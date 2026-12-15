#include "luau.h"
#include "lopcodes.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

#define USE (void)vm; (void)th; (void)base; (void)nargs
#define NATIVE(n) static int n(lvm* vm, LThread* th, int base, int nargs)
#define ARG(i) ((i) < nargs ? th->stack[base + (i)] : lv_nil())
#define PI 3.14159265358979323846

static const double WAIT_MIN = 1.0 / 30.0;

static vr_place* PL(lvm* vm)
{
    return &vm->scene->place;
}

static vr_inst* INST(lvm* vm, int idx)
{
    return &vm->scene->place.inst[idx];
}

static int valid_inst(lvm* vm, int idx)
{
    return idx >= 0 && idx < vm->scene->place.count;
}

static Value sv(lvm* vm, const char* s)
{
    LStr* str = lstr_c(vm, s);
    return str ? lv_obj(LT_STR, str) : lv_nil();
}

static const char* vstr(Value v)
{
    return v.t == LT_STR ? ((LStr*)v.u.o)->s : NULL;
}

static int push(lvm* vm, LThread* th, Value v)
{
    return lvm_push(vm, th, v) ? 1 : -2;
}

static LUd* as_ud(Value v, int kind)
{
    if (v.t == LT_UD && ((LUd*)v.u.o)->kind == kind) return (LUd*)v.u.o;
    return NULL;
}

static int as_inst(Value v)
{
    LUd* u = as_ud(v, UD_INSTANCE);
    return u ? u->i0 : -1;
}

static int get_num(lvm* vm, Value v, double def, const char* what, double* out)
{
    if (v.t == LT_NIL) {
        *out = def;
        return 1;
    }
    if (lv_tonumber(v, out)) return 1;
    lvm_error(vm, "invalid argument to %s (number expected, got %s)", what, lv_typename(v));
    return 0;
}

static int need_num(lvm* vm, Value v, const char* what, double* out)
{
    if (v.t == LT_NUM) {
        *out = v.u.n;
        return 1;
    }
    if (v.t == LT_STR && lv_tonumber(v, out)) return 1;
    lvm_error(vm, "invalid argument to %s (number expected, got %s)", what, lv_typename(v));
    return 0;
}

static Value mk_vec(lvm* vm, v3 v)
{
    LUd* u = lud_new(vm, UD_VEC3);
    if (!u) return lv_nil();
    u->d.v = v;
    return lv_obj(LT_UD, u);
}

static Value mk_cf(lvm* vm, cfr c)
{
    LUd* u = lud_new(vm, UD_CFRAME);
    if (!u) return lv_nil();
    u->d.cf = c;
    return lv_obj(LT_UD, u);
}

static Value mk_col(lvm* vm, v3 c)
{
    LUd* u = lud_new(vm, UD_COLOR3);
    if (!u) return lv_nil();
    u->d.v = c;
    return lv_obj(LT_UD, u);
}

static Value mk_signal(lvm* vm)
{
    LUd* u = lud_new(vm, UD_SIGNAL);
    return u ? lv_obj(LT_UD, u) : lv_nil();
}

static cfr cf_pos(v3 p)
{
    cfr c = cf_identity();
    c.p = p;
    return c;
}

static cfr rot_x(float a)
{
    cfr c = cf_identity();
    float co = cosf(a), si = sinf(a);
    c.r[4] = co; c.r[5] = -si; c.r[7] = si; c.r[8] = co;
    return c;
}

static cfr rot_y(float a)
{
    cfr c = cf_identity();
    float co = cosf(a), si = sinf(a);
    c.r[0] = co; c.r[2] = si; c.r[6] = -si; c.r[8] = co;
    return c;
}

static cfr rot_z(float a)
{
    cfr c = cf_identity();
    float co = cosf(a), si = sinf(a);
    c.r[0] = co; c.r[1] = -si; c.r[3] = si; c.r[4] = co;
    return c;
}

static cfr euler_yxz(float rx, float ry, float rz)
{
    cfr a = rot_y(ry), b = rot_x(rx), c = rot_z(rz), t;
    t = cf_mul(&a, &b);
    return cf_mul(&t, &c);
}

static void to_orientation(const cfr* c, float* rx, float* ry, float* rz)
{
    float s = -c->r[5];
    if (s > 1) s = 1;
    if (s < -1) s = -1;
    *rx = asinf(s);
    if (fabsf(s) < 0.99999f) {
        *ry = atan2f(c->r[2], c->r[8]);
        *rz = atan2f(c->r[3], c->r[4]);
    } else {
        *ry = atan2f(-c->r[6], c->r[0]);
        *rz = 0;
    }
}

static void to_euler_xyz(const cfr* c, float* rx, float* ry, float* rz)
{
    float s = c->r[2];
    if (s > 1) s = 1;
    if (s < -1) s = -1;
    *ry = asinf(s);
    if (fabsf(s) < 0.99999f) {
        *rx = atan2f(-c->r[5], c->r[8]);
        *rz = atan2f(-c->r[1], c->r[0]);
    } else {
        *rx = atan2f(c->r[7], c->r[4]);
        *rz = 0;
    }
}

static cfr look_at(v3 pos, v3 at, v3 up)
{
    cfr c = cf_identity();
    v3 f = v3sub(at, pos), r, u;
    if (v3len(f) < 1e-9f) {
        c.p = pos;
        return c;
    }
    f = v3norm(f);
    r = v3cross(f, up);
    if (v3len(r) < 1e-6f) r = v3cross(f, v3make(0, 0, fabsf(f.y) > 0 ? -1.0f : 1.0f));
    if (v3len(r) < 1e-6f) r = v3make(1, 0, 0);
    r = v3norm(r);
    u = v3cross(r, f);
    c.r[0] = r.x; c.r[3] = r.y; c.r[6] = r.z;
    c.r[1] = u.x; c.r[4] = u.y; c.r[7] = u.z;
    c.r[2] = -f.x; c.r[5] = -f.y; c.r[8] = -f.z;
    c.p = pos;
    return c;
}

static cfr axis_angle(v3 axis, float a)
{
    cfr c = cf_identity();
    float q[4], s;
    axis = v3norm(axis);
    s = sinf(a * 0.5f);
    q[0] = axis.x * s;
    q[1] = axis.y * s;
    q[2] = axis.z * s;
    q[3] = cosf(a * 0.5f);
    cf_from_quat(&c, q);
    return c;
}

typedef struct {
    const char* name;
    int value;
} EnumItemDef;

typedef struct {
    const char* name;
    const EnumItemDef* items;
} EnumDef;

static const EnumItemDef e_style[] = { { "Linear", 0 }, { "Sine", 1 }, { "Back", 2 }, { "Quad", 3 }, { "Quart", 4 }, { "Quint", 5 }, { "Bounce", 6 }, { "Elastic", 7 }, { "Exponential", 8 }, { "Circular", 9 }, { "Cubic", 10 }, { NULL, 0 } };
static const EnumItemDef e_dir[] = { { "In", 0 }, { "Out", 1 }, { "InOut", 2 }, { NULL, 0 } };
static const EnumItemDef e_material[] = { { "Plastic", 256 }, { "SmoothPlastic", 272 }, { "Neon", 288 }, { "Wood", 512 }, { "WoodPlanks", 528 }, { "Marble", 784 }, { "Basalt", 788 }, { "Slate", 800 }, { "CrackedLava", 804 }, { "Concrete", 816 }, { "Limestone", 820 }, { "Granite", 832 }, { "Pavement", 836 }, { "Brick", 848 }, { "Pebble", 864 }, { "Cobblestone", 880 }, { "Rock", 896 }, { "Sandstone", 912 }, { "CorrodedMetal", 1040 }, { "DiamondPlate", 1056 }, { "Foil", 1072 }, { "Metal", 1088 }, { "Grass", 1280 }, { "LeafyGrass", 1284 }, { "Sand", 1296 }, { "Fabric", 1312 }, { "Snow", 1328 }, { "Mud", 1344 }, { "Ground", 1360 }, { "Asphalt", 1376 }, { "Salt", 1392 }, { "Ice", 1536 }, { "Glacier", 1552 }, { "Glass", 1568 }, { "ForceField", 1584 }, { "Air", 1792 }, { "Water", 2048 }, { NULL, 0 } };
static const EnumItemDef e_parttype[] = { { "Ball", 0 }, { "Block", 1 }, { "Cylinder", 2 }, { NULL, 0 } };
static const EnumItemDef e_playback[] = { { "Begin", 0 }, { "Delayed", 1 }, { "Playing", 2 }, { "Paused", 3 }, { "Completed", 4 }, { "Cancelled", 5 }, { NULL, 0 } };
static const EnumItemDef e_renderprio[] = { { "First", 0 }, { "Input", 100 }, { "Camera", 200 }, { "Character", 300 }, { "Last", 2000 }, { NULL, 0 } };
static const EnumItemDef e_normal[] = { { "Right", 0 }, { "Top", 1 }, { "Back", 2 }, { "Left", 3 }, { "Bottom", 4 }, { "Front", 5 }, { NULL, 0 } };
static const EnumItemDef e_surface[] = { { "Smooth", 0 }, { "Glue", 1 }, { "Weld", 2 }, { "Studs", 3 }, { "Inlet", 4 }, { "Universal", 5 }, { "Hinge", 6 }, { "Motor", 7 }, { "SteppingMotor", 8 }, { "SmoothNoOutlines", 10 }, { NULL, 0 } };

static const EnumDef enum_defs[] = {
    { "EasingStyle", e_style },
    { "EasingDirection", e_dir },
    { "Material", e_material },
    { "PartType", e_parttype },
    { "PlaybackState", e_playback },
    { "RenderPriority", e_renderprio },
    { "NormalId", e_normal },
    { "SurfaceType", e_surface },
    { NULL, NULL }
};

enum { EN_STYLE = 0, EN_DIR, EN_MATERIAL, EN_PARTTYPE, EN_PLAYBACK };

static Value mk_enumitem(lvm* vm, int type, int value)
{
    const EnumItemDef* it;
    LUd* u;
    for (it = enum_defs[type].items; it->name; it++)
        if (it->value == value) break;
    u = lud_new(vm, UD_ENUMITEM);
    if (!u) return lv_nil();
    u->i0 = type;
    u->i1 = value;
    u->s0 = lstr_c(vm, it->name ? it->name : "Unknown");
    return lv_obj(LT_UD, u);
}

static int enum_value(lvm* vm, Value v, int type, int* out)
{
    LUd* u = as_ud(v, UD_ENUMITEM);
    if (u && u->i0 == type) {
        *out = u->i1;
        return 1;
    }
    if (v.t == LT_NUM) {
        *out = (int)v.u.n;
        return 1;
    }
    if (v.t == LT_STR) {
        const EnumItemDef* it;
        for (it = enum_defs[type].items; it->name; it++)
            if (!strcmp(it->name, vstr(v))) {
                *out = it->value;
                return 1;
            }
    }
    lvm_error(vm, "invalid value for Enum.%s", enum_defs[type].name);
    return 0;
}

static const char* service_names[] = { "Workspace", "Lighting", "RunService", "TweenService", "Players", "ReplicatedStorage", "ReplicatedFirst",
    "ServerStorage", "ServerScriptService", "StarterGui", "StarterPack", "StarterPlayer", "SoundService", "Teams", "Chat", "Debris",
    "UserInputService", "ContextActionService", "HttpService", "CollectionService", "MarketplaceService", "TextService", "PhysicsService",
    "GuiService", "BadgeService", "DataStoreService", "MessagingService", "PathfindingService", "TeleportService", "LocalizationService", NULL };

static int is_service_name(const char* n)
{
    int i;
    for (i = 0; service_names[i]; i++)
        if (!strcmp(service_names[i], n)) return 1;
    return 0;
}

static int find_child_class(lvm* vm, int parent, const char* cls)
{
    return vr_place_find_child_class(PL(vm), parent, cls);
}

static int get_service(lvm* vm, const char* name)
{
    int idx = find_child_class(vm, vm->game, name);
    if (idx >= 0) return idx;
    if (!is_service_name(name)) return -1;
    idx = vr_place_new_inst(PL(vm), name, name, vm->game);
    return idx;
}

LUd* llib_instance(lvm* vm, int idx)
{
    LUd* u;
    if (!valid_inst(vm, idx)) return NULL;
    if (idx >= vm->inst_ud_cap) {
        int nc = vm->inst_ud_cap ? vm->inst_ud_cap : 256, i;
        LUd** na;
        while (nc <= idx) nc *= 2;
        na = (LUd**)realloc(vm->inst_ud, sizeof(LUd*) * (size_t)nc);
        if (!na) return NULL;
        for (i = vm->inst_ud_cap; i < nc; i++) na[i] = NULL;
        vm->inst_ud = na;
        vm->inst_ud_cap = nc;
    }
    if (vm->inst_ud[idx]) return vm->inst_ud[idx];
    u = lud_new(vm, UD_INSTANCE);
    if (!u) return NULL;
    u->i0 = idx;
    vm->inst_ud[idx] = u;
    return u;
}

static Value inst_val(lvm* vm, int idx)
{
    LUd* u = idx >= 0 ? llib_instance(vm, idx) : NULL;
    return u ? lv_obj(LT_UD, u) : lv_nil();
}

static int isa(lvm* vm, int idx, const char* cls)
{
    vr_inst* in = INST(vm, idx);
    if (!strcmp(in->cls, cls) || !strcmp(cls, "Instance")) return 1;
    if (in->kind == VK_PART && (!strcmp(cls, "BasePart") || !strcmp(cls, "PVInstance"))) return 1;
    if (in->kind == VK_PART && !strcmp(cls, "FormFactorPart") && (!strcmp(in->cls, "Part") || !strcmp(in->cls, "WedgePart") || !strcmp(in->cls, "CornerWedgePart"))) return 1;
    if (in->kind == VK_PART && !strcmp(cls, "Part") && (!strcmp(in->cls, "SpawnLocation") || !strcmp(in->cls, "Seat"))) return 1;
    if ((in->kind == VK_MODEL || in->kind == VK_WORKSPACE) && (!strcmp(cls, "PVInstance") || !strcmp(cls, "Model"))) return 1;
    if ((in->kind == VK_SCRIPT || in->kind == VK_LOCALSCRIPT) && (!strcmp(cls, "BaseScript") || !strcmp(cls, "LuaSourceContainer"))) return 1;
    if (in->kind == VK_LOCALSCRIPT && !strcmp(cls, "Script")) return 1;
    if (in->kind == VK_MODULESCRIPT && !strcmp(cls, "LuaSourceContainer")) return 1;
    if (in->kind == VK_MESH && (!strcmp(cls, "DataModelMesh") || (!strcmp(cls, "FileMesh") && !strcmp(in->cls, "SpecialMesh")) || (!strcmp(cls, "BevelMesh") && strcmp(in->cls, "SpecialMesh")))) return 1;
    if (idx == vm->game && !strcmp(cls, "ServiceProvider")) return 1;
    return 0;
}

static void touch(lvm* vm, int idx)
{
    vr_inst_touch(vm->scene, idx);
}

static void lighting_changed(lvm* vm)
{
    vr_compute_lighting(vm->scene);
}

static void model_bounds(lvm* vm, int idx, v3* mn, v3* mx, int* any)
{
    int c, guard = 0;
    vr_inst* in = INST(vm, idx);
    if (in->kind == VK_PART) {
        v3 h = v3scale(in->size, 0.5f), e;
        e.x = fabsf(in->cf.r[0]) * h.x + fabsf(in->cf.r[1]) * h.y + fabsf(in->cf.r[2]) * h.z;
        e.y = fabsf(in->cf.r[3]) * h.x + fabsf(in->cf.r[4]) * h.y + fabsf(in->cf.r[5]) * h.z;
        e.z = fabsf(in->cf.r[6]) * h.x + fabsf(in->cf.r[7]) * h.y + fabsf(in->cf.r[8]) * h.z;
        mn->x = fminf(mn->x, in->cf.p.x - e.x); mn->y = fminf(mn->y, in->cf.p.y - e.y); mn->z = fminf(mn->z, in->cf.p.z - e.z);
        mx->x = fmaxf(mx->x, in->cf.p.x + e.x); mx->y = fmaxf(mx->y, in->cf.p.y + e.y); mx->z = fmaxf(mx->z, in->cf.p.z + e.z);
        *any = 1;
    }
    for (c = in->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) model_bounds(vm, c, mn, mx, any);
}

static cfr get_pivot(lvm* vm, int idx)
{
    vr_inst* in = INST(vm, idx);
    v3 mn = v3make(1e30f, 1e30f, 1e30f), mx = v3make(-1e30f, -1e30f, -1e30f);
    int any = 0;
    if (in->kind == VK_PART) return in->cf;
    model_bounds(vm, idx, &mn, &mx, &any);
    if (!any) return cf_identity();
    return cf_pos(v3scale(v3add(mn, mx), 0.5f));
}

static void move_parts(lvm* vm, int idx, const cfr* delta, int depth)
{
    int c, guard = 0;
    vr_inst* in = INST(vm, idx);
    if (depth > 256) return;
    if (in->kind == VK_PART) in->cf = cf_mul(delta, &in->cf);
    for (c = in->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) move_parts(vm, c, delta, depth + 1);
}

static void pivot_to(lvm* vm, int idx, cfr target)
{
    cfr cur = get_pivot(vm, idx), inv = cf_inverse(&cur), delta = cf_mul(&target, &inv);
    move_parts(vm, idx, &delta, 0);
    touch(vm, idx);
}

static void kill_tree(lvm* vm, int idx, int depth)
{
    int c, guard = 0;
    if (depth > 256) return;
    INST(vm, idx)->alive = 0;
    for (c = INST(vm, idx)->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) kill_tree(vm, c, depth + 1);
}

static void fmt_time_of_day(float ct, char* buf, size_t n)
{
    int sec = (int)floor(fmod(ct, 24.0) * 3600.0 + 0.5);
    if (sec < 0) sec += 86400;
    snprintf(buf, n, "%02d:%02d:%02d", (sec / 3600) % 24, (sec / 60) % 60, sec % 60);
}

static int read_prop(lvm* vm, int idx, const char* k, Value* out)
{
    vr_inst* in = INST(vm, idx);
    vr_lighting* L = &PL(vm)->lighting;
    if (!strcmp(k, "Name")) { *out = sv(vm, in->name); return 1; }
    if (!strcmp(k, "ClassName")) { *out = sv(vm, in->cls); return 1; }
    if (!strcmp(k, "Parent")) { *out = in->parent >= 0 ? inst_val(vm, in->parent) : lv_nil(); return 1; }
    if (in->kind == VK_PART || in->kind == VK_CAMERA) {
        if (!strcmp(k, "CFrame")) { *out = mk_cf(vm, in->cf); return 1; }
        if (!strcmp(k, "Position")) { *out = mk_vec(vm, in->cf.p); return 1; }
        if (!strcmp(k, "Focus") && in->kind == VK_CAMERA) { *out = mk_cf(vm, in->cf); return 1; }
        if (!strcmp(k, "FieldOfView") && in->kind == VK_CAMERA) { *out = lv_num(70); return 1; }
    }
    if (in->kind == VK_PART) {
        if (!strcmp(k, "Size")) { *out = mk_vec(vm, in->size); return 1; }
        if (!strcmp(k, "Color")) { *out = mk_col(vm, in->color); return 1; }
        if (!strcmp(k, "Transparency")) { *out = lv_num(in->transparency); return 1; }
        if (!strcmp(k, "Anchored")) { *out = lv_bool(in->anchored); return 1; }
        if (!strcmp(k, "CanCollide")) { *out = lv_bool(in->cancollide); return 1; }
        if (!strcmp(k, "Material")) { *out = mk_enumitem(vm, EN_MATERIAL, in->material); return 1; }
        if (!strcmp(k, "Orientation") || !strcmp(k, "Rotation")) {
            float rx, ry, rz;
            if (k[0] == 'O') to_orientation(&in->cf, &rx, &ry, &rz);
            else to_euler_xyz(&in->cf, &rx, &ry, &rz);
            *out = mk_vec(vm, v3make(rx * (float)(180.0 / PI), ry * (float)(180.0 / PI), rz * (float)(180.0 / PI)));
            return 1;
        }
        if (!strcmp(k, "Shape")) { *out = mk_enumitem(vm, EN_PARTTYPE, in->shape == VS_BALL ? 0 : in->shape == VS_CYLINDER ? 2 : 1); return 1; }
        if (!strcmp(k, "Velocity") || !strcmp(k, "AssemblyLinearVelocity") || !strcmp(k, "AssemblyAngularVelocity") || !strcmp(k, "RotVelocity")) { *out = mk_vec(vm, v3make(0, 0, 0)); return 1; }
        if (!strcmp(k, "Reflectance")) { *out = lv_num(0); return 1; }
        if (!strcmp(k, "Locked") || !strcmp(k, "Massless")) { *out = lv_bool(0); return 1; }
        if (!strcmp(k, "CastShadow") || !strcmp(k, "CanTouch") || !strcmp(k, "CanQuery") || !strcmp(k, "Archivable")) { *out = lv_bool(1); return 1; }
    }
    if (in->kind == VK_MESH) {
        if (!strcmp(k, "Scale")) { *out = mk_vec(vm, in->mscale); return 1; }
        if (!strcmp(k, "Offset")) { *out = mk_vec(vm, in->moffset); return 1; }
    }
    if (in->kind == VK_SCRIPT || in->kind == VK_LOCALSCRIPT) {
        if (!strcmp(k, "Disabled")) { *out = lv_bool(in->disabled); return 1; }
        if (!strcmp(k, "Enabled")) { *out = lv_bool(!in->disabled); return 1; }
    }
    if (in->kind == VK_LIGHTING) {
        if (!strcmp(k, "ClockTime")) { *out = lv_num(L->clock_time); return 1; }
        if (!strcmp(k, "TimeOfDay")) {
            char buf[32];
            fmt_time_of_day(L->clock_time, buf, sizeof(buf));
            *out = sv(vm, buf);
            return 1;
        }
        if (!strcmp(k, "Ambient")) { *out = mk_col(vm, L->ambient); return 1; }
        if (!strcmp(k, "OutdoorAmbient")) { *out = mk_col(vm, L->outdoor_ambient); return 1; }
        if (!strcmp(k, "FogColor")) { *out = mk_col(vm, L->fog_color); return 1; }
        if (!strcmp(k, "FogEnd")) { *out = lv_num(L->fog_end); return 1; }
        if (!strcmp(k, "FogStart")) { *out = lv_num(L->fog_start); return 1; }
        if (!strcmp(k, "Brightness")) { *out = lv_num(L->brightness); return 1; }
    }
    return 0;
}

static int arg_vec(lvm* vm, Value v, const char* what, v3* out)
{
    LUd* u = as_ud(v, UD_VEC3);
    if (!u) {
        lvm_error(vm, "%s expects a Vector3, got %s", what, lv_typename(v));
        return 0;
    }
    *out = u->d.v;
    return 1;
}

static int arg_col(lvm* vm, Value v, const char* what, v3* out)
{
    LUd* u = as_ud(v, UD_COLOR3);
    if (!u) {
        lvm_error(vm, "%s expects a Color3, got %s", what, lv_typename(v));
        return 0;
    }
    *out = u->d.v;
    return 1;
}

static int arg_cf(lvm* vm, Value v, const char* what, cfr* out)
{
    LUd* u = as_ud(v, UD_CFRAME);
    if (!u) {
        lvm_error(vm, "%s expects a CFrame, got %s", what, lv_typename(v));
        return 0;
    }
    *out = u->d.cf;
    return 1;
}

static int finite3(v3 v)
{
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z) && fabsf(v.x) < 1e7f && fabsf(v.y) < 1e7f && fabsf(v.z) < 1e7f;
}

static int finite_cf(const cfr* c)
{
    int i;
    for (i = 0; i < 9; i++)
        if (!isfinite(c->r[i])) return 0;
    return finite3(c->p);
}

static int set_parent(lvm* vm, int idx, Value v)
{
    int p = -1;
    if (v.t != LT_NIL) {
        p = as_inst(v);
        if (p < 0) return lvm_error(vm, "Parent must be an Instance or nil"), 0;
        if (idx == vm->game) return lvm_error(vm, "cannot change the parent of the DataModel"), 0;
        {
            int a = p, guard = 0;
            while (a >= 0 && guard++ < PL(vm)->count) {
                if (a == idx) return lvm_error(vm, "attempt to set parent of %s to a descendant", INST(vm, idx)->name), 0;
                a = INST(vm, a)->parent;
            }
        }
    }
    touch(vm, idx);
    vr_place_set_parent(PL(vm), idx, p);
    touch(vm, idx);
    return 1;
}

static int write_prop(lvm* vm, int idx, const char* k, Value v)
{
    vr_inst* in = INST(vm, idx);
    vr_lighting* L = &PL(vm)->lighting;
    double d;
    if (!strcmp(k, "Name")) {
        LStr* s = v.t == LT_STR ? (LStr*)v.u.o : lv_tostring(vm, v);
        char* n;
        if (!s) return lvm_error(vm, "out of memory"), 0;
        n = vr_strdup(s->s);
        if (!n) return lvm_error(vm, "out of memory"), 0;
        free(in->name);
        in->name = n;
        return 1;
    }
    if (!strcmp(k, "Parent")) return set_parent(vm, idx, v);
    if (in->kind == VK_PART || in->kind == VK_CAMERA) {
        if (!strcmp(k, "CFrame") || (in->kind == VK_CAMERA && !strcmp(k, "Focus"))) {
            cfr c;
            if (!arg_cf(vm, v, k, &c)) return 0;
            if (!finite_cf(&c)) return 1;
            if (k[0] == 'C') in->cf = c;
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Position")) {
            v3 p;
            if (!arg_vec(vm, v, k, &p)) return 0;
            if (!finite3(p)) return 1;
            in->cf.p = p;
            touch(vm, idx);
            return 1;
        }
        if (in->kind == VK_CAMERA && (!strcmp(k, "FieldOfView") || !strcmp(k, "CameraType") || !strcmp(k, "CameraSubject"))) return 1;
    }
    if (in->kind == VK_PART) {
        if (!strcmp(k, "Size")) {
            v3 s;
            if (!arg_vec(vm, v, k, &s)) return 0;
            if (!finite3(s)) return 1;
            in->size = v3make(fmaxf(s.x, 0.001f), fmaxf(s.y, 0.001f), fmaxf(s.z, 0.001f));
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Color")) {
            v3 c;
            if (!arg_col(vm, v, k, &c)) return 0;
            in->color = c;
            in->has_color3 = 1;
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "BrickColor")) {
            LUd* u = as_ud(v, UD_COLOR3);
            if (!u) return lvm_error(vm, "BrickColor expects a BrickColor"), 0;
            in->color = u->d.v;
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Transparency")) {
            if (!need_num(vm, v, k, &d)) return 0;
            if (d != d) d = 0;
            in->transparency = (float)(d < 0 ? 0 : d > 1 ? 1 : d);
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Anchored")) { in->anchored = lv_truthy(v); return 1; }
        if (!strcmp(k, "CanCollide")) { in->cancollide = lv_truthy(v); touch(vm, idx); return 1; }
        if (!strcmp(k, "Material")) {
            int m;
            if (!enum_value(vm, v, EN_MATERIAL, &m)) return 0;
            in->material = m;
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Orientation") || !strcmp(k, "Rotation")) {
            v3 o;
            cfr c;
            float f = (float)(PI / 180.0);
            if (!arg_vec(vm, v, k, &o)) return 0;
            if (!finite3(o)) return 1;
            c = k[0] == 'O' ? euler_yxz(o.x * f, o.y * f, o.z * f) : cf_from_euler_xyz(o.x * f, o.y * f, o.z * f);
            c.p = in->cf.p;
            in->cf = c;
            touch(vm, idx);
            return 1;
        }
        if (!strcmp(k, "Velocity") || !strcmp(k, "AssemblyLinearVelocity") || !strcmp(k, "AssemblyAngularVelocity") || !strcmp(k, "RotVelocity") ||
            !strcmp(k, "Reflectance") || !strcmp(k, "Locked") || !strcmp(k, "Massless") || !strcmp(k, "CastShadow") || !strcmp(k, "CanTouch") ||
            !strcmp(k, "CanQuery") || !strcmp(k, "Archivable") || !strcmp(k, "TopSurface") || !strcmp(k, "BottomSurface") ||
            !strcmp(k, "LeftSurface") || !strcmp(k, "RightSurface") || !strcmp(k, "FrontSurface") || !strcmp(k, "BackSurface") || !strcmp(k, "CollisionGroup"))
            return 1;
    }
    if (in->kind == VK_MESH) {
        v3 s;
        if (!strcmp(k, "Scale") || !strcmp(k, "Offset")) {
            if (!arg_vec(vm, v, k, &s)) return 0;
            if (!finite3(s)) return 1;
            if (k[0] == 'S') in->mscale = s;
            else in->moffset = s;
            touch(vm, idx);
            return 1;
        }
    }
    if (in->kind == VK_SCRIPT || in->kind == VK_LOCALSCRIPT) {
        if (!strcmp(k, "Disabled")) { in->disabled = lv_truthy(v); return 1; }
        if (!strcmp(k, "Enabled")) { in->disabled = !lv_truthy(v); return 1; }
    }
    if (in->kind == VK_LIGHTING) {
        if (!strcmp(k, "ClockTime")) {
            if (!need_num(vm, v, k, &d)) return 0;
            if (d == d && fabs(d) < 1e9) {
                d = fmod(d, 24.0);
                if (d < 0) d += 24.0;
                L->clock_time = (float)d;
                lighting_changed(vm);
            }
            return 1;
        }
        if (!strcmp(k, "TimeOfDay")) {
            long h = 0, m = 0, s = 0;
            char* e;
            const char* t = vstr(v);
            if (!t) return lvm_error(vm, "TimeOfDay expects a string"), 0;
            h = strtol(t, &e, 10);
            if (e != t) {
                if (*e == ':') m = strtol(e + 1, &e, 10);
                if (*e == ':') s = strtol(e + 1, &e, 10);
                L->clock_time = (float)fmod(fabs(h + m / 60.0 + s / 3600.0), 24.0);
                lighting_changed(vm);
            }
            return 1;
        }
        if (!strcmp(k, "Ambient") || !strcmp(k, "OutdoorAmbient") || !strcmp(k, "FogColor")) {
            v3 c;
            if (!arg_col(vm, v, k, &c)) return 0;
            if (k[0] == 'A') L->ambient = c;
            else if (k[0] == 'O') L->outdoor_ambient = c;
            else L->fog_color = c;
            lighting_changed(vm);
            return 1;
        }
        if (!strcmp(k, "FogEnd") || !strcmp(k, "FogStart") || !strcmp(k, "Brightness")) {
            if (!need_num(vm, v, k, &d)) return 0;
            if (d != d || fabs(d) > 1e9) return 1;
            if (!strcmp(k, "FogEnd")) L->fog_end = (float)d;
            else if (!strcmp(k, "FogStart")) L->fog_start = (float)d;
            else L->brightness = (float)d;
            lighting_changed(vm);
            return 1;
        }
        if (!strcmp(k, "GlobalShadows") || !strcmp(k, "ShadowSoftness") || !strcmp(k, "EnvironmentDiffuseScale") || !strcmp(k, "EnvironmentSpecularScale") ||
            !strcmp(k, "ExposureCompensation") || !strcmp(k, "GeographicLatitude") || !strcmp(k, "ColorShift_Top") || !strcmp(k, "ColorShift_Bottom"))
            return 1;
    }
    return -1;
}

static Value method_table_get(lvm* vm, const char* tname, Value key)
{
    Value t = ltab_get(vm->registry, sv(vm, tname));
    if (t.t != LT_TABLE) return lv_nil();
    return ltab_get((LTable*)t.u.o, key);
}

static Value inst_index(lvm* vm, int idx, Value key, int* err)
{
    const char* k = vstr(key);
    vr_inst* in;
    Value out = lv_nil();
    int c;
    if (!k) {
        lvm_error(vm, "attempt to index Instance with %s", lv_typename(key));
        *err = 1;
        return out;
    }
    if (read_prop(vm, idx, k, &out)) return out;
    out = method_table_get(vm, "Instance", key);
    if (out.t != LT_NIL) return out;
    in = INST(vm, idx);
    if (!strcmp(in->cls, "RunService")) {
        if (!strcmp(k, "Heartbeat")) return lv_obj(LT_UD, vm->sig_heartbeat);
        if (!strcmp(k, "Stepped") || !strcmp(k, "PreSimulation") || !strcmp(k, "PostSimulation")) return lv_obj(LT_UD, !strcmp(k, "PostSimulation") ? vm->sig_heartbeat : vm->sig_stepped);
        if (!strcmp(k, "RenderStepped") || !strcmp(k, "PreRender")) return lv_obj(LT_UD, vm->sig_render);
    }
    if (in->kind == VK_WORKSPACE) {
        if (!strcmp(k, "CurrentCamera")) return inst_val(vm, find_child_class(vm, idx, "Camera"));
        if (!strcmp(k, "Gravity")) return lv_num(196.2);
        if (!strcmp(k, "DistributedGameTime")) return lv_num(vm->time);
    }
    if (!strcmp(in->cls, "Players")) {
        if (!strcmp(k, "LocalPlayer")) return lv_nil();
        if (!strcmp(k, "PlayerAdded") || !strcmp(k, "PlayerRemoving")) return mk_signal(vm);
    }
    if (idx == vm->game) {
        int s;
        if (!strcmp(k, "Workspace") || !strcmp(k, "workspace")) return inst_val(vm, get_service(vm, "Workspace"));
        if (!strcmp(k, "PlaceId") || !strcmp(k, "GameId") || !strcmp(k, "CreatorId")) return lv_num(0);
        if (!strcmp(k, "JobId")) return sv(vm, "");
        s = find_child_class(vm, idx, k);
        if (s >= 0) return inst_val(vm, s);
    }
    if (!strcmp(k, "Changed") || !strcmp(k, "ChildAdded") || !strcmp(k, "ChildRemoved") || !strcmp(k, "DescendantAdded") || !strcmp(k, "DescendantRemoving") ||
        !strcmp(k, "AncestryChanged") || !strcmp(k, "Destroying") || ((in->kind == VK_PART) && (!strcmp(k, "Touched") || !strcmp(k, "TouchEnded"))) ||
        !strcmp(k, "AttributeChanged"))
        return mk_signal(vm);
    c = vr_place_find_child(PL(vm), idx, k);
    if (c >= 0) return inst_val(vm, c);
    lvm_error(vm, "%s is not a valid member of %s \"%s\"", k, in->cls, in->name);
    *err = 1;
    return lv_nil();
}

static double ease(int style, int dir, double t)
{
    double r;
    if (t <= 0) return 0;
    if (t >= 1) return 1;
    if (dir == 0) {
        switch (style) {
        case 0: return t;
        case 1: return 1 - cos(t * PI / 2);
        case 2: { double c1 = 1.70158, c3 = c1 + 1; return c3 * t * t * t - c1 * t * t; }
        case 3: return t * t;
        case 4: return t * t * t * t;
        case 5: return t * t * t * t * t;
        case 6: return 1 - ease(6, 1, 1 - t);
        case 7: return -pow(2, 10 * t - 10) * sin((t * 10 - 10.75) * (2 * PI / 3));
        case 8: return pow(2, 10 * t - 10);
        case 9: return 1 - sqrt(1 - t * t);
        case 10: return t * t * t;
        default: return t;
        }
    }
    if (dir == 1) {
        if (style == 6) {
            double n1 = 7.5625, d1 = 2.75;
            if (t < 1 / d1) return n1 * t * t;
            if (t < 2 / d1) { t -= 1.5 / d1; return n1 * t * t + 0.75; }
            if (t < 2.5 / d1) { t -= 2.25 / d1; return n1 * t * t + 0.9375; }
            t -= 2.625 / d1;
            return n1 * t * t + 0.984375;
        }
        return 1 - ease(style, 0, 1 - t);
    }
    if (t < 0.5) r = ease(style, 0, t * 2) * 0.5;
    else r = 1 - ease(style, 0, 2 - t * 2) * 0.5;
    return r;
}

static Value lerp_value(lvm* vm, Value a, Value b, double t)
{
    LUd *ua, *ub;
    if (a.t == LT_NUM && b.t == LT_NUM) return lv_num(a.u.n + (b.u.n - a.u.n) * t);
    if (a.t == LT_UD && b.t == LT_UD) {
        ua = (LUd*)a.u.o;
        ub = (LUd*)b.u.o;
        if (ua->kind == ub->kind) {
            if (ua->kind == UD_VEC3) return mk_vec(vm, v3lerp(ua->d.v, ub->d.v, (float)t));
            if (ua->kind == UD_COLOR3) return mk_col(vm, v3lerp(ua->d.v, ub->d.v, (float)t));
            if (ua->kind == UD_CFRAME) {
                cfr c = cf_lerp(&ua->d.cf, &ub->d.cf, (float)t);
                c.p = v3lerp(ua->d.cf.p, ub->d.cf.p, (float)t);
                return mk_cf(vm, c);
            }
        }
    }
    return t < 1 ? a : b;
}

static void fire_signal(lvm* vm, LUd* sig, Value* args, int nargs);

static void tween_apply(lvm* vm, LTween* tw, double a)
{
    int k;
    if (!valid_inst(vm, tw->inst)) return;
    for (k = 0; k < tw->nprops; k++) {
        Value v = lerp_value(vm, tw->from[k], tw->to[k], a);
        if (write_prop(vm, tw->inst, tw->pname[k]->s, v) != 1) vm->err_set = 0;
    }
}

static void tween_remove_active(lvm* vm, LTween* tw)
{
    int i;
    for (i = 0; i < vm->ntweens; i++) {
        if (vm->tweens[i] == tw) {
            vm->tweens[i] = vm->tweens[--vm->ntweens];
            return;
        }
    }
}

static void tween_finish(lvm* vm, LTween* tw, int state)
{
    Value arg;
    tw->playing = 0;
    tween_remove_active(vm, tw);
    arg = mk_enumitem(vm, EN_PLAYBACK, state);
    if (tw->completed) fire_signal(vm, tw->completed, &arg, 1);
}

static void tween_update(lvm* vm, LTween* tw, double dt)
{
    double e, cyc_len, u, t;
    long long cyc;
    tw->elapsed += dt;
    e = tw->elapsed - tw->delay;
    if (e < 0) return;
    if (tw->time <= 0) {
        tween_apply(vm, tw, tw->reverses ? 0 : 1);
        tween_finish(vm, tw, 4);
        return;
    }
    cyc_len = tw->time * (tw->reverses ? 2 : 1);
    cyc = (long long)floor(e / cyc_len);
    if (tw->repeat >= 0 && cyc > tw->repeat) {
        tween_apply(vm, tw, tw->reverses ? 0 : 1);
        tween_finish(vm, tw, 4);
        return;
    }
    u = e - (double)cyc * cyc_len;
    t = u < tw->time ? u / tw->time : 1 - (u - tw->time) / tw->time;
    tween_apply(vm, tw, ease(tw->style, tw->dir, t));
}

void llib_ud_traverse(lvm* vm, LUd* u)
{
    if (u->kind == UD_TWEEN && u->ptr) {
        LTween* tw = (LTween*)u->ptr;
        int k;
        if (tw->completed) lgc_mark_obj(vm, &tw->completed->h);
        for (k = 0; k < tw->nprops; k++) {
            if (tw->pname[k]) lgc_mark_obj(vm, &tw->pname[k]->h);
            lgc_mark_value(vm, tw->from[k]);
            lgc_mark_value(vm, tw->to[k]);
        }
    }
    if (u->kind == UD_INSTANCE && u->ptr) lgc_mark_obj(vm, (GCObj*)u->ptr);
}

void llib_ud_free(lvm* vm, LUd* u)
{
    if (u->kind == UD_TWEEN && u->ptr) {
        tween_remove_active(vm, (LTween*)u->ptr);
        free(u->ptr);
        u->ptr = NULL;
    }
}

static Value vec_index(lvm* vm, LUd* u, const char* k, Value key)
{
    v3 v = u->d.v;
    if (k && k[1] == 0) {
        if (k[0] == 'X' || k[0] == 'x') return lv_num(v.x);
        if (k[0] == 'Y' || k[0] == 'y') return lv_num(v.y);
        if (k[0] == 'Z' || k[0] == 'z') return lv_num(v.z);
    }
    if (k && !strcmp(k, "Magnitude")) return lv_num(v3len(v));
    if (k && !strcmp(k, "Unit")) return mk_vec(vm, v3len(v) > 0 ? v3scale(v, 1.0f / v3len(v)) : v3make(NAN, NAN, NAN));
    return method_table_get(vm, "Vector3", key);
}

static Value cf_index(lvm* vm, LUd* u, const char* k, Value key)
{
    cfr* c = &u->d.cf;
    if (k) {
        if (!strcmp(k, "Position") || !strcmp(k, "p")) return mk_vec(vm, c->p);
        if (!strcmp(k, "X") || !strcmp(k, "x")) return lv_num(c->p.x);
        if (!strcmp(k, "Y") || !strcmp(k, "y")) return lv_num(c->p.y);
        if (!strcmp(k, "Z") || !strcmp(k, "z")) return lv_num(c->p.z);
        if (!strcmp(k, "LookVector") || !strcmp(k, "lookVector")) return mk_vec(vm, v3scale(cf_col(c, 2), -1));
        if (!strcmp(k, "RightVector") || !strcmp(k, "XVector") || !strcmp(k, "rightVector")) return mk_vec(vm, cf_col(c, 0));
        if (!strcmp(k, "UpVector") || !strcmp(k, "YVector") || !strcmp(k, "upVector")) return mk_vec(vm, cf_col(c, 1));
        if (!strcmp(k, "ZVector")) return mk_vec(vm, cf_col(c, 2));
        if (!strcmp(k, "Rotation")) {
            cfr r = *c;
            r.p = v3make(0, 0, 0);
            return mk_cf(vm, r);
        }
    }
    return method_table_get(vm, "CFrame", key);
}

Value llib_index(lvm* vm, Value obj, Value key, int* err)
{
    LUd* u = (LUd*)obj.u.o;
    const char* k = vstr(key);
    Value r = lv_nil();
    switch (u->kind) {
    case UD_INSTANCE:
        if (!valid_inst(vm, u->i0)) break;
        return inst_index(vm, u->i0, key, err);
    case UD_VEC3:
        r = vec_index(vm, u, k, key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_CFRAME:
        r = cf_index(vm, u, k, key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_COLOR3:
        if (k && (!strcmp(k, "R") || !strcmp(k, "r"))) return lv_num(u->d.v.x);
        if (k && (!strcmp(k, "G") || !strcmp(k, "g"))) return lv_num(u->d.v.y);
        if (k && (!strcmp(k, "B") || !strcmp(k, "b"))) return lv_num(u->d.v.z);
        if (k && !strcmp(k, "Color")) return mk_col(vm, u->d.v);
        r = method_table_get(vm, "Color3", key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_ENUMITEM:
        if (k && !strcmp(k, "Name")) return lv_obj(LT_STR, u->s0);
        if (k && !strcmp(k, "Value")) return lv_num(u->i1);
        if (k && !strcmp(k, "EnumType")) {
            LUd* e = lud_new(vm, UD_ENUM);
            if (!e) break;
            e->i0 = u->i0;
            return lv_obj(LT_UD, e);
        }
        break;
    case UD_ENUM:
        if (k) {
            const EnumItemDef* it;
            if (!strcmp(k, "GetEnumItems")) return method_table_get(vm, "Enum", key);
            for (it = enum_defs[u->i0].items; it->name; it++)
                if (!strcmp(it->name, k)) return mk_enumitem(vm, u->i0, it->value);
        }
        break;
    case UD_ENUMS:
        if (k) {
            int i;
            for (i = 0; enum_defs[i].name; i++) {
                if (!strcmp(enum_defs[i].name, k)) {
                    LUd* e = lud_new(vm, UD_ENUM);
                    if (!e) break;
                    e->i0 = i;
                    return lv_obj(LT_UD, e);
                }
            }
        }
        break;
    case UD_TWEENINFO:
        if (k && !strcmp(k, "Time")) return lv_num(u->d.d[0]);
        if (k && !strcmp(k, "EasingStyle")) return mk_enumitem(vm, EN_STYLE, u->i0);
        if (k && !strcmp(k, "EasingDirection")) return mk_enumitem(vm, EN_DIR, u->i1);
        if (k && !strcmp(k, "RepeatCount")) return lv_num(u->d.d[1]);
        if (k && !strcmp(k, "Reverses")) return lv_bool(u->d.d[2] != 0);
        if (k && !strcmp(k, "DelayTime")) return lv_num(u->d.d[3]);
        break;
    case UD_TWEEN:
        if (k && !strcmp(k, "Completed") && u->ptr) return lv_obj(LT_UD, ((LTween*)u->ptr)->completed);
        if (k && !strcmp(k, "PlaybackState") && u->ptr) {
            LTween* tw = (LTween*)u->ptr;
            return mk_enumitem(vm, EN_PLAYBACK, tw->playing ? 2 : tw->done_count ? 4 : 0);
        }
        if (k && !strcmp(k, "Instance") && u->ptr) return inst_val(vm, ((LTween*)u->ptr)->inst);
        r = method_table_get(vm, "Tween", key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_SIGNAL:
        r = method_table_get(vm, "Signal", key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_CONNECTION:
        if (k && !strcmp(k, "Connected")) {
            int ok = u->i0 >= 0 && u->i0 < vm->nconns && vm->conns[u->i0].alive && vm->conns[u->i0].gen == u->i1;
            return lv_bool(ok);
        }
        r = method_table_get(vm, "Connection", key);
        if (r.t != LT_NIL) return r;
        break;
    case UD_RANDOM:
        r = method_table_get(vm, "Random", key);
        if (r.t != LT_NIL) return r;
        break;
    default:
        break;
    }
    if (k) lvm_error(vm, "%s is not a valid member of %s", k, lv_typename(obj));
    else lvm_error(vm, "attempt to index %s with %s", lv_typename(obj), lv_typename(key));
    *err = 1;
    return lv_nil();
}

int llib_newindex(lvm* vm, Value obj, Value key, Value val)
{
    LUd* u = (LUd*)obj.u.o;
    const char* k = vstr(key);
    int r;
    if (u->kind != UD_INSTANCE || !k) {
        lvm_error(vm, "%s cannot be assigned to", k ? k : "value");
        return 0;
    }
    if (!valid_inst(vm, u->i0)) return 1;
    r = write_prop(vm, u->i0, k, val);
    if (r == 1) return 1;
    if (r == 0) return 0;
    lvm_error(vm, "unable to assign property %s of %s \"%s\" (unsupported)", k, INST(vm, u->i0)->cls, INST(vm, u->i0)->name);
    return 0;
}

int llib_arith(lvm* vm, int op, Value a, Value b, Value* out)
{
    LUd* ua = a.t == LT_UD ? (LUd*)a.u.o : NULL;
    LUd* ub = b.t == LT_UD ? (LUd*)b.u.o : NULL;
    double n;
    if (op == OP_NEG && ua && ua->kind == UD_VEC3) {
        *out = mk_vec(vm, v3scale(ua->d.v, -1));
        return 1;
    }
    if (ua && ua->kind == UD_VEC3) {
        v3 x = ua->d.v;
        if (ub && ub->kind == UD_VEC3) {
            v3 y = ub->d.v;
            switch (op) {
            case OP_ADD: *out = mk_vec(vm, v3add(x, y)); return 1;
            case OP_SUB: *out = mk_vec(vm, v3sub(x, y)); return 1;
            case OP_MUL: *out = mk_vec(vm, v3mul(x, y)); return 1;
            case OP_DIV: *out = mk_vec(vm, v3make(x.x / y.x, x.y / y.y, x.z / y.z)); return 1;
            case OP_IDIV: *out = mk_vec(vm, v3make(floorf(x.x / y.x), floorf(x.y / y.y), floorf(x.z / y.z))); return 1;
            default: break;
            }
        } else if (lv_tonumber(b, &n) && b.t == LT_NUM) {
            float f = (float)n;
            switch (op) {
            case OP_MUL: *out = mk_vec(vm, v3scale(x, f)); return 1;
            case OP_DIV: *out = mk_vec(vm, v3make(x.x / f, x.y / f, x.z / f)); return 1;
            case OP_IDIV: *out = mk_vec(vm, v3make(floorf(x.x / f), floorf(x.y / f), floorf(x.z / f))); return 1;
            default: break;
            }
        }
    }
    if (ub && ub->kind == UD_VEC3 && a.t == LT_NUM && op == OP_MUL) {
        *out = mk_vec(vm, v3scale(ub->d.v, (float)a.u.n));
        return 1;
    }
    if (ua && ua->kind == UD_CFRAME) {
        if (ub && ub->kind == UD_CFRAME && op == OP_MUL) {
            *out = mk_cf(vm, cf_mul(&ua->d.cf, &ub->d.cf));
            return 1;
        }
        if (ub && ub->kind == UD_VEC3) {
            if (op == OP_MUL) { *out = mk_vec(vm, cf_point(&ua->d.cf, ub->d.v)); return 1; }
            if (op == OP_ADD || op == OP_SUB) {
                cfr c = ua->d.cf;
                c.p = op == OP_ADD ? v3add(c.p, ub->d.v) : v3sub(c.p, ub->d.v);
                *out = mk_cf(vm, c);
                return 1;
            }
        }
    }
    if (ua && ua->kind == UD_COLOR3 && ub && ub->kind == UD_COLOR3 && (op == OP_ADD || op == OP_SUB || op == OP_MUL)) {
        *out = mk_col(vm, op == OP_ADD ? v3add(ua->d.v, ub->d.v) : op == OP_SUB ? v3sub(ua->d.v, ub->d.v) : v3mul(ua->d.v, ub->d.v));
        return 1;
    }
    if (op == OP_NEG) lvm_error(vm, "attempt to perform arithmetic (unm) on %s", lv_typename(a));
    else lvm_error(vm, "attempt to perform arithmetic on %s and %s", lv_typename(a), lv_typename(b));
    return 0;
}

int llib_ud_eq(Value a, Value b)
{
    LUd* x = (LUd*)a.u.o;
    LUd* y = (LUd*)b.u.o;
    if (x->kind != y->kind) return 0;
    switch (x->kind) {
    case UD_VEC3:
    case UD_COLOR3:
        return x->d.v.x == y->d.v.x && x->d.v.y == y->d.v.y && x->d.v.z == y->d.v.z;
    case UD_CFRAME:
        return !memcmp(&x->d.cf, &y->d.cf, sizeof(cfr));
    case UD_ENUMITEM:
        return x->i0 == y->i0 && x->i1 == y->i1;
    case UD_ENUM:
        return x->i0 == y->i0;
    case UD_INSTANCE:
        return x->i0 == y->i0;
    case UD_TWEENINFO:
        return x->i0 == y->i0 && x->i1 == y->i1 && !memcmp(x->d.d, y->d.d, sizeof(double) * 4);
    default:
        return 0;
    }
}

static void fmtf(char* b, size_t n, double v)
{
    if (v == floor(v) && fabs(v) < 1e15) snprintf(b, n, "%.0f", v);
    else snprintf(b, n, "%.9g", v);
}

LStr* llib_ud_tostring(lvm* vm, LUd* u)
{
    char buf[512], a[48], b[48], c[48];
    switch (u->kind) {
    case UD_INSTANCE:
        return lstr_c(vm, valid_inst(vm, u->i0) ? INST(vm, u->i0)->name : "Instance");
    case UD_VEC3:
    case UD_COLOR3:
        fmtf(a, sizeof(a), u->d.v.x);
        fmtf(b, sizeof(b), u->d.v.y);
        fmtf(c, sizeof(c), u->d.v.z);
        snprintf(buf, sizeof(buf), "%s, %s, %s", a, b, c);
        return lstr_c(vm, buf);
    case UD_CFRAME:
    {
        int i;
        size_t n = 0;
        float comp[12];
        comp[0] = u->d.cf.p.x;
        comp[1] = u->d.cf.p.y;
        comp[2] = u->d.cf.p.z;
        for (i = 0; i < 9; i++) comp[3 + i] = u->d.cf.r[i];
        buf[0] = 0;
        for (i = 0; i < 12; i++) {
            fmtf(a, sizeof(a), comp[i]);
            n += (size_t)snprintf(buf + n, sizeof(buf) - n, i ? ", %s" : "%s", a);
            if (n >= sizeof(buf)) break;
        }
        return lstr_c(vm, buf);
    }
    case UD_ENUMITEM:
        snprintf(buf, sizeof(buf), "Enum.%s.%s", enum_defs[u->i0].name, u->s0 ? u->s0->s : "");
        return lstr_c(vm, buf);
    case UD_ENUM:
        return lstr_c(vm, enum_defs[u->i0].name);
    case UD_ENUMS:
        return lstr_c(vm, "Enums");
    case UD_SIGNAL:
        return lstr_c(vm, "Signal");
    case UD_CONNECTION:
        return lstr_c(vm, "Connection");
    case UD_TWEEN:
        return lstr_c(vm, "Tween");
    case UD_TWEENINFO:
        snprintf(buf, sizeof(buf), "Time:%g DelayTime:%g RepeatCount:%g Reverses:%s EasingDirection:%s EasingStyle:%s", u->d.d[0], u->d.d[3], u->d.d[1],
                 u->d.d[2] != 0 ? "True" : "False", e_dir[u->i1 >= 0 && u->i1 <= 2 ? u->i1 : 1].name, e_style[u->i0 >= 0 && u->i0 <= 10 ? u->i0 : 3].name);
        return lstr_c(vm, buf);
    default:
        return lstr_c(vm, "userdata");
    }
}

void llib_mark(lvm* vm)
{
    (void)vm;
}

static void fire_signal(lvm* vm, LUd* sig, Value* args, int nargs)
{
    int i, n = vm->nconns, nth;
    for (i = 0; i < n && i < vm->nconns; i++) {
        LConn* c = &vm->conns[i];
        Value fn;
        int script;
        if (!c->alive || c->signal != &sig->h) continue;
        if (c->script >= 0 && c->script < vm->nscripts && !vm->scripts[c->script].alive) {
            c->alive = 0;
            continue;
        }
        fn = c->fn;
        script = c->script;
        if (c->once) c->alive = 0;
        vm->budget = 2000000;
        lvm_spawn(vm, fn, args, nargs, script);
    }
    nth = vm->nthreads;
    for (i = 0; i < nth && i < vm->nthreads; i++) {
        LThread* th = vm->threads[i];
        int k, ok = 1;
        if (th->status != TH_SIGNAL || th->wait_on != &sig->h) continue;
        th->wait_on = NULL;
        th->status = TH_READY;
        for (k = 0; k < nargs && ok; k++) ok = lvm_push(vm, th, args[k]);
        if (!ok) {
            vm->err_set = 0;
            continue;
        }
        vm->budget = 2000000;
        lvm_resume(vm, th, nargs);
    }
}

NATIVE(sig_connect)
{
    LUd* sig = as_ud(ARG(0), UD_SIGNAL);
    Value fn = ARG(1);
    LConn* c = NULL;
    LUd* cu;
    int i, slot = -1;
    USE;
    if (!sig) return lvm_error(vm, "Connect must be called with a colon");
    if (fn.t != LT_FUNC) return lvm_error(vm, "Connect expects a function, got %s", lv_typename(fn));
    for (i = 0; i < vm->nconns; i++)
        if (!vm->conns[i].alive) {
            slot = i;
            break;
        }
    if (slot < 0) {
        if (vm->nconns >= vm->capconns) {
            int nc = vm->capconns ? vm->capconns * 2 : 16;
            LConn* na;
            if (nc > 100000) return lvm_error(vm, "too many connections");
            na = (LConn*)realloc(vm->conns, sizeof(LConn) * (size_t)nc);
            if (!na) return lvm_error(vm, "out of memory");
            vm->conns = na;
            vm->capconns = nc;
        }
        slot = vm->nconns++;
    }
    cu = lud_new(vm, UD_CONNECTION);
    if (!cu) return lvm_error(vm, "out of memory");
    c = &vm->conns[slot];
    memset(c, 0, sizeof(*c));
    c->signal = &sig->h;
    c->fn = fn;
    c->script = th->script;
    c->alive = 1;
    c->once = th->stack[base - 1].t == LT_FUNC && ((LNative*)th->stack[base - 1].u.o)->up.t == LT_BOOL;
    c->gen = (int)(++vm->conn_gen & 0x7fffffff);
    c->ud = cu;
    cu->i0 = slot;
    cu->i1 = c->gen;
    return push(vm, th, lv_obj(LT_UD, cu));
}

NATIVE(sig_wait)
{
    LUd* sig = as_ud(ARG(0), UD_SIGNAL);
    USE;
    if (!sig) return lvm_error(vm, "Wait must be called with a colon");
    th->status = TH_SIGNAL;
    th->wait_on = &sig->h;
    return -1;
}

NATIVE(conn_disconnect)
{
    LUd* u = as_ud(ARG(0), UD_CONNECTION);
    USE;
    if (u && u->i0 >= 0 && u->i0 < vm->nconns && vm->conns[u->i0].gen == u->i1) {
        vm->conns[u->i0].alive = 0;
        vm->conns[u->i0].ud = NULL;
    }
    return 0;
}

static int do_wait(lvm* vm, LThread* th, double t)
{
    if (!(t >= WAIT_MIN)) t = WAIT_MIN;
    if (t > 1e9) t = 1e9;
    th->status = TH_WAIT;
    th->wake = vm->time + t;
    th->wait_start = vm->time;
    th->wait_on = NULL;
    return -1;
}

NATIVE(f_wait)
{
    double t;
    USE;
    if (!get_num(vm, ARG(0), 0, "wait", &t)) return -2;
    return do_wait(vm, th, t);
}

NATIVE(f_task_wait)
{
    double t;
    USE;
    if (!get_num(vm, ARG(0), 0, "task.wait", &t)) return -2;
    if (!(t > 0)) t = 1.0 / 60.0;
    th->status = TH_WAIT;
    th->wake = vm->time + (t > 1e9 ? 1e9 : t);
    th->wait_start = vm->time;
    return -1;
}

static LThread* get_thread_arg(Value v)
{
    if (v.t == LT_THREAD) return (LThread*)v.u.o;
    return NULL;
}

static int resume_coroutine(lvm* vm, LThread* co, Value* args, int nargs, int* yielded_from, int* nyield)
{
    int i, r, save;
    *yielded_from = -1;
    *nyield = 0;
    if (co->status != TH_NORMAL && co->status != TH_READY) {
        lvm_error(vm, "cannot resume %s coroutine", co->status == TH_DEAD ? "dead" : "non suspended");
        return -2;
    }
    if (co->nframes == 0 && co->yield_func < 0) {
        if (!lvm_ensure(vm, co, nargs + 2)) return -2;
        co->top = 1;
        for (i = 0; i < nargs; i++) co->stack[co->top++] = args[i];
    } else {
        for (i = 0; i < nargs; i++)
            if (!lvm_push(vm, co, args[i])) return -2;
    }
    save = vm->resume_no_fail;
    vm->resume_no_fail = 1;
    r = lvm_resume(vm, co, nargs);
    vm->resume_no_fail = save;
    if (r == 1 && co->status == TH_NORMAL && co->yield_func >= 0) {
        *yielded_from = co->yield_func + 1;
        *nyield = co->top - *yielded_from;
        if (*nyield < 0) *nyield = 0;
    }
    return r;
}

static int spawn_value(lvm* vm, LThread* th, Value f, Value* args, int nargs, Value* out)
{
    LThread* co = get_thread_arg(f);
    if (co) {
        int yf, ny, r;
        r = resume_coroutine(vm, co, args, nargs, &yf, &ny);
        if (r == -2) return 0;
        if (r < 0) {
            char msg[600];
            snprintf(msg, sizeof(msg), "%s", vm->err);
            vm->err_set = 0;
            lvm_script_fail(vm, co->script, msg);
        }
        *out = f;
        return 1;
    }
    if (f.t != LT_FUNC) {
        lvm_error(vm, "task.spawn expects a function or thread, got %s", lv_typename(f));
        return 0;
    }
    {
        LThread* nt = lvm_thread_new(vm, th->script);
        int i;
        if (!nt || !lvm_ensure(vm, nt, nargs + 2)) {
            lvm_error(vm, "out of memory");
            return 0;
        }
        nt->stack[0] = f;
        for (i = 0; i < nargs; i++) nt->stack[1 + i] = args[i];
        nt->top = 1 + nargs;
        nt->start_nargs = nargs;
        *out = lv_obj(LT_THREAD, nt);
        vm->budget = 2000000;
        lvm_resume(vm, nt, nargs);
    }
    return 1;
}

static Value* copy_args(lvm* vm, LThread* th, int base, int from, int nargs, int* n)
{
    Value* a;
    int i;
    *n = nargs > from ? nargs - from : 0;
    a = (Value*)malloc(sizeof(Value) * (size_t)(*n + 1));
    if (!a) {
        lvm_error(vm, "out of memory");
        return NULL;
    }
    for (i = 0; i < *n; i++) a[i] = th->stack[base + from + i];
    return a;
}

NATIVE(f_task_spawn)
{
    Value* a;
    Value out = lv_nil();
    int n, ok;
    long long budget = vm->budget;
    USE;
    a = copy_args(vm, th, base, 1, nargs, &n);
    if (!a) return -2;
    ok = spawn_value(vm, th, ARG(0), a, n, &out);
    free(a);
    vm->budget = budget;
    if (!ok) return -2;
    return push(vm, th, out);
}

static int deferred(lvm* vm, LThread* th, Value f, Value* args, int nargs, double delay, Value* out)
{
    LThread* nt;
    int i;
    if (f.t != LT_FUNC) return lvm_error(vm, "expected a function, got %s", lv_typename(f)), 0;
    nt = lvm_thread_new(vm, th->script);
    if (!nt || !lvm_ensure(vm, nt, nargs + 2)) return lvm_error(vm, "out of memory"), 0;
    nt->stack[0] = f;
    for (i = 0; i < nargs; i++) nt->stack[1 + i] = args[i];
    nt->top = 1 + nargs;
    nt->start_nargs = nargs;
    nt->status = TH_WAIT;
    nt->wake = vm->time + delay;
    nt->wait_start = vm->time;
    *out = lv_obj(LT_THREAD, nt);
    return 1;
}

NATIVE(f_task_defer)
{
    Value* a;
    Value out = lv_nil();
    int n, ok;
    USE;
    if (get_thread_arg(ARG(0))) {
        LThread* co = get_thread_arg(ARG(0));
        if (co->status == TH_NORMAL) co->status = TH_READY;
        return push(vm, th, ARG(0));
    }
    a = copy_args(vm, th, base, 1, nargs, &n);
    if (!a) return -2;
    ok = deferred(vm, th, ARG(0), a, n, 0, &out);
    free(a);
    if (!ok) return -2;
    return push(vm, th, out);
}

NATIVE(f_task_delay)
{
    Value* a;
    Value out = lv_nil();
    double t;
    int n, ok;
    USE;
    if (!get_num(vm, ARG(0), 0, "task.delay", &t)) return -2;
    if (!(t >= 0)) t = 0;
    a = copy_args(vm, th, base, 2, nargs, &n);
    if (!a) return -2;
    ok = deferred(vm, th, ARG(1), a, n, t, &out);
    free(a);
    if (!ok) return -2;
    return push(vm, th, out);
}

NATIVE(f_spawn)
{
    Value out = lv_nil();
    USE;
    if (!deferred(vm, th, ARG(0), NULL, 0, WAIT_MIN, &out)) return -2;
    return 0;
}

NATIVE(f_delay)
{
    Value out = lv_nil();
    double t;
    USE;
    if (!get_num(vm, ARG(0), 0, "delay", &t)) return -2;
    if (!(t >= WAIT_MIN)) t = WAIT_MIN;
    if (!deferred(vm, th, ARG(1), NULL, 0, t, &out)) return -2;
    return 0;
}

NATIVE(f_task_cancel)
{
    LThread* co = get_thread_arg(ARG(0));
    USE;
    if (!co) return lvm_error(vm, "task.cancel expects a thread");
    if (co == th) return lvm_error(vm, "cannot cancel the running thread");
    if (co->status != TH_RUNNING && co->status != TH_NORMAL + 100) {
        co->status = TH_DEAD;
        co->nframes = 0;
        co->top = 0;
    }
    return 0;
}

NATIVE(co_create)
{
    Value f = ARG(0);
    LThread* co;
    USE;
    if (f.t != LT_FUNC) return lvm_error(vm, "coroutine.create expects a function");
    co = lvm_thread_new(vm, th->script);
    if (!co || !lvm_ensure(vm, co, 2)) return lvm_error(vm, "out of memory");
    co->stack[0] = f;
    co->top = 1;
    co->status = TH_NORMAL;
    co->coro = 1;
    return push(vm, th, lv_obj(LT_THREAD, co));
}

static int co_resume_common(lvm* vm, LThread* th, LThread* co, int base, int from, int nargs, int wrap)
{
    Value* a;
    int n, yf, ny, r, i;
    a = copy_args(vm, th, base, from, nargs, &n);
    if (!a) return -2;
    r = resume_coroutine(vm, co, a, n, &yf, &ny);
    free(a);
    if (r == -2) {
        if (wrap) return -2;
        {
            LStr* m = lstr_c(vm, vm->err);
            vm->err_set = 0;
            if (!lvm_push(vm, th, lv_bool(0)) || !lvm_push(vm, th, m ? lv_obj(LT_STR, m) : lv_nil())) return -2;
            return 2;
        }
    }
    if (r < 0) {
        if (wrap) return -2;
        {
            LStr* m = lstr_c(vm, vm->err);
            vm->err_set = 0;
            if (!lvm_push(vm, th, lv_bool(0)) || !lvm_push(vm, th, m ? lv_obj(LT_STR, m) : lv_nil())) return -2;
            return 2;
        }
    }
    if (!wrap && !lvm_push(vm, th, lv_bool(1))) return -2;
    for (i = 0; i < ny; i++)
        if (!lvm_push(vm, th, co->stack[yf + i])) return -2;
    if (yf >= 0) co->top = yf;
    return ny + (wrap ? 0 : 1);
}

NATIVE(co_resume)
{
    LThread* co = get_thread_arg(ARG(0));
    USE;
    if (!co) return lvm_error(vm, "coroutine.resume expects a thread");
    if (co == th) return lvm_error(vm, "cannot resume non suspended coroutine");
    return co_resume_common(vm, th, co, base, 1, nargs, 0);
}

NATIVE(co_wrapped)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    LThread* co = get_thread_arg(self->up);
    USE;
    if (!co) return lvm_error(vm, "invalid wrapped coroutine");
    return co_resume_common(vm, th, co, base, 0, nargs, 1);
}

NATIVE(co_wrap)
{
    LNative* w;
    int r;
    USE;
    r = co_create(vm, th, base, nargs);
    if (r != 1) return r;
    w = lnative_new(vm, co_wrapped, "wrapped coroutine");
    if (!w) return lvm_error(vm, "out of memory");
    w->up = th->stack[th->top - 1];
    th->stack[th->top - 1] = lv_obj(LT_FUNC, w);
    return 1;
}

NATIVE(co_yield)
{
    USE;
    if (!th->coro) return lvm_error(vm, "attempt to yield from outside a coroutine");
    th->status = TH_NORMAL;
    return -1;
}

NATIVE(co_status)
{
    LThread* co = get_thread_arg(ARG(0));
    USE;
    if (!co) return lvm_error(vm, "coroutine.status expects a thread");
    if (co == th) return push(vm, th, sv(vm, "running"));
    if (co->status == TH_DEAD) return push(vm, th, sv(vm, "dead"));
    if (co->status == TH_RUNNING) return push(vm, th, sv(vm, "normal"));
    return push(vm, th, sv(vm, "suspended"));
}

NATIVE(co_running)
{
    USE;
    return push(vm, th, lv_obj(LT_THREAD, th));
}

NATIVE(co_isyieldable)
{
    USE;
    return push(vm, th, lv_bool(th->coro));
}

static void print_line(lvm* vm, LThread* th, int base, int nargs, const char* tag)
{
    char buf[1024];
    size_t n = 0;
    int i;
    const char* who = (th->script >= 0 && th->script < vm->nscripts && vm->scripts[th->script].name) ? vm->scripts[th->script].name : "script";
    buf[0] = 0;
    for (i = 0; i < nargs; i++) {
        LStr* s = lv_tostring(vm, th->stack[base + i]);
        const char* t = s ? s->s : "?";
        n += (size_t)snprintf(buf + n, sizeof(buf) - n, i ? " %s" : "%s", t);
        if (n >= sizeof(buf)) {
            n = sizeof(buf) - 1;
            break;
        }
    }
    vr_log("%s %s: %s", tag, who, buf);
}

NATIVE(f_print)
{
    USE;
    print_line(vm, th, base, nargs, "print");
    return 0;
}

NATIVE(f_warn)
{
    USE;
    print_line(vm, th, base, nargs, "warn");
    return 0;
}

NATIVE(f_error)
{
    Value m = ARG(0);
    LStr* s;
    USE;
    if (m.t == LT_NIL) return lvm_error(vm, "nil");
    s = lv_tostring(vm, m);
    return lvm_error(vm, "%s", s ? s->s : "error");
}

NATIVE(f_assert)
{
    USE;
    if (!lv_truthy(ARG(0))) {
        LStr* s = nargs > 1 ? lv_tostring(vm, ARG(1)) : NULL;
        return lvm_error(vm, "%s", s ? s->s : "assertion failed!");
    }
    return nargs;
}

static const char* lua_type(Value v)
{
    switch (v.t) {
    case LT_UD: return "userdata";
    default: return lv_typename(v);
    }
}

NATIVE(f_type)
{
    USE;
    if (nargs < 1) return lvm_error(vm, "missing argument to type");
    return push(vm, th, sv(vm, lua_type(ARG(0))));
}

NATIVE(f_typeof)
{
    USE;
    if (nargs < 1) return lvm_error(vm, "missing argument to typeof");
    return push(vm, th, sv(vm, lv_typename(ARG(0))));
}

NATIVE(f_tostring)
{
    Value v = ARG(0);
    LStr* s;
    USE;
    if (v.t == LT_TABLE && ((LTable*)v.u.o)->meta) {
        Value h = ltab_get(((LTable*)v.u.o)->meta, sv(vm, "__tostring")), out;
        if (h.t == LT_FUNC) {
            if (!lvm_call_sync(vm, h, &v, 1, &out, 1)) return -2;
            return push(vm, th, out);
        }
    }
    s = lv_tostring(vm, v);
    if (!s) return lvm_error(vm, "out of memory");
    return push(vm, th, lv_obj(LT_STR, s));
}

NATIVE(f_tonumber)
{
    Value v = ARG(0);
    double d, b;
    USE;
    if (nargs > 1 && ARG(1).t != LT_NIL) {
        const char* s = vstr(v);
        char* end;
        long long r;
        if (!need_num(vm, ARG(1), "tonumber", &b)) return -2;
        if (!s || b < 2 || b > 36) return push(vm, th, lv_nil());
        r = strtoll(s, &end, (int)b);
        while (*end == ' ') end++;
        if (*end || end == s) return push(vm, th, lv_nil());
        return push(vm, th, lv_num((double)r));
    }
    if (lv_tonumber(v, &d)) return push(vm, th, lv_num(d));
    return push(vm, th, lv_nil());
}

NATIVE(f_next)
{
    Value t = ARG(0), k = ARG(1), v;
    int r;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to next (table expected, got %s)", lv_typename(t));
    r = ltab_next((LTable*)t.u.o, &k, &v);
    if (r < 0) return lvm_error(vm, "invalid key to next");
    if (r == 0) return push(vm, th, lv_nil());
    if (!lvm_push(vm, th, k) || !lvm_push(vm, th, v)) return -2;
    return 2;
}

NATIVE(f_pairs)
{
    Value t = ARG(0);
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to pairs (table expected, got %s)", lv_typename(t));
    if (!lvm_push(vm, th, ltab_get(vm->builtins, sv(vm, "next"))) || !lvm_push(vm, th, t) || !lvm_push(vm, th, lv_nil())) return -2;
    return 3;
}

NATIVE(f_ipairs_iter)
{
    Value t = ARG(0), v;
    double i = ARG(1).t == LT_NUM ? ARG(1).u.n + 1 : 1;
    USE;
    if (t.t != LT_TABLE) return push(vm, th, lv_nil());
    v = ltab_get((LTable*)t.u.o, lv_num(i));
    if (v.t == LT_NIL) return push(vm, th, lv_nil());
    if (!lvm_push(vm, th, lv_num(i)) || !lvm_push(vm, th, v)) return -2;
    return 2;
}

NATIVE(f_ipairs)
{
    Value t = ARG(0);
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to ipairs (table expected, got %s)", lv_typename(t));
    if (!lvm_push(vm, th, ltab_get(vm->registry, sv(vm, "ipairs_iter"))) || !lvm_push(vm, th, t) || !lvm_push(vm, th, lv_num(0))) return -2;
    return 3;
}

NATIVE(f_select)
{
    Value n = ARG(0);
    double i;
    USE;
    if (n.t == LT_STR && vstr(n)[0] == '#') return push(vm, th, lv_num(nargs - 1));
    if (!need_num(vm, n, "select", &i)) return -2;
    if (i < 0) i = nargs + i;
    else if (i == 0) return lvm_error(vm, "invalid argument to select (index out of range)");
    if (i < 1) return lvm_error(vm, "invalid argument to select (index out of range)");
    if (i >= nargs) return 0;
    return nargs - (int)i;
}

NATIVE(f_rawget)
{
    USE;
    if (ARG(0).t != LT_TABLE) return lvm_error(vm, "rawget expects a table");
    return push(vm, th, ltab_get((LTable*)ARG(0).u.o, ARG(1)));
}

NATIVE(f_rawset)
{
    USE;
    if (ARG(0).t != LT_TABLE) return lvm_error(vm, "rawset expects a table");
    if (ARG(1).t == LT_NIL) return lvm_error(vm, "table index is nil");
    ltab_set(vm, (LTable*)ARG(0).u.o, ARG(1), ARG(2));
    return push(vm, th, ARG(0));
}

NATIVE(f_rawequal)
{
    USE;
    return push(vm, th, lv_bool(lv_equal(ARG(0), ARG(1))));
}

NATIVE(f_rawlen)
{
    Value v = ARG(0);
    USE;
    if (v.t == LT_TABLE) return push(vm, th, lv_num(ltab_len((LTable*)v.u.o)));
    if (v.t == LT_STR) return push(vm, th, lv_num(((LStr*)v.u.o)->len));
    return lvm_error(vm, "rawlen expects a table or string");
}

NATIVE(f_setmetatable)
{
    Value t = ARG(0), m = ARG(1);
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "setmetatable expects a table");
    if (m.t != LT_NIL && m.t != LT_TABLE) return lvm_error(vm, "setmetatable expects a table or nil");
    ((LTable*)t.u.o)->meta = m.t == LT_TABLE ? (LTable*)m.u.o : NULL;
    return push(vm, th, t);
}

NATIVE(f_getmetatable)
{
    Value t = ARG(0);
    USE;
    if (t.t == LT_TABLE && ((LTable*)t.u.o)->meta) {
        LTable* m = ((LTable*)t.u.o)->meta;
        Value p = ltab_get(m, sv(vm, "__metatable"));
        if (p.t != LT_NIL) return push(vm, th, p);
        return push(vm, th, lv_obj(LT_TABLE, m));
    }
    if (t.t == LT_STR) return push(vm, th, ltab_get(vm->registry, sv(vm, "string_meta")));
    return push(vm, th, lv_nil());
}

NATIVE(f_unpack)
{
    Value t = ARG(0);
    double i, j;
    int k, n;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "unpack expects a table");
    if (!get_num(vm, ARG(1), 1, "unpack", &i)) return -2;
    if (!get_num(vm, ARG(2), ltab_len((LTable*)t.u.o), "unpack", &j)) return -2;
    if (j - i >= 8000) return lvm_error(vm, "too many results to unpack");
    if (j < i) return 0;
    n = (int)(j - i) + 1;
    if (!lvm_ensure(vm, th, n)) return -2;
    for (k = 0; k < n; k++) th->stack[th->top++] = ltab_get((LTable*)t.u.o, lv_num(i + k));
    return n;
}

NATIVE(f_unsupported)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    USE;
    return lvm_error(vm, "%s is not supported", self->name ? self->name : "this function");
}

NATIVE(f_tick)
{
    USE;
    return push(vm, th, lv_num((double)time(NULL) + fmod(vm->time, 1.0)));
}

NATIVE(f_time)
{
    USE;
    return push(vm, th, lv_num(vm->time));
}

NATIVE(f_os_clock)
{
    USE;
    return push(vm, th, lv_num(vr_now_seconds()));
}

NATIVE(f_os_time)
{
    USE;
    return push(vm, th, lv_num((double)time(NULL)));
}

static unsigned rng_next(unsigned* s)
{
    unsigned x = *s ? *s : 0x9e3779b9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static double rng_unit(unsigned* s)
{
    return (rng_next(s) >> 8) * (1.0 / 16777216.0);
}

static int random_common(lvm* vm, LThread* th, unsigned* st, Value a, Value b, int nargs, int integer_mode)
{
    double lo, hi, r = rng_unit(st);
    if (nargs == 0) {
        if (integer_mode) return lvm_error(vm, "missing argument");
        return push(vm, th, lv_num(r));
    }
    if (nargs == 1) {
        lo = integer_mode ? 1 : 0;
        if (!need_num(vm, a, "random", &hi)) return -2;
        if (!integer_mode) {
            lo = 1;
        }
    } else {
        if (!need_num(vm, a, "random", &lo) || !need_num(vm, b, "random", &hi)) return -2;
    }
    lo = floor(lo);
    hi = floor(hi);
    if (lo > hi) return lvm_error(vm, "invalid argument to random (interval is empty)");
    return push(vm, th, lv_num(lo + floor(r * (hi - lo + 1))));
}

NATIVE(m_random)
{
    USE;
    return random_common(vm, th, &vm->rng, ARG(0), ARG(1), nargs, 0);
}

NATIVE(m_randomseed)
{
    double d;
    USE;
    if (!need_num(vm, ARG(0), "math.randomseed", &d)) return -2;
    vm->rng = (unsigned)(long long)d ^ 0x5bd1e995u;
    if (!vm->rng) vm->rng = 1;
    return 0;
}

typedef double (*fn1)(double);

static int math1(lvm* vm, LThread* th, int base, int nargs, fn1 f, const char* name)
{
    double x;
    if (!need_num(vm, ARG(0), name, &x)) return -2;
    return push(vm, th, lv_num(f(x)));
}

static double d_round(double x) { return x >= 0 ? floor(x + 0.5) : ceil(x - 0.5); }
static double d_sign(double x) { return x > 0 ? 1 : x < 0 ? -1 : 0; }

#define MATH1(n, f) NATIVE(n) { USE; return math1(vm, th, base, nargs, f, #f); }
MATH1(m_abs, fabs)
MATH1(m_floor, floor)
MATH1(m_ceil, ceil)
MATH1(m_sqrt, sqrt)
MATH1(m_sin, sin)
MATH1(m_cos, cos)
MATH1(m_tan, tan)
MATH1(m_asin, asin)
MATH1(m_acos, acos)
MATH1(m_exp, exp)
MATH1(m_log10, log10)
MATH1(m_sinh, sinh)
MATH1(m_cosh, cosh)
MATH1(m_tanh, tanh)
MATH1(m_round, d_round)
MATH1(m_sign, d_sign)

NATIVE(m_deg)
{
    double x;
    USE;
    if (!need_num(vm, ARG(0), "math.deg", &x)) return -2;
    return push(vm, th, lv_num(x * 180.0 / PI));
}

NATIVE(m_rad)
{
    double x;
    USE;
    if (!need_num(vm, ARG(0), "math.rad", &x)) return -2;
    return push(vm, th, lv_num(x * PI / 180.0));
}

NATIVE(m_log)
{
    double x, b;
    USE;
    if (!need_num(vm, ARG(0), "math.log", &x)) return -2;
    if (nargs > 1) {
        if (!need_num(vm, ARG(1), "math.log", &b)) return -2;
        return push(vm, th, lv_num(log(x) / log(b)));
    }
    return push(vm, th, lv_num(log(x)));
}

NATIVE(m_atan)
{
    double y, x = 1;
    USE;
    if (!need_num(vm, ARG(0), "math.atan", &y)) return -2;
    if (nargs > 1 && !need_num(vm, ARG(1), "math.atan", &x)) return -2;
    return push(vm, th, lv_num(atan2(y, x)));
}

NATIVE(m_atan2)
{
    double y, x;
    USE;
    if (!need_num(vm, ARG(0), "math.atan2", &y) || !need_num(vm, ARG(1), "math.atan2", &x)) return -2;
    return push(vm, th, lv_num(atan2(y, x)));
}

NATIVE(m_pow)
{
    double x, y;
    USE;
    if (!need_num(vm, ARG(0), "math.pow", &x) || !need_num(vm, ARG(1), "math.pow", &y)) return -2;
    return push(vm, th, lv_num(pow(x, y)));
}

NATIVE(m_fmod)
{
    double x, y;
    USE;
    if (!need_num(vm, ARG(0), "math.fmod", &x) || !need_num(vm, ARG(1), "math.fmod", &y)) return -2;
    return push(vm, th, lv_num(fmod(x, y)));
}

NATIVE(m_modf)
{
    double x, ip, fp;
    USE;
    if (!need_num(vm, ARG(0), "math.modf", &x)) return -2;
    fp = modf(x, &ip);
    if (!lvm_push(vm, th, lv_num(ip)) || !lvm_push(vm, th, lv_num(fp))) return -2;
    return 2;
}

NATIVE(m_min)
{
    double r, x;
    int i;
    USE;
    if (!need_num(vm, ARG(0), "math.min", &r)) return -2;
    for (i = 1; i < nargs; i++) {
        if (!need_num(vm, ARG(i), "math.min", &x)) return -2;
        if (x < r) r = x;
    }
    return push(vm, th, lv_num(r));
}

NATIVE(m_max)
{
    double r, x;
    int i;
    USE;
    if (!need_num(vm, ARG(0), "math.max", &r)) return -2;
    for (i = 1; i < nargs; i++) {
        if (!need_num(vm, ARG(i), "math.max", &x)) return -2;
        if (x > r) r = x;
    }
    return push(vm, th, lv_num(r));
}

NATIVE(m_clamp)
{
    double x, lo, hi;
    USE;
    if (!need_num(vm, ARG(0), "math.clamp", &x) || !need_num(vm, ARG(1), "math.clamp", &lo) || !need_num(vm, ARG(2), "math.clamp", &hi)) return -2;
    if (lo > hi) return lvm_error(vm, "invalid argument to math.clamp (max must be greater than or equal to min)");
    return push(vm, th, lv_num(x < lo ? lo : x > hi ? hi : x));
}

NATIVE(m_lerp)
{
    double a, b, t;
    USE;
    if (!need_num(vm, ARG(0), "math.lerp", &a) || !need_num(vm, ARG(1), "math.lerp", &b) || !need_num(vm, ARG(2), "math.lerp", &t)) return -2;
    return push(vm, th, lv_num(a + (b - a) * t));
}

static double hash3(int x, int y, int z)
{
    unsigned h = (unsigned)x * 374761393u + (unsigned)y * 668265263u + (unsigned)z * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;
    return (h & 0xffffff) / 8388607.5 - 1.0;
}

static double smooth(double t)
{
    return t * t * t * (t * (t * 6 - 15) + 10);
}

NATIVE(m_noise)
{
    double x, y, z, fx, fy, fz, r = 0;
    int ix, iy, iz, a, b, c;
    USE;
    if (!need_num(vm, ARG(0), "math.noise", &x) || !get_num(vm, ARG(1), 0, "math.noise", &y) || !get_num(vm, ARG(2), 0, "math.noise", &z)) return -2;
    if (!(fabs(x) < 1e9 && fabs(y) < 1e9 && fabs(z) < 1e9)) return push(vm, th, lv_num(0));
    ix = (int)floor(x);
    iy = (int)floor(y);
    iz = (int)floor(z);
    fx = smooth(x - ix);
    fy = smooth(y - iy);
    fz = smooth(z - iz);
    for (a = 0; a < 2; a++)
        for (b = 0; b < 2; b++)
            for (c = 0; c < 2; c++)
                r += hash3(ix + a, iy + b, iz + c) * (a ? fx : 1 - fx) * (b ? fy : 1 - fy) * (c ? fz : 1 - fz);
    if (x == floor(x) && y == floor(y) && z == floor(z)) r = 0;
    return push(vm, th, lv_num(r * 0.5));
}

static LStr* need_str(lvm* vm, Value v, const char* what)
{
    if (v.t == LT_STR) return (LStr*)v.u.o;
    if (v.t == LT_NUM) return lv_tostring(vm, v);
    lvm_error(vm, "invalid argument to %s (string expected, got %s)", what, lv_typename(v));
    return NULL;
}

static int push_lstr(lvm* vm, LThread* th, const char* s, int n)
{
    LStr* r = lstr_new(vm, s, n);
    if (!r) return lvm_error(vm, "out of memory");
    return push(vm, th, lv_obj(LT_STR, r));
}

NATIVE(s_len)
{
    LStr* s = need_str(vm, ARG(0), "string.len");
    USE;
    if (!s) return -2;
    return push(vm, th, lv_num(s->len));
}

static int str_range(int len, double i, double j, int* a, int* b)
{
    if (i < 0) i = len + i + 1;
    if (j < 0) j = len + j + 1;
    if (i < 1) i = 1;
    if (j > len) j = len;
    *a = (int)i;
    *b = (int)j;
    return *a <= *b;
}

NATIVE(s_sub)
{
    LStr* s = need_str(vm, ARG(0), "string.sub");
    double i, j;
    int a, b;
    USE;
    if (!s) return -2;
    if (!get_num(vm, ARG(1), 1, "string.sub", &i) || !get_num(vm, ARG(2), -1, "string.sub", &j)) return -2;
    if (!str_range(s->len, i, j, &a, &b)) return push_lstr(vm, th, "", 0);
    return push_lstr(vm, th, s->s + a - 1, b - a + 1);
}

static int s_case(lvm* vm, LThread* th, int base, int nargs, int up)
{
    LStr* s = need_str(vm, ARG(0), up ? "string.upper" : "string.lower");
    char* b;
    int i, r;
    if (!s) return -2;
    b = (char*)malloc((size_t)s->len + 1);
    if (!b) return lvm_error(vm, "out of memory");
    for (i = 0; i < s->len; i++) {
        char c = s->s[i];
        if (up && c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (!up && c >= 'A' && c <= 'Z') c = (char)(c + 32);
        b[i] = c;
    }
    r = push_lstr(vm, th, b, s->len);
    free(b);
    return r;
}

NATIVE(s_upper) { USE; return s_case(vm, th, base, nargs, 1); }
NATIVE(s_lower) { USE; return s_case(vm, th, base, nargs, 0); }

NATIVE(s_rep)
{
    LStr* s = need_str(vm, ARG(0), "string.rep");
    LStr* sep = NULL;
    double n;
    long long total;
    char* b;
    int i, r, p = 0, sl;
    USE;
    if (!s || !need_num(vm, ARG(1), "string.rep", &n)) return -2;
    if (nargs > 2 && ARG(2).t != LT_NIL && !(sep = need_str(vm, ARG(2), "string.rep"))) return -2;
    if (n <= 0) return push_lstr(vm, th, "", 0);
    sl = sep ? sep->len : 0;
    total = (long long)n * s->len + (long long)(n - 1) * sl;
    if (total > 16 * 1024 * 1024) return lvm_error(vm, "resulting string is too large");
    b = (char*)malloc((size_t)total + 1);
    if (!b) return lvm_error(vm, "out of memory");
    for (i = 0; i < (int)n; i++) {
        if (i && sl) {
            memcpy(b + p, sep->s, (size_t)sl);
            p += sl;
        }
        memcpy(b + p, s->s, (size_t)s->len);
        p += s->len;
    }
    r = push_lstr(vm, th, b, p);
    free(b);
    return r;
}

NATIVE(s_reverse)
{
    LStr* s = need_str(vm, ARG(0), "string.reverse");
    char* b;
    int i, r;
    USE;
    if (!s) return -2;
    b = (char*)malloc((size_t)s->len + 1);
    if (!b) return lvm_error(vm, "out of memory");
    for (i = 0; i < s->len; i++) b[i] = s->s[s->len - 1 - i];
    r = push_lstr(vm, th, b, s->len);
    free(b);
    return r;
}

NATIVE(s_byte)
{
    LStr* s = need_str(vm, ARG(0), "string.byte");
    double i, j;
    int a, b, k;
    USE;
    if (!s) return -2;
    if (!get_num(vm, ARG(1), 1, "string.byte", &i)) return -2;
    if (!get_num(vm, ARG(2), i, "string.byte", &j)) return -2;
    if (!str_range(s->len, i, j, &a, &b)) return 0;
    if (!lvm_ensure(vm, th, b - a + 1)) return -2;
    for (k = a; k <= b; k++) th->stack[th->top++] = lv_num((unsigned char)s->s[k - 1]);
    return b - a + 1;
}

NATIVE(s_char)
{
    char buf[256];
    char* b = buf;
    int i, r;
    double d;
    USE;
    if (nargs > 256) {
        b = (char*)malloc((size_t)nargs);
        if (!b) return lvm_error(vm, "out of memory");
    }
    for (i = 0; i < nargs; i++) {
        if (!need_num(vm, ARG(i), "string.char", &d) || d < 0 || d > 255) {
            if (b != buf) free(b);
            if (!vm->err_set) lvm_error(vm, "invalid argument to string.char (value out of range)");
            return -2;
        }
        b[i] = (char)(int)d;
    }
    r = push_lstr(vm, th, b, nargs);
    if (b != buf) free(b);
    return r;
}

typedef struct {
    const char* src;
    const char* src_end;
    const char* pat_end;
    int level;
    int depth;
    struct {
        const char* init;
        int len;
    } cap[32];
    lvm* vm;
    int err;
} MatchState;

#define CAP_UNF (-1)
#define CAP_POS (-2)

static const char* do_match(MatchState* ms, const char* s, const char* p);

static int class_end(MatchState* ms, const char* p, const char** out)
{
    if (*p == '%') {
        if (p + 1 >= ms->pat_end) {
            ms->err = 1;
            return 0;
        }
        *out = p + 2;
        return 1;
    }
    if (*p == '[') {
        p++;
        if (p < ms->pat_end && *p == '^') p++;
        do {
            if (p >= ms->pat_end) {
                ms->err = 1;
                return 0;
            }
            if (*p++ == '%' && p < ms->pat_end) p++;
        } while (p < ms->pat_end && *p != ']');
        if (p >= ms->pat_end) {
            ms->err = 1;
            return 0;
        }
        *out = p + 1;
        return 1;
    }
    *out = p + 1;
    return 1;
}

static int match_class(int c, int cl)
{
    int r;
    switch (cl | 0x20) {
    case 'a': r = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'); break;
    case 'c': r = c < 32 || c == 127; break;
    case 'd': r = c >= '0' && c <= '9'; break;
    case 'g': r = c > 32 && c < 127; break;
    case 'l': r = c >= 'a' && c <= 'z'; break;
    case 'p': r = (c > 32 && c < 48) || (c >= 58 && c <= 64) || (c >= 91 && c <= 96) || (c >= 123 && c <= 126); break;
    case 's': r = c == ' ' || (c >= 9 && c <= 13); break;
    case 'u': r = c >= 'A' && c <= 'Z'; break;
    case 'w': r = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); break;
    case 'x': r = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); break;
    default: return cl == c;
    }
    if (cl >= 'A' && cl <= 'Z') r = !r;
    return r;
}

static int match_set(int c, const char* p, const char* ec)
{
    int neg = 0;
    p++;
    if (*p == '^') {
        neg = 1;
        p++;
    }
    while (p < ec) {
        if (*p == '%' && p + 1 < ec) {
            p++;
            if (match_class(c, (unsigned char)*p)) return !neg;
            p++;
        } else if (p + 2 < ec && p[1] == '-') {
            if ((unsigned char)p[0] <= c && c <= (unsigned char)p[2]) return !neg;
            p += 3;
        } else {
            if ((unsigned char)*p == c) return !neg;
            p++;
        }
    }
    return neg;
}

static int single_match(MatchState* ms, const char* s, const char* p, const char* ep)
{
    int c;
    if (s >= ms->src_end) return 0;
    c = (unsigned char)*s;
    switch (*p) {
    case '.': return 1;
    case '%': return match_class(c, (unsigned char)p[1]);
    case '[': return match_set(c, p, ep - 1);
    default: return (unsigned char)*p == c;
    }
}

static const char* max_expand(MatchState* ms, const char* s, const char* p, const char* ep)
{
    long i = 0;
    while (single_match(ms, s + i, p, ep)) i++;
    while (i >= 0) {
        const char* r = do_match(ms, s + i, ep + 1);
        if (r) return r;
        i--;
    }
    return NULL;
}

static const char* min_expand(MatchState* ms, const char* s, const char* p, const char* ep)
{
    for (;;) {
        const char* r = do_match(ms, s, ep + 1);
        if (r) return r;
        if (single_match(ms, s, p, ep)) s++;
        else return NULL;
    }
}

static const char* do_match(MatchState* ms, const char* s, const char* p)
{
    const char* ep;
    if (++ms->depth > 200 || ms->err) {
        ms->err = 1;
        return NULL;
    }
    while (p < ms->pat_end) {
        if (*p == '(') {
            const char* r;
            if (ms->level >= 32) {
                ms->err = 1;
                return NULL;
            }
            ms->cap[ms->level].init = s;
            ms->cap[ms->level].len = (p + 1 < ms->pat_end && p[1] == ')') ? CAP_POS : CAP_UNF;
            ms->level++;
            r = do_match(ms, s, p + (ms->cap[ms->level - 1].len == CAP_POS ? 2 : 1));
            if (!r) ms->level--;
            ms->depth--;
            return r;
        }
        if (*p == ')') {
            int l = ms->level - 1;
            const char* r;
            while (l >= 0 && ms->cap[l].len != CAP_UNF) l--;
            if (l < 0) {
                ms->err = 1;
                return NULL;
            }
            ms->cap[l].len = (int)(s - ms->cap[l].init);
            r = do_match(ms, s, p + 1);
            if (!r) ms->cap[l].len = CAP_UNF;
            ms->depth--;
            return r;
        }
        if (*p == '$' && p + 1 == ms->pat_end) {
            ms->depth--;
            return s == ms->src_end ? s : NULL;
        }
        if (*p == '%' && p + 1 < ms->pat_end && (p[1] == 'b' || p[1] == 'f')) {
            ms->err = 2;
            return NULL;
        }
        if (!class_end(ms, p, &ep)) return NULL;
        if (ep < ms->pat_end && *ep == '?') {
            const char* r;
            if (single_match(ms, s, p, ep) && (r = do_match(ms, s + 1, ep + 1))) {
                ms->depth--;
                return r;
            }
            p = ep + 1;
            continue;
        }
        if (ep < ms->pat_end && (*ep == '*' || *ep == '+' || *ep == '-')) {
            const char* r;
            if (*ep == '+') r = single_match(ms, s, p, ep) ? max_expand(ms, s + 1, p, ep) : NULL;
            else if (*ep == '*') r = max_expand(ms, s, p, ep);
            else r = min_expand(ms, s, p, ep);
            ms->depth--;
            return r;
        }
        if (!single_match(ms, s, p, ep)) {
            ms->depth--;
            return NULL;
        }
        s++;
        p = ep;
    }
    ms->depth--;
    return s;
}

static int push_capture(MatchState* ms, LThread* th, int i, const char* s, const char* e)
{
    lvm* vm = ms->vm;
    if (i >= ms->level) {
        if (i == 0) return push_lstr(vm, th, s, (int)(e - s)) == 1;
        return 0;
    }
    if (ms->cap[i].len == CAP_POS) return lvm_push(vm, th, lv_num((double)(ms->cap[i].init - ms->src + 1)));
    return push_lstr(vm, th, ms->cap[i].init, ms->cap[i].len) == 1;
}

static int push_captures(MatchState* ms, LThread* th, const char* s, const char* e, int whole)
{
    int n = (ms->level == 0 && whole) ? 1 : ms->level, i;
    for (i = 0; i < n; i++)
        if (!push_capture(ms, th, i, s, e)) return -2;
    return n;
}

static int pattern_error(lvm* vm, MatchState* ms)
{
    if (ms->err == 2) return lvm_error(vm, "pattern items %%b and %%f are not supported");
    return lvm_error(vm, "malformed or too complex pattern");
}

static int has_specials(const LStr* p)
{
    int i;
    for (i = 0; i < p->len; i++)
        if (strchr("^$*+?.([%-", p->s[i])) return 1;
    return 0;
}

static int str_find_aux(lvm* vm, LThread* th, int base, int nargs, int find)
{
    LStr* s = need_str(vm, ARG(0), find ? "string.find" : "string.match");
    LStr* p = s ? need_str(vm, ARG(1), find ? "string.find" : "string.match") : NULL;
    double init;
    int i0;
    if (!s || !p) return -2;
    if (!get_num(vm, ARG(2), 1, "string.find", &init)) return -2;
    if (init < 0) init = s->len + init + 1;
    if (init < 1) init = 1;
    if (init > s->len + 1) return push(vm, th, lv_nil());
    i0 = (int)init - 1;
    if (find && (lv_truthy(ARG(3)) || !has_specials(p))) {
        int k;
        for (k = i0; k + p->len <= s->len; k++) {
            if (!memcmp(s->s + k, p->s, (size_t)p->len)) {
                if (!lvm_push(vm, th, lv_num(k + 1)) || !lvm_push(vm, th, lv_num(k + p->len))) return -2;
                return 2;
            }
        }
        return push(vm, th, lv_nil());
    }
    {
        MatchState ms;
        const char* sp = s->s + i0;
        const char* pp = p->s;
        int anchor = p->len > 0 && pp[0] == '^';
        memset(&ms, 0, sizeof(ms));
        ms.vm = vm;
        ms.src = s->s;
        ms.src_end = s->s + s->len;
        ms.pat_end = p->s + p->len;
        if (anchor) pp++;
        do {
            const char* e;
            ms.level = 0;
            ms.depth = 0;
            e = do_match(&ms, sp, pp);
            if (ms.err) return pattern_error(vm, &ms);
            if (e) {
                if (find) {
                    int n;
                    if (!lvm_push(vm, th, lv_num((double)(sp - s->s + 1))) || !lvm_push(vm, th, lv_num((double)(e - s->s)))) return -2;
                    n = push_captures(&ms, th, NULL, NULL, 0);
                    return n < 0 ? -2 : n + 2;
                }
                return push_captures(&ms, th, sp, e, 1);
            }
        } while (sp++ < ms.src_end && !anchor);
    }
    return push(vm, th, lv_nil());
}

NATIVE(s_find) { USE; return str_find_aux(vm, th, base, nargs, 1); }
NATIVE(s_match) { USE; return str_find_aux(vm, th, base, nargs, 0); }

NATIVE(s_gmatch_iter)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    LTable* st = (LTable*)self->up.u.o;
    LStr* s = (LStr*)ltab_get(st, lv_num(1)).u.o;
    LStr* p = (LStr*)ltab_get(st, lv_num(2)).u.o;
    int pos = (int)ltab_get(st, lv_num(3)).u.n;
    MatchState ms;
    const char* sp;
    USE;
    memset(&ms, 0, sizeof(ms));
    ms.vm = vm;
    ms.src = s->s;
    ms.src_end = s->s + s->len;
    ms.pat_end = p->s + p->len;
    for (sp = s->s + pos; sp <= ms.src_end; sp++) {
        const char* e;
        ms.level = 0;
        ms.depth = 0;
        e = do_match(&ms, sp, p->s);
        if (ms.err) return pattern_error(vm, &ms);
        if (e) {
            int np = (int)(e - s->s);
            if (e == sp) np++;
            ltab_set(vm, st, lv_num(3), lv_num(np));
            return push_captures(&ms, th, sp, e, 1);
        }
    }
    ltab_set(vm, st, lv_num(3), lv_num(s->len + 1));
    return 0;
}

NATIVE(s_gmatch)
{
    LStr* s = need_str(vm, ARG(0), "string.gmatch");
    LStr* p = s ? need_str(vm, ARG(1), "string.gmatch") : NULL;
    LTable* st;
    LNative* it;
    USE;
    if (!s || !p) return -2;
    st = ltab_new(vm, 0, 0);
    it = lnative_new(vm, s_gmatch_iter, "gmatch iterator");
    if (!st || !it) return lvm_error(vm, "out of memory");
    ltab_set(vm, st, lv_num(1), lv_obj(LT_STR, s));
    ltab_set(vm, st, lv_num(2), lv_obj(LT_STR, p));
    ltab_set(vm, st, lv_num(3), lv_num(0));
    it->up = lv_obj(LT_TABLE, st);
    return push(vm, th, lv_obj(LT_FUNC, it));
}

typedef struct {
    char* b;
    size_t n;
    size_t cap;
    int oom;
} SBuf;

static void sb_add(SBuf* b, const char* s, size_t n)
{
    if (b->oom) return;
    if (b->n + n + 1 > b->cap) {
        size_t nc = b->cap ? b->cap * 2 : 64;
        char* nb;
        while (nc < b->n + n + 1) nc *= 2;
        if (nc > 64u * 1024u * 1024u) {
            b->oom = 1;
            return;
        }
        nb = (char*)realloc(b->b, nc);
        if (!nb) {
            b->oom = 1;
            return;
        }
        b->b = nb;
        b->cap = nc;
    }
    memcpy(b->b + b->n, s, n);
    b->n += n;
}

NATIVE(s_gsub)
{
    LStr* s = need_str(vm, ARG(0), "string.gsub");
    LStr* p = s ? need_str(vm, ARG(1), "string.gsub") : NULL;
    Value repl = ARG(2);
    double maxn;
    int count = 0, anchor, r;
    MatchState ms;
    const char *sp, *pp;
    SBuf out;
    USE;
    if (!s || !p) return -2;
    if (!get_num(vm, ARG(3), 1e18, "string.gsub", &maxn)) return -2;
    if (repl.t != LT_STR && repl.t != LT_NUM && repl.t != LT_TABLE && repl.t != LT_FUNC) return lvm_error(vm, "invalid replacement value for string.gsub");
    if (repl.t == LT_NUM) repl = lv_obj(LT_STR, lv_tostring(vm, repl));
    memset(&out, 0, sizeof(out));
    memset(&ms, 0, sizeof(ms));
    ms.vm = vm;
    ms.src = s->s;
    ms.src_end = s->s + s->len;
    ms.pat_end = p->s + p->len;
    pp = p->s;
    anchor = p->len > 0 && pp[0] == '^';
    if (anchor) pp++;
    sp = s->s;
    while (count < maxn) {
        const char* e;
        ms.level = 0;
        ms.depth = 0;
        e = do_match(&ms, sp, pp);
        if (ms.err) {
            free(out.b);
            return pattern_error(vm, &ms);
        }
        if (e) {
            count++;
            if (repl.t == LT_STR) {
                LStr* rs = (LStr*)repl.u.o;
                int i;
                for (i = 0; i < rs->len; i++) {
                    if (rs->s[i] == '%' && i + 1 < rs->len) {
                        char c = rs->s[++i];
                        if (c == '0') sb_add(&out, sp, (size_t)(e - sp));
                        else if (c >= '1' && c <= '9') {
                            int ci = c - '1';
                            if (ci < ms.level && ms.cap[ci].len >= 0) sb_add(&out, ms.cap[ci].init, (size_t)ms.cap[ci].len);
                            else if (ci == 0 && ms.level == 0) sb_add(&out, sp, (size_t)(e - sp));
                            else if (ci < ms.level && ms.cap[ci].len == CAP_POS) {
                                char nb[32];
                                int nl = snprintf(nb, sizeof(nb), "%d", (int)(ms.cap[ci].init - s->s + 1));
                                sb_add(&out, nb, (size_t)nl);
                            } else {
                                free(out.b);
                                return lvm_error(vm, "invalid capture index in replacement string");
                            }
                        } else sb_add(&out, &c, 1);
                    } else sb_add(&out, rs->s + i, 1);
                }
            } else {
                Value key, val;
                int top0 = th->top, n;
                n = push_captures(&ms, th, sp, e, 1);
                if (n < 0) {
                    free(out.b);
                    return -2;
                }
                key = th->stack[top0];
                if (repl.t == LT_TABLE) {
                    val = ltab_get((LTable*)repl.u.o, key);
                } else {
                    Value args[32];
                    int k;
                    for (k = 0; k < n && k < 32; k++) args[k] = th->stack[top0 + k];
                    if (!lvm_call_sync(vm, repl, args, n < 32 ? n : 32, &val, 1)) {
                        free(out.b);
                        return -2;
                    }
                }
                th->top = top0;
                if (!lv_truthy(val)) sb_add(&out, sp, (size_t)(e - sp));
                else if (val.t == LT_STR || val.t == LT_NUM) {
                    LStr* vs = lv_tostring(vm, val);
                    if (vs) sb_add(&out, vs->s, (size_t)vs->len);
                } else {
                    free(out.b);
                    return lvm_error(vm, "invalid replacement value (a %s)", lv_typename(val));
                }
            }
        }
        if (e && e > sp) sp = e;
        else if (sp < ms.src_end) {
            sb_add(&out, sp, 1);
            sp++;
        } else break;
        if (anchor) break;
    }
    if (sp < ms.src_end) sb_add(&out, sp, (size_t)(ms.src_end - sp));
    if (out.oom) {
        free(out.b);
        return lvm_error(vm, "out of memory");
    }
    r = push_lstr(vm, th, out.b ? out.b : "", (int)out.n);
    free(out.b);
    if (r != 1) return -2;
    if (!lvm_push(vm, th, lv_num(count))) return -2;
    return 2;
}

NATIVE(s_split)
{
    LStr* s = need_str(vm, ARG(0), "string.split");
    LStr* sep = NULL;
    LTable* t;
    int i = 0, start = 0, idx = 1;
    USE;
    if (!s) return -2;
    if (nargs > 1 && ARG(1).t != LT_NIL && !(sep = need_str(vm, ARG(1), "string.split"))) return -2;
    t = ltab_new(vm, 0, 0);
    if (!t) return lvm_error(vm, "out of memory");
    if (!sep) sep = lstr_c(vm, ",");
    if (sep->len == 0) {
        for (i = 0; i < s->len; i++) {
            LStr* c = lstr_new(vm, s->s + i, 1);
            if (c) ltab_set(vm, t, lv_num(idx++), lv_obj(LT_STR, c));
        }
        return push(vm, th, lv_obj(LT_TABLE, t));
    }
    for (i = 0; i + sep->len <= s->len;) {
        if (!memcmp(s->s + i, sep->s, (size_t)sep->len)) {
            LStr* c = lstr_new(vm, s->s + start, i - start);
            if (c) ltab_set(vm, t, lv_num(idx++), lv_obj(LT_STR, c));
            i += sep->len;
            start = i;
        } else i++;
    }
    {
        LStr* c = lstr_new(vm, s->s + start, s->len - start);
        if (c) ltab_set(vm, t, lv_num(idx++), lv_obj(LT_STR, c));
    }
    return push(vm, th, lv_obj(LT_TABLE, t));
}

NATIVE(s_format)
{
    LStr* f = need_str(vm, ARG(0), "string.format");
    SBuf out;
    int i, ai = 1, r;
    USE;
    if (!f) return -2;
    memset(&out, 0, sizeof(out));
    for (i = 0; i < f->len; i++) {
        char spec[32], tmp[512];
        int sl = 0, n;
        char c = f->s[i];
        if (c != '%') {
            sb_add(&out, &c, 1);
            continue;
        }
        if (++i >= f->len) {
            free(out.b);
            return lvm_error(vm, "invalid format string");
        }
        if (f->s[i] == '%') {
            sb_add(&out, "%", 1);
            continue;
        }
        spec[sl++] = '%';
        while (i < f->len && strchr("-+ #0", f->s[i]) && sl < 8) spec[sl++] = f->s[i++];
        while (i < f->len && f->s[i] >= '0' && f->s[i] <= '9' && sl < 12) spec[sl++] = f->s[i++];
        if (i < f->len && f->s[i] == '.') {
            spec[sl++] = f->s[i++];
            while (i < f->len && f->s[i] >= '0' && f->s[i] <= '9' && sl < 16) spec[sl++] = f->s[i++];
        }
        if (i >= f->len) {
            free(out.b);
            return lvm_error(vm, "invalid format string");
        }
        c = f->s[i];
        if (ai >= nargs && c != '%') {
            free(out.b);
            return lvm_error(vm, "bad argument #%d to format (missing argument)", ai + 1);
        }
        switch (c) {
        case 'd':
        case 'i':
        {
            double d;
            if (!need_num(vm, ARG(ai), "string.format", &d)) {
                free(out.b);
                return -2;
            }
            ai++;
            spec[sl++] = 'l';
            spec[sl++] = 'l';
            spec[sl++] = 'd';
            spec[sl] = 0;
            n = snprintf(tmp, sizeof(tmp), spec, (long long)d);
            break;
        }
        case 'x':
        case 'X':
        case 'o':
        case 'u':
        {
            double d;
            if (!need_num(vm, ARG(ai), "string.format", &d)) {
                free(out.b);
                return -2;
            }
            ai++;
            spec[sl++] = 'l';
            spec[sl++] = 'l';
            spec[sl++] = c;
            spec[sl] = 0;
            n = snprintf(tmp, sizeof(tmp), spec, (unsigned long long)(long long)d);
            break;
        }
        case 'c':
        {
            double d;
            if (!need_num(vm, ARG(ai), "string.format", &d)) {
                free(out.b);
                return -2;
            }
            ai++;
            tmp[0] = (char)(int)d;
            n = 1;
            break;
        }
        case 'f':
        case 'F':
        case 'e':
        case 'E':
        case 'g':
        case 'G':
        {
            double d;
            if (!need_num(vm, ARG(ai), "string.format", &d)) {
                free(out.b);
                return -2;
            }
            ai++;
            spec[sl++] = c;
            spec[sl] = 0;
            n = snprintf(tmp, sizeof(tmp), spec, d);
            break;
        }
        case 's':
        case 'q':
        {
            LStr* sv2 = lv_tostring(vm, ARG(ai));
            ai++;
            if (!sv2) {
                free(out.b);
                return lvm_error(vm, "out of memory");
            }
            if (c == 'q') {
                int k;
                sb_add(&out, "\"", 1);
                for (k = 0; k < sv2->len; k++) {
                    char ch = sv2->s[k];
                    if (ch == '"' || ch == '\\') sb_add(&out, "\\", 1);
                    if (ch == '\n') sb_add(&out, "\\n", 2);
                    else sb_add(&out, &ch, 1);
                }
                sb_add(&out, "\"", 1);
                n = 0;
            } else if (sl == 1) {
                sb_add(&out, sv2->s, (size_t)sv2->len);
                n = 0;
            } else {
                spec[sl++] = 's';
                spec[sl] = 0;
                n = snprintf(tmp, sizeof(tmp), spec, sv2->s);
            }
            break;
        }
        default:
            free(out.b);
            return lvm_error(vm, "invalid conversion '%%%c' to format", c);
        }
        if (n > 0) sb_add(&out, tmp, (size_t)(n < (int)sizeof(tmp) ? n : (int)sizeof(tmp) - 1));
    }
    if (out.oom) {
        free(out.b);
        return lvm_error(vm, "out of memory");
    }
    r = push_lstr(vm, th, out.b ? out.b : "", (int)out.n);
    free(out.b);
    return r;
}

NATIVE(t_insert)
{
    Value t = ARG(0);
    LTable* tb;
    int n, i;
    double pos;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.insert (table expected, got %s)", lv_typename(t));
    tb = (LTable*)t.u.o;
    n = ltab_len(tb);
    if (nargs == 2) {
        ltab_set(vm, tb, lv_num(n + 1), ARG(1));
        return 0;
    }
    if (nargs != 3) return lvm_error(vm, "wrong number of arguments to table.insert");
    if (!need_num(vm, ARG(1), "table.insert", &pos)) return -2;
    if (pos < 1 || pos > n + 1) return lvm_error(vm, "invalid argument to table.insert (position out of bounds)");
    for (i = n; i >= (int)pos; i--) ltab_set(vm, tb, lv_num(i + 1), ltab_get(tb, lv_num(i)));
    ltab_set(vm, tb, lv_num(pos), ARG(2));
    return 0;
}

NATIVE(t_remove)
{
    Value t = ARG(0), v;
    LTable* tb;
    int n, i;
    double pos;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.remove (table expected, got %s)", lv_typename(t));
    tb = (LTable*)t.u.o;
    n = ltab_len(tb);
    if (!get_num(vm, ARG(1), n, "table.remove", &pos)) return -2;
    if (n == 0 && (pos == 0 || pos == n)) return push(vm, th, ltab_get(tb, lv_num(pos)));
    if (pos < 1 || pos > n + 1) return lvm_error(vm, "invalid argument to table.remove (position out of bounds)");
    v = ltab_get(tb, lv_num(pos));
    for (i = (int)pos; i < n; i++) ltab_set(vm, tb, lv_num(i), ltab_get(tb, lv_num(i + 1)));
    if ((int)pos <= n) ltab_set(vm, tb, lv_num(n), lv_nil());
    return push(vm, th, v);
}

NATIVE(t_concat)
{
    Value t = ARG(0);
    LStr* sep = NULL;
    SBuf out;
    double i, j;
    int k, r;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.concat (table expected, got %s)", lv_typename(t));
    if (nargs > 1 && ARG(1).t != LT_NIL && !(sep = need_str(vm, ARG(1), "table.concat"))) return -2;
    if (!get_num(vm, ARG(2), 1, "table.concat", &i) || !get_num(vm, ARG(3), ltab_len((LTable*)t.u.o), "table.concat", &j)) return -2;
    memset(&out, 0, sizeof(out));
    for (k = (int)i; k <= (int)j; k++) {
        Value v = ltab_get((LTable*)t.u.o, lv_num(k));
        LStr* s;
        if (v.t != LT_STR && v.t != LT_NUM) {
            free(out.b);
            return lvm_error(vm, "invalid value (at index %d) in table for concat", k);
        }
        s = lv_tostring(vm, v);
        if (k > (int)i && sep) sb_add(&out, sep->s, (size_t)sep->len);
        if (s) sb_add(&out, s->s, (size_t)s->len);
    }
    if (out.oom) {
        free(out.b);
        return lvm_error(vm, "out of memory");
    }
    r = push_lstr(vm, th, out.b ? out.b : "", (int)out.n);
    free(out.b);
    return r;
}

static int sort_less(lvm* vm, Value cmp, Value a, Value b, int* res)
{
    if (cmp.t == LT_FUNC) {
        Value args[2], out;
        args[0] = a;
        args[1] = b;
        if (!lvm_call_sync(vm, cmp, args, 2, &out, 1)) return 0;
        *res = lv_truthy(out);
        return 1;
    }
    if (a.t == LT_NUM && b.t == LT_NUM) {
        *res = a.u.n < b.u.n;
        return 1;
    }
    if (a.t == LT_STR && b.t == LT_STR) {
        *res = strcmp(((LStr*)a.u.o)->s, ((LStr*)b.u.o)->s) < 0;
        return 1;
    }
    lvm_error(vm, "attempt to compare %s and %s", lv_typename(a), lv_typename(b));
    return 0;
}

static int merge_sort(lvm* vm, Value cmp, Value* a, Value* tmp, int n)
{
    int m, i, j, k, res;
    if (n < 2) return 1;
    m = n / 2;
    if (!merge_sort(vm, cmp, a, tmp, m) || !merge_sort(vm, cmp, a + m, tmp, n - m)) return 0;
    i = 0;
    j = m;
    k = 0;
    while (i < m && j < n) {
        if (!sort_less(vm, cmp, a[j], a[i], &res)) return 0;
        tmp[k++] = res ? a[j++] : a[i++];
    }
    while (i < m) tmp[k++] = a[i++];
    while (j < n) tmp[k++] = a[j++];
    memcpy(a, tmp, sizeof(Value) * (size_t)n);
    return 1;
}

NATIVE(t_sort)
{
    Value t = ARG(0), cmp = ARG(1);
    LTable* tb;
    Value *a, *tmp;
    int n, i, ok;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.sort (table expected, got %s)", lv_typename(t));
    if (cmp.t != LT_NIL && cmp.t != LT_FUNC) return lvm_error(vm, "invalid argument to table.sort (function expected)");
    tb = (LTable*)t.u.o;
    n = ltab_len(tb);
    if (n < 2) return 0;
    a = (Value*)malloc(sizeof(Value) * (size_t)n * 2);
    if (!a) return lvm_error(vm, "out of memory");
    tmp = a + n;
    for (i = 0; i < n; i++) a[i] = ltab_get(tb, lv_num(i + 1));
    ok = merge_sort(vm, cmp, a, tmp, n);
    if (ok)
        for (i = 0; i < n; i++) ltab_set(vm, tb, lv_num(i + 1), a[i]);
    free(a);
    return ok ? 0 : -2;
}

NATIVE(t_find)
{
    Value t = ARG(0);
    double init;
    int n, i;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.find (table expected)");
    if (!get_num(vm, ARG(2), 1, "table.find", &init)) return -2;
    n = ltab_len((LTable*)t.u.o);
    for (i = (int)init; i <= n; i++)
        if (lv_equal(ltab_get((LTable*)t.u.o, lv_num(i)), ARG(1))) return push(vm, th, lv_num(i));
    return push(vm, th, lv_nil());
}

NATIVE(t_clear)
{
    Value t = ARG(0);
    LTable* tb;
    int i;
    USE;
    if (t.t != LT_TABLE) return lvm_error(vm, "invalid argument to table.clear (table expected)");
    tb = (LTable*)t.u.o;
    tb->asize = 0;
    for (i = 0; i < tb->ncap; i++) tb->node[i].val = lv_nil();
    return 0;
}

NATIVE(t_pack)
{
    LTable* t = ltab_new(vm, 0, 0);
    int i;
    USE;
    if (!t) return lvm_error(vm, "out of memory");
    for (i = 0; i < nargs; i++) ltab_set(vm, t, lv_num(i + 1), ARG(i));
    ltab_set(vm, t, sv(vm, "n"), lv_num(nargs));
    return push(vm, th, lv_obj(LT_TABLE, t));
}

NATIVE(t_create)
{
    LTable* t = ltab_new(vm, 0, 0);
    double n;
    int i;
    USE;
    if (!t) return lvm_error(vm, "out of memory");
    if (!need_num(vm, ARG(0), "table.create", &n)) return -2;
    if (n > 1e7) return lvm_error(vm, "table.create size is too large");
    if (ARG(1).t != LT_NIL)
        for (i = 1; i <= (int)n; i++) ltab_set(vm, t, lv_num(i), ARG(1));
    return push(vm, th, lv_obj(LT_TABLE, t));
}

NATIVE(t_getn)
{
    USE;
    if (ARG(0).t != LT_TABLE) return lvm_error(vm, "table expected");
    return push(vm, th, lv_num(ltab_len((LTable*)ARG(0).u.o)));
}

NATIVE(v3_new)
{
    double x, y, z;
    USE;
    if (!get_num(vm, ARG(0), 0, "Vector3.new", &x) || !get_num(vm, ARG(1), 0, "Vector3.new", &y) || !get_num(vm, ARG(2), 0, "Vector3.new", &z)) return -2;
    return push(vm, th, mk_vec(vm, v3make((float)x, (float)y, (float)z)));
}

static int self_vec(lvm* vm, Value v, v3* out)
{
    LUd* u = as_ud(v, UD_VEC3);
    if (!u) return lvm_error(vm, "expected a Vector3 (use a colon for methods)"), 0;
    *out = u->d.v;
    return 1;
}

NATIVE(v3_dot)
{
    v3 a, b;
    USE;
    if (!self_vec(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), "Dot", &b)) return -2;
    return push(vm, th, lv_num(v3dot(a, b)));
}

NATIVE(v3_cross)
{
    v3 a, b;
    USE;
    if (!self_vec(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), "Cross", &b)) return -2;
    return push(vm, th, mk_vec(vm, v3cross(a, b)));
}

NATIVE(v3_lerp)
{
    v3 a, b;
    double t;
    USE;
    if (!self_vec(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), "Lerp", &b) || !need_num(vm, ARG(2), "Lerp", &t)) return -2;
    return push(vm, th, mk_vec(vm, v3lerp(a, b, (float)t)));
}

NATIVE(v3_minmax)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    int mx = self->up.t == LT_BOOL;
    v3 a, b;
    int i;
    USE;
    if (!self_vec(vm, ARG(0), &a)) return -2;
    for (i = 1; i < nargs; i++) {
        if (!arg_vec(vm, ARG(i), mx ? "Max" : "Min", &b)) return -2;
        a = mx ? v3make(fmaxf(a.x, b.x), fmaxf(a.y, b.y), fmaxf(a.z, b.z)) : v3make(fminf(a.x, b.x), fminf(a.y, b.y), fminf(a.z, b.z));
    }
    return push(vm, th, mk_vec(vm, a));
}

NATIVE(v3_abs)
{
    v3 a;
    USE;
    if (!self_vec(vm, ARG(0), &a)) return -2;
    return push(vm, th, mk_vec(vm, v3make(fabsf(a.x), fabsf(a.y), fabsf(a.z))));
}

NATIVE(v3_floor)
{
    v3 a;
    USE;
    if (!self_vec(vm, ARG(0), &a)) return -2;
    return push(vm, th, mk_vec(vm, v3make(floorf(a.x), floorf(a.y), floorf(a.z))));
}

NATIVE(v3_ceil)
{
    v3 a;
    USE;
    if (!self_vec(vm, ARG(0), &a)) return -2;
    return push(vm, th, mk_vec(vm, v3make(ceilf(a.x), ceilf(a.y), ceilf(a.z))));
}

NATIVE(v3_angle)
{
    v3 a, b;
    float d;
    USE;
    if (!self_vec(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), "Angle", &b)) return -2;
    d = v3len(a) * v3len(b);
    d = d > 0 ? v3dot(a, b) / d : 1;
    if (d > 1) d = 1;
    if (d < -1) d = -1;
    return push(vm, th, lv_num(acos(d)));
}

NATIVE(v3_fuzzy)
{
    v3 a, b;
    double eps;
    USE;
    if (!self_vec(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), "FuzzyEq", &b) || !get_num(vm, ARG(2), 1e-5, "FuzzyEq", &eps)) return -2;
    return push(vm, th, lv_bool(v3len(v3sub(a, b)) <= eps));
}

NATIVE(cf_new)
{
    double n[12];
    int i;
    USE;
    if (nargs == 0) return push(vm, th, mk_cf(vm, cf_identity()));
    if (as_ud(ARG(0), UD_VEC3)) {
        v3 p = as_ud(ARG(0), UD_VEC3)->d.v, at;
        if (nargs >= 2 && ARG(1).t != LT_NIL) {
            if (!arg_vec(vm, ARG(1), "CFrame.new", &at)) return -2;
            return push(vm, th, mk_cf(vm, look_at(p, at, v3make(0, 1, 0))));
        }
        return push(vm, th, mk_cf(vm, cf_pos(p)));
    }
    if (nargs != 3 && nargs != 7 && nargs != 12) return lvm_error(vm, "invalid number of arguments to CFrame.new");
    for (i = 0; i < nargs; i++)
        if (!need_num(vm, ARG(i), "CFrame.new", &n[i])) return -2;
    if (nargs == 3) return push(vm, th, mk_cf(vm, cf_pos(v3make((float)n[0], (float)n[1], (float)n[2]))));
    if (nargs == 7) {
        cfr c = cf_identity();
        float q[4], l;
        q[0] = (float)n[3];
        q[1] = (float)n[4];
        q[2] = (float)n[5];
        q[3] = (float)n[6];
        l = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (l > 1e-9f)
            for (i = 0; i < 4; i++) q[i] /= l;
        else
            q[3] = 1;
        cf_from_quat(&c, q);
        c.p = v3make((float)n[0], (float)n[1], (float)n[2]);
        return push(vm, th, mk_cf(vm, c));
    }
    {
        cfr c;
        c.p = v3make((float)n[0], (float)n[1], (float)n[2]);
        for (i = 0; i < 9; i++) c.r[i] = (float)n[3 + i];
        return push(vm, th, mk_cf(vm, c));
    }
}

static int three_nums(lvm* vm, LThread* th, int base, int nargs, const char* what, float* a, float* b, float* c)
{
    double x, y, z;
    if (!get_num(vm, ARG(0), 0, what, &x) || !get_num(vm, ARG(1), 0, what, &y) || !get_num(vm, ARG(2), 0, what, &z)) return 0;
    *a = (float)x;
    *b = (float)y;
    *c = (float)z;
    return 1;
}

NATIVE(cf_angles)
{
    float x, y, z;
    USE;
    if (!three_nums(vm, th, base, nargs, "CFrame.Angles", &x, &y, &z)) return -2;
    return push(vm, th, mk_cf(vm, cf_from_euler_xyz(x, y, z)));
}

NATIVE(cf_yxz)
{
    float x, y, z;
    USE;
    if (!three_nums(vm, th, base, nargs, "CFrame.fromOrientation", &x, &y, &z)) return -2;
    return push(vm, th, mk_cf(vm, euler_yxz(x, y, z)));
}

NATIVE(cf_lookat)
{
    v3 p, at, up = v3make(0, 1, 0);
    USE;
    if (!arg_vec(vm, ARG(0), "CFrame.lookAt", &p) || !arg_vec(vm, ARG(1), "CFrame.lookAt", &at)) return -2;
    if (nargs > 2 && ARG(2).t != LT_NIL && !arg_vec(vm, ARG(2), "CFrame.lookAt", &up)) return -2;
    return push(vm, th, mk_cf(vm, look_at(p, at, up)));
}

NATIVE(cf_axisangle)
{
    v3 ax;
    double a;
    USE;
    if (!arg_vec(vm, ARG(0), "CFrame.fromAxisAngle", &ax) || !need_num(vm, ARG(1), "CFrame.fromAxisAngle", &a)) return -2;
    return push(vm, th, mk_cf(vm, axis_angle(ax, (float)a)));
}

NATIVE(cf_frommatrix)
{
    v3 p, x, y, z;
    cfr c;
    USE;
    if (!arg_vec(vm, ARG(0), "CFrame.fromMatrix", &p) || !arg_vec(vm, ARG(1), "CFrame.fromMatrix", &x) || !arg_vec(vm, ARG(2), "CFrame.fromMatrix", &y)) return -2;
    if (nargs > 3 && ARG(3).t != LT_NIL) {
        if (!arg_vec(vm, ARG(3), "CFrame.fromMatrix", &z)) return -2;
    } else z = v3norm(v3cross(x, y));
    c.r[0] = x.x; c.r[3] = x.y; c.r[6] = x.z;
    c.r[1] = y.x; c.r[4] = y.y; c.r[7] = y.z;
    c.r[2] = z.x; c.r[5] = z.y; c.r[8] = z.z;
    c.p = p;
    return push(vm, th, mk_cf(vm, c));
}

static int self_cf(lvm* vm, Value v, cfr* out)
{
    LUd* u = as_ud(v, UD_CFRAME);
    if (!u) return lvm_error(vm, "expected a CFrame (use a colon for methods)"), 0;
    *out = u->d.cf;
    return 1;
}

NATIVE(cfm_inverse)
{
    cfr c;
    USE;
    if (!self_cf(vm, ARG(0), &c)) return -2;
    return push(vm, th, mk_cf(vm, cf_inverse(&c)));
}

NATIVE(cfm_lerp)
{
    cfr a, b, c;
    double t;
    USE;
    if (!self_cf(vm, ARG(0), &a) || !arg_cf(vm, ARG(1), "Lerp", &b) || !need_num(vm, ARG(2), "Lerp", &t)) return -2;
    c = cf_lerp(&a, &b, (float)t);
    c.p = v3lerp(a.p, b.p, (float)t);
    return push(vm, th, mk_cf(vm, c));
}

NATIVE(cfm_toworld)
{
    cfr a, b;
    USE;
    if (!self_cf(vm, ARG(0), &a)) return -2;
    if (nargs < 2) return push(vm, th, mk_cf(vm, a));
    if (!arg_cf(vm, ARG(1), "ToWorldSpace", &b)) return -2;
    return push(vm, th, mk_cf(vm, cf_mul(&a, &b)));
}

NATIVE(cfm_toobject)
{
    cfr a, b, inv;
    USE;
    if (!self_cf(vm, ARG(0), &a)) return -2;
    if (nargs < 2) return push(vm, th, mk_cf(vm, cf_identity()));
    if (!arg_cf(vm, ARG(1), "ToObjectSpace", &b)) return -2;
    inv = cf_inverse(&a);
    return push(vm, th, mk_cf(vm, cf_mul(&inv, &b)));
}

NATIVE(cfm_point)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    int mode = (int)self->up.u.n;
    cfr a, inv;
    v3 v, r;
    USE;
    if (!self_cf(vm, ARG(0), &a) || !arg_vec(vm, ARG(1), self->name, &v)) return -2;
    inv = cf_inverse(&a);
    switch (mode) {
    case 0: r = cf_point(&a, v); break;
    case 1: r = cf_point(&inv, v); break;
    case 2: r = cf_rotate(&a, v); break;
    default: r = cf_inv_rotate(&a, v); break;
    }
    return push(vm, th, mk_vec(vm, r));
}

NATIVE(cfm_components)
{
    cfr c;
    int i;
    USE;
    if (!self_cf(vm, ARG(0), &c)) return -2;
    if (!lvm_ensure(vm, th, 12)) return -2;
    th->stack[th->top++] = lv_num(c.p.x);
    th->stack[th->top++] = lv_num(c.p.y);
    th->stack[th->top++] = lv_num(c.p.z);
    for (i = 0; i < 9; i++) th->stack[th->top++] = lv_num(c.r[i]);
    return 12;
}

NATIVE(cfm_euler)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    cfr c;
    float x, y, z;
    USE;
    if (!self_cf(vm, ARG(0), &c)) return -2;
    if (self->up.t == LT_BOOL) to_orientation(&c, &x, &y, &z);
    else to_euler_xyz(&c, &x, &y, &z);
    if (!lvm_push(vm, th, lv_num(x)) || !lvm_push(vm, th, lv_num(y)) || !lvm_push(vm, th, lv_num(z))) return -2;
    return 3;
}

NATIVE(cfm_ortho)
{
    cfr c;
    USE;
    if (!self_cf(vm, ARG(0), &c)) return -2;
    cf_orthonormalize(&c);
    return push(vm, th, mk_cf(vm, c));
}

NATIVE(col_new)
{
    double r, g, b;
    USE;
    if (!get_num(vm, ARG(0), 0, "Color3.new", &r) || !get_num(vm, ARG(1), 0, "Color3.new", &g) || !get_num(vm, ARG(2), 0, "Color3.new", &b)) return -2;
    return push(vm, th, mk_col(vm, v3make((float)r, (float)g, (float)b)));
}

NATIVE(col_rgb)
{
    double r, g, b;
    USE;
    if (!get_num(vm, ARG(0), 0, "Color3.fromRGB", &r) || !get_num(vm, ARG(1), 0, "Color3.fromRGB", &g) || !get_num(vm, ARG(2), 0, "Color3.fromRGB", &b)) return -2;
    return push(vm, th, mk_col(vm, v3make((float)(r / 255.0), (float)(g / 255.0), (float)(b / 255.0))));
}

static v3 hsv_to_rgb(double h, double s, double v)
{
    double r = v, g = v, b = v, f, p, q, t;
    int i;
    h = fmod(h, 1.0);
    if (h < 0) h += 1;
    if (s <= 0) return v3make((float)v, (float)v, (float)v);
    h *= 6;
    i = (int)floor(h);
    f = h - i;
    p = v * (1 - s);
    q = v * (1 - s * f);
    t = v * (1 - s * (1 - f));
    switch (i % 6) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
    }
    return v3make((float)r, (float)g, (float)b);
}

NATIVE(col_hsv)
{
    double h, s, v;
    USE;
    if (!get_num(vm, ARG(0), 0, "Color3.fromHSV", &h) || !get_num(vm, ARG(1), 0, "Color3.fromHSV", &s) || !get_num(vm, ARG(2), 0, "Color3.fromHSV", &v)) return -2;
    return push(vm, th, mk_col(vm, hsv_to_rgb(h, s, v)));
}

NATIVE(col_hex)
{
    const char* s = vstr(ARG(0));
    unsigned x = 0;
    int n = 0;
    USE;
    if (!s) return lvm_error(vm, "Color3.fromHex expects a string");
    if (*s == '#') s++;
    while (s[n] && n < 6) {
        int c = s[n], v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (v < 0) return lvm_error(vm, "invalid hex color");
        x = x * 16 + (unsigned)v;
        n++;
    }
    if (n != 6) return lvm_error(vm, "invalid hex color");
    return push(vm, th, mk_col(vm, v3make(((x >> 16) & 255) / 255.0f, ((x >> 8) & 255) / 255.0f, (x & 255) / 255.0f)));
}

NATIVE(colm_lerp)
{
    LUd* a = as_ud(ARG(0), UD_COLOR3);
    v3 b;
    double t;
    USE;
    if (!a) return lvm_error(vm, "expected a Color3 (use a colon for methods)");
    if (!arg_col(vm, ARG(1), "Lerp", &b) || !need_num(vm, ARG(2), "Lerp", &t)) return -2;
    return push(vm, th, mk_col(vm, v3lerp(a->d.v, b, (float)t)));
}

NATIVE(colm_tohsv)
{
    LUd* a = as_ud(ARG(0), UD_COLOR3);
    double r, g, b, mx, mn, h = 0, s, v, d;
    USE;
    if (!a) return lvm_error(vm, "expected a Color3");
    r = a->d.v.x;
    g = a->d.v.y;
    b = a->d.v.z;
    mx = fmax(r, fmax(g, b));
    mn = fmin(r, fmin(g, b));
    v = mx;
    d = mx - mn;
    s = mx > 0 ? d / mx : 0;
    if (d > 0) {
        if (mx == r) h = fmod((g - b) / d, 6.0);
        else if (mx == g) h = (b - r) / d + 2;
        else h = (r - g) / d + 4;
        h /= 6;
        if (h < 0) h += 1;
    }
    if (!lvm_push(vm, th, lv_num(h)) || !lvm_push(vm, th, lv_num(s)) || !lvm_push(vm, th, lv_num(v))) return -2;
    return 3;
}

NATIVE(bc_new)
{
    double n;
    USE;
    if (ARG(0).t == LT_NUM) {
        n = ARG(0).u.n;
        return push(vm, th, mk_col(vm, vr_brickcolor((int)n)));
    }
    if (as_ud(ARG(0), UD_COLOR3)) return push(vm, th, ARG(0));
    if (nargs >= 3) {
        double r, g, b;
        if (!need_num(vm, ARG(0), "BrickColor.new", &r) || !need_num(vm, ARG(1), "BrickColor.new", &g) || !need_num(vm, ARG(2), "BrickColor.new", &b)) return -2;
        return push(vm, th, mk_col(vm, v3make((float)r, (float)g, (float)b)));
    }
    return lvm_error(vm, "BrickColor names are not supported");
}

NATIVE(ti_new)
{
    LUd* u = lud_new(vm, UD_TWEENINFO);
    double t, rep, delay;
    int style = 3, dir = 1;
    USE;
    if (!u) return lvm_error(vm, "out of memory");
    if (!get_num(vm, ARG(0), 1, "TweenInfo.new", &t)) return -2;
    if (ARG(1).t != LT_NIL && !enum_value(vm, ARG(1), EN_STYLE, &style)) return -2;
    if (ARG(2).t != LT_NIL && !enum_value(vm, ARG(2), EN_DIR, &dir)) return -2;
    if (!get_num(vm, ARG(3), 0, "TweenInfo.new", &rep) || !get_num(vm, ARG(5), 0, "TweenInfo.new", &delay)) return -2;
    if (!(t >= 0)) t = 0;
    if (!(delay >= 0)) delay = 0;
    u->i0 = style;
    u->i1 = dir;
    u->d.d[0] = t;
    u->d.d[1] = rep;
    u->d.d[2] = lv_truthy(ARG(4)) ? 1 : 0;
    u->d.d[3] = delay;
    return push(vm, th, lv_obj(LT_UD, u));
}

NATIVE(ts_create)
{
    int inst = as_inst(ARG(1));
    LUd* info = as_ud(ARG(2), UD_TWEENINFO);
    Value props = ARG(3), k, v;
    LUd* u;
    LTween* tw;
    USE;
    if (inst < 0) return lvm_error(vm, "TweenService:Create expects an Instance");
    if (!info) return lvm_error(vm, "TweenService:Create expects a TweenInfo");
    if (props.t != LT_TABLE) return lvm_error(vm, "TweenService:Create expects a property table");
    tw = (LTween*)calloc(1, sizeof(LTween));
    if (!tw) return lvm_error(vm, "out of memory");
    u = lud_new(vm, UD_TWEEN);
    if (!u) {
        free(tw);
        return lvm_error(vm, "out of memory");
    }
    u->ptr = tw;
    tw->ud = u;
    tw->inst = inst;
    tw->time = info->d.d[0];
    tw->style = info->i0;
    tw->dir = info->i1;
    tw->repeat = info->d.d[1] < 0 ? -1 : (int)fmin(info->d.d[1], 1e9);
    tw->reverses = info->d.d[2] != 0;
    tw->delay = info->d.d[3];
    {
        LUd* sig = lud_new(vm, UD_SIGNAL);
        if (!sig) return lvm_error(vm, "out of memory");
        tw->completed = sig;
    }
    k = lv_nil();
    while (ltab_next((LTable*)props.u.o, &k, &v) == 1) {
        Value cur;
        const char* name = vstr(k);
        if (!name) return lvm_error(vm, "tween property names must be strings");
        if (tw->nprops >= 16) return lvm_error(vm, "too many tween properties");
        if (!read_prop(vm, inst, name, &cur)) return lvm_error(vm, "%s is not a tweenable property of %s", name, INST(vm, inst)->cls);
        if (!((cur.t == LT_NUM && v.t == LT_NUM) || (cur.t == LT_UD && v.t == LT_UD && ((LUd*)cur.u.o)->kind == ((LUd*)v.u.o)->kind) || cur.t == LT_BOOL))
            return lvm_error(vm, "invalid value for tween property %s", name);
        tw->pname[tw->nprops] = (LStr*)k.u.o;
        tw->to[tw->nprops] = v;
        tw->from[tw->nprops] = cur;
        tw->nprops++;
    }
    return push(vm, th, lv_obj(LT_UD, u));
}

NATIVE(tw_play)
{
    LUd* u = as_ud(ARG(0), UD_TWEEN);
    LTween* tw;
    int i, k;
    USE;
    if (!u || !u->ptr) return lvm_error(vm, "Play must be called with a colon on a Tween");
    tw = (LTween*)u->ptr;
    if (tw->playing) return 0;
    for (i = 0; i < vm->ntweens; i++) {
        LTween* o = vm->tweens[i];
        int j, clash = 0;
        if (o == tw || o->inst != tw->inst) continue;
        for (j = 0; j < o->nprops && !clash; j++)
            for (k = 0; k < tw->nprops; k++)
                if (o->pname[j] == tw->pname[k]) clash = 1;
        if (clash) {
            o->playing = 0;
            vm->tweens[i] = vm->tweens[--vm->ntweens];
            i--;
        }
    }
    if (tw->elapsed <= 0 || tw->done_count || !tw->paused_once) {
        for (k = 0; k < tw->nprops; k++) {
            Value cur;
            if (read_prop(vm, tw->inst, tw->pname[k]->s, &cur)) tw->from[k] = cur;
        }
        tw->elapsed = 0;
        tw->done_count = 0;
    }
    tw->paused_once = 0;
    if (vm->ntweens >= vm->captweens) {
        int nc = vm->captweens ? vm->captweens * 2 : 16;
        LTween** na = (LTween**)realloc(vm->tweens, sizeof(LTween*) * (size_t)nc);
        if (!na) return lvm_error(vm, "out of memory");
        vm->tweens = na;
        vm->captweens = nc;
    }
    vm->tweens[vm->ntweens++] = tw;
    tw->playing = 1;
    return 0;
}

NATIVE(tw_pause)
{
    LUd* u = as_ud(ARG(0), UD_TWEEN);
    LTween* tw;
    USE;
    if (!u || !u->ptr) return lvm_error(vm, "Pause must be called with a colon on a Tween");
    tw = (LTween*)u->ptr;
    if (tw->playing) {
        tw->playing = 0;
        tw->paused_once = 1;
        tween_remove_active(vm, tw);
    }
    return 0;
}

NATIVE(tw_cancel)
{
    LUd* u = as_ud(ARG(0), UD_TWEEN);
    LTween* tw;
    USE;
    if (!u || !u->ptr) return lvm_error(vm, "Cancel must be called with a colon on a Tween");
    tw = (LTween*)u->ptr;
    tw->elapsed = 0;
    tw->paused_once = 0;
    if (tw->playing) {
        tw->playing = 0;
        tween_remove_active(vm, tw);
    }
    return 0;
}

NATIVE(rnd_new)
{
    LUd* u = lud_new(vm, UD_RANDOM);
    double seed;
    USE;
    if (!u) return lvm_error(vm, "out of memory");
    if (!get_num(vm, ARG(0), vr_now_seconds() * 1000.0 + vm->rng, "Random.new", &seed)) return -2;
    u->i0 = (int)((unsigned)(long long)seed ^ 0x2545f491u);
    if (!u->i0) u->i0 = 1;
    return push(vm, th, lv_obj(LT_UD, u));
}

NATIVE(rnd_number)
{
    LUd* u = as_ud(ARG(0), UD_RANDOM);
    unsigned st;
    double lo, hi, r;
    USE;
    if (!u) return lvm_error(vm, "NextNumber must be called with a colon");
    if (!get_num(vm, ARG(1), 0, "NextNumber", &lo) || !get_num(vm, ARG(2), 1, "NextNumber", &hi)) return -2;
    st = (unsigned)u->i0;
    r = rng_unit(&st);
    u->i0 = (int)st;
    return push(vm, th, lv_num(lo + (hi - lo) * r));
}

NATIVE(rnd_integer)
{
    LUd* u = as_ud(ARG(0), UD_RANDOM);
    unsigned st;
    int r;
    USE;
    if (!u) return lvm_error(vm, "NextInteger must be called with a colon");
    st = (unsigned)u->i0;
    r = random_common(vm, th, &st, ARG(1), ARG(2), 2, 1);
    u->i0 = (int)st;
    return r;
}

static int self_inst(lvm* vm, Value v, const char* m)
{
    int i = as_inst(v);
    if (i < 0 || !valid_inst(vm, i)) lvm_error(vm, "%s must be called with a colon on an Instance", m);
    return i;
}

static int find_desc(lvm* vm, int idx, const char* name, int by_class, int which, int depth)
{
    int c, guard = 0, r;
    if (depth > 256) return -1;
    for (c = INST(vm, idx)->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) {
        if (by_class ? (which ? isa(vm, c, name) : !strcmp(INST(vm, c)->cls, name)) : !strcmp(INST(vm, c)->name, name)) return c;
    }
    guard = 0;
    for (c = INST(vm, idx)->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) {
        r = find_desc(vm, c, name, by_class, which, depth + 1);
        if (r >= 0) return r;
    }
    return -1;
}

NATIVE(i_findfirstchild)
{
    int idx = self_inst(vm, ARG(0), "FindFirstChild");
    LStr* n;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), "FindFirstChild"))) return -2;
    if (lv_truthy(ARG(2))) return push(vm, th, inst_val(vm, find_desc(vm, idx, n->s, 0, 0, 0)));
    return push(vm, th, inst_val(vm, vr_place_find_child(PL(vm), idx, n->s)));
}

NATIVE(i_findclass)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    int which = self->up.t == LT_BOOL;
    int idx = self_inst(vm, ARG(0), self->name);
    LStr* n;
    int c, guard = 0;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), self->name))) return -2;
    if (lv_truthy(ARG(2))) return push(vm, th, inst_val(vm, find_desc(vm, idx, n->s, 1, which, 0)));
    for (c = INST(vm, idx)->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling)
        if (which ? isa(vm, c, n->s) : !strcmp(INST(vm, c)->cls, n->s)) return push(vm, th, inst_val(vm, c));
    return push(vm, th, lv_nil());
}

NATIVE(i_findancestor)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    int mode = (int)self->up.u.n;
    int idx = self_inst(vm, ARG(0), self->name), a, guard = 0;
    LStr* n;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), self->name))) return -2;
    for (a = INST(vm, idx)->parent; a >= 0 && guard++ < PL(vm)->count; a = INST(vm, a)->parent) {
        if ((mode == 0 && !strcmp(INST(vm, a)->name, n->s)) || (mode == 1 && !strcmp(INST(vm, a)->cls, n->s)) || (mode == 2 && isa(vm, a, n->s)))
            return push(vm, th, inst_val(vm, a));
    }
    return push(vm, th, lv_nil());
}

NATIVE(i_waitforchild)
{
    int idx = self_inst(vm, ARG(0), "WaitForChild"), c;
    LStr* n;
    double t;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), "WaitForChild"))) return -2;
    c = vr_place_find_child(PL(vm), idx, n->s);
    if (c >= 0) return push(vm, th, inst_val(vm, c));
    if (nargs > 2 && ARG(2).t != LT_NIL) {
        if (!need_num(vm, ARG(2), "WaitForChild", &t)) return -2;
        th->status = TH_WAIT;
        th->wake = vm->time + (t > 0 ? t : 0);
        th->wait_start = vm->time;
        return -1;
    }
    return lvm_error(vm, "infinite yield on WaitForChild(\"%s\") because %s has no such child", n->s, INST(vm, idx)->name);
}

static int collect(lvm* vm, LTable* t, int idx, int deep, int* n, int depth)
{
    int c, guard = 0;
    if (depth > 256) return 1;
    for (c = INST(vm, idx)->first_child; c >= 0 && guard++ < PL(vm)->count; c = INST(vm, c)->next_sibling) {
        if (!INST(vm, c)->alive) continue;
        if (!ltab_set(vm, t, lv_num(++*n), inst_val(vm, c))) return 0;
        if (deep && !collect(vm, t, c, 1, n, depth + 1)) return 0;
    }
    return 1;
}

NATIVE(i_getchildren)
{
    LNative* self = (LNative*)th->stack[base - 1].u.o;
    int idx = self_inst(vm, ARG(0), self->name), n = 0;
    LTable* t;
    USE;
    if (idx < 0) return -2;
    t = ltab_new(vm, 0, 0);
    if (!t || !collect(vm, t, idx, self->up.t == LT_BOOL, &n, 0)) return lvm_error(vm, "out of memory");
    return push(vm, th, lv_obj(LT_TABLE, t));
}

NATIVE(i_isa)
{
    int idx = self_inst(vm, ARG(0), "IsA");
    LStr* n;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), "IsA"))) return -2;
    return push(vm, th, lv_bool(isa(vm, idx, n->s)));
}

static int is_desc(lvm* vm, int a, int b)
{
    int guard = 0;
    for (a = INST(vm, a)->parent; a >= 0 && guard++ < PL(vm)->count; a = INST(vm, a)->parent)
        if (a == b) return 1;
    return 0;
}

NATIVE(i_isdescendantof)
{
    int idx = self_inst(vm, ARG(0), "IsDescendantOf"), o = as_inst(ARG(1));
    USE;
    if (idx < 0) return -2;
    return push(vm, th, lv_bool(o >= 0 && is_desc(vm, idx, o)));
}

NATIVE(i_isancestorof)
{
    int idx = self_inst(vm, ARG(0), "IsAncestorOf"), o = as_inst(ARG(1));
    USE;
    if (idx < 0) return -2;
    return push(vm, th, lv_bool(o >= 0 && is_desc(vm, o, idx)));
}

NATIVE(i_getfullname)
{
    int idx = self_inst(vm, ARG(0), "GetFullName"), chain[64], n = 0, i;
    char buf[1024];
    size_t p = 0;
    USE;
    if (idx < 0) return -2;
    while (idx >= 0 && idx != vm->game && n < 64) {
        chain[n++] = idx;
        idx = INST(vm, idx)->parent;
    }
    buf[0] = 0;
    for (i = n - 1; i >= 0 && p < sizeof(buf); i--) p += (size_t)snprintf(buf + p, sizeof(buf) - p, i == n - 1 ? "%s" : ".%s", INST(vm, chain[i])->name);
    return push(vm, th, sv(vm, buf));
}

NATIVE(i_destroy)
{
    int idx = self_inst(vm, ARG(0), "Destroy");
    USE;
    if (idx < 0) return -2;
    if (idx == vm->game || INST(vm, idx)->kind == VK_WORKSPACE || INST(vm, idx)->kind == VK_LIGHTING) return lvm_error(vm, "cannot destroy %s", INST(vm, idx)->name);
    kill_tree(vm, idx, 0);
    touch(vm, idx);
    vr_place_set_parent(PL(vm), idx, -1);
    return 0;
}

NATIVE(i_clearchildren)
{
    int idx = self_inst(vm, ARG(0), "ClearAllChildren");
    USE;
    if (idx < 0) return -2;
    while (INST(vm, idx)->first_child >= 0) {
        int c = INST(vm, idx)->first_child;
        kill_tree(vm, c, 0);
        touch(vm, c);
        vr_place_set_parent(PL(vm), c, -1);
    }
    return 0;
}

NATIVE(i_getservice)
{
    int idx = self_inst(vm, ARG(0), "GetService"), s;
    LStr* n;
    USE;
    if (idx < 0) return -2;
    if (!(n = need_str(vm, ARG(1), "GetService"))) return -2;
    s = get_service(vm, n->s);
    if (s < 0) return lvm_error(vm, "'%s' is not a valid Service name", n->s);
    return push(vm, th, inst_val(vm, s));
}

NATIVE(i_getpivot)
{
    int idx = self_inst(vm, ARG(0), "GetPivot");
    USE;
    if (idx < 0) return -2;
    return push(vm, th, mk_cf(vm, get_pivot(vm, idx)));
}

NATIVE(i_pivotto)
{
    int idx = self_inst(vm, ARG(0), "PivotTo");
    cfr c;
    USE;
    if (idx < 0) return -2;
    if (!arg_cf(vm, ARG(1), "PivotTo", &c)) return -2;
    if (!finite_cf(&c)) return 0;
    pivot_to(vm, idx, c);
    return 0;
}

NATIVE(i_moveto)
{
    int idx = self_inst(vm, ARG(0), "MoveTo");
    v3 p;
    cfr c;
    USE;
    if (idx < 0) return -2;
    if (!arg_vec(vm, ARG(1), "MoveTo", &p)) return -2;
    if (!finite3(p)) return 0;
    c = get_pivot(vm, idx);
    c.p = p;
    pivot_to(vm, idx, c);
    return 0;
}

NATIVE(i_translateby)
{
    int idx = self_inst(vm, ARG(0), "TranslateBy");
    v3 p;
    cfr c;
    USE;
    if (idx < 0) return -2;
    if (!arg_vec(vm, ARG(1), "TranslateBy", &p)) return -2;
    if (!finite3(p)) return 0;
    c = get_pivot(vm, idx);
    c.p = v3add(c.p, p);
    pivot_to(vm, idx, c);
    return 0;
}

NATIVE(i_nil)
{
    USE;
    return push(vm, th, lv_nil());
}

NATIVE(i_noop)
{
    USE;
    return 0;
}

NATIVE(i_true)
{
    USE;
    return push(vm, th, lv_bool(1));
}

NATIVE(i_false)
{
    USE;
    return push(vm, th, lv_bool(0));
}

NATIVE(i_emptytable)
{
    LTable* t = ltab_new(vm, 0, 0);
    USE;
    if (!t) return lvm_error(vm, "out of memory");
    return push(vm, th, lv_obj(LT_TABLE, t));
}

NATIVE(i_signal)
{
    USE;
    return push(vm, th, mk_signal(vm));
}

NATIVE(i_bindrender)
{
    Value fn = ARG(3);
    int r;
    USE;
    if (fn.t != LT_FUNC) return lvm_error(vm, "BindToRenderStep expects a function");
    th->stack[base] = lv_obj(LT_UD, vm->sig_render);
    th->stack[base + 1] = fn;
    th->top = base + 2;
    r = sig_connect(vm, th, base, 2);
    if (r != 1) return r;
    th->top--;
    return 0;
}

NATIVE(i_mass)
{
    int idx = self_inst(vm, ARG(0), "GetMass");
    v3 s;
    USE;
    if (idx < 0) return -2;
    s = INST(vm, idx)->size;
    return push(vm, th, lv_num(s.x * s.y * s.z * 0.7));
}

NATIVE(i_debris)
{
    int idx = as_inst(ARG(1));
    double t;
    Value out = lv_nil(), args[1], helper;
    USE;
    if (idx < 0) return lvm_error(vm, "AddItem expects an Instance");
    if (!get_num(vm, ARG(2), 10, "AddItem", &t)) return -2;
    helper = ltab_get(vm->registry, sv(vm, "destroy_helper"));
    args[0] = ARG(1);
    if (!deferred(vm, th, helper, args, 1, t > 0 ? t : 0, &out)) return -2;
    return 0;
}

NATIVE(f_destroy_helper)
{
    int idx = as_inst(ARG(0));
    USE;
    if (idx < 0 || !valid_inst(vm, idx)) return 0;
    if (idx == vm->game || INST(vm, idx)->kind == VK_WORKSPACE) return 0;
    kill_tree(vm, idx, 0);
    touch(vm, idx);
    vr_place_set_parent(PL(vm), idx, -1);
    return 0;
}

NATIVE(i_clone)
{
    USE;
    return lvm_error(vm, "Clone is not supported");
}

NATIVE(i_getattribute)
{
    USE;
    return push(vm, th, lv_nil());
}

NATIVE(e_getitems)
{
    LUd* e = as_ud(ARG(0), UD_ENUM);
    LTable* t;
    const EnumItemDef* it;
    int n = 0;
    USE;
    if (!e) return lvm_error(vm, "GetEnumItems must be called with a colon");
    t = ltab_new(vm, 0, 0);
    if (!t) return lvm_error(vm, "out of memory");
    for (it = enum_defs[e->i0].items; it->name; it++) ltab_set(vm, t, lv_num(++n), mk_enumitem(vm, e->i0, it->value));
    return push(vm, th, lv_obj(LT_TABLE, t));
}

static LNative* reg_fn(lvm* vm, LTable* t, const char* name, lnative_fn fn)
{
    LNative* n = lnative_new(vm, fn, name);
    if (n) ltab_set(vm, t, sv(vm, name), lv_obj(LT_FUNC, n));
    return n;
}

static LTable* reg_table(lvm* vm, LTable* parent, const char* name)
{
    LTable* t = ltab_new(vm, 0, 0);
    if (t && parent) ltab_set(vm, parent, sv(vm, name), lv_obj(LT_TABLE, t));
    return t;
}

static void reg_flag(LNative* n, int flag)
{
    if (n) n->up = flag ? lv_bool(1) : lv_nil();
}

static void reg_num(LNative* n, double v)
{
    if (n) n->up = lv_num(v);
}

void llib_open(lvm* vm)
{
    LTable *B = vm->builtins, *t, *R = vm->registry;
    LNative* n;
    reg_fn(vm, B, "print", f_print);
    reg_fn(vm, B, "warn", f_warn);
    reg_fn(vm, B, "error", f_error);
    reg_fn(vm, B, "assert", f_assert);
    reg_fn(vm, B, "type", f_type);
    reg_fn(vm, B, "typeof", f_typeof);
    reg_fn(vm, B, "tostring", f_tostring);
    reg_fn(vm, B, "tonumber", f_tonumber);
    reg_fn(vm, B, "next", f_next);
    reg_fn(vm, B, "pairs", f_pairs);
    reg_fn(vm, B, "ipairs", f_ipairs);
    reg_fn(vm, R, "ipairs_iter", f_ipairs_iter);
    reg_fn(vm, B, "select", f_select);
    reg_fn(vm, B, "rawget", f_rawget);
    reg_fn(vm, B, "rawset", f_rawset);
    reg_fn(vm, B, "rawequal", f_rawequal);
    reg_fn(vm, B, "rawlen", f_rawlen);
    reg_fn(vm, B, "setmetatable", f_setmetatable);
    reg_fn(vm, B, "getmetatable", f_getmetatable);
    reg_fn(vm, B, "unpack", f_unpack);
    n = lvm_make_pcall(vm);
    if (n) ltab_set(vm, B, sv(vm, "pcall"), lv_obj(LT_FUNC, n));
    reg_fn(vm, B, "require", f_unsupported);
    reg_fn(vm, B, "loadstring", f_unsupported);
    reg_fn(vm, B, "getfenv", f_unsupported);
    reg_fn(vm, B, "setfenv", f_unsupported);
    reg_fn(vm, B, "xpcall", f_unsupported);
    reg_fn(vm, B, "wait", f_wait);
    reg_fn(vm, B, "spawn", f_spawn);
    reg_fn(vm, B, "delay", f_delay);
    reg_fn(vm, B, "tick", f_tick);
    reg_fn(vm, B, "time", f_time);
    reg_fn(vm, B, "elapsedTime", f_time);
    ltab_set(vm, B, sv(vm, "_G"), lv_obj(LT_TABLE, ltab_new(vm, 0, 0)));
    ltab_set(vm, B, sv(vm, "shared"), lv_obj(LT_TABLE, ltab_new(vm, 0, 0)));
    ltab_set(vm, B, sv(vm, "_VERSION"), sv(vm, "Luau"));

    t = reg_table(vm, B, "task");
    reg_fn(vm, t, "wait", f_task_wait);
    reg_fn(vm, t, "spawn", f_task_spawn);
    reg_fn(vm, t, "defer", f_task_defer);
    reg_fn(vm, t, "delay", f_task_delay);
    reg_fn(vm, t, "cancel", f_task_cancel);

    t = reg_table(vm, B, "coroutine");
    reg_fn(vm, t, "create", co_create);
    reg_fn(vm, t, "resume", co_resume);
    reg_fn(vm, t, "yield", co_yield);
    reg_fn(vm, t, "wrap", co_wrap);
    reg_fn(vm, t, "status", co_status);
    reg_fn(vm, t, "running", co_running);
    reg_fn(vm, t, "isyieldable", co_isyieldable);

    t = reg_table(vm, B, "os");
    reg_fn(vm, t, "clock", f_os_clock);
    reg_fn(vm, t, "time", f_os_time);

    t = reg_table(vm, B, "math");
    reg_fn(vm, t, "abs", m_abs);
    reg_fn(vm, t, "floor", m_floor);
    reg_fn(vm, t, "ceil", m_ceil);
    reg_fn(vm, t, "sqrt", m_sqrt);
    reg_fn(vm, t, "sin", m_sin);
    reg_fn(vm, t, "cos", m_cos);
    reg_fn(vm, t, "tan", m_tan);
    reg_fn(vm, t, "asin", m_asin);
    reg_fn(vm, t, "acos", m_acos);
    reg_fn(vm, t, "atan", m_atan);
    reg_fn(vm, t, "atan2", m_atan2);
    reg_fn(vm, t, "exp", m_exp);
    reg_fn(vm, t, "log", m_log);
    reg_fn(vm, t, "log10", m_log10);
    reg_fn(vm, t, "pow", m_pow);
    reg_fn(vm, t, "fmod", m_fmod);
    reg_fn(vm, t, "modf", m_modf);
    reg_fn(vm, t, "min", m_min);
    reg_fn(vm, t, "max", m_max);
    reg_fn(vm, t, "clamp", m_clamp);
    reg_fn(vm, t, "sign", m_sign);
    reg_fn(vm, t, "round", m_round);
    reg_fn(vm, t, "deg", m_deg);
    reg_fn(vm, t, "rad", m_rad);
    reg_fn(vm, t, "sinh", m_sinh);
    reg_fn(vm, t, "cosh", m_cosh);
    reg_fn(vm, t, "tanh", m_tanh);
    reg_fn(vm, t, "lerp", m_lerp);
    reg_fn(vm, t, "noise", m_noise);
    reg_fn(vm, t, "random", m_random);
    reg_fn(vm, t, "randomseed", m_randomseed);
    ltab_set(vm, t, sv(vm, "pi"), lv_num(PI));
    ltab_set(vm, t, sv(vm, "huge"), lv_num(HUGE_VAL));

    t = vm->string_lib;
    ltab_set(vm, B, sv(vm, "string"), lv_obj(LT_TABLE, t));
    reg_fn(vm, t, "len", s_len);
    reg_fn(vm, t, "sub", s_sub);
    reg_fn(vm, t, "upper", s_upper);
    reg_fn(vm, t, "lower", s_lower);
    reg_fn(vm, t, "rep", s_rep);
    reg_fn(vm, t, "reverse", s_reverse);
    reg_fn(vm, t, "byte", s_byte);
    reg_fn(vm, t, "char", s_char);
    reg_fn(vm, t, "find", s_find);
    reg_fn(vm, t, "match", s_match);
    reg_fn(vm, t, "gmatch", s_gmatch);
    reg_fn(vm, t, "gsub", s_gsub);
    reg_fn(vm, t, "split", s_split);
    reg_fn(vm, t, "format", s_format);
    {
        LTable* sm = ltab_new(vm, 0, 0);
        if (sm) {
            ltab_set(vm, sm, sv(vm, "__index"), lv_obj(LT_TABLE, t));
            ltab_set(vm, R, sv(vm, "string_meta"), lv_obj(LT_TABLE, sm));
        }
    }

    t = reg_table(vm, B, "table");
    reg_fn(vm, t, "insert", t_insert);
    reg_fn(vm, t, "remove", t_remove);
    reg_fn(vm, t, "concat", t_concat);
    reg_fn(vm, t, "sort", t_sort);
    reg_fn(vm, t, "find", t_find);
    reg_fn(vm, t, "clear", t_clear);
    reg_fn(vm, t, "pack", t_pack);
    reg_fn(vm, t, "unpack", f_unpack);
    reg_fn(vm, t, "create", t_create);
    reg_fn(vm, t, "getn", t_getn);

    t = reg_table(vm, B, "Vector3");
    reg_fn(vm, t, "new", v3_new);
    ltab_set(vm, t, sv(vm, "zero"), mk_vec(vm, v3make(0, 0, 0)));
    ltab_set(vm, t, sv(vm, "one"), mk_vec(vm, v3make(1, 1, 1)));
    ltab_set(vm, t, sv(vm, "xAxis"), mk_vec(vm, v3make(1, 0, 0)));
    ltab_set(vm, t, sv(vm, "yAxis"), mk_vec(vm, v3make(0, 1, 0)));
    ltab_set(vm, t, sv(vm, "zAxis"), mk_vec(vm, v3make(0, 0, 1)));
    t = reg_table(vm, R, "Vector3");
    reg_fn(vm, t, "Dot", v3_dot);
    reg_fn(vm, t, "Cross", v3_cross);
    reg_fn(vm, t, "Lerp", v3_lerp);
    reg_flag(reg_fn(vm, t, "Max", v3_minmax), 1);
    reg_flag(reg_fn(vm, t, "Min", v3_minmax), 0);
    reg_fn(vm, t, "Abs", v3_abs);
    reg_fn(vm, t, "Floor", v3_floor);
    reg_fn(vm, t, "Ceil", v3_ceil);
    reg_fn(vm, t, "Angle", v3_angle);
    reg_fn(vm, t, "FuzzyEq", v3_fuzzy);

    t = reg_table(vm, B, "CFrame");
    reg_fn(vm, t, "new", cf_new);
    reg_fn(vm, t, "Angles", cf_angles);
    reg_fn(vm, t, "fromEulerAnglesXYZ", cf_angles);
    reg_fn(vm, t, "fromEulerAnglesYXZ", cf_yxz);
    reg_fn(vm, t, "fromOrientation", cf_yxz);
    reg_fn(vm, t, "lookAt", cf_lookat);
    reg_fn(vm, t, "fromAxisAngle", cf_axisangle);
    reg_fn(vm, t, "fromMatrix", cf_frommatrix);
    ltab_set(vm, t, sv(vm, "identity"), mk_cf(vm, cf_identity()));
    t = reg_table(vm, R, "CFrame");
    reg_fn(vm, t, "Inverse", cfm_inverse);
    reg_fn(vm, t, "inverse", cfm_inverse);
    reg_fn(vm, t, "Lerp", cfm_lerp);
    reg_fn(vm, t, "lerp", cfm_lerp);
    reg_fn(vm, t, "ToWorldSpace", cfm_toworld);
    reg_fn(vm, t, "toWorldSpace", cfm_toworld);
    reg_fn(vm, t, "ToObjectSpace", cfm_toobject);
    reg_fn(vm, t, "toObjectSpace", cfm_toobject);
    reg_num(reg_fn(vm, t, "PointToWorldSpace", cfm_point), 0);
    reg_num(reg_fn(vm, t, "pointToWorldSpace", cfm_point), 0);
    reg_num(reg_fn(vm, t, "PointToObjectSpace", cfm_point), 1);
    reg_num(reg_fn(vm, t, "pointToObjectSpace", cfm_point), 1);
    reg_num(reg_fn(vm, t, "VectorToWorldSpace", cfm_point), 2);
    reg_num(reg_fn(vm, t, "vectorToWorldSpace", cfm_point), 2);
    reg_num(reg_fn(vm, t, "VectorToObjectSpace", cfm_point), 3);
    reg_num(reg_fn(vm, t, "vectorToObjectSpace", cfm_point), 3);
    reg_fn(vm, t, "GetComponents", cfm_components);
    reg_fn(vm, t, "components", cfm_components);
    reg_flag(reg_fn(vm, t, "ToEulerAnglesXYZ", cfm_euler), 0);
    reg_flag(reg_fn(vm, t, "toEulerAnglesXYZ", cfm_euler), 0);
    reg_flag(reg_fn(vm, t, "ToEulerAnglesYXZ", cfm_euler), 1);
    reg_flag(reg_fn(vm, t, "ToOrientation", cfm_euler), 1);
    reg_fn(vm, t, "Orthonormalize", cfm_ortho);

    t = reg_table(vm, B, "Color3");
    reg_fn(vm, t, "new", col_new);
    reg_fn(vm, t, "fromRGB", col_rgb);
    reg_fn(vm, t, "fromHSV", col_hsv);
    reg_fn(vm, t, "fromHex", col_hex);
    t = reg_table(vm, R, "Color3");
    reg_fn(vm, t, "Lerp", colm_lerp);
    reg_fn(vm, t, "lerp", colm_lerp);
    reg_fn(vm, t, "ToHSV", colm_tohsv);

    t = reg_table(vm, B, "BrickColor");
    reg_fn(vm, t, "new", bc_new);

    t = reg_table(vm, B, "TweenInfo");
    reg_fn(vm, t, "new", ti_new);

    t = reg_table(vm, B, "Random");
    reg_fn(vm, t, "new", rnd_new);
    t = reg_table(vm, R, "Random");
    reg_fn(vm, t, "NextNumber", rnd_number);
    reg_fn(vm, t, "NextInteger", rnd_integer);

    t = reg_table(vm, B, "Instance");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "Instance.new";
    t = reg_table(vm, B, "UDim2");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "UDim2.new";
    n = reg_fn(vm, t, "fromScale", f_unsupported);
    if (n) n->name = "UDim2.fromScale";
    n = reg_fn(vm, t, "fromOffset", f_unsupported);
    if (n) n->name = "UDim2.fromOffset";
    t = reg_table(vm, B, "UDim");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "UDim.new";
    t = reg_table(vm, B, "Vector2");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "Vector2.new";
    t = reg_table(vm, B, "Ray");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "Ray.new";
    t = reg_table(vm, B, "NumberSequence");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "NumberSequence.new";
    t = reg_table(vm, B, "ColorSequence");
    n = reg_fn(vm, t, "new", f_unsupported);
    if (n) n->name = "ColorSequence.new";

    {
        LUd* e = lud_new(vm, UD_ENUMS);
        if (e) ltab_set(vm, B, sv(vm, "Enum"), lv_obj(LT_UD, e));
    }
    t = reg_table(vm, R, "Enum");
    reg_fn(vm, t, "GetEnumItems", e_getitems);

    t = reg_table(vm, R, "Signal");
    reg_flag(reg_fn(vm, t, "Connect", sig_connect), 0);
    reg_flag(reg_fn(vm, t, "connect", sig_connect), 0);
    reg_flag(reg_fn(vm, t, "ConnectParallel", sig_connect), 0);
    reg_flag(reg_fn(vm, t, "Once", sig_connect), 1);
    reg_fn(vm, t, "Wait", sig_wait);
    reg_fn(vm, t, "wait", sig_wait);
    t = reg_table(vm, R, "Connection");
    reg_fn(vm, t, "Disconnect", conn_disconnect);
    reg_fn(vm, t, "disconnect", conn_disconnect);
    t = reg_table(vm, R, "Tween");
    reg_fn(vm, t, "Play", tw_play);
    reg_fn(vm, t, "Pause", tw_pause);
    reg_fn(vm, t, "Cancel", tw_cancel);
    reg_fn(vm, t, "Destroy", i_noop);

    t = reg_table(vm, R, "Instance");
    reg_fn(vm, t, "FindFirstChild", i_findfirstchild);
    reg_fn(vm, t, "findFirstChild", i_findfirstchild);
    reg_flag(reg_fn(vm, t, "FindFirstChildOfClass", i_findclass), 0);
    reg_flag(reg_fn(vm, t, "FindFirstChildWhichIsA", i_findclass), 1);
    reg_num(reg_fn(vm, t, "FindFirstAncestor", i_findancestor), 0);
    reg_num(reg_fn(vm, t, "FindFirstAncestorOfClass", i_findancestor), 1);
    reg_num(reg_fn(vm, t, "FindFirstAncestorWhichIsA", i_findancestor), 2);
    reg_fn(vm, t, "WaitForChild", i_waitforchild);
    reg_flag(reg_fn(vm, t, "GetChildren", i_getchildren), 0);
    reg_flag(reg_fn(vm, t, "getChildren", i_getchildren), 0);
    reg_flag(reg_fn(vm, t, "GetDescendants", i_getchildren), 1);
    reg_fn(vm, t, "IsA", i_isa);
    reg_fn(vm, t, "isA", i_isa);
    reg_fn(vm, t, "IsDescendantOf", i_isdescendantof);
    reg_fn(vm, t, "IsAncestorOf", i_isancestorof);
    reg_fn(vm, t, "GetFullName", i_getfullname);
    reg_fn(vm, t, "Destroy", i_destroy);
    reg_fn(vm, t, "Remove", i_destroy);
    reg_fn(vm, t, "remove", i_destroy);
    reg_fn(vm, t, "ClearAllChildren", i_clearchildren);
    reg_fn(vm, t, "Clone", i_clone);
    reg_fn(vm, t, "GetService", i_getservice);
    reg_fn(vm, t, "FindService", i_getservice);
    reg_fn(vm, t, "getService", i_getservice);
    reg_fn(vm, t, "GetPivot", i_getpivot);
    reg_fn(vm, t, "GetPrimaryPartCFrame", i_getpivot);
    reg_fn(vm, t, "GetModelCFrame", i_getpivot);
    reg_fn(vm, t, "PivotTo", i_pivotto);
    reg_fn(vm, t, "SetPrimaryPartCFrame", i_pivotto);
    reg_fn(vm, t, "MoveTo", i_moveto);
    reg_fn(vm, t, "TranslateBy", i_translateby);
    reg_fn(vm, t, "GetAttribute", i_getattribute);
    reg_fn(vm, t, "SetAttribute", i_noop);
    reg_fn(vm, t, "GetAttributes", i_emptytable);
    reg_fn(vm, t, "GetTags", i_emptytable);
    reg_fn(vm, t, "HasTag", i_false);
    reg_fn(vm, t, "AddTag", i_noop);
    reg_fn(vm, t, "RemoveTag", i_noop);
    reg_fn(vm, t, "GetPropertyChangedSignal", i_signal);
    reg_fn(vm, t, "GetAttributeChangedSignal", i_signal);
    reg_fn(vm, t, "IsClient", i_true);
    reg_fn(vm, t, "IsServer", i_true);
    reg_fn(vm, t, "IsStudio", i_false);
    reg_fn(vm, t, "IsRunning", i_true);
    reg_fn(vm, t, "IsRunMode", i_false);
    reg_fn(vm, t, "BindToRenderStep", i_bindrender);
    reg_fn(vm, t, "UnbindFromRenderStep", i_noop);
    reg_fn(vm, t, "Create", ts_create);
    reg_fn(vm, t, "GetPlayers", i_emptytable);
    reg_fn(vm, t, "GetTagged", i_emptytable);
    reg_fn(vm, t, "AddItem", i_debris);
    reg_fn(vm, t, "GetMass", i_mass);
    reg_fn(vm, t, "SetNetworkOwner", i_noop);
    reg_fn(vm, t, "BreakJoints", i_noop);
    reg_fn(vm, t, "MakeJoints", i_noop);
    reg_fn(vm, t, "GetTouchingParts", i_emptytable);
    reg_fn(vm, t, "GetConnectedParts", i_emptytable);
    reg_fn(vm, t, "GetJoints", i_emptytable);
    reg_fn(vm, t, "CanSetNetworkOwnership", i_true);
    reg_fn(vm, t, "GetNetworkOwner", i_nil);
    reg_fn(vm, R, "destroy_helper", f_destroy_helper);
}

void lvm_script_fail(lvm* vm, int script, const char* msg)
{
    int i;
    if (script < 0 || script >= vm->nscripts) {
        vr_log("script error: %s", msg);
        return;
    }
    if (!vm->scripts[script].alive) return;
    vm->scripts[script].alive = 0;
    vr_log("script %s disabled: %s", vm->scripts[script].name ? vm->scripts[script].name : "?", msg);
    for (i = 0; i < vm->nconns; i++)
        if (vm->conns[i].alive && vm->conns[i].script == script) vm->conns[i].alive = 0;
    for (i = 0; i < vm->nthreads; i++) {
        LThread* th = vm->threads[i];
        if (th->script == script && th->status != TH_RUNNING) {
            th->status = TH_DEAD;
            th->nframes = 0;
            th->top = 0;
        }
    }
}

static char* full_name(lvm* vm, int idx)
{
    int chain[64], n = 0, i;
    char buf[512];
    size_t p = 0;
    while (idx >= 0 && idx != vm->game && n < 64) {
        chain[n++] = idx;
        idx = INST(vm, idx)->parent;
    }
    buf[0] = 0;
    for (i = n - 1; i >= 0 && p < sizeof(buf); i--) p += (size_t)snprintf(buf + p, sizeof(buf) - p, i == n - 1 ? "%s" : ".%s", INST(vm, chain[i])->name);
    return vr_strdup(buf);
}

lvm* lvm_create(vr_scene* s)
{
    lvm* vm;
    int i, count;
    if (!s) return NULL;
    vm = (lvm*)calloc(1, sizeof(lvm));
    if (!vm) return NULL;
    vm->scene = s;
    vm->gc_threshold = 8u * 1024u * 1024u;
    vm->rng = 0x12345678u;
    vm->cur_script = -1;
    vm->builtins = ltab_new(vm, 0, 0);
    vm->string_lib = ltab_new(vm, 0, 0);
    vm->registry = ltab_new(vm, 0, 0);
    if (!vm->builtins || !vm->string_lib || !vm->registry) {
        lvm_destroy(vm);
        return NULL;
    }
    count = s->place.count;
    vm->game = vr_place_new_inst(&s->place, "DataModel", "Game", -1);
    if (vm->game < 0) {
        lvm_destroy(vm);
        return NULL;
    }
    for (i = 0; i < count; i++)
        if (s->place.inst[i].parent < 0) vr_place_set_parent(&s->place, i, vm->game);
    vm->sig_heartbeat = lud_new(vm, UD_SIGNAL);
    vm->sig_stepped = lud_new(vm, UD_SIGNAL);
    vm->sig_render = lud_new(vm, UD_SIGNAL);
    vm->sig_dummy = lud_new(vm, UD_SIGNAL);
    if (!vm->sig_heartbeat || !vm->sig_stepped || !vm->sig_render || !vm->sig_dummy) {
        lvm_destroy(vm);
        return NULL;
    }
    llib_open(vm);
    ltab_set(vm, vm->builtins, sv(vm, "game"), inst_val(vm, vm->game));
    ltab_set(vm, vm->builtins, sv(vm, "Game"), inst_val(vm, vm->game));
    if (s->workspace >= 0) {
        ltab_set(vm, vm->builtins, sv(vm, "workspace"), inst_val(vm, s->workspace));
        ltab_set(vm, vm->builtins, sv(vm, "Workspace"), inst_val(vm, s->workspace));
    }
    return vm;
}

void lvm_destroy(lvm* vm)
{
    int i;
    if (!vm) return;
    lgc_free_all(vm);
    for (i = 0; i < vm->nscripts; i++) free(vm->scripts[i].name);
    free(vm->scripts);
    free(vm->threads);
    free(vm->conns);
    free(vm->tweens);
    free(vm->inst_ud);
    free(vm);
}

static int script_should_run(lvm* vm, int idx)
{
    vr_inst* in = INST(vm, idx);
    int a, guard = 0, under = 0;
    if (in->kind != VK_SCRIPT && in->kind != VK_LOCALSCRIPT) return 0;
    if (!in->source || !in->source[0]) return 0;
    for (a = in->parent; a >= 0 && guard++ < PL(vm)->count; a = INST(vm, a)->parent) {
        vr_inst* p = INST(vm, a);
        if (in->kind == VK_SCRIPT && (p->kind == VK_WORKSPACE || !strcmp(p->cls, "ServerScriptService"))) under = 1;
        if (in->kind == VK_LOCALSCRIPT && (!strcmp(p->cls, "StarterPlayerScripts") || !strcmp(p->cls, "ReplicatedFirst") || p->kind == VK_WORKSPACE)) under = 1;
    }
    return under;
}

void lvm_start_scripts(lvm* vm)
{
    int i, count, cap = 0;
    if (!vm) return;
    count = PL(vm)->count;
    for (i = 0; i < count; i++) {
        LProto* p;
        LClosure* cl;
        LScript* sc;
        char err[512];
        int si;
        if (!script_should_run(vm, i)) continue;
        if (INST(vm, i)->disabled) {
            char* nm = full_name(vm, i);
            vr_log("script %s skipped: disabled in the place", nm ? nm : "?");
            free(nm);
            continue;
        }
        if (vm->nscripts >= cap) {
            int nc = cap ? cap * 2 : 16;
            LScript* ns = (LScript*)realloc(vm->scripts, sizeof(LScript) * (size_t)nc);
            if (!ns) return;
            vm->scripts = ns;
            cap = nc;
        }
        si = vm->nscripts++;
        sc = &vm->scripts[si];
        memset(sc, 0, sizeof(*sc));
        sc->inst = i;
        sc->alive = 1;
        sc->name = full_name(vm, i);
        sc->env = ltab_new(vm, 0, 0);
        if (!sc->env) {
            lvm_script_fail(vm, si, "out of memory");
            continue;
        }
        ltab_set(vm, sc->env, sv(vm, "script"), inst_val(vm, i));
        err[0] = 0;
        p = lcompile(vm, INST(vm, i)->source, strlen(INST(vm, i)->source), INST(vm, i)->name, err, sizeof(err));
        if (!p) {
            lvm_script_fail(vm, si, err[0] ? err : "compile error");
            continue;
        }
        cl = (LClosure*)lgc_alloc(vm, sizeof(LClosure), GO_CLOSURE);
        if (!cl) {
            lvm_script_fail(vm, si, "out of memory");
            continue;
        }
        cl->p = p;
        cl->nup = 0;
        vr_log("script %s started", sc->name ? sc->name : "?");
        vm->budget = 2000000;
        lvm_spawn(vm, lv_obj(LT_FUNC, cl), NULL, 0, si);
    }
}

static void resume_waiting(lvm* vm)
{
    int i, n = vm->nthreads;
    for (i = 0; i < n && i < vm->nthreads; i++) {
        LThread* th = vm->threads[i];
        if (th->script >= 0 && th->script < vm->nscripts && !vm->scripts[th->script].alive && th->status != TH_RUNNING) {
            th->status = TH_DEAD;
            continue;
        }
        if (th->status == TH_WAIT && th->wake <= vm->time + 1e-9) {
            vm->budget = 2000000;
            if (th->nframes == 0 && th->yield_func < 0) {
                th->status = TH_READY;
                lvm_resume(vm, th, th->start_nargs);
            } else {
                double el = vm->time - th->wait_start;
                if (!lvm_push(vm, th, lv_num(el)) || !lvm_push(vm, th, lv_num(vm->time))) {
                    vm->err_set = 0;
                    th->status = TH_DEAD;
                    continue;
                }
                th->status = TH_READY;
                lvm_resume(vm, th, 2);
            }
        } else if (th->status == TH_READY && th->nframes == 0 && th->yield_func < 0 && th->top > 0) {
            vm->budget = 2000000;
            lvm_resume(vm, th, th->start_nargs);
        } else if (th->status == TH_READY && (th->nframes > 0 || th->yield_func >= 0)) {
            vm->budget = 2000000;
            lvm_resume(vm, th, 0);
        }
    }
}

static void compact_threads(lvm* vm)
{
    int i, j = 0;
    for (i = 0; i < vm->nthreads; i++) {
        LThread* th = vm->threads[i];
        if (th->status == TH_DEAD) th->in_list = 0;
        else vm->threads[j++] = th;
    }
    vm->nthreads = j;
    j = 0;
    while (vm->nconns > 0 && !vm->conns[vm->nconns - 1].alive) vm->nconns--;
}

static void substep(lvm* vm, double dt)
{
    Value args[2];
    int i;
    vm->time += dt;
    args[0] = lv_num(dt);
    fire_signal(vm, vm->sig_render, args, 1);
    args[0] = lv_num(vm->time);
    args[1] = lv_num(dt);
    fire_signal(vm, vm->sig_stepped, args, 2);
    args[0] = lv_num(dt);
    fire_signal(vm, vm->sig_heartbeat, args, 1);
    resume_waiting(vm);
    for (i = 0; i < vm->ntweens; i++) {
        LTween* tw = vm->tweens[i];
        if (!tw->playing) continue;
        tween_update(vm, tw, dt);
        if (i < vm->ntweens && vm->tweens[i] != tw) i--;
    }
    compact_threads(vm);
}

void lvm_step(lvm* vm, double dt)
{
    int n, i;
    double sub;
    if (!vm || !(dt > 0)) return;
    n = (int)ceil(dt * 60.0 - 1e-6);
    if (n < 1) n = 1;
    if (n > 16) n = 16;
    sub = dt / n;
    for (i = 0; i < n; i++) substep(vm, sub);
    lgc_step(vm);
}

void llib_step(lvm* vm, double dt)
{
    lvm_step(vm, dt);
}
