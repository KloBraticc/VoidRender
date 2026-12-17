#include "vr_internal.h"
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

static VR_THREAD_LOCAL char g_error[512];

void vr_set_error(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_error, sizeof(g_error), fmt, ap);
    va_end(ap);
}

const char* vr_get_error_text(void);
const char* vr_get_error_text(void)
{
    return g_error[0] ? g_error : "no error";
}

static int g_log_enabled = -1;

void vr_log(const char* fmt, ...)
{
    va_list ap;
    if (g_log_enabled < 0) {
        const char* e = getenv("VOIDRENDER_LOG");
        g_log_enabled = (e && *e && *e != '0') ? 1 : 0;
    }
    if (!g_log_enabled) return;
    va_start(ap, fmt);
    fputs("[VoidRender] ", stderr);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

char* vr_strndup(const char* s, size_t n)
{
    char* d = (char*)malloc(n + 1);
    if (!d) return NULL;
    if (n) memcpy(d, s, n);
    d[n] = 0;
    return d;
}

char* vr_strdup(const char* s)
{
    return s ? vr_strndup(s, strlen(s)) : NULL;
}

void* vr_realloc_array(void* p, size_t count, size_t elem)
{
    if (elem && count > ((size_t)-1) / elem) return NULL;
    return realloc(p, count * elem);
}

int vr_classify(const char* cls, int* is_mesh)
{
    static const char* parts[] = { "Part", "WedgePart", "CornerWedgePart", "TrussPart", "SpawnLocation", "Seat", "VehicleSeat", "SkateboardPlatform", "FlagStand", NULL };
    static const char* meshes[] = { "MeshPart", "UnionOperation", "NegateOperation", "IntersectOperation", "PartOperation", NULL };
    static const char* services[] = { "Players", "ReplicatedStorage", "ServerStorage", "ServerScriptService", "StarterGui", "StarterPack", "StarterPlayer", "SoundService", "Teams", "Chat", "TweenService", "RunService", NULL };
    int i;
    *is_mesh = 0;
    if (!cls) return VK_OTHER;
    for (i = 0; parts[i]; i++) if (!strcmp(cls, parts[i])) return VK_PART;
    for (i = 0; meshes[i]; i++) if (!strcmp(cls, meshes[i])) { *is_mesh = 1; return VK_PART; }
    if (!strcmp(cls, "Model")) return VK_MODEL;
    if (!strcmp(cls, "Folder")) return VK_FOLDER;
    if (!strcmp(cls, "Script")) return VK_SCRIPT;
    if (!strcmp(cls, "LocalScript")) return VK_LOCALSCRIPT;
    if (!strcmp(cls, "ModuleScript")) return VK_MODULESCRIPT;
    if (!strcmp(cls, "Workspace")) return VK_WORKSPACE;
    if (!strcmp(cls, "Lighting")) return VK_LIGHTING;
    if (!strcmp(cls, "Sky")) return VK_SKY;
    if (!strcmp(cls, "Camera")) return VK_CAMERA;
    if (!strcmp(cls, "SpecialMesh") || !strcmp(cls, "BlockMesh") || !strcmp(cls, "CylinderMesh")) return VK_MESH;
    for (i = 0; services[i]; i++) if (!strcmp(cls, services[i])) return VK_SERVICE;
    return VK_OTHER;
}

int vr_place_new_inst(vr_place* pl, const char* cls, const char* name, int parent)
{
    vr_inst* in;
    if (pl->count >= pl->cap) {
        int nc = pl->cap ? pl->cap * 2 : 256;
        vr_inst* ni = (vr_inst*)vr_realloc_array(pl->inst, (size_t)nc, sizeof(vr_inst));
        if (!ni) return -1;
        pl->inst = ni;
        pl->cap = nc;
    }
    in = &pl->inst[pl->count];
    memset(in, 0, sizeof(*in));
    in->cls = vr_strdup(cls ? cls : "Instance");
    in->name = vr_strdup(name ? name : (cls ? cls : "Instance"));
    if (!in->cls || !in->name) {
        free(in->cls);
        free(in->name);
        return -1;
    }
    in->kind = vr_classify(in->cls, &in->is_mesh);
    in->parent = -1;
    in->first_child = -1;
    in->next_sibling = -1;
    in->alive = 1;
    in->cf = cf_identity();
    in->size = v3make(4, 1, 2);
    in->color = v3make(163 / 255.0f, 162 / 255.0f, 165 / 255.0f);
    in->material = 256;
    in->anchored = 1;
    in->cancollide = 1;
    in->shape = VS_BLOCK;
    in->mscale = v3make(1, 1, 1);
    in->mesh_type = !strcmp(in->cls, "CylinderMesh") ? 4 : 6;
    if (!strcmp(in->cls, "WedgePart")) in->shape = VS_WEDGE;
    else if (!strcmp(in->cls, "CornerWedgePart")) in->shape = VS_CORNERWEDGE;
    pl->count++;
    if (parent >= 0) vr_place_set_parent(pl, pl->count - 1, parent);
    return pl->count - 1;
}

static void unlink_child(vr_place* pl, int idx)
{
    int p = pl->inst[idx].parent, c, prev = -1, guard = 0;
    if (p < 0) return;
    c = pl->inst[p].first_child;
    while (c >= 0 && guard++ < pl->count + 1) {
        if (c == idx) {
            if (prev < 0) pl->inst[p].first_child = pl->inst[c].next_sibling;
            else pl->inst[prev].next_sibling = pl->inst[c].next_sibling;
            break;
        }
        prev = c;
        c = pl->inst[c].next_sibling;
    }
    pl->inst[idx].parent = -1;
    pl->inst[idx].next_sibling = -1;
}

void vr_place_set_parent(vr_place* pl, int idx, int parent)
{
    int a, guard = 0, last, g2 = 0;
    if (idx < 0 || idx >= pl->count) return;
    if (parent >= pl->count) return;
    for (a = parent; a >= 0 && guard++ <= pl->count; a = pl->inst[a].parent)
        if (a == idx) return;
    unlink_child(pl, idx);
    if (parent < 0) return;
    pl->inst[idx].parent = parent;
    last = pl->inst[parent].first_child;
    if (last < 0) {
        pl->inst[parent].first_child = idx;
        return;
    }
    while (pl->inst[last].next_sibling >= 0 && g2++ <= pl->count) last = pl->inst[last].next_sibling;
    pl->inst[last].next_sibling = idx;
}

int vr_place_find_child(const vr_place* pl, int parent, const char* name)
{
    int c, guard = 0;
    if (parent < 0 || parent >= pl->count || !name) return -1;
    for (c = pl->inst[parent].first_child; c >= 0 && guard++ <= pl->count; c = pl->inst[c].next_sibling)
        if (pl->inst[c].alive && pl->inst[c].name && !strcmp(pl->inst[c].name, name)) return c;
    return -1;
}

int vr_place_find_child_class(const vr_place* pl, int parent, const char* cls)
{
    int c, guard = 0;
    if (parent < 0 || parent >= pl->count || !cls) return -1;
    for (c = pl->inst[parent].first_child; c >= 0 && guard++ <= pl->count; c = pl->inst[c].next_sibling)
        if (pl->inst[c].alive && !strcmp(pl->inst[c].cls, cls)) return c;
    return -1;
}

void vr_place_free(vr_place* pl)
{
    int i;
    if (!pl) return;
    for (i = 0; i < pl->count; i++) {
        free(pl->inst[i].cls);
        free(pl->inst[i].name);
        free(pl->inst[i].source);
    }
    free(pl->inst);
    free(pl->smooth_grid);
    pl->smooth_grid = NULL;
    pl->smooth_grid_len = 0;
    pl->inst = NULL;
    pl->count = pl->cap = 0;
}

v3 vr_brickcolor(int id)
{
    static const struct { int id; unsigned char r, g, b; } t[] = {
        {1,242,243,243},{2,161,165,162},{5,215,197,154},{18,204,142,105},{21,196,40,28},{23,13,105,172},
        {24,245,205,48},{26,27,42,53},{28,40,127,71},{37,75,151,75},{38,160,95,53},{45,180,210,228},
        {101,218,134,122},{102,110,153,202},{104,107,50,124},{105,226,155,64},{106,218,133,65},{107,0,143,156},
        {119,164,189,71},{125,234,184,146},{135,116,134,157},{141,39,70,45},{151,120,144,130},{153,149,121,119},
        {192,105,64,40},{194,163,162,165},{199,99,95,98},{208,229,228,223},{217,124,92,70},{226,253,234,141},
        {1001,248,248,248},{1002,205,205,205},{1003,17,17,17},{1004,255,0,0},{1005,255,176,0},{1006,180,128,255},
        {1007,163,75,75},{1008,193,190,66},{1009,255,255,0},{1010,0,0,255},{1011,0,32,96},{1012,33,84,185},
        {1013,4,175,236},{1014,170,85,0},{1015,170,0,170},{1016,255,102,204},{1017,255,175,0},{1018,18,238,212},
        {1019,0,255,255},{1020,0,255,0},{1021,58,125,21},{1022,127,142,100},{1023,140,91,159},{1024,175,221,255},
        {1025,255,201,201},{1026,177,167,255},{1027,159,243,233},{1028,204,255,204},{1029,255,255,204},
        {1030,255,204,153},{1031,98,37,209},{1032,255,0,191}
    };
    size_t i;
    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++)
        if (t[i].id == id) return v3make(t[i].r / 255.0f, t[i].g / 255.0f, t[i].b / 255.0f);
    return v3make(163 / 255.0f, 162 / 255.0f, 165 / 255.0f);
}
