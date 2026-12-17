#include "scene.h"
#include <stdlib.h>
#include <string.h>

#define CH_DT (1.0 / 120.0)
#define CH_GRAVITY 110.0f

static const float r6_parts[6][9] = {
    { 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 1.0f, 13 / 255.0f, 105 / 255.0f, 172 / 255.0f },
    { 0.0f, 1.6f, 0.0f, 1.25f, 1.2f, 1.2f, 245 / 255.0f, 205 / 255.0f, 48 / 255.0f },
    { -1.5f, 0.0f, 0.0f, 1.0f, 2.0f, 1.0f, 245 / 255.0f, 205 / 255.0f, 48 / 255.0f },
    { 1.5f, 0.0f, 0.0f, 1.0f, 2.0f, 1.0f, 245 / 255.0f, 205 / 255.0f, 48 / 255.0f },
    { -0.5f, -2.0f, 0.0f, 1.0f, 2.0f, 1.0f, 164 / 255.0f, 189 / 255.0f, 71 / 255.0f },
    { 0.5f, -2.0f, 0.0f, 1.0f, 2.0f, 1.0f, 164 / 255.0f, 189 / 255.0f, 71 / 255.0f }
};

static cfr rot_axis(v3 a, float ang)
{
    cfr c = cf_identity();
    float co = cosf(ang), si = sinf(ang), t = 1 - co;
    a = v3norm(a);
    c.r[0] = t * a.x * a.x + co;       c.r[1] = t * a.x * a.y - si * a.z; c.r[2] = t * a.x * a.z + si * a.y;
    c.r[3] = t * a.x * a.y + si * a.z; c.r[4] = t * a.y * a.y + co;       c.r[5] = t * a.y * a.z - si * a.x;
    c.r[6] = t * a.x * a.z - si * a.y; c.r[7] = t * a.y * a.z + si * a.x; c.r[8] = t * a.z * a.z + co;
    return c;
}

static void cam_axes(const vr_scene* s, v3* fh, v3* rh)
{
    v3 f = s->cam.fwd;
    f.y = 0;
    if (v3len(f) < 1e-4f) f = v3make(0, 0, -1);
    *fh = v3norm(f);
    *rh = v3norm(v3cross(*fh, v3make(0, 1, 0)));
}

static cfr char_rot(const vr_scene* s, float yaw, float roll, float pitch)
{
    v3 fh, rh;
    cfr ry = cf_from_euler_xyz(0, yaw, 0), a, b, t;
    cam_axes(s, &fh, &rh);
    a = rot_axis(fh, roll);
    b = rot_axis(rh, pitch);
    t = cf_mul(&a, &b);
    return cf_mul(&t, &ry);
}

static int ground_below(const vr_scene* s, v3 p, float* out)
{
    float t;
    if (vr_raycast(s, v3add(p, v3make(0, 1.5f, 0)), v3make(0, -1, 0), 4000.0f, 0, &t, NULL, NULL)) {
        *out = p.y + 1.5f - t;
        return 1;
    }
    return 0;
}

static float project_height(const vr_scene* s, v3 feet, float* sx, float* sy)
{
    float x0, y0, d0, x1, y1, d1;
    if (!vr_project(s, feet, 1280, 720, &x0, &y0, &d0)) return -1;
    if (!vr_project(s, v3add(feet, v3make(0, 5.2f, 0)), 1280, 720, &x1, &y1, &d1)) return -1;
    *sx = x0;
    *sy = y0;
    return y0 - y1;
}

static int visible_point(const vr_scene* s, v3 p)
{
    v3 d = v3sub(p, s->cam.eye);
    float dist = v3len(d), t;
    if (dist < 1e-3f) return 1;
    d = v3scale(d, 1.0f / dist);
    if (vr_raycast(s, s->cam.eye, d, dist, 1, &t, NULL, NULL) && t < dist - 0.4f) return 0;
    return 1;
}

static int char_on_screen(const vr_scene* s, v3 root)
{
    int w = s->ch.last_w > 0 ? s->ch.last_w : 1280, h = s->ch.last_h > 0 ? s->ch.last_h : 720;
    float sx, sy, z;
    v3 head = v3add(root, v3make(0, 1.5f, 0));
    if (!vr_project(s, head, w, h, &sx, &sy, &z)) return 0;
    if (sx < 0 || sy < 0 || sx >= (float)w || sy >= (float)h) return 0;
    return visible_point(s, head) || visible_point(s, root);
}


static int spot_ok(const vr_scene* s, v3 feet)
{
    static const float off[5][2] = { {0, 0}, {0.9f, 0.4f}, {-0.9f, 0.4f}, {0.9f, -0.4f}, {-0.9f, -0.4f} };
    int k;
    float t;
    for (k = 0; k < 5; k++) {
        v3 b = v3add(feet, v3make(off[k][0], 0.15f, off[k][1]));
        v3 n;
        if (vr_raycast(s, b, v3make(0, 1, 0), 5.4f, 0, &t, NULL, NULL)) return 0;
        if (vr_raycast(s, b, v3make(0, 1, 0), 5.4f, 1, &t, NULL, NULL)) return 0;
        if (k > 0) {
            if (!vr_raycast(s, v3add(b, v3make(0, 0.5f, 0)), v3make(0, -1, 0), 1.6f, 0, &t, &n, NULL)) return 0;
            if (n.y < 0.7f) return 0;
        }
    }
    if (!visible_point(s, v3add(feet, v3make(0, 1.0f, 0)))) return 0;
    if (!visible_point(s, v3add(feet, v3make(0, 3.0f, 0)))) return 0;
    if (!visible_point(s, v3add(feet, v3make(0, 4.8f, 0)))) return 0;
    return 1;
}

static void place_at(vr_scene* s, v3 feet)
{
    vr_character* c = &s->ch;
    v3 d = v3sub(s->cam.eye, feet);
    c->home = v3add(feet, v3make(0, c->feet, 0));
    c->home_yaw = atan2f(-d.x, -d.z);
    c->cur.pos = c->home;
    c->cur.yaw = c->home_yaw;
    c->cur.tilt_x = c->cur.tilt_z = 0;
    c->prev = c->cur;
    c->vel = v3make(0, 0, 0);
    c->grounded = 1;
    c->ground_y = feet.y;
    c->roll = c->pitch = c->roll_v = c->pitch_v = 0;
    c->thrown = 0;
    c->pick_eye = s->cam.eye;
    c->pick_fwd = s->cam.fwd;
}

int pick_character_spot(vr_scene* s)
{
    int gx, gy, found = 0;
    float best = 1e30f;
    v3 best_feet = v3make(0, 0, 0);
    for (gy = 0; gy < 9; gy++) {
        for (gx = 0; gx < 11; gx++) {
            float px = 1280.0f * (0.3f + 0.4f * (float)gx / 10.0f);
            float py = 720.0f * (0.5f + 0.42f * (float)gy / 8.0f);
            v3 d = vr_screen_ray(s, px, py, 1280, 720), n, feet;
            float t, sx, sy, hpx, score;
            if (!vr_raycast(s, s->cam.eye, d, 3000.0f, 0, &t, &n, NULL)) continue;
            if (n.y < 0.85f) continue;
            feet = v3add(s->cam.eye, v3scale(d, t));
            feet.y += 0.01f;
            if (!spot_ok(s, feet)) continue;
            hpx = project_height(s, feet, &sx, &sy);
            if (hpx <= 0) continue;
            score = fabsf(sx / 1280.0f - 0.5f) * 1.6f + fabsf(sy / 720.0f - 0.74f) + fabsf(logf(hpx / (720.0f * 0.2f))) * 0.6f;
            if (sy - hpx < 20.0f) score += 1.0f;
            if (score < best) {
                best = score;
                best_feet = feet;
                found = 1;
            }
        }
    }
    vr_log("character spot search found %s", found ? "a walkable spot" : "nothing");
    if (!found) {
        v3 p = v3add(s->cam.eye, v3scale(s->cam.fwd, 30.0f));
        float gyv;
        if (ground_below(s, p, &gyv)) p.y = gyv;
        best_feet = p;
        vr_log("no walkable spot found for the character, using a point in front of the camera");
    }
    place_at(s, best_feet);
    s->ch.picked = found;
    return found;
}

void vr_char_init(vr_scene* s)
{
    vr_character* c = &s->ch;
    c->present = 1;
    c->feet = 3.0f;
    c->height = 5.2f;
    c->half = v3make(2.0f, 2.6f, 0.6f);
    c->last_w = 1280;
    c->last_h = 720;
    pick_character_spot(s);
}

void vr_char_get_frame(const vr_scene* s, cfr* out)
{
    const vr_character* c = &s->ch;
    float a = (float)(c->accum / CH_DT);
    v3 pos;
    float roll, pitch;
    if (a < 0) a = 0;
    if (a > 1) a = 1;
    if (c->dragging) a = 1;
    pos = v3lerp(c->prev.pos, c->cur.pos, a);
    roll = c->prev.tilt_z + (c->cur.tilt_z - c->prev.tilt_z) * a;
    pitch = c->prev.tilt_x + (c->cur.tilt_x - c->prev.tilt_x) * a;
    *out = char_rot(s, c->cur.yaw, roll, pitch);
    out->p = pos;
}

int vr_char_part_count(const vr_scene* s)
{
    return s->ch.present && !s->ch.has_avatar ? 6 : 0;
}

void vr_char_part(const vr_scene* s, int i, cfr* cf, v3* size, v3* color)
{
    cfr root;
    if (i < 0 || i > 5) i = 0;
    vr_char_get_frame(s, &root);
    *cf = root;
    cf->p = cf_point(&root, v3make(r6_parts[i][0], r6_parts[i][1], r6_parts[i][2]));
    *size = v3make(r6_parts[i][3], r6_parts[i][4], r6_parts[i][5]);
    *color = v3make(r6_parts[i][6], r6_parts[i][7], r6_parts[i][8]);
}

static void fixed_step(vr_scene* s)
{
    vr_character* c = &s->ch;
    float dt = (float)CH_DT;
    v3 fh, rh;
    cfr R;
    c->prev = c->cur;
    cam_axes(s, &fh, &rh);
    if (c->dragging) {
        v3 target = c->has_target ? c->drag_target : c->gpos;
        v3 nv = v3scale(v3sub(target, c->gpos), 1.0f / dt);
        v3 acc = v3scale(v3sub(nv, c->gvel), 1.0f / dt);
        float L = v3len(c->grab_local), lat, ver, g = 60.0f, al = v3len(acc);
        if (L < 1.5f) L = 1.5f;
        if (al > 400.0f) acc = v3scale(acc, 400.0f / al);
        c->gvel = v3lerp(c->gvel, nv, 0.35f);
        c->gpos = target;
        lat = v3dot(acc, rh);
        ver = v3dot(acc, fh);
        c->roll_v += (-(g / L) * sinf(c->roll) + (lat / L) * cosf(c->roll) * 0.35f) * dt;
        c->pitch_v += (-(g / L) * sinf(c->pitch) - (ver / L) * cosf(c->pitch) * 0.35f) * dt;
        c->roll_v *= 1.0f - 3.0f * dt;
        c->pitch_v *= 1.0f - 3.0f * dt;
        c->roll += c->roll_v * dt;
        c->pitch += c->pitch_v * dt;
        if (c->roll > 1.4f) { c->roll = 1.4f; c->roll_v = 0; }
        if (c->roll < -1.4f) { c->roll = -1.4f; c->roll_v = 0; }
        if (c->pitch > 1.1f) { c->pitch = 1.1f; c->pitch_v = 0; }
        if (c->pitch < -1.1f) { c->pitch = -1.1f; c->pitch_v = 0; }
        R = char_rot(s, c->cur.yaw, c->roll, c->pitch);
        c->cur.pos = v3sub(c->gpos, cf_rotate(&R, c->grab_local));
        c->vel = c->gvel;
        c->grounded = 0;
    } else {
        float gy;
        c->roll_v += (-70.0f * c->roll - 9.0f * c->roll_v) * dt;
        c->pitch_v += (-70.0f * c->pitch - 9.0f * c->pitch_v) * dt;
        c->roll += c->roll_v * dt;
        c->pitch += c->pitch_v * dt;
        if (!c->grounded) {
            v3 np;
            c->vel.y -= CH_GRAVITY * dt;
            c->vel.x *= 1.0f - 0.6f * dt;
            c->vel.z *= 1.0f - 0.6f * dt;
            if (c->vel.y < -250.0f) c->vel.y = -250.0f;
            np = v3add(c->cur.pos, v3scale(c->vel, dt));
            if (ground_below(s, v3make(np.x, c->cur.pos.y - c->feet + 0.6f, np.z), &gy) && np.y - c->feet <= gy && c->vel.y <= 0) {
                np.y = gy + c->feet;
                c->ground_y = gy;
                c->vel.x = 0.0f;
                c->vel.z = 0.0f;
                if (c->thrown && c->vel.y < -14.0f) {
                    c->pitch_v += -c->vel.y * 0.03f;
                    c->vel.y = -c->vel.y * 0.32f;
                } else {
                    c->vel = v3make(0, 0, 0);
                    c->grounded = 1;
                    c->thrown = 0;
                }
            }
            c->cur.pos = np;
            if (c->grounded && !char_on_screen(s, np)) c->cur.pos.y = s->map_min.y - 1000.0f;
            if (c->cur.pos.y < s->map_min.y - 200.0f || !(c->cur.pos.y == c->cur.pos.y)) {
                c->cur.pos = c->home;
                c->cur.yaw = c->home_yaw;
                c->vel = v3make(0, 0, 0);
                c->grounded = 1;
                c->roll = c->pitch = c->roll_v = c->pitch_v = 0;
                c->prev = c->cur;
            }
        } else {
            if (ground_below(s, v3make(c->cur.pos.x, c->cur.pos.y - c->feet + 0.6f, c->cur.pos.z), &gy)) {
                if (gy < c->cur.pos.y - c->feet - 0.05f) c->grounded = 0;
            } else {
                c->grounded = 0;
            }
        }
    }
    c->cur.tilt_z = c->roll;
    c->cur.tilt_x = c->pitch;
}

void vr_char_step(vr_scene* s, double dt)
{
    vr_character* c = &s->ch;
    int n = 0;
    vr_rig_step(s, dt);
    if (!c->present) return;
    if (!c->touched && !c->dragging) {
        int moved = v3len(v3sub(s->cam.eye, c->pick_eye)) > 0.5f || v3dot(s->cam.fwd, c->pick_fwd) < 0.999f;
        c->settle += dt;
        c->retry += dt;
        if (moved || (c->retry >= 0.25 && (!c->grounded || (!c->picked && c->settle < 3.0)))) {
            c->retry = 0;
            pick_character_spot(s);
            c->accum = 0;
        }
        c->hidden = !c->picked && c->settle < 3.0;
    } else {
        c->hidden = 0;
    }
    c->accum += dt;
    while (c->accum >= CH_DT && n < 60) {
        fixed_step(s);
        c->accum -= CH_DT;
        n++;
    }
    if (c->accum > CH_DT) c->accum = 0;
}

static int ray_char(const vr_scene* s, v3 o, v3 d, float* t_out)
{
    cfr root, inv;
    v3 lo, ld, mn, mx;
    float t0 = 0, t1 = 1e30f;
    int k;
    vr_char_get_frame(s, &root);
    inv = cf_inverse(&root);
    lo = cf_point(&inv, o);
    ld = cf_rotate(&inv, d);
    mn = v3make(-s->ch.half.x, -s->ch.feet, -s->ch.half.z);
    mx = v3make(s->ch.half.x, 2.3f, s->ch.half.z);
    for (k = 0; k < 3; k++) {
        float oo = k == 0 ? lo.x : (k == 1 ? lo.y : lo.z);
        float dd = k == 0 ? ld.x : (k == 1 ? ld.y : ld.z);
        float a = k == 0 ? mn.x : (k == 1 ? mn.y : mn.z);
        float b = k == 0 ? mx.x : (k == 1 ? mx.y : mx.z);
        if (fabsf(dd) < 1e-9f) {
            if (oo < a || oo > b) return 0;
        } else {
            float ta = (a - oo) / dd, tb = (b - oo) / dd, tmp;
            if (ta > tb) { tmp = ta; ta = tb; tb = tmp; }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return 0;
        }
    }
    *t_out = t0;
    return 1;
}

int vr_char_pointer(vr_scene* s, int kind, float x, float y, int w, int h)
{
    vr_character* c = &s->ch;
    v3 d, o = s->cam.eye;
    float t;
    if (!c->present || c->hidden) return 0;
    d = vr_screen_ray(s, x, y, w, h);
    if (kind == 0) {
        float wt;
        if (!ray_char(s, o, d, &t)) return 0;
        if (vr_raycast(s, o, d, t, 1, &wt, NULL, NULL) && wt < t - 0.1f) return 0;
        {
            cfr root;
            v3 hit = v3add(o, v3scale(d, t));
            cfr R;
            vr_char_get_frame(s, &root);
            R = root;
            R.p = v3make(0, 0, 0);
            c->grab_local = cf_inv_rotate(&R, v3sub(hit, root.p));
            c->cur.pos = root.p;
            c->prev = c->cur;
            c->accum = 0;
            c->gpos = hit;
            c->gvel = v3make(0, 0, 0);
            c->plane_point = hit;
            c->plane_normal = s->cam.fwd;
            c->drag_target = hit;
            c->has_target = 1;
            c->dragging = 1;
            c->grounded = 0;
            c->touched = 1;
            c->hidden = 0;
        }
        return 1;
    }
    if (kind == 1) {
        if (c->dragging) {
            float den = v3dot(d, c->plane_normal);
            if (fabsf(den) > 1e-5f) {
                float tt = v3dot(v3sub(c->plane_point, o), c->plane_normal) / den;
                if (tt > 0.5f && tt < 5000.0f) {
                    cfr R;
                    c->drag_target = v3add(o, v3scale(d, tt));
                    c->has_target = 1;
                    R = char_rot(s, c->cur.yaw, c->roll, c->pitch);
                    c->cur.pos = v3sub(c->drag_target, cf_rotate(&R, c->grab_local));
                    c->prev = c->cur;
                }
            }
            return 1;
        }
        return ray_char(s, o, d, &t);
    }
    if (c->dragging) {
        c->dragging = 0;
        c->grounded = 0;
        c->thrown = 1;
        c->vel = c->gvel;
        if (v3len(c->vel) > 80.0f) c->vel = v3scale(v3norm(c->vel), 80.0f);
        if (v3len(c->vel) < 6.0f) c->vel = v3make(0, 0, 0);
        return 1;
    }
    return ray_char(s, o, d, &t);
}

static const char* r15_names[15] = { "LowerTorso", "UpperTorso", "Head", "RightUpperArm", "RightLowerArm", "RightHand", "LeftUpperArm", "LeftLowerArm", "LeftHand", "RightUpperLeg", "RightLowerLeg", "RightFoot", "LeftUpperLeg", "LeftLowerLeg", "LeftFoot" };
static const int r15_parent[15] = { -1, 0, 1, 1, 3, 4, 1, 6, 7, 0, 9, 10, 0, 12, 13 };
static const char* r6_names[6] = { "Torso", "Head", "Right Arm", "Left Arm", "Right Leg", "Left Leg" };
static const int r6_parent[6] = { -1, 0, 0, 0, 0, 0 };
static const float r6_rc[6][9] = {
    { -1, 0, 0, 0, 0, 1, 0, 1, 0 },
    { -1, 0, 0, 0, 0, 1, 0, 1, 0 },
    { 0, 0, 1, 0, 1, 0, -1, 0, 0 },
    { 0, 0, -1, 0, 1, 0, 1, 0, 0 },
    { 0, 0, 1, 0, 1, 0, -1, 0, 0 },
    { 0, 0, -1, 0, 1, 0, 1, 0, 0 },
};

typedef struct gbox {
    v3 mn, mx, c;
    int body;
    int bone;
} gbox;

static void track_free(vr_track* t)
{
    free(t->t);
    free(t->cf);
    free(t->style);
    free(t->dir);
    memset(t, 0, sizeof(*t));
}

void vr_rig_free(vr_rig* r)
{
    int i;
    for (i = 0; i < VR_MAX_BONES; i++) track_free(&r->tracks[i]);
    free(r->vbone);
    free(r->ap);
    free(r->an);
    memset(r, 0, sizeof(*r));
}

static int cmp_desc_y(const void* a, const void* b, const gbox* g)
{
    float ya = g[*(const int*)a].c.y, yb = g[*(const int*)b].c.y;
    return ya < yb ? 1 : (ya > yb ? -1 : 0);
}

static void sort_by_y(int* idx, int n, const gbox* g)
{
    int i, j;
    for (i = 1; i < n; i++)
        for (j = i; j > 0 && cmp_desc_y(&idx[j - 1], &idx[j], g) > 0; j--) {
            int t = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = t;
        }
}

static v3 top_of(const gbox* b, float drop)
{
    return v3make(b->c.x, b->mx.y - (b->mx.y - b->mn.y) * drop, b->c.z);
}

void vr_rig_build(vr_scene* s, float unit)
{
    vr_rig* r = &s->ch.rig;
    const vr_mesh* m = &s->ch.avatar;
    gbox* g;
    int i, nbody = 0, ng = m->ngrp, k;
    int body[64], arms[64], rest[64], na = 0, nr = 0, head = -1;
    float midx = 0;
    vr_rig_free(r);
    if (!m->vgrp || ng <= 0) return;
    g = (gbox*)calloc((size_t)ng, sizeof(gbox));
    if (!g) return;
    for (i = 0; i < ng; i++) {
        g[i].mn = v3make(1e30f, 1e30f, 1e30f);
        g[i].mx = v3make(-1e30f, -1e30f, -1e30f);
        g[i].bone = -1;
        g[i].body = !strncmp(m->grps[i], "Player", 6);
    }
    for (i = 0; i < m->nv; i++) {
        int gi = m->vgrp[i];
        v3 p = m->p[i];
        if (gi < 0 || gi >= ng) continue;
        g[gi].mn = v3make(fminf(g[gi].mn.x, p.x), fminf(g[gi].mn.y, p.y), fminf(g[gi].mn.z, p.z));
        g[gi].mx = v3make(fmaxf(g[gi].mx.x, p.x), fmaxf(g[gi].mx.y, p.y), fmaxf(g[gi].mx.z, p.z));
    }
    for (i = 0; i < ng; i++) {
        if (g[i].mn.x > g[i].mx.x) g[i].body = 0;
        g[i].c = v3scale(v3add(g[i].mn, g[i].mx), 0.5f);
        if (g[i].body && nbody < 64) {
            body[nbody++] = i;
            midx += g[i].c.x;
        }
    }
    if (nbody != 15 && nbody != 6) {
        free(g);
        return;
    }
    midx /= (float)nbody;
    for (i = 0; i < nbody; i++)
        if (head < 0 || g[body[i]].c.y > g[head].c.y) head = body[i];
    for (i = 0; i < nbody; i++)
        if (body[i] != head) rest[nr++] = body[i];
    {
        int want = nbody == 15 ? 6 : 2, j;
        for (j = 0; j < want; j++) {
            int best = -1;
            for (i = 0; i < nr; i++)
                if (best < 0 || fabsf(g[rest[i]].c.x - midx) > fabsf(g[rest[best]].c.x - midx)) best = i;
            arms[na++] = rest[best];
            rest[best] = rest[--nr];
        }
    }
    sort_by_y(rest, nr, g);
    {
        int ra[3], la[3], rl[3], ll[3], nra = 0, nla = 0, nrl = 0, nll = 0, per = nbody == 15 ? 3 : 1, torso = nbody == 15 ? 2 : 1;
        sort_by_y(arms, na, g);
        for (i = 0; i < na; i++) {
            if (g[arms[i]].c.x > midx && nra < per) ra[nra++] = arms[i];
            else if (g[arms[i]].c.x <= midx && nla < per) la[nla++] = arms[i];
        }
        for (i = torso; i < nr; i++) {
            if (g[rest[i]].c.x > midx && nrl < per) rl[nrl++] = rest[i];
            else if (g[rest[i]].c.x <= midx && nll < per) ll[nll++] = rest[i];
        }
        if (nra != per || nla != per || nrl != per || nll != per) {
            free(g);
            return;
        }
        if (nbody == 15) {
            int map[15];
            map[0] = rest[1];
            map[1] = rest[0];
            map[2] = head;
            for (k = 0; k < 3; k++) {
                map[3 + k] = ra[k];
                map[6 + k] = la[k];
                map[9 + k] = rl[k];
                map[12 + k] = ll[k];
            }
            r->nb = 15;
            for (k = 0; k < 15; k++) {
                g[map[k]].bone = k;
                r->parent[k] = r15_parent[k];
                r->name[k] = r15_names[k];
                memcpy(r->rc[k], cf_identity().r, sizeof(r->rc[k]));
            }
            r->pivot[0] = g[map[0]].c;
            r->pivot[1] = top_of(&g[map[0]], 0.0f);
            r->pivot[2] = top_of(&g[map[1]], 0.0f);
            for (k = 0; k < 2; k++) {
                int b = 3 + k * 3;
                r->pivot[b] = top_of(&g[map[b]], 0.15f);
                r->pivot[b + 1] = top_of(&g[map[b + 1]], 0.0f);
                r->pivot[b + 2] = top_of(&g[map[b + 2]], 0.0f);
                b = 9 + k * 3;
                r->pivot[b] = top_of(&g[map[b]], 0.0f);
                r->pivot[b + 1] = top_of(&g[map[b + 1]], 0.0f);
                r->pivot[b + 2] = top_of(&g[map[b + 2]], 0.0f);
            }
        } else {
            int map[6];
            map[0] = rest[0];
            map[1] = head;
            map[2] = ra[0];
            map[3] = la[0];
            map[4] = rl[0];
            map[5] = ll[0];
            r->nb = 6;
            r->r6 = 1;
            for (k = 0; k < 6; k++) {
                g[map[k]].bone = k;
                r->parent[k] = r6_parent[k];
                r->name[k] = r6_names[k];
                memcpy(r->rc[k], r6_rc[k], sizeof(r->rc[k]));
            }
            r->pivot[0] = g[map[0]].c;
            r->pivot[1] = top_of(&g[map[0]], 0.0f);
            r->pivot[2] = top_of(&g[map[2]], 0.25f);
            r->pivot[3] = top_of(&g[map[3]], 0.25f);
            r->pivot[4] = top_of(&g[map[4]], 0.0f);
            r->pivot[5] = top_of(&g[map[5]], 0.0f);
        }
    }
    for (i = 0; i < ng; i++) {
        int j, best = -1;
        float bd = 1e30f;
        if (g[i].bone >= 0) continue;
        for (j = 0; j < ng; j++) {
            v3 q, d;
            float dd;
            if (g[j].bone < 0) continue;
            q = v3make(fmaxf(g[j].mn.x, fminf(g[i].c.x, g[j].mx.x)), fmaxf(g[j].mn.y, fminf(g[i].c.y, g[j].mx.y)), fmaxf(g[j].mn.z, fminf(g[i].c.z, g[j].mx.z)));
            d = v3sub(q, g[i].c);
            dd = v3dot(d, d);
            if (dd < bd) {
                bd = dd;
                best = g[j].bone;
            }
        }
        g[i].bone = best;
    }
    r->vbone = (int*)malloc(sizeof(int) * (size_t)m->nv);
    r->ap = (v3*)malloc(sizeof(v3) * (size_t)m->nv);
    r->an = (v3*)malloc(sizeof(v3) * (size_t)m->nv);
    if (!r->vbone || !r->ap || !r->an) {
        free(g);
        vr_rig_free(r);
        return;
    }
    for (i = 0; i < m->nv; i++) {
        int gi = m->vgrp[i];
        r->vbone[i] = gi >= 0 && gi < ng && g[gi].bone >= 0 ? g[gi].bone : 0;
    }
    r->unit = unit;
    free(g);
}

static void track_add(vr_track* t, float time, const cfr* cf, int style, int dir)
{
    int n = t->n, i;
    float* nt = (float*)realloc(t->t, sizeof(float) * (size_t)(n + 1));
    cfr* nc;
    unsigned char *ns, *nd;
    if (!nt) return;
    t->t = nt;
    nc = (cfr*)realloc(t->cf, sizeof(cfr) * (size_t)(n + 1));
    if (!nc) return;
    t->cf = nc;
    ns = (unsigned char*)realloc(t->style, (size_t)(n + 1));
    if (!ns) return;
    t->style = ns;
    nd = (unsigned char*)realloc(t->dir, (size_t)(n + 1));
    if (!nd) return;
    t->dir = nd;
    i = n;
    while (i > 0 && t->t[i - 1] > time) {
        t->t[i] = t->t[i - 1];
        t->cf[i] = t->cf[i - 1];
        t->style[i] = t->style[i - 1];
        t->dir[i] = t->dir[i - 1];
        i--;
    }
    t->t[i] = time;
    t->cf[i] = *cf;
    t->style[i] = (unsigned char)(style & 255);
    t->dir[i] = (unsigned char)(dir & 255);
    t->n = n + 1;
}

static void collect_poses(vr_rig* r, const vr_place* pl, int idx, float time, int depth)
{
    int c, guard = 0;
    if (depth > 64) return;
    for (c = pl->inst[idx].first_child; c >= 0 && guard++ <= pl->count; c = pl->inst[c].next_sibling) {
        const vr_inst* in = &pl->inst[c];
        if (in->cls && !strcmp(in->cls, "Pose") && in->name) {
            int b;
            for (b = 0; b < r->nb; b++)
                if (!strcmp(in->name, r->name[b])) break;
            if (b < r->nb && (!in->has_weight || in->weight > 0.0f)) track_add(&r->tracks[b], time, &in->cf, in->ease_style, in->ease_dir);
        }
        collect_poses(r, pl, c, time, depth + 1);
    }
}

int vr_rig_load_animation(vr_scene* s, const char* path)
{
    vr_rig* r = &s->ch.rig;
    vr_place pl;
    size_t size = 0;
    unsigned char* data;
    int i, any = 0;
    if (!s->ch.has_avatar || r->nb <= 0) {
        vr_set_error("the avatar has no rig to animate");
        return 0;
    }
    data = vr_read_file(path, &size);
    if (!data) {
        vr_set_error("could not read the animation file");
        return 0;
    }
    if (!vr_place_load(&pl, data, size)) {
        free(data);
        return 0;
    }
    free(data);
    for (i = 0; i < VR_MAX_BONES; i++) track_free(&r->tracks[i]);
    r->length = 0;
    for (i = 0; i < pl.count; i++) {
        const vr_inst* in = &pl.inst[i];
        if (!in->alive || !in->cls || strcmp(in->cls, "Keyframe")) continue;
        collect_poses(r, &pl, i, in->time_val, 0);
        if (in->time_val > r->length) r->length = in->time_val;
    }
    vr_place_free(&pl);
    for (i = 0; i < r->nb; i++)
        if (r->tracks[i].n > 0) any = 1;
    if (!any) {
        vr_set_error("the animation has no poses for this rig");
        return 0;
    }
    r->animated = 1;
    r->clock = 0;
    vr_rig_step(s, 0.0);
    return 1;
}

static float ease_in(int style, float a)
{
    switch (style) {
    case 2: {
        float t = a - 1.0f;
        if (a <= 0.0f) return 0.0f;
        if (a >= 1.0f) return 1.0f;
        return -powf(2.0f, 10.0f * t) * sinf((t - 0.075f) * 6.2831853f / 0.3f);
    }
    case 3:
    case 5:
        return a * a * a;
    case 4: {
        float b = 1.0f - a, o;
        if (b < 1.0f / 2.75f) o = 7.5625f * b * b;
        else if (b < 2.0f / 2.75f) { b -= 1.5f / 2.75f; o = 7.5625f * b * b + 0.75f; }
        else if (b < 2.5f / 2.75f) { b -= 2.25f / 2.75f; o = 7.5625f * b * b + 0.9375f; }
        else { b -= 2.625f / 2.75f; o = 7.5625f * b * b + 0.984375f; }
        return 1.0f - o;
    }
    default:
        return a;
    }
}

static float ease(int style, int dir, float a)
{
    if (style == 1) return 0.0f;
    if (style == 0) return a;
    if (dir == 1) return 1.0f - ease_in(style, 1.0f - a);
    if (dir == 2) return a < 0.5f ? ease_in(style, a * 2.0f) * 0.5f : 1.0f - ease_in(style, 2.0f - a * 2.0f) * 0.5f;
    return ease_in(style, a);
}

static cfr track_eval(const vr_track* t, float time)
{
    int i;
    if (t->n <= 0) return cf_identity();
    if (time <= t->t[0] || t->n == 1) return t->cf[0];
    if (time >= t->t[t->n - 1]) return t->cf[t->n - 1];
    for (i = 0; i + 1 < t->n; i++)
        if (time < t->t[i + 1]) {
            float span = t->t[i + 1] - t->t[i];
            float a = span > 1e-6f ? (time - t->t[i]) / span : 1.0f;
            return cf_lerp(&t->cf[i], &t->cf[i + 1], ease(t->style[i], t->dir[i], a));
        }
    return t->cf[t->n - 1];
}

void vr_rig_step(vr_scene* s, double dt)
{
    vr_rig* r = &s->ch.rig;
    const vr_mesh* m = &s->ch.avatar;
    cfr world[VR_MAX_BONES];
    float time;
    int b, i;
    if (!r->animated || r->nb <= 0 || !r->ap) return;
    r->clock += dt;
    time = r->length > 1e-4f ? (float)fmod(r->clock, (double)r->length) : 0.0f;
    for (b = 0; b < r->nb; b++) {
        cfr pose = track_eval(&r->tracks[b], time), rc, rct, tmp, j;
        memcpy(rc.r, r->rc[b], sizeof(rc.r));
        rc.p = v3make(0, 0, 0);
        rct = cf_inverse(&rc);
        pose.p = v3scale(pose.p, r->unit);
        tmp = cf_mul(&rc, &pose);
        j = cf_mul(&tmp, &rct);
        j.p = v3add(v3sub(r->pivot[b], cf_rotate(&j, r->pivot[b])), j.p);
        world[b] = r->parent[b] >= 0 ? cf_mul(&world[r->parent[b]], &j) : j;
    }
    for (i = 0; i < m->nv; i++) {
        const cfr* w = &world[r->vbone[i]];
        r->ap[i] = cf_point(w, m->p[i]);
        r->an[i] = m->n ? cf_rotate(w, m->n[i]) : v3make(0, 1, 0);
    }
}
