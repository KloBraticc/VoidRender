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
