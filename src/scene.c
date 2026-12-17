#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "scene.h"
#include "../include/voidrender.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

const char* vr_get_error_text(void);
static void free_mats(vr_tex* mats, int n);

static float smoothstepf(float a, float b, float x)
{
    float t = (x - a) / (b - a);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return t * t * (3 - 2 * t);
}

static v3 lin3(v3 c)
{
    return v3make(powf(c.x > 0 ? c.x : 0, 2.2f), powf(c.y > 0 ? c.y : 0, 2.2f), powf(c.z > 0 ? c.z : 0, 2.2f));
}

static v3 sky_dir(float hour, float lat)
{
    float H = (hour - 12.0f) / 24.0f * 6.2831853f;
    float up = cosf(lat) * cosf(H), east = -sinf(H), north = -sinf(lat) * cosf(H);
    return v3norm(v3make(-east, up, -north));
}

static v3 key3(float e, const float* ke, const v3* kc, int n)
{
    int i;
    if (e >= ke[0]) return kc[0];
    for (i = 1; i < n; i++)
        if (e >= ke[i]) return v3lerp(kc[i], kc[i - 1], smoothstepf(ke[i], ke[i - 1], e));
    return kc[n - 1];
}

static float local_hour(void)
{
    time_t now = time(NULL);
    struct tm lt;
#ifdef _WIN32
    if (localtime_s(&lt, &now) != 0) return 14.0f;
#else
    if (!localtime_r(&now, &lt)) return 14.0f;
#endif
    return (float)lt.tm_hour + (float)lt.tm_min / 60.0f + (float)lt.tm_sec / 3600.0f;
}

static float moon_phase_now(void)
{
    double d = ((double)time(NULL) - 947182440.0) / 86400.0 / 29.530588853;
    d -= floor(d);
    return (float)d;
}

static float hour_diff(float a, float b)
{
    float d = fmodf(a - b + 36.0f, 24.0f) - 12.0f;
    return d;
}

void vr_time_tick(vr_scene* s, double dt)
{
    const vr_lighting* L = &s->place.lighting;
    float target, d;
    if (s->time_mode == VR_TIME_PLACE) {
        target = L->clock_time;
    } else if (s->time_mode == VR_TIME_LOCAL) {
        target = local_hour();
    } else {
        s->cycle_hour = fmod(s->cycle_hour + dt * (double)s->time_speed / 3600.0, 24.0);
        target = (float)s->cycle_hour;
    }
    target = fmodf(target, 24.0f);
    if (target < 0) target += 24.0f;
    if (!s->time_init) {
        s->cur_hour = target;
        s->time_init = 1;
    } else {
        d = hour_diff(target, s->cur_hour);
        if (fabsf(d) > 0.25f) {
            float k = (float)dt * 1.2f;
            if (k > 1) k = 1;
            d *= k;
            if (fabsf(d) < 0.01f) d = d < 0 ? -0.01f : 0.01f;
        }
        s->cur_hour = fmodf(s->cur_hour + d + 24.0f, 24.0f);
    }
    if (s->time_mode != VR_TIME_PLACE && fabsf(hour_diff(s->cur_hour, s->lit_hour)) >= 1.0f / 300.0f) {
        s->light_soft = fabsf(hour_diff(s->cur_hour, s->lit_hour)) < 0.05f;
        vr_compute_lighting(s);
        s->light_soft = 0;
    }
}

void vr_compute_lighting(vr_scene* s)
{
    static const float ke[5] = { 0.30f, 0.03f, -0.07f, -0.18f, -0.30f };
    static const v3 kz[5] = { { 0.05f, 0.17f, 0.60f }, { 0.07f, 0.13f, 0.38f }, { 0.03f, 0.045f, 0.13f }, { 0.010f, 0.016f, 0.045f }, { 0.006f, 0.010f, 0.030f } };
    static const v3 kh[5] = { { 0.55f, 0.66f, 0.82f }, { 0.95f, 0.52f, 0.28f }, { 0.36f, 0.20f, 0.24f }, { 0.04f, 0.045f, 0.085f }, { 0.020f, 0.028f, 0.055f } };
    const vr_lighting* L = &s->place.lighting;
    float t = s->time_mode == VR_TIME_PLACE || !s->time_init ? L->clock_time : s->cur_hour, lat, m, inten, bk, e, moonup, moonlit, sunk, moonk;
    v3 dir, mdir, trans, zen, hor, amb, oamb, floor_amb;
    t = fmodf(t, 24.0f);
    if (t < 0) t += 24.0f;
    s->cur_hour = t;
    s->lit_hour = t;
    lat = L->latitude * 3.14159265f / 180.0f;
    dir = sky_dir(t, lat);
    e = dir.y;
    s->moon_phase = moon_phase_now();
    mdir = sky_dir(t - s->moon_phase * 24.8f, lat + 0.09f);
    s->true_sun = dir;
    s->moon_dir = mdir;
    s->star_rot = t / 24.0f * 6.2831853f;
    s->day = smoothstepf(-0.08f, 0.12f, e);
    s->night = 1.0f - smoothstepf(-0.20f, -0.02f, e);
    m = 1.0f / ((e > 0 ? e : 0) + 0.025f);
    trans = v3make(expf(-0.035f * m), expf(-0.07f * m), expf(-0.15f * m));
    bk = 0.55f + 0.225f * (L->brightness < 0 ? 0 : (L->brightness > 6 ? 6 : L->brightness));
    inten = 2.6f * bk;
    amb = lin3(L->ambient);
    oamb = lin3(L->outdoor_ambient);
    sunk = smoothstepf(-0.03f, 0.10f, e);
    moonup = smoothstepf(0.0f, 0.12f, mdir.y);
    moonlit = 0.5f - 0.5f * cosf(s->moon_phase * 6.2831853f);
    moonk = (1.0f - smoothstepf(-0.12f, -0.03f, e)) * moonup * (0.25f + 0.75f * moonlit);
    if (e > -0.03f) {
        s->sun_dir = dir.y < 0.02f ? v3norm(v3make(dir.x, 0.02f, dir.z)) : dir;
        s->sun_col = v3scale(trans, inten * sunk);
    } else {
        s->sun_dir = mdir.y < 0.05f ? v3norm(v3make(mdir.x, 0.05f, mdir.z)) : mdir;
        s->sun_col = v3scale(v3make(0.55f, 0.65f, 0.95f), 0.42f * moonk);
    }
    zen = key3(e, ke, kz, 5);
    hor = key3(e, ke, kh, 5);
    if (L->has_atmo) {
        float hz = L->atmo_haze / 10.0f;
        if (hz < 0) hz = 0;
        if (hz > 1) hz = 1;
        hor = v3lerp(hor, v3mul(hor, v3add(v3scale(lin3(L->atmo_color), 0.6f), v3make(0.4f, 0.4f, 0.4f))), (0.15f + hz * 0.5f) * s->day);
    }
    s->sky_zenith = zen;
    s->sky_horizon = hor;
    floor_amb = v3scale(v3make(0.045f, 0.055f, 0.085f), s->night);
    s->amb_up = v3add(v3add(v3scale(v3lerp(zen, hor, 0.35f), 0.9f), v3scale(v3add(amb, oamb), 0.3f)), floor_amb);
    s->amb_down = v3add(v3add(v3scale(v3make(0.30f, 0.27f, 0.22f), 0.22f * inten * s->day * (e > 0 ? e : 0) + 0.02f), v3scale(amb, 0.3f)), v3scale(floor_amb, 0.5f));
    s->fog_start = 0;
    s->fog_inv_range = 0;
    s->fog_k = 1.0f / 5000.0f;
    s->fog_max = 1.0f;
    s->fog_color = hor;
    if (L->has_atmo) {
        float d = L->atmo_density;
        if (d < 0) d = 0;
        if (d > 1) d = 1;
        s->fog_k = d * 0.005f + 1.0f / 5000.0f;
    }
    if (L->fog_end < 99999.0f && L->fog_end > L->fog_start) {
        s->fog_start = L->fog_start;
        s->fog_inv_range = 1.0f / (L->fog_end - L->fog_start);
        s->fog_color = v3lerp(lin3(L->fog_color), hor, s->night * 0.85f);
    }
    s->exposure = powf(2.0f, L->exposure < -3 ? -3 : (L->exposure > 3 ? 3 : L->exposure)) * (1.0f + 1.6f * s->night);
    s->light_version++;
    if (!s->light_soft) s->light_hard++;
}

void vr_update_camera(vr_scene* s)
{
    vr_camera* c = &s->cam;
    vr_place* pl = &s->place;
    int cp = vr_place_find_child(pl, s->workspace, "CameraPart");
    s->camera_part = cp;
    if (s->cam_override) {
        *c = s->cam_fixed;
        return;
    }
    c->fov_deg = 70.0f;
    if (cp >= 0 && pl->inst[cp].kind == VK_PART) {
        const cfr* cf = &pl->inst[cp].cf;
        v3 f = v3scale(cf_col(cf, 2), -1.0f);
        c->eye = cf->p;
        c->fwd = v3norm(f);
        if (fabsf(c->fwd.y) > 0.995f) {
            c->right = v3norm(cf_col(cf, 0));
        } else {
            c->right = v3norm(v3cross(c->fwd, v3make(0, 1, 0)));
        }
        c->up = v3cross(c->right, c->fwd);
        return;
    }
    {
        v3 ctr = v3scale(v3add(s->map_min, s->map_max), 0.5f);
        v3 ext = v3sub(s->map_max, s->map_min);
        float r = v3len(ext) * 0.5f;
        if (!(r > 1.0f) || r > 1e6f) r = 50.0f;
        c->eye = v3add(ctr, v3scale(v3norm(v3make(1.0f, 0.55f, 1.0f)), r * 1.15f));
        c->fwd = v3norm(v3sub(ctr, c->eye));
        c->right = v3norm(v3cross(c->fwd, v3make(0, 1, 0)));
        c->up = v3cross(c->right, c->fwd);
    }
}

int vr_project(const vr_scene* s, v3 p, int w, int h, float* sx, float* sy, float* depth)
{
    const vr_camera* c = &s->cam;
    v3 d = v3sub(p, c->eye);
    float zv = v3dot(d, c->fwd), f;
    if (zv < 0.05f || h <= 0) return 0;
    f = (float)h * 0.5f / tanf(c->fov_deg * 0.5f * 3.14159265f / 180.0f);
    *sx = (float)w * 0.5f + v3dot(d, c->right) * f / zv;
    *sy = (float)h * 0.5f - v3dot(d, c->up) * f / zv;
    *depth = zv;
    return 1;
}

v3 vr_screen_ray(const vr_scene* s, float x, float y, int w, int h)
{
    const vr_camera* c = &s->cam;
    float f = (float)h * 0.5f / tanf(c->fov_deg * 0.5f * 3.14159265f / 180.0f);
    float nx = (x - (float)w * 0.5f) / f, ny = -(y - (float)h * 0.5f) / f;
    return v3norm(v3add(c->fwd, v3add(v3scale(c->right, nx), v3scale(c->up, ny))));
}

static void touch_rec(vr_scene* s, int idx, int depth)
{
    int c, guard = 0;
    if (depth > 512) return;
    s->place.inst[idx].version++;
    for (c = s->place.inst[idx].first_child; c >= 0 && guard++ <= s->place.count; c = s->place.inst[c].next_sibling)
        touch_rec(s, c, depth + 1);
}

void vr_inst_touch(vr_scene* s, int idx)
{
    vr_inst* in;
    if (!s || idx < 0 || idx >= s->place.count) return;
    in = &s->place.inst[idx];
    if (in->kind == VK_MESH && in->parent >= 0) s->place.inst[in->parent].version++;
    touch_rec(s, idx, 0);
}

static void compute_bounds(vr_scene* s)
{
    int i, any = 0;
    v3 mn = v3make(1e30f, 1e30f, 1e30f), mx = v3make(-1e30f, -1e30f, -1e30f);
    for (i = 0; i < s->nparts; i++) {
        const vr_rpart* rp = &s->parts[i];
        if (rp->hidden || rp->tpl < 0 || rp->radius > 1500.0f) continue;
        mn = v3make(fminf(mn.x, rp->bmin.x), fminf(mn.y, rp->bmin.y), fminf(mn.z, rp->bmin.z));
        mx = v3make(fmaxf(mx.x, rp->bmax.x), fmaxf(mx.y, rp->bmax.y), fmaxf(mx.z, rp->bmax.z));
        any = 1;
    }
    if (!any) {
        mn = v3make(-50, -5, -50);
        mx = v3make(50, 20, 50);
    }
    s->map_min = mn;
    s->map_max = mx;
}

static void scene_free(vr_scene* s)
{
    int i;
    if (!s) return;
    if (s->vm) lvm_destroy(s->vm);
    vr_raster_free(s);
    if (s->pool) vr_pool_destroy(s->pool);
    vr_parts_free(s);
    free(s->order);
    free(s->order_key);
    for (i = 0; i < TPL_COUNT; i++) vr_mesh_free(&s->tpl[i]);
    vr_rig_free(&s->ch.rig);
    vr_mesh_free(&s->ch.avatar);
    free(s->ch.avatar_tex.px);
    free_mats(s->ch.avatar_mats, s->ch.avatar_nmat);
    vr_place_free(&s->place);
    free(s);
}

VR_API vr_scene* vr_open(const char* path_utf8)
{
    vr_scene* s;
    unsigned char* data;
    size_t size = 0;
    int i, n;
    if (!path_utf8 || !*path_utf8) {
        vr_set_error("no place path given");
        return NULL;
    }
    data = vr_read_file(path_utf8, &size);
    if (!data) {
        vr_set_error("could not read place file");
        return NULL;
    }
    s = (vr_scene*)calloc(1, sizeof(vr_scene));
    if (!s) {
        free(data);
        vr_set_error("out of memory");
        return NULL;
    }
    if (!vr_place_load(&s->place, data, size)) {
        free(data);
        free(s);
        return NULL;
    }
    free(data);
    s->workspace = -1;
    s->lighting = -1;
    s->camera_part = -1;
    for (i = 0; i < s->place.count; i++) {
        const vr_inst* in = &s->place.inst[i];
        if (in->kind == VK_WORKSPACE && s->workspace < 0 && in->parent < 0) s->workspace = i;
        if (in->kind == VK_LIGHTING && s->lighting < 0 && in->parent < 0) s->lighting = i;
    }
    if (s->workspace < 0) {
        for (i = 0; i < s->place.count; i++)
            if (s->place.inst[i].kind == VK_WORKSPACE) { s->workspace = i; break; }
    }
    if (s->workspace < 0) {
        s->workspace = vr_place_new_inst(&s->place, "Workspace", "Workspace", -1);
        if (s->workspace < 0) {
            vr_set_error("out of memory");
            scene_free(s);
            return NULL;
        }
    }
    if (s->lighting >= 0) s->place.lighting.has_sky = vr_place_find_child_class(&s->place, s->lighting, "Sky") >= 0;
    if (!vr_build_templates(s) || !vr_build_parts(s)) {
        scene_free(s);
        return NULL;
    }
    n = vr_cpu_count();
    if (n > 16) n = 16;
    if (n < 1) n = 1;
    s->pool = vr_pool_create(n);
    s->nthreads = vr_pool_threads(s->pool);
    s->quality = 2;
    s->opt_shadows = 1;
    s->opt_ssao = -1;
    s->opt_fxaa = -1;
    s->opt_pcf = -1;
    s->opt_specular = 1;
    s->opt_fog = 1;
    s->opt_gray_sky = 0;
    s->opt_character = 1;
    s->opt_texture = 1.0f;
    s->opt_grass = 1.0f;
    s->opt_grass_min = 100.0f;
    s->opt_grass_max = 290.0f;
    s->opt_render_distance = 0.0f;
    s->time_mode = VR_TIME_LOCAL;
    s->time_speed = 60.0f;
    s->cycle_hour = s->place.lighting.clock_time;
    vr_compute_lighting(s);
    s->camera_part = vr_place_find_child(&s->place, s->workspace, "CameraPart");
    vr_update_parts(s);
    compute_bounds(s);
    vr_update_camera(s);
    vr_update_parts(s);
    vr_char_init(s);
    s->opt_character_present = s->ch.present;
    s->vm = lvm_create(s);
    if (s->vm) lvm_start_scripts(s->vm);
    vr_log("opened place with %d instances and %d parts using %d threads", s->place.count, s->nparts, s->nthreads);
    return s;
}

VR_API void vr_close(vr_scene* s)
{
    scene_free(s);
}

VR_API void vr_step(vr_scene* s, double dt_seconds)
{
    if (!s) {
        vr_set_error("scene is null");
        return;
    }
    if (!(dt_seconds >= 0.0) || dt_seconds > 1e6) dt_seconds = 0.0;
    if (dt_seconds > 0.25) dt_seconds = 0.25;
    s->time += dt_seconds;
    vr_time_tick(s, dt_seconds);
    if (s->vm) lvm_step(s->vm, dt_seconds);
    vr_update_camera(s);
    vr_update_parts(s);
    vr_char_step(s, dt_seconds);
}

VR_API int vr_render(vr_scene* s, unsigned int* bgra, int width, int height, int stride_bytes)
{
    int n = 0, i;
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (!bgra) {
        vr_set_error("pixel buffer is null");
        return 0;
    }
    if (width <= 0 || height <= 0 || width > 4096 || height > 4096 || (long long)width * height > 12LL * 1024 * 1024) {
        vr_set_error("render size %dx%d is out of range", width, height);
        return 0;
    }
    if (stride_bytes < width * 4 || (stride_bytes & 3)) {
        vr_set_error("stride %d is invalid for width %d", stride_bytes, width);
        return 0;
    }
    for (i = 0; i < s->place.count; i++)
        if (s->place.inst[i].kind == VK_PART) n++;
    if (n != s->nparts - s->nterrain) {
        if (!vr_build_parts(s)) return 0;
    }
    vr_update_camera(s);
    vr_update_parts(s);
    s->ch.last_w = width;
    s->ch.last_h = height;
    if (!vr_render_frame(s, (uint32_t*)bgra, width, height, stride_bytes)) return 0;
    s->frame++;
    return 1;
}

VR_API int vr_pointer(vr_scene* s, int kind, float x, float y, int width, int height)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (kind < 0 || kind > 2) {
        vr_set_error("pointer kind %d is invalid", kind);
        return 0;
    }
    if (width <= 0 || height <= 0 || !(x == x) || !(y == y)) {
        vr_set_error("pointer viewport is invalid");
        return 0;
    }
    return vr_char_pointer(s, kind, x, y, width, height);
}

static void free_mats(vr_tex* mats, int n)
{
    int i;
    if (!mats) return;
    for (i = 0; i < n; i++) free(mats[i].px);
    free(mats);
}

static int install_avatar(vr_scene* s, vr_mesh* m, vr_tex* mats, int nmat)
{
    int i;
    v3 mn, mx, c;
    float sc, hgt;
    mn = v3make(1e30f, 1e30f, 1e30f);
    mx = v3make(-1e30f, -1e30f, -1e30f);
    for (i = 0; i < m->nv; i++) {
        v3 p = m->p[i];
        mn = v3make(fminf(mn.x, p.x), fminf(mn.y, p.y), fminf(mn.z, p.z));
        mx = v3make(fmaxf(mx.x, p.x), fmaxf(mx.y, p.y), fmaxf(mx.z, p.z));
    }
    hgt = mx.y - mn.y;
    if (!(hgt > 1e-6f) || hgt > 1e7f) {
        vr_mesh_free(m);
        free_mats(mats, nmat);
        vr_set_error("avatar mesh has no height");
        return 0;
    }
    sc = 5.2f / hgt;
    c = v3make((mn.x + mx.x) * 0.5f, mn.y, (mn.z + mx.z) * 0.5f);
    for (i = 0; i < m->nv; i++) {
        v3 p = v3scale(v3sub(m->p[i], c), sc);
        p.y -= s->ch.feet;
        m->p[i] = p;
    }
    vr_rig_free(&s->ch.rig);
    vr_mesh_free(&s->ch.avatar);
    free(s->ch.avatar_tex.px);
    memset(&s->ch.avatar_tex, 0, sizeof(s->ch.avatar_tex));
    free_mats(s->ch.avatar_mats, s->ch.avatar_nmat);
    s->ch.avatar = *m;
    s->ch.avatar_mats = mats;
    s->ch.avatar_nmat = nmat;
    s->ch.has_avatar = 1;
    s->ch.half = v3make(fmaxf(1.0f, (mx.x - mn.x) * sc * 0.5f), 2.6f, fmaxf(0.5f, (mx.z - mn.z) * sc * 0.5f));
    vr_rig_build(s, sc);
    return 1;
}

VR_API int vr_load_avatar_obj(vr_scene* s, const char* obj_path_utf8, const char* texture_png_path_utf8)
{
    vr_mesh m;
    vr_tex* mats = NULL;
    int nmat = 0;
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    memset(&m, 0, sizeof(m));
    if (!obj_path_utf8) {
        vr_set_error("obj path is null");
        return 0;
    }
    if (!vr_load_obj(obj_path_utf8, &m)) return 0;
    if (texture_png_path_utf8 && *texture_png_path_utf8) {
        mats = (vr_tex*)calloc(1, sizeof(vr_tex));
        if (!mats || !vr_load_png(texture_png_path_utf8, mats)) {
            free(mats);
            vr_mesh_free(&m);
            return 0;
        }
        nmat = 1;
        free(m.tmat);
        m.tmat = NULL;
    }
    return install_avatar(s, &m, mats, nmat);
}

typedef struct mtl_entry {
    char name[128];
    float kd[3];
    char map[512];
} mtl_entry;

static int parse_mtl(const char* path, mtl_entry** out)
{
    size_t size = 0;
    char* text = (char*)vr_read_file(path, &size);
    char* line;
    mtl_entry* list = NULL;
    int n = 0;
    *out = NULL;
    if (!text) return -1;
    line = text;
    while (line && *line) {
        char* next = strchr(line, '\n');
        char* p = line;
        size_t len;
        if (next) *next++ = 0;
        while (*p == ' ' || *p == '\t') p++;
        len = strcspn(p, "\r");
        p[len] = 0;
        if (!strncmp(p, "newmtl", 6) && (p[6] == ' ' || p[6] == '\t')) {
            mtl_entry* grown = (mtl_entry*)vr_realloc_array(list, (size_t)n + 1, sizeof(mtl_entry));
            char* name = p + 7;
            if (!grown) break;
            list = grown;
            memset(&list[n], 0, sizeof(mtl_entry));
            while (*name == ' ' || *name == '\t') name++;
            snprintf(list[n].name, sizeof(list[n].name), "%s", name);
            list[n].name[strcspn(list[n].name, " \t")] = 0;
            list[n].kd[0] = list[n].kd[1] = list[n].kd[2] = 0.8f;
            n++;
        } else if (n > 0 && p[0] == 'K' && p[1] == 'd' && (p[2] == ' ' || p[2] == '\t')) {
            char* e;
            list[n - 1].kd[0] = strtof(p + 3, &e);
            list[n - 1].kd[1] = strtof(e, &e);
            list[n - 1].kd[2] = strtof(e, &e);
        } else if (n > 0 && !strncmp(p, "map_Kd", 6) && (p[6] == ' ' || p[6] == '\t')) {
            char* file = p + 7;
            while (*file == ' ' || *file == '\t') file++;
            snprintf(list[n - 1].map, sizeof(list[n - 1].map), "%s", file);
        }
        line = next;
    }
    free(text);
    *out = list;
    return n;
}

static unsigned char clamp_byte(float v)
{
    if (!(v > 0)) return 0;
    if (v >= 255.0f) return 255;
    return (unsigned char)(v + 0.5f);
}

static int bake_material(const vr_tex* src, const float kd[3], vr_tex* dst)
{
    size_t i, count = src && src->px ? (size_t)src->w * (size_t)src->h : 1;
    float kr = kd[0] * 255.0f, kg = kd[1] * 255.0f, kb = kd[2] * 255.0f;
    dst->px = (uint32_t*)malloc(count * sizeof(uint32_t));
    if (!dst->px) return 0;
    dst->w = src && src->px ? src->w : 1;
    dst->h = src && src->px ? src->h : 1;
    for (i = 0; i < count; i++) {
        uint32_t p = src && src->px ? src->px[i] : 0;
        float a = (float)(p >> 24) * (1.0f / 255.0f), ia = 1.0f - a;
        unsigned r = clamp_byte((float)((p >> 16) & 255) * a + kr * ia);
        unsigned g = clamp_byte((float)((p >> 8) & 255) * a + kg * ia);
        unsigned b = clamp_byte((float)(p & 255) * a + kb * ia);
        dst->px[i] = 0xff000000u | (r << 16) | (g << 8) | b;
    }
    return 1;
}

VR_API int vr_load_avatar_mtl(vr_scene* s, const char* obj_path_utf8, const char* mtl_path_utf8)
{
    vr_mesh m;
    mtl_entry* entries = NULL;
    vr_tex* mats;
    vr_tex* loaded;
    char dir[1024];
    int nentries, i, j = 0, nmat;
    size_t dirlen = 0;
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (!obj_path_utf8 || !mtl_path_utf8) {
        vr_set_error("avatar path is null");
        return 0;
    }
    memset(&m, 0, sizeof(m));
    if (!vr_load_obj(obj_path_utf8, &m)) return 0;
    nentries = parse_mtl(mtl_path_utf8, &entries);
    if (nentries < 0) {
        vr_mesh_free(&m);
        vr_set_error("could not read avatar MTL file");
        return 0;
    }
    for (i = 0; mtl_path_utf8[i]; i++)
        if (mtl_path_utf8[i] == '/' || mtl_path_utf8[i] == '\\') dirlen = (size_t)i + 1;
    if (dirlen >= sizeof(dir)) dirlen = 0;
    memcpy(dir, mtl_path_utf8, dirlen);
    dir[dirlen] = 0;
    nmat = m.nmat > 0 ? m.nmat : 1;
    mats = (vr_tex*)calloc((size_t)nmat, sizeof(vr_tex));
    loaded = (vr_tex*)calloc((size_t)(nentries > 0 ? nentries : 1), sizeof(vr_tex));
    if (!mats || !loaded) {
        free(mats);
        free(loaded);
        free(entries);
        vr_mesh_free(&m);
        vr_set_error("out of memory while reading avatar MTL");
        return 0;
    }
    for (j = 0; j < nentries; j++) {
        char full[1600];
        int k, dup = -1;
        if (!entries[j].map[0]) continue;
        for (k = 0; k < j; k++)
            if (!strcmp(entries[k].map, entries[j].map) && loaded[k].px) dup = k;
        if (dup >= 0) {
            loaded[j] = loaded[dup];
            continue;
        }
        if (entries[j].map[0] == '/' || strchr(entries[j].map, ':')) snprintf(full, sizeof(full), "%s", entries[j].map);
        else snprintf(full, sizeof(full), "%s%s", dir, entries[j].map);
        if (!vr_load_png(full, &loaded[j])) memset(&loaded[j], 0, sizeof(vr_tex));
    }
    for (i = 0; i < nmat; i++) {
        const mtl_entry* e = NULL;
        static const float grey[3] = { 0.8f, 0.8f, 0.8f };
        int k;
        if (m.nmat > 0)
            for (k = 0; k < nentries; k++)
                if (!strcmp(entries[k].name, m.mats[i])) {
                    e = &entries[k];
                    j = k;
                    break;
                }
        if (!bake_material(e ? &loaded[j] : NULL, e ? e->kd : grey, &mats[i])) {
            free_mats(mats, nmat);
            mats = NULL;
            break;
        }
    }
    for (j = 0; j < nentries; j++) {
        int k, shared = 0;
        for (k = 0; k < j; k++)
            if (loaded[k].px == loaded[j].px) shared = 1;
        if (!shared) free(loaded[j].px);
    }
    free(loaded);
    free(entries);
    if (!mats) {
        vr_mesh_free(&m);
        vr_set_error("out of memory while baking avatar materials");
        return 0;
    }
    return install_avatar(s, &m, mats, nmat);
}

VR_API int vr_set_quality(vr_scene* s, int level)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (level < 0 || level > 2) {
        vr_set_error("quality level %d is invalid", level);
        return 0;
    }
    s->quality = level;
    return 1;
}

static int opt_flag(double v)
{
    return v < 0 ? -1 : (v >= 0.5 ? 1 : 0);
}

static float opt_unit(double v)
{
    return v < 0 ? 0.0f : (v > 1 ? 1.0f : (float)v);
}

VR_API int vr_set_camera(vr_scene* s, float ex, float ey, float ez, float tx, float ty, float tz, float fov_deg)
{
    vr_camera* c;
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    c = &s->cam_fixed;
    c->eye = v3make(ex, ey, ez);
    c->fwd = v3norm(v3sub(v3make(tx, ty, tz), c->eye));
    if (fabsf(c->fwd.y) > 0.995f) {
        c->right = v3make(1, 0, 0);
    } else {
        c->right = v3norm(v3cross(c->fwd, v3make(0, 1, 0)));
    }
    c->up = v3cross(c->right, c->fwd);
    c->fov_deg = fov_deg > 1.0f && fov_deg < 170.0f ? fov_deg : 70.0f;
    s->cam_override = 1;
    vr_update_camera(s);
    return 1;
}

VR_API int vr_set_option(vr_scene* s, const char* name, double value)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (!name || !*name) {
        vr_set_error("option name is null");
        return 0;
    }
    if (!(value == value)) {
        vr_set_error("option %s has an invalid value", name);
        return 0;
    }
    if (!strcmp(name, "quality")) {
        s->quality = value < 0 ? 0 : (value > 2 ? 2 : (int)value);
    } else if (!strcmp(name, "shadows")) {
        s->opt_shadows = value >= 0.5;
    } else if (!strcmp(name, "ssao")) {
        s->opt_ssao = opt_flag(value);
    } else if (!strcmp(name, "fxaa")) {
        s->opt_fxaa = opt_flag(value);
    } else if (!strcmp(name, "soft_shadows")) {
        s->opt_pcf = opt_flag(value);
    } else if (!strcmp(name, "specular")) {
        s->opt_specular = value >= 0.5;
    } else if (!strcmp(name, "fog")) {
        s->opt_fog = value >= 0.5;
    } else if (!strcmp(name, "gray_sky")) {
        s->opt_gray_sky = value >= 0.5;
    } else if (!strcmp(name, "texture_detail")) {
        s->opt_texture = opt_unit(value);
    } else if (!strcmp(name, "grass")) {
        s->opt_grass = opt_unit(value);
    } else if (!strcmp(name, "grass_min_distance")) {
        s->opt_grass_min = value > 0 && value < 1e7 ? (float)value : 0.0f;
    } else if (!strcmp(name, "grass_max_distance")) {
        s->opt_grass_max = value > 0 && value < 1e7 ? (float)value : 0.0f;
    } else if (!strcmp(name, "render_distance")) {
        s->opt_render_distance = value > 0 && value < 1e7 ? (float)value : 0.0f;
    } else if (!strcmp(name, "character")) {
        s->opt_character = value >= 0.5;
        s->ch.present = s->opt_character ? s->opt_character_present : 0;
    } else {
        vr_set_error("unknown option %s", name);
        return 0;
    }
    s->opt_version++;
    return 1;
}

VR_API const char* vr_last_error(void)
{
    return vr_get_error_text();
}

VR_API int vr_set_time_of_day(vr_scene* s, float hour)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    hour = fmodf(hour, 24.0f);
    if (hour < 0) hour += 24.0f;
    s->cycle_hour = hour;
    s->cur_hour = hour;
    s->time_init = 1;
    vr_compute_lighting(s);
    return 1;
}

VR_API int vr_set_time_mode(vr_scene* s, int mode, float speed)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (mode < VR_TIME_PLACE || mode > VR_TIME_CYCLE) {
        vr_set_error("time mode %d is invalid", mode);
        return 0;
    }
    if (mode == VR_TIME_CYCLE) {
        if (!(speed > 0.0f) || speed > 86400.0f) speed = 60.0f;
        if (s->time_mode != VR_TIME_CYCLE) s->cycle_hour = s->cur_hour;
        s->time_speed = speed;
    }
    s->time_mode = mode;
    if (mode == VR_TIME_PLACE) vr_compute_lighting(s);
    return 1;
}

VR_API int vr_load_avatar_animation(vr_scene* s, const char* path_utf8)
{
    if (!s) {
        vr_set_error("scene is null");
        return 0;
    }
    if (!path_utf8 || !*path_utf8) {
        vr_set_error("animation path is null");
        return 0;
    }
    return vr_rig_load_animation(s, path_utf8);
}
