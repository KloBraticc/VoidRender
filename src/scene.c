#include "scene.h"
#include "../include/voidrender.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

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

void vr_compute_lighting(vr_scene* s)
{
    const vr_lighting* L = &s->place.lighting;
    float t = L->clock_time, lat, H, up, east, north, sunset, m, inten, bk;
    v3 dir, trans, zen, hor, amb, oamb;
    t = fmodf(t, 24.0f);
    if (t < 0) t += 24.0f;
    lat = L->latitude * 3.14159265f / 180.0f;
    H = (t - 12.0f) / 24.0f * 6.2831853f;
    up = cosf(lat) * cosf(H);
    east = -sinf(H);
    north = -sinf(lat) * cosf(H);
    dir = v3norm(v3make(-east, up, -north));
    s->day = smoothstepf(-0.08f, 0.12f, dir.y);
    sunset = 1.0f - smoothstepf(0.02f, 0.45f, dir.y);
    m = 1.0f / ((dir.y > 0 ? dir.y : 0) + 0.025f);
    trans = v3make(expf(-0.035f * m), expf(-0.07f * m), expf(-0.15f * m));
    bk = 0.55f + 0.225f * (L->brightness < 0 ? 0 : (L->brightness > 6 ? 6 : L->brightness));
    inten = 2.6f * bk;
    amb = lin3(L->ambient);
    oamb = lin3(L->outdoor_ambient);
    if (s->day > 0.02f) {
        s->sun_dir = dir;
        s->sun_col = v3scale(trans, inten * s->day);
    } else {
        s->sun_dir = v3norm(v3make(east, -dir.y, north));
        s->sun_col = v3make(0.05f, 0.065f, 0.11f);
    }
    zen = v3lerp(v3make(0.004f, 0.007f, 0.02f), v3make(0.05f, 0.17f, 0.60f), s->day);
    hor = v3lerp(v3make(0.012f, 0.016f, 0.035f), v3lerp(v3make(0.55f, 0.66f, 0.82f), v3make(0.95f, 0.55f, 0.32f), sunset * 0.8f), s->day);
    if (L->has_atmo) {
        float hz = L->atmo_haze / 10.0f;
        if (hz < 0) hz = 0;
        if (hz > 1) hz = 1;
        hor = v3lerp(hor, v3mul(hor, v3add(v3scale(lin3(L->atmo_color), 0.6f), v3make(0.4f, 0.4f, 0.4f))), 0.15f + hz * 0.5f);
    }
    s->sky_zenith = zen;
    s->sky_horizon = hor;
    s->amb_up = v3add(v3scale(v3lerp(zen, hor, 0.35f), 0.9f), v3scale(v3add(amb, oamb), 0.3f));
    s->amb_down = v3add(v3scale(v3make(0.30f, 0.27f, 0.22f), 0.22f * inten * s->day * (dir.y > 0 ? dir.y : 0) + 0.02f), v3scale(amb, 0.3f));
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
        s->fog_color = lin3(L->fog_color);
    }
    s->exposure = powf(2.0f, L->exposure < -3 ? -3 : (L->exposure > 3 ? 3 : L->exposure));
    s->light_version++;
}

void vr_update_camera(vr_scene* s)
{
    vr_camera* c = &s->cam;
    vr_place* pl = &s->place;
    int cp = vr_place_find_child(pl, s->workspace, "CameraPart");
    s->camera_part = cp;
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
    if (s->parts) {
        for (i = 0; i < s->nparts; i++) {
            free(s->parts[i].wp);
            free(s->parts[i].wn);
            free(s->parts[i].col);
            free(s->parts[i].fn);
        }
        free(s->parts);
    }
    free(s->order);
    free(s->order_key);
    for (i = 0; i < TPL_COUNT; i++) vr_mesh_free(&s->tpl[i]);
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
    vr_compute_lighting(s);
    s->camera_part = vr_place_find_child(&s->place, s->workspace, "CameraPart");
    vr_update_parts(s);
    compute_bounds(s);
    vr_update_camera(s);
    vr_update_parts(s);
    vr_char_init(s);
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
    if (n != s->nparts) {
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
    vr_mesh_free(&s->ch.avatar);
    free(s->ch.avatar_tex.px);
    memset(&s->ch.avatar_tex, 0, sizeof(s->ch.avatar_tex));
    free_mats(s->ch.avatar_mats, s->ch.avatar_nmat);
    s->ch.avatar = *m;
    s->ch.avatar_mats = mats;
    s->ch.avatar_nmat = nmat;
    s->ch.has_avatar = 1;
    s->ch.half = v3make(fmaxf(1.0f, (mx.x - mn.x) * sc * 0.5f), 2.6f, fmaxf(0.5f, (mx.z - mn.z) * sc * 0.5f));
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

VR_API const char* vr_last_error(void)
{
    return vr_get_error_text();
}
