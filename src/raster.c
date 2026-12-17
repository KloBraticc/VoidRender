#include "scene.h"
#include "simd.h"
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

#define TILE 64
#define TF_FLAT 1
#define TF_TEX 2
#define TF_FLATN 4
#define NATTR 8
#define SKY_N 256
#define SH_PAD 2
#define AO_S 4
#define BSLICES 6
#define AO_SHIFT 2

typedef struct rtri {
    int minx, miny, maxx, maxy;
    int A[3], B[3], E0[3];
    float iw, diwx, diwy;
    float c[3], dcx[3], dcy[3];
    float n[3], dnx[3], dny[3];
    float u, dux, duy, v, dvx, dvy;
    float alpha;
    float key;
    int flags;
    int mat;
    uint32_t pc;
    uint32_t pn;
    v3 fn;
    const vr_tex* tex;
} rtri;

typedef struct tbuf {
    rtri* t;
    int n;
    int cap;
    int* cnt;
    int* fill;
    int* idx;
    int idx_cap;
    int ntiles;
} tbuf;

struct vr_chunk {
    tbuf op;
    tbuf tr;
    int begin;
    int end;
    void* clip;
    int clip_cap;
    v3* wpos;
    int wpos_cap;
};

typedef struct vr_mat {
    float ks;
    int shin;
    float metal;
    float env;
    float emissive;
    float noise;
    float nfreq;
    float f0;
    float fogmul;
} vr_mat;

enum { M_PLASTIC = 0, M_SMOOTH, M_NEON, M_WOOD, M_STONE, M_METAL, M_RUST, M_GRASS, M_ICE, M_GLASS, M_WATER, M_FABRIC, M_FIELD, M_AVATAR, M_COUNT };

static const vr_mat mat_table[M_COUNT] = {
    { 2.0f, 5, 0.0f, 0.05f, 0.0f, 0.0f, 0.0f, 0.04f, 1.0f },
    { 3.5f, 7, 0.0f, 0.20f, 0.0f, 0.0f, 0.0f, 0.04f, 1.0f },
    { 0.0f, 1, 0.0f, 0.00f, 1.0f, 0.0f, 0.0f, 0.04f, 0.3f },
    { 1.0f, 4, 0.0f, 0.02f, 0.0f, 0.16f, 0.7f, 0.04f, 1.0f },
    { 1.0f, 4, 0.0f, 0.02f, 0.0f, 0.12f, 1.3f, 0.04f, 1.0f },
    { 1.0f, 6, 1.0f, 0.60f, 0.0f, 0.03f, 2.0f, 0.00f, 1.0f },
    { 0.6f, 4, 0.5f, 0.10f, 0.0f, 0.20f, 0.9f, 0.04f, 1.0f },
    { 0.4f, 3, 0.0f, 0.00f, 0.0f, 0.22f, 0.45f, 0.04f, 1.0f },
    { 3.0f, 7, 0.0f, 0.30f, 0.0f, 0.05f, 0.5f, 0.06f, 1.0f },
    { 6.0f, 8, 0.0f, 1.00f, 0.0f, 0.0f, 0.0f, 0.06f, 1.0f },
    { 6.0f, 8, 0.0f, 1.00f, 0.0f, 0.0f, 0.0f, 0.03f, 1.0f },
    { 0.3f, 2, 0.0f, 0.00f, 0.0f, 0.10f, 3.0f, 0.04f, 1.0f },
    { 2.0f, 6, 0.0f, 0.20f, 0.6f, 0.0f, 0.0f, 0.04f, 0.5f },
    { 1.5f, 5, 0.0f, 0.04f, 0.0f, 0.0f, 0.0f, 0.04f, 1.0f }
};

typedef struct smap {
    int res;
    float* d;
    size_t cap;
    v3 au, av, al;
    float u0, v0, scale, texel, zfar;
    int valid;
    float* proj;
    size_t proj_cap;
    const v3* soup;
    size_t ntri;
    float sig[10];
    unsigned vsig;
    unsigned age;
} smap;

typedef struct sjob {
    smap* m;
    int y0, y1;
} sjob;

typedef struct rctx {
    vr_scene* s;
    uint32_t* out;
    int w, h, stride;
    int tw, th, ntiles;
    float focal, hw, hh;
    tbuf trans;
    vr_chunk chr;
    float* zb;
    uint32_t* gal;
    uint32_t* gn;
    uint32_t* ldr;
    uint32_t* fx;
    uint64_t* ghash;
    uint64_t* thash;
    unsigned char* tdirty;
    int tcap;
    int cache_ok, fx_ok, sh_ok;
    float* shc;
    float* shz;
    uint64_t pgsig;
    uint64_t gsig;
    unsigned shadow_gen;
    int cr[4], pcr[4], crb[4];
    int lw, lh;
    cfr proot;
    size_t npx_cap;
    float* ao;
    float* aot;
    int w2, h2;
    size_t n2_cap;
    smap casc[2];
    smap cb[2];
    int bprog;
    int have_sl;
    v3 SL, BL;
    unsigned lver, frame_no, full_sg;
    unsigned* tlv;
    unsigned* tsg;
    unsigned char* tcm;
    unsigned char* tcp;
    smap chm;
    v3* soup;
    size_t soup_n, soup_cap;
    v3* csoup;
    size_t csoup_n, csoup_cap;
    sjob jobs[160];
    int njobs;
    float sky[SKY_N][3];
    unsigned light_ver;
    int light_init;
    v3 L, sun, amb_up, amb_down, fogc, hor, zen, gnd, tsun, moond;
    float night, moon_phase, twk, starm[9];
    unsigned char* tsky;
    float fog_start, fog_inv, fog_k, fog_max, exposure;
    float sun_cos;
    int quality, ssao_on, fxaa_on, pcf_on, shadows_on, spec_on;
    float tex_mul, grass_mul, draw_dist;
    unsigned opt_seen;
    int rows_per_job;
} rctx;

typedef struct cvert {
    float X, Y, W;
    float a[NATTR];
} cvert;

static int material_class(int m)
{
    switch (m) {
    case 272: return M_SMOOTH;
    case 288: return M_NEON;
    case 512: case 528: return M_WOOD;
    case 784: case 788: case 800: case 804: case 816: case 820: case 832: case 836: case 848: case 864: case 880: case 896: case 912: return M_STONE;
    case 1040: return M_RUST;
    case 1056: case 1072: case 1088: return M_METAL;
    case 1280: case 1284: case 1296: case 1392: case 1376: return M_GRASS;
    case 1312: return M_FABRIC;
    case 1536: case 1552: return M_ICE;
    case 1568: return M_GLASS;
    case 1584: return M_FIELD;
    case 2048: return M_WATER;
    default: return M_PLASTIC;
    }
}

static uint32_t pack_alb(float r, float g, float b, int mat)
{
    int ri = (int)(r * 255.0f + 0.5f), gi = (int)(g * 255.0f + 0.5f), bi = (int)(b * 255.0f + 0.5f);
    if (ri < 0) ri = 0;
    if (gi < 0) gi = 0;
    if (bi < 0) bi = 0;
    if (ri > 255) ri = 255;
    if (gi > 255) gi = 255;
    if (bi > 255) bi = 255;
    return ((uint32_t)mat << 24) | ((uint32_t)ri << 16) | ((uint32_t)gi << 8) | (uint32_t)bi;
}

static uint32_t pack_nrm(v3 n)
{
    int x = (int)(n.x * 511.5f + 511.5f), y = (int)(n.y * 511.5f + 511.5f), z = (int)(n.z * 511.5f + 511.5f);
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (z < 0) z = 0;
    if (x > 1023) x = 1023;
    if (y > 1023) y = 1023;
    if (z > 1023) z = 1023;
    return (uint32_t)x | ((uint32_t)y << 10) | ((uint32_t)z << 20);
}

static v3 unpack_nrm(uint32_t p)
{
    const float k = 1.0f / 511.5f;
    return (v3make((float)(p & 1023) * k - 1.0f, (float)((p >> 10) & 1023) * k - 1.0f, (float)((p >> 20) & 1023) * k - 1.0f));
}

static int tbuf_push(tbuf* b, rtri** out)
{
    if (b->n >= b->cap) {
        int nc = b->cap ? b->cap * 2 : 1024;
        rtri* nt = (rtri*)vr_realloc_array(b->t, (size_t)nc, sizeof(rtri));
        if (!nt) return 0;
        b->t = nt;
        b->cap = nc;
    }
    *out = &b->t[b->n++];
    return 1;
}

static void tbuf_free(tbuf* b)
{
    free(b->t);
    free(b->cnt);
    free(b->fill);
    free(b->idx);
    memset(b, 0, sizeof(*b));
}

static int tbuf_bin(tbuf* b, int ntiles, int tw)
{
    int i, total;
    if (b->ntiles != ntiles || !b->cnt || !b->fill) {
        free(b->cnt);
        free(b->fill);
        b->cnt = (int*)malloc(sizeof(int) * (size_t)(ntiles + 1));
        b->fill = (int*)malloc(sizeof(int) * (size_t)(ntiles + 1));
        if (!b->cnt || !b->fill) {
            free(b->cnt);
            free(b->fill);
            b->cnt = b->fill = NULL;
            b->ntiles = 0;
            return 0;
        }
        b->ntiles = ntiles;
    }
    memset(b->cnt, 0, sizeof(int) * (size_t)(ntiles + 1));
    for (i = 0; i < b->n; i++) {
        const rtri* t = &b->t[i];
        int x, y, x0 = t->minx / TILE, x1 = t->maxx / TILE, y0 = t->miny / TILE, y1 = t->maxy / TILE;
        for (y = y0; y <= y1; y++)
            for (x = x0; x <= x1; x++) b->cnt[y * tw + x + 1]++;
    }
    for (i = 0; i < ntiles; i++) b->cnt[i + 1] += b->cnt[i];
    total = b->cnt[ntiles];
    if (total > b->idx_cap) {
        int* ni = (int*)vr_realloc_array(b->idx, (size_t)total, sizeof(int));
        if (!ni) {
            memset(b->cnt, 0, sizeof(int) * (size_t)(ntiles + 1));
            return 0;
        }
        b->idx = ni;
        b->idx_cap = total;
    }
    memcpy(b->fill, b->cnt, sizeof(int) * (size_t)ntiles);
    for (i = 0; i < b->n; i++) {
        const rtri* t = &b->t[i];
        int x, y, x0 = t->minx / TILE, x1 = t->maxx / TILE, y0 = t->miny / TILE, y1 = t->maxy / TILE;
        for (y = y0; y <= y1; y++)
            for (x = x0; x <= x1; x++) b->idx[b->fill[y * tw + x]++] = i;
    }
    return 1;
}

static void plane3(const float* fx, const float* fy, const float* a, float inv_det, float ox, float oy, float* v0, float* dx, float* dy)
{
    float d1 = a[1] - a[0], d2 = a[2] - a[0];
    float ex1 = fx[1] - fx[0], ey1 = fy[1] - fy[0], ex2 = fx[2] - fx[0], ey2 = fy[2] - fy[0];
    *dx = (d1 * ey2 - d2 * ey1) * inv_det;
    *dy = (d2 * ex1 - d1 * ex2) * inv_det;
    *v0 = a[0] + *dx * (ox - fx[0]) + *dy * (oy - fy[0]);
}

static void setup_tri(const rctx* R, tbuf* dst, const cvert* v0, const cvert* v1, const cvert* v2, int flags, int mat, float alpha, const vr_tex* tex, v3 fn)
{
    const cvert* v[3];
    int X[3], Y[3], i, k, minX, maxX, minY, maxY, minx, maxx, miny, maxy;
    long long area;
    float fx[3], fy[3], iw[3], inv_det, ox, oy, a[3];
    rtri* t;
    v[0] = v0;
    v[1] = v1;
    v[2] = v2;
    for (i = 0; i < 3; i++) {
        float iwv, sx, sy;
        if (!(v[i]->W > 1e-6f)) return;
        iwv = 1.0f / v[i]->W;
        sx = v[i]->X * iwv * 8.0f;
        sy = v[i]->Y * iwv * 8.0f;
        if (!(sx > 0.0f)) sx = 0;
        if (!(sy > 0.0f)) sy = 0;
        if (sx > (float)(R->w * 8)) sx = (float)(R->w * 8);
        if (sy > (float)(R->h * 8)) sy = (float)(R->h * 8);
        X[i] = (int)lrintf(sx);
        Y[i] = (int)lrintf(sy);
        iw[i] = iwv;
    }
    area = (long long)(X[1] - X[0]) * (Y[2] - Y[0]) - (long long)(X[2] - X[0]) * (Y[1] - Y[0]);
    if (area == 0) return;
    if (area < 0) {
        int tx = X[1], ty = Y[1];
        float tw = iw[1];
        const cvert* tv = v[1];
        X[1] = X[2]; Y[1] = Y[2]; iw[1] = iw[2]; v[1] = v[2];
        X[2] = tx; Y[2] = ty; iw[2] = tw; v[2] = tv;
    }
    minX = maxX = X[0];
    minY = maxY = Y[0];
    for (i = 1; i < 3; i++) {
        if (X[i] < minX) minX = X[i];
        if (X[i] > maxX) maxX = X[i];
        if (Y[i] < minY) minY = Y[i];
        if (Y[i] > maxY) maxY = Y[i];
    }
    if (maxX < 4 || maxY < 4) return;
    minx = (minX + 3) >> 3;
    miny = (minY + 3) >> 3;
    maxx = (maxX - 4) >> 3;
    maxy = (maxY - 4) >> 3;
    if (maxx > R->w - 1) maxx = R->w - 1;
    if (maxy > R->h - 1) maxy = R->h - 1;
    if (minx > maxx || miny > maxy) return;
    if (!tbuf_push(dst, &t)) return;
    t->minx = minx;
    t->miny = miny;
    t->maxx = maxx;
    t->maxy = maxy;
    for (i = 0; i < 3; i++) {
        int j = (i + 1) % 3;
        int A = Y[i] - Y[j], B = X[j] - X[i];
        int tl = A > 0 || (A == 0 && B > 0);
        long long e = (long long)A * (8 * minx + 4 - X[i]) + (long long)B * (8 * miny + 4 - Y[i]) + (tl ? 0 : -1);
        t->A[i] = A;
        t->B[i] = B;
        t->E0[i] = (int)e;
    }
    for (i = 0; i < 3; i++) {
        fx[i] = (float)X[i] * 0.125f;
        fy[i] = (float)Y[i] * 0.125f;
    }
    inv_det = 1.0f / ((fx[1] - fx[0]) * (fy[2] - fy[0]) - (fx[2] - fx[0]) * (fy[1] - fy[0]));
    ox = (float)minx + 0.5f;
    oy = (float)miny + 0.5f;
    plane3(fx, fy, iw, inv_det, ox, oy, &t->iw, &t->diwx, &t->diwy);
    t->flags = flags;
    t->mat = mat;
    t->alpha = alpha;
    t->tex = tex;
    t->fn = fn;
    t->key = 3.0f / (iw[0] + iw[1] + iw[2]);
    t->pc = pack_alb(v[0]->a[0], v[0]->a[1], v[0]->a[2], mat);
    t->pn = pack_nrm(fn);
    for (k = 0; k < 3; k++) {
        if (flags & TF_FLAT) {
            t->c[k] = v[0]->a[k];
            t->dcx[k] = t->dcy[k] = 0;
        } else {
            for (i = 0; i < 3; i++) a[i] = v[i]->a[k] * iw[i];
            plane3(fx, fy, a, inv_det, ox, oy, &t->c[k], &t->dcx[k], &t->dcy[k]);
        }
        if (flags & TF_FLATN) {
            t->n[k] = k == 0 ? fn.x : (k == 1 ? fn.y : fn.z);
            t->dnx[k] = t->dny[k] = 0;
        } else {
            for (i = 0; i < 3; i++) a[i] = v[i]->a[5 + k] * iw[i];
            plane3(fx, fy, a, inv_det, ox, oy, &t->n[k], &t->dnx[k], &t->dny[k]);
        }
    }
    if (flags & TF_TEX) {
        for (i = 0; i < 3; i++) a[i] = v[i]->a[3] * iw[i];
        plane3(fx, fy, a, inv_det, ox, oy, &t->u, &t->dux, &t->duy);
        for (i = 0; i < 3; i++) a[i] = v[i]->a[4] * iw[i];
        plane3(fx, fy, a, inv_det, ox, oy, &t->v, &t->dvx, &t->dvy);
    }
}

static int clip_poly(const cvert* in, int n, cvert* out, int plane, float W, float H, int nattr)
{
    int i, m = 0;
    for (i = 0; i < n; i++) {
        const cvert* a = &in[i];
        const cvert* b = &in[(i + 1) % n];
        float da, db;
        switch (plane) {
        case 0: da = a->W - 0.05f; db = b->W - 0.05f; break;
        case 1: da = a->X; db = b->X; break;
        case 2: da = W * a->W - a->X; db = W * b->W - b->X; break;
        case 3: da = a->Y; db = b->Y; break;
        default: da = H * a->W - a->Y; db = H * b->W - b->Y; break;
        }
        if (da >= 0) out[m++] = *a;
        if ((da >= 0) != (db >= 0)) {
            float t = da / (da - db);
            cvert* o = &out[m++];
            int k;
            o->X = a->X + (b->X - a->X) * t;
            o->Y = a->Y + (b->Y - a->Y) * t;
            o->W = a->W + (b->W - a->W) * t;
            for (k = 0; k < nattr; k++) o->a[k] = a->a[k] + (b->a[k] - a->a[k]) * t;
        }
    }
    return m;
}

static unsigned outcode(const rctx* R, const cvert* v)
{
    unsigned c = 0;
    if (!(v->W >= 0.05f)) c |= 1;
    if (v->X < 0) c |= 2;
    if (v->X > (float)R->w * v->W) c |= 4;
    if (v->Y < 0) c |= 8;
    if (v->Y > (float)R->h * v->W) c |= 16;
    return c;
}

static void emit_tri(const rctx* R, tbuf* dst, const cvert* a, const cvert* b, const cvert* c, int flags, int mat, float alpha, const vr_tex* tex, v3 fn)
{
    unsigned ca = outcode(R, a), cb = outcode(R, b), cc = outcode(R, c), any;
    cvert p0[16], p1[16];
    int n, pl, i;
    if (ca & cb & cc) return;
    any = ca | cb | cc;
    if (!any) {
        setup_tri(R, dst, a, b, c, flags, mat, alpha, tex, fn);
        return;
    }
    p0[0] = *a;
    p0[1] = *b;
    p0[2] = *c;
    n = 3;
    for (pl = 0; pl < 5 && n >= 3; pl++) {
        if (!(any & (1u << pl))) continue;
        n = clip_poly(p0, n, p1, pl, (float)R->w, (float)R->h, NATTR);
        if (n > 9) n = 9;
        memcpy(p0, p1, sizeof(cvert) * (size_t)n);
    }
    for (i = 1; i + 1 < n; i++) setup_tri(R, dst, &p0[0], &p0[i], &p0[i + 1], flags, mat, alpha, tex, fn);
}

static void to_clip(const rctx* R, v3 p, cvert* o)
{
    const vr_camera* c = &R->s->cam;
    v3 d = v3sub(p, c->eye);
    float xv = v3dot(d, c->right), yv = v3dot(d, c->up), zv = v3dot(d, c->fwd);
    o->X = (float)R->w * 0.5f * zv + R->focal * xv;
    o->Y = (float)R->h * 0.5f * zv - R->focal * yv;
    o->W = zv;
}

static int chunk_reserve(vr_chunk* ch, int nv)
{
    if (nv > ch->clip_cap) {
        void* nc = vr_realloc_array(ch->clip, (size_t)nv, sizeof(cvert));
        v3* nw;
        if (!nc) return 0;
        ch->clip = nc;
        nw = (v3*)vr_realloc_array(ch->wpos, (size_t)nv, sizeof(v3));
        if (!nw) return 0;
        ch->wpos = nw;
        ch->clip_cap = nv;
    }
    return 1;
}

static int soup_reserve(v3** buf, size_t* cap, size_t need)
{
    if (need > *cap) {
        size_t nc = *cap ? *cap : 4096;
        v3* nb;
        while (nc < need) nc *= 2;
        nb = (v3*)vr_realloc_array(*buf, nc, sizeof(v3));
        if (!nb) return 0;
        *buf = nb;
        *cap = nc;
    }
    return 1;
}

static int blade_tris(const vr_scene* s, const vr_rpart* rp)
{
    const vr_mesh* m = VR_PART_MESH(s, rp);
    float d = v3len(v3sub(rp->center, s->cam.eye)), f = 1.0f, lod;
    if (s->opt_grass_max <= 0.0f) return 0;
    if (d > s->opt_grass_min) f = 1.0f - (d - s->opt_grass_min) / (s->opt_grass_max - s->opt_grass_min + 1e-3f);
    lod = 32.0f / (d + 1.0f);
    if (lod > 1.0f) lod = 1.0f;
    if (lod < 0.08f) lod = 0.08f;
    f *= lod;
    if (f <= 0) return 0;
    return ((int)((float)m->ntri * f + 0.5f)) & ~1;
}

#define BLADE_SHADOW_RANGE 80.0f

static int blade_shadow_tris(const vr_scene* s, const vr_rpart* rp)
{
    if (v3len(v3sub(rp->center, s->cam.eye)) - rp->radius > BLADE_SHADOW_RANGE) return 0;
    return blade_tris(s, rp) / 2;
}

static void emit_part(const rctx* R, vr_chunk* ch, const vr_rpart* rp)
{
    const vr_scene* s = R->s;
    const vr_mesh* m = VR_PART_MESH(s, rp);
    int i, mat = material_class(rp->material), ntri = m->ntri;
    int transparent = rp->alpha < 0.999f;
    tbuf* dst = transparent ? &ch->tr : &ch->op;
    cvert* cv;
    int nv = m->nv;
    if (rp->blades) ntri = blade_tris(s, rp);
    if (rp->blades) {
        if (ntri <= 0) return;
        nv = (ntri / 2) * 4;
        if (nv > m->nv) nv = m->nv;
    }
    if (!chunk_reserve(ch, nv)) return;
    cv = (cvert*)ch->clip;
    for (i = 0; i < nv; i++) {
        to_clip(R, rp->wp[i], &cv[i]);
        cv[i].a[0] = rp->col[i * 3];
        cv[i].a[1] = rp->col[i * 3 + 1];
        cv[i].a[2] = rp->col[i * 3 + 2];
        cv[i].a[3] = 0;
        cv[i].a[4] = 0;
        cv[i].a[5] = rp->wn[i].x;
        cv[i].a[6] = rp->wn[i].y;
        cv[i].a[7] = rp->wn[i].z;
    }
    for (i = 0; i < ntri; i++) {
        const int* id = &m->idx[i * 3];
        const cvert* a = &cv[id[0]];
        const cvert* b = &cv[id[1]];
        const cvert* c = &cv[id[2]];
        int flags = 0;
        if (!transparent && !rp->blades && v3dot(rp->fn[i], v3sub(rp->wp[id[0]], s->cam.eye)) >= 0) continue;
        if (a->a[0] == b->a[0] && a->a[0] == c->a[0] && a->a[1] == b->a[1] && a->a[1] == c->a[1] && a->a[2] == b->a[2] && a->a[2] == c->a[2])
            flags |= TF_FLAT;
        if (a->a[5] == b->a[5] && a->a[5] == c->a[5] && a->a[6] == b->a[6] && a->a[6] == c->a[6] && a->a[7] == b->a[7] && a->a[7] == c->a[7])
            flags |= TF_FLATN;
        emit_tri(R, dst, a, b, c, flags, mat, rp->alpha, NULL, rp->fn[i]);
    }
}

static void emit_character(rctx* R)
{
    vr_scene* s = R->s;
    vr_chunk* ch = &R->chr;
    cfr root;
    int p, i;
    ch->op.n = 0;
    ch->tr.n = 0;
    R->csoup_n = 0;
    if (!s->ch.present || s->ch.hidden) return;
    vr_char_get_frame(s, &root);
    if (s->ch.has_avatar) {
        const vr_mesh* m = &s->ch.avatar;
        int textured = s->ch.avatar_mats && s->ch.avatar_nmat > 0;
        const vr_tex* tx = textured ? &s->ch.avatar_mats[0] : NULL;
        float base = textured ? 1.0f : 0.9f;
        int anim = s->ch.rig.animated && s->ch.rig.ap;
        const v3* P = anim ? s->ch.rig.ap : m->p;
        const v3* N = anim ? s->ch.rig.an : m->n;
        cvert* cv;
        if (!chunk_reserve(ch, m->nv)) return;
        if (!soup_reserve(&R->csoup, &R->csoup_cap, (size_t)m->ntri * 3)) return;
        cv = (cvert*)ch->clip;
        for (i = 0; i < m->nv; i++) {
            v3 wp = cf_point(&root, P[i]);
            v3 wn = N ? v3norm(cf_rotate(&root, N[i])) : v3make(0, 1, 0);
            to_clip(R, wp, &cv[i]);
            cv[i].a[0] = cv[i].a[1] = cv[i].a[2] = base;
            cv[i].a[3] = m->uv ? m->uv[i * 2] : 0;
            cv[i].a[4] = m->uv ? m->uv[i * 2 + 1] : 0;
            cv[i].a[5] = wn.x;
            cv[i].a[6] = wn.y;
            cv[i].a[7] = wn.z;
            ch->wpos[i] = wp;
        }
        for (i = 0; i < m->ntri; i++) {
            const int* id = &m->idx[i * 3];
            v3 a = ch->wpos[id[0]], b = ch->wpos[id[1]], c = ch->wpos[id[2]];
            v3 fn = v3norm(v3cross(v3sub(b, a), v3sub(c, a)));
            R->csoup[R->csoup_n++] = a;
            R->csoup[R->csoup_n++] = b;
            R->csoup[R->csoup_n++] = c;
            if (v3dot(fn, v3sub(a, s->cam.eye)) >= 0) continue;
            if (textured && m->tmat && m->tmat[i] >= 0 && m->tmat[i] < s->ch.avatar_nmat) tx = &s->ch.avatar_mats[m->tmat[i]];
            emit_tri(R, &ch->op, &cv[id[0]], &cv[id[1]], &cv[id[2]], (tx ? TF_TEX : 0) | TF_FLAT | (N ? 0 : TF_FLATN), M_AVATAR, 1.0f, tx, fn);
        }
        return;
    }
    if (!soup_reserve(&R->csoup, &R->csoup_cap, 6 * 36)) return;
    for (p = 0; p < vr_char_part_count(s); p++) {
        cfr cf;
        v3 size, color;
        const vr_mesh* m = &s->tpl[TPL_BOX];
        cvert cv[24];
        v3 wp[24];
        vr_char_part(s, p, &cf, &size, &color);
        color = v3make(powf(color.x, 1.1f), powf(color.y, 1.1f), powf(color.z, 1.1f));
        for (i = 0; i < m->nv && i < 24; i++) {
            v3 wn = v3norm(cf_rotate(&cf, m->n[i]));
            wp[i] = cf_point(&cf, v3mul(m->p[i], size));
            to_clip(R, wp[i], &cv[i]);
            cv[i].a[0] = color.x;
            cv[i].a[1] = color.y;
            cv[i].a[2] = color.z;
            cv[i].a[3] = cv[i].a[4] = 0;
            cv[i].a[5] = wn.x;
            cv[i].a[6] = wn.y;
            cv[i].a[7] = wn.z;
        }
        for (i = 0; i < m->ntri && i < 12; i++) {
            const int* id = &m->idx[i * 3];
            v3 fn = v3norm(v3cross(v3sub(wp[id[1]], wp[id[0]]), v3sub(wp[id[2]], wp[id[0]])));
            R->csoup[R->csoup_n++] = wp[id[0]];
            R->csoup[R->csoup_n++] = wp[id[1]];
            R->csoup[R->csoup_n++] = wp[id[2]];
            if (v3dot(fn, v3sub(wp[id[0]], s->cam.eye)) >= 0) continue;
            emit_tri(R, &ch->op, &cv[id[0]], &cv[id[1]], &cv[id[2]], TF_FLAT | TF_FLATN, M_AVATAR, 1.0f, NULL, fn);
        }
    }
}

static inline f4 clamp01(f4 x)
{
    return f4_min(f4_max(x, f4_set1(0.0f)), f4_set1(1.0f));
}

static void sample_tex(const vr_tex* tx, f4 u, f4 v, f4* r, f4* g, f4* b)
{
    float uu[4], vv[4], rr[4], gg[4], bb[4];
    int k;
    f4_store(uu, u);
    f4_store(vv, v);
    for (k = 0; k < 4; k++) {
        float fu = uu[k] - floorf(uu[k]), fv = vv[k] - floorf(vv[k]);
        int x = (int)(fu * (float)tx->w), y = (int)((1.0f - fv) * (float)tx->h);
        uint32_t p;
        if (!(x >= 0)) x = 0;
        if (!(y >= 0)) y = 0;
        if (x >= tx->w) x = tx->w - 1;
        if (y >= tx->h) y = tx->h - 1;
        p = tx->px[(size_t)y * (size_t)tx->w + (size_t)x];
        rr[k] = (float)((p >> 16) & 255) * (1.0f / 255.0f);
        gg[k] = (float)((p >> 8) & 255) * (1.0f / 255.0f);
        bb[k] = (float)(p & 255) * (1.0f / 255.0f);
    }
    *r = f4_load(rr);
    *g = f4_load(gg);
    *b = f4_load(bb);
}

static void draw_gb(const rctx* R, const rtri* t, int tx0, int ty0, int tx1, int ty1)
{
    int bx0 = t->minx > tx0 ? t->minx : tx0;
    int by0 = t->miny > ty0 ? t->miny : ty0;
    int bx1 = t->maxx < tx1 ? t->maxx : tx1;
    int by1 = t->maxy < ty1 ? t->maxy : ty1;
    int dxp, dyp, y, k;
    int e[3];
    i4 lane[3], s0, s1, s2;
    float fy;
    f4 lanef = f4_setr(0, 1, 2, 3);
    f4 four = f4_set1(4.0f), s255 = f4_set1(255.0f), n511 = f4_set1(511.5f);
    f4 diwx = f4_set1(t->diwx);
    i4 pc = i4_set1((int32_t)t->pc), pn = i4_set1((int32_t)t->pn), matb = i4_set1((int32_t)((uint32_t)t->mat << 24));
    int flat = (t->flags & TF_FLAT) && !(t->flags & TF_TEX), flatn = t->flags & TF_FLATN;
    int tex = (t->flags & TF_TEX) && t->tex && t->tex->px;
    if (bx0 > bx1 || by0 > by1) return;
    dxp = bx0 - t->minx;
    dyp = by0 - t->miny;
    for (k = 0; k < 3; k++) {
        e[k] = t->E0[k] + t->A[k] * 8 * dxp + t->B[k] * 8 * dyp;
        lane[k] = i4_setr(0, 8 * t->A[k], 16 * t->A[k], 24 * t->A[k]);
    }
    s0 = i4_set1(32 * t->A[0]);
    s1 = i4_set1(32 * t->A[1]);
    s2 = i4_set1(32 * t->A[2]);
    fy = (float)dyp;
    for (y = by0; y <= by1; y++, fy += 1.0f) {
        i4 E0 = i4_add(i4_set1(e[0]), lane[0]);
        i4 E1 = i4_add(i4_set1(e[1]), lane[1]);
        i4 E2 = i4_add(i4_set1(e[2]), lane[2]);
        size_t row = (size_t)y * (size_t)R->w;
        int x, seen = 0;
        f4 xo = f4_add(f4_set1((float)dxp), lanef);
        f4 iwrow = f4_set1(t->iw + fy * t->diwy);
        for (x = bx0; x <= bx1; x += 4) {
            i4 inside = i4_sign_clear_mask(i4_or(i4_or(E0, E1), E2));
            int rem = bx1 - x + 1;
            if (rem < 4) inside = i4_and(inside, i4_setr(-1, rem > 1 ? -1 : 0, rem > 2 ? -1 : 0, 0));
            if (i4_any(inside)) {
                float zt[4];
                uint32_t at[4], nt[4];
                float* zp = R->zb + row + x;
                uint32_t* ap = R->gal + row + x;
                uint32_t* np = R->gn + row + x;
                f4 iwv = f4_add(iwrow, f4_mul(xo, diwx));
                f4 zold;
                i4 m;
                seen = 1;
                if (rem < 4) {
                    memcpy(zt, zp, sizeof(float) * (size_t)rem);
                    memcpy(at, ap, sizeof(uint32_t) * (size_t)rem);
                    memcpy(nt, np, sizeof(uint32_t) * (size_t)rem);
                    zp = zt;
                    ap = at;
                    np = nt;
                }
                zold = f4_load(zp);
                m = i4_and(inside, f4_cmpgt(iwv, zold));
                if (i4_any(m)) {
                    i4 alb, nrm;
                    f4_store(zp, f4_select(m, iwv, zold));
                    if (flat) {
                        alb = pc;
                    } else {
                        f4 w = f4_rcp(iwv), r, g, b;
                        r = f4_mul(f4_add(f4_set1(t->c[0] + fy * t->dcy[0]), f4_mul(xo, f4_set1(t->dcx[0]))), w);
                        g = f4_mul(f4_add(f4_set1(t->c[1] + fy * t->dcy[1]), f4_mul(xo, f4_set1(t->dcx[1]))), w);
                        b = f4_mul(f4_add(f4_set1(t->c[2] + fy * t->dcy[2]), f4_mul(xo, f4_set1(t->dcx[2]))), w);
                        if (t->flags & TF_FLAT) {
                            r = f4_set1(t->c[0]);
                            g = f4_set1(t->c[1]);
                            b = f4_set1(t->c[2]);
                        }
                        if (tex) {
                            f4 u = f4_mul(f4_add(f4_set1(t->u + fy * t->duy), f4_mul(xo, f4_set1(t->dux))), w);
                            f4 v = f4_mul(f4_add(f4_set1(t->v + fy * t->dvy), f4_mul(xo, f4_set1(t->dvx))), w);
                            f4 tr, tg, tb;
                            sample_tex(t->tex, u, v, &tr, &tg, &tb);
                            r = f4_mul(r, tr);
                            g = f4_mul(g, tg);
                            b = f4_mul(b, tb);
                        }
                        r = f4_mul(clamp01(r), s255);
                        g = f4_mul(clamp01(g), s255);
                        b = f4_mul(clamp01(b), s255);
                        alb = i4_or(i4_or(i4_sll(f4_to_i4(r), 16), i4_sll(f4_to_i4(g), 8)), i4_or(f4_to_i4(b), matb));
                    }
                    if (flatn) {
                        nrm = pn;
                    } else {
                        f4 nx = f4_add(f4_set1(t->n[0] + fy * t->dny[0]), f4_mul(xo, f4_set1(t->dnx[0])));
                        f4 ny = f4_add(f4_set1(t->n[1] + fy * t->dny[1]), f4_mul(xo, f4_set1(t->dnx[1])));
                        f4 nz = f4_add(f4_set1(t->n[2] + fy * t->dny[2]), f4_mul(xo, f4_set1(t->dnx[2])));
                        f4 l2 = f4_max(f4_add(f4_add(f4_mul(nx, nx), f4_mul(ny, ny)), f4_mul(nz, nz)), f4_set1(1e-20f));
                        f4 inv = f4_mul(f4_div(f4_set1(1.0f), f4_sqrt(l2)), n511);
                        i4 ix = f4_to_i4(f4_add(f4_mul(nx, inv), n511));
                        i4 iy = f4_to_i4(f4_add(f4_mul(ny, inv), n511));
                        i4 iz = f4_to_i4(f4_add(f4_mul(nz, inv), n511));
                        nrm = i4_or(ix, i4_or(i4_sll(iy, 10), i4_sll(iz, 20)));
                    }
                    i4_store(ap, i4_select(m, alb, i4_load(ap)));
                    i4_store(np, i4_select(m, nrm, i4_load(np)));
                }
                if (rem < 4) {
                    memcpy(R->zb + row + x, zt, sizeof(float) * (size_t)rem);
                    memcpy(R->gal + row + x, at, sizeof(uint32_t) * (size_t)rem);
                    memcpy(R->gn + row + x, nt, sizeof(uint32_t) * (size_t)rem);
                }
            } else if (seen) {
                break;
            }
            E0 = i4_add(E0, s0);
            E1 = i4_add(E1, s1);
            E2 = i4_add(E2, s2);
            xo = f4_add(xo, four);
        }
        for (k = 0; k < 3; k++) e[k] += 8 * t->B[k];
    }
}

static float hash3(int x, int y, int z)
{
    uint32_t h = (uint32_t)x * 73856093u ^ (uint32_t)y * 19349663u ^ (uint32_t)z * 83492791u;
    h ^= h >> 13;
    h *= 0x5bd1e995u;
    h ^= h >> 15;
    return (float)(h & 0xffffu) * (1.0f / 65535.0f);
}

static float vnoise(v3 p)
{
    float fx = floorf(p.x), fy = floorf(p.y), fz = floorf(p.z);
    int x = (int)fx, y = (int)fy, z = (int)fz;
    float tx = p.x - fx, ty = p.y - fy, tz = p.z - fz;
    float a, b, c, d;
    tx = tx * tx * (3 - 2 * tx);
    ty = ty * ty * (3 - 2 * ty);
    tz = tz * tz * (3 - 2 * tz);
    a = hash3(x, y, z) + (hash3(x + 1, y, z) - hash3(x, y, z)) * tx;
    b = hash3(x, y + 1, z) + (hash3(x + 1, y + 1, z) - hash3(x, y + 1, z)) * tx;
    c = hash3(x, y, z + 1) + (hash3(x + 1, y, z + 1) - hash3(x, y, z + 1)) * tx;
    d = hash3(x, y + 1, z + 1) + (hash3(x + 1, y + 1, z + 1) - hash3(x, y + 1, z + 1)) * tx;
    a += (b - a) * ty;
    c += (d - c) * ty;
    return a + (c - a) * tz;
}

static void sky_at(const rctx* R, float dy, float* o)
{
    float f = (dy * 0.5f + 0.5f) * (float)(SKY_N - 1);
    int i;
    float t;
    if (f < 0) f = 0;
    if (f > (float)(SKY_N - 1)) f = (float)(SKY_N - 1);
    i = (int)f;
    if (i > SKY_N - 2) i = SKY_N - 2;
    t = f - (float)i;
    o[0] = R->sky[i][0] + (R->sky[i + 1][0] - R->sky[i][0]) * t;
    o[1] = R->sky[i][1] + (R->sky[i + 1][1] - R->sky[i][1]) * t;
    o[2] = R->sky[i][2] + (R->sky[i + 1][2] - R->sky[i][2]) * t;
}

static void sky4(const rctx* R, f4 dy, float* r, float* g, float* b)
{
    f4 zero = f4_set1(0.0f), one = f4_set1(1.0f);
    f4 up = f4_max(dy, zero), a1 = f4_sqrt(up), a2 = f4_sqrt(a1), a3 = f4_sqrt(a2);
    f4 tu = f4_mul(a2, a3), td = f4_min(f4_mul(f4_sub(zero, dy), f4_set1(5.0f)), one);
    i4 above = f4_cmpgt(dy, f4_set1(-1e-9f));
    f4 t = f4_select(above, tu, td);
    f4_store(r, f4_add(f4_set1(R->hor.x), f4_mul(t, f4_select(above, f4_set1(R->zen.x - R->hor.x), f4_set1(R->gnd.x - R->hor.x)))));
    f4_store(g, f4_add(f4_set1(R->hor.y), f4_mul(t, f4_select(above, f4_set1(R->zen.y - R->hor.y), f4_set1(R->gnd.y - R->hor.y)))));
    f4_store(b, f4_add(f4_set1(R->hor.z), f4_mul(t, f4_select(above, f4_set1(R->zen.z - R->hor.z), f4_set1(R->gnd.z - R->hor.z)))));
}

static float smoothstepf(float a, float b, float x)
{
    float t = (x - a) / (b - a);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return t * t * (3 - 2 * t);
}

static uint32_t hash3i(int x, int y, int z)
{
    uint32_t h = (uint32_t)x * 0x8da6b343u ^ (uint32_t)y * 0xd8163841u ^ (uint32_t)z * 0xcb1ab31fu;
    h ^= h >> 15;
    h *= 0x2c1b3c6du;
    h ^= h >> 12;
    h *= 0x297a2d39u;
    h ^= h >> 15;
    return h;
}

static void night_sky(const rctx* R, v3 d, float* o)
{
    float fade = R->night * smoothstepf(-0.01f, 0.12f, d.y), cm, rm = 0.0085f;
    if (d.y < -0.01f) return;
    cm = v3dot(d, R->moond);
    if (cm > cosf(rm) && R->moond.y > -0.01f) {
        v3 q = v3scale(v3sub(d, v3scale(R->moond, cm)), 1.0f / sinf(rm));
        float r2 = v3dot(q, q), zc, lit, b, vis = 0.35f + 0.65f * R->night;
        v3 n;
        if (r2 > 1.0f) r2 = 1.0f;
        zc = sqrtf(1.0f - r2);
        n = v3sub(q, v3scale(R->moond, zc));
        lit = v3dot(n, R->tsun);
        b = lit > 0.0f ? 0.9f + 0.1f * zc : 0.025f;
        b *= 0.85f + 0.15f * vnoise(v3scale(n, 3.0f));
        o[0] += (0.95f * b * 1.6f - o[0]) * vis;
        o[1] += (0.93f * b * 1.6f - o[1]) * vis;
        o[2] += (0.86f * b * 1.6f - o[2]) * vis;
        return;
    }
    if (fade <= 0.001f) return;
    {
        const float* M = R->starm;
        v3 r = v3make(M[0] * d.x + M[1] * d.y + M[2] * d.z, M[3] * d.x + M[4] * d.y + M[5] * d.z, M[6] * d.x + M[7] * d.y + M[8] * d.z);
        const float K = 140.0f;
        int cx = (int)floorf(r.x * K), cy = (int)floorf(r.y * K), cz = (int)floorf(r.z * K);
        uint32_t h = hash3i(cx, cy, cz);
        float band = v3dot(r, v3make(0.46f, 0.62f, 0.64f)), mw;
        mw = expf(-band * band * 30.0f) * (0.35f + 0.65f * vnoise(v3scale(r, 7.0f))) * 0.022f * fade;
        o[0] += mw * 0.85f;
        o[1] += mw * 0.88f;
        o[2] += mw;
        if ((h & 255u) < 24u) {
            v3 sp = v3norm(v3make(((float)cx + 0.25f + 0.5f * (float)((h >> 8) & 255u) / 255.0f) / K, ((float)cy + 0.25f + 0.5f * (float)((h >> 16) & 255u) / 255.0f) / K, ((float)cz + 0.25f + 0.5f * (float)(h >> 24) / 255.0f) / K));
            float ang = sqrtf(fmaxf(0.0f, 2.0f - 2.0f * v3dot(r, sp))) * R->focal;
            if (ang < 1.1f) {
                float u = (float)((h >> 3) & 31u) / 31.0f, b, tw;
                u = u * u;
                b = (0.18f + 5.0f * u * u * u) * fade;
                tw = 1.0f + 0.12f * sinf(R->twk + (float)(h & 1023u));
                b *= tw * (1.1f - ang);
                o[0] += b * (0.9f + 0.2f * (float)(h & 7u) / 7.0f);
                o[1] += b * 0.95f;
                o[2] += b * (1.1f - 0.2f * (float)(h & 7u) / 7.0f);
            }
        }
    }
}

static void build_sky(rctx* R)
{
    const vr_scene* s = R->s;
    int i;
    v3 ground = v3add(v3scale(s->sky_horizon, 0.45f), v3scale(s->amb_down, 0.5f));
    for (i = 0; i < SKY_N; i++) {
        float y = (float)i / (float)(SKY_N - 1) * 2.0f - 1.0f;
        v3 c;
        if (y >= 0) {
            float t = powf(y, 0.375f);
            c = v3lerp(s->sky_horizon, s->sky_zenith, t);
        } else {
            float t = -y * 5.0f;
            if (t > 1) t = 1;
            c = v3lerp(s->sky_horizon, ground, t);
        }
        R->sky[i][0] = c.x;
        R->sky[i][1] = c.y;
        R->sky[i][2] = c.z;
    }
    R->L = s->sun_dir;
    R->hor = s->sky_horizon;
    R->zen = s->sky_zenith;
    R->gnd = ground;
    R->sun = s->sun_col;
    R->tsun = s->true_sun;
    R->moond = s->moon_dir;
    R->night = s->night;
    R->moon_phase = s->moon_phase;
    {
        float ca = cosf(s->star_rot), sa = sinf(s->star_rot), la = s->place.lighting.latitude * 3.14159265f / 180.0f;
        v3 a = v3make(0.0f, sinf(la), -cosf(la));
        float t1 = 1.0f - ca;
        R->starm[0] = ca + a.x * a.x * t1;
        R->starm[1] = a.x * a.y * t1 - a.z * sa;
        R->starm[2] = a.x * a.z * t1 + a.y * sa;
        R->starm[3] = a.y * a.x * t1 + a.z * sa;
        R->starm[4] = ca + a.y * a.y * t1;
        R->starm[5] = a.y * a.z * t1 - a.x * sa;
        R->starm[6] = a.z * a.x * t1 - a.y * sa;
        R->starm[7] = a.z * a.y * t1 + a.x * sa;
        R->starm[8] = ca + a.z * a.z * t1;
    }
    R->amb_up = s->amb_up;
    R->amb_down = s->amb_down;
    R->fogc = s->fog_color;
    R->fog_start = s->fog_start;
    R->fog_inv = s->fog_inv_range;
    R->fog_k = s->fog_k;
    R->fog_max = s->fog_max;
    R->exposure = s->exposure > 0 ? s->exposure : 1.0f;
    if (!s->opt_fog) {
        R->fog_inv = 0;
        R->fog_max = 0;
    }
    if (s->opt_gray_sky) {
        v3* g[4];
        int k;
        g[0] = &R->hor;
        g[1] = &R->zen;
        g[2] = &R->gnd;
        g[3] = &R->fogc;
        for (k = 0; k < 4; k++) {
            float y = (g[k]->x * 0.2126f + g[k]->y * 0.7152f + g[k]->z * 0.0722f) * 0.85f;
            *g[k] = v3make(y, y, y);
        }
        for (i = 0; i < SKY_N; i++) {
            float y = (R->sky[i][0] * 0.2126f + R->sky[i][1] * 0.7152f + R->sky[i][2] * 0.0722f) * 0.85f;
            R->sky[i][0] = R->sky[i][1] = R->sky[i][2] = y;
        }
    }
    R->light_ver = s->light_version;
    R->light_init = 1;
}

static float smap_look(const smap* m, v3 p, v3 n, int pcf)
{
    v3 q;
    float u, v, d, fx, fy, c[4][4], wx[4], wy[4], sum;
    int ix, iy, i, j, a;
    const float* row;
    if (!m->valid) return -1;
    q = v3add(p, v3scale(n, m->texel * 2.0f));
    u = (v3dot(q, m->au) - m->u0) * m->scale - 0.5f;
    v = (v3dot(q, m->av) - m->v0) * m->scale - 0.5f;
    if (!(u >= 1.0f && v >= 1.0f && u < (float)(m->res - 3) && v < (float)(m->res - 3))) return -1;
    d = v3dot(q, m->al) + m->texel * 2.0f;
    ix = (int)u;
    iy = (int)v;
    fx = u - (float)ix;
    fy = v - (float)iy;
    row = m->d + (size_t)iy * (size_t)m->res + ix;
    a = (row[0] <= d) + (row[1] <= d) + (row[m->res] <= d) + (row[m->res + 1] <= d);
    if (!pcf) {
        float t0 = (row[0] <= d ? 1.0f : 0.0f) * (1 - fx) + (row[1] <= d ? 1.0f : 0.0f) * fx;
        float t1 = (row[m->res] <= d ? 1.0f : 0.0f) * (1 - fx) + (row[m->res + 1] <= d ? 1.0f : 0.0f) * fx;
        return t0 * (1 - fy) + t1 * fy;
    }
    if (a == 0 || a == 4) {
        const float* r0 = row - m->res - 1;
        const float* r3 = row + 2 * m->res - 1;
        int b = (r0[0] <= d) + (r0[3] <= d) + (r3[0] <= d) + (r3[3] <= d);
        if (a == 0 && b == 0) return 0.0f;
        if (a == 4 && b == 4) return 1.0f;
    }
    for (j = 0; j < 4; j++) {
        const float* r = row + (j - 1) * m->res - 1;
        for (i = 0; i < 4; i++) c[j][i] = r[i] <= d ? 1.0f : 0.0f;
    }
    wx[0] = 1 - fx; wx[1] = 1; wx[2] = 1; wx[3] = fx;
    wy[0] = 1 - fy; wy[1] = 1; wy[2] = 1; wy[3] = fy;
    sum = 0;
    for (j = 0; j < 4; j++)
        sum += wy[j] * (wx[0] * c[j][0] + wx[1] * c[j][1] + wx[2] * c[j][2] + wx[3] * c[j][3]);
    return sum * (1.0f / 9.0f);
}

static int is_grass(int mc)
{
    return mc == M_GRASS || mc == M_FIELD;
}

static float noise_mul(const rctx* R, int mc)
{
    return is_grass(mc) ? R->tex_mul * (0.4f + 0.6f * R->grass_mul) : R->tex_mul * 1.6f;
}

static float blade_noise(const rctx* R, int mc, v3 p)
{
    if (!is_grass(mc) || R->grass_mul <= 0) return 0.0f;
    return R->grass_mul * 0.55f * (vnoise(v3scale(p, 9.0f)) * 2.0f - 1.0f);
}

static float shadow_at(const rctx* R, v3 p, v3 n, float z)
{
    float sh = 1.0f, r = -1.0f;
    if (!R->shadows_on) return 1.0f;
    if (z < R->casc[0].zfar) r = smap_look(&R->casc[0], p, n, R->pcf_on);
    if (r < 0) r = smap_look(&R->casc[1], p, n, R->pcf_on);
    if (r >= 0) sh = r;
    if (R->chm.valid && sh > 0) {
        r = smap_look(&R->chm, p, n, R->pcf_on);
        if (r >= 0 && r < sh) sh = r;
    }
    return sh;
}

static float pow2k(float x, int k)
{
    while (k-- > 0) x *= x;
    return x;
}

static float pow5(float x)
{
    float x2 = x * x;
    return x2 * x2 * x;
}

static void shade(const rctx* R, v3 p, v3 n, v3 v, v3 alb, int mc, float ao, float z, float* o)
{
    const vr_mat* m = &mat_table[mc];
    float ndl, ndv, sh = 0, kd, direct, t;
    v3 amb;
    if (m->noise > 0) {
        float k = vnoise(v3scale(p, m->nfreq)) * 0.65f + vnoise(v3scale(p, m->nfreq * 4.1f)) * 0.35f;
        k = 1.0f + m->noise * noise_mul(R, mc) * (k * 2.0f - 1.0f) + blade_noise(R, mc, p);
        alb = v3scale(alb, k);
    }
    if (m->emissive >= 1.0f) {
        o[0] = alb.x * 1.6f;
        o[1] = alb.y * 1.6f;
        o[2] = alb.z * 1.6f;
        return;
    }
    ndv = v3dot(n, v);
    if (ndv < 0) {
        n = v3scale(n, -1.0f);
        ndv = -ndv;
    }
    ndl = v3dot(n, R->L);
    if (ndl > 0) sh = shadow_at(R, p, n, z);
    direct = ndl > 0 ? ndl * sh : 0;
    kd = 1.0f - m->metal;
    t = n.y * 0.5f + 0.5f;
    amb = v3scale(v3lerp(R->amb_down, R->amb_up, t), ao);
    o[0] = alb.x * (R->sun.x * direct * kd + amb.x * (kd + m->metal * 0.3f));
    o[1] = alb.y * (R->sun.y * direct * kd + amb.y * (kd + m->metal * 0.3f));
    o[2] = alb.z * (R->sun.z * direct * kd + amb.z * (kd + m->metal * 0.3f));
    if (direct > 0 && m->ks > 0 && R->spec_on) {
        v3 hv = v3norm(v3add(R->L, v));
        float ndh = v3dot(n, hv), vh = v3dot(v, hv), shin = (float)(1 << m->shin), sp, fr;
        if (ndh > 0) {
            sp = pow2k(ndh, m->shin) * (shin + 8.0f) * 0.04f * m->ks * direct;
            fr = pow5(1.0f - (vh > 0 ? vh : 0));
            if (m->metal > 0) {
                o[0] += R->sun.x * sp * (alb.x + (1 - alb.x) * fr) * 0.3f;
                o[1] += R->sun.y * sp * (alb.y + (1 - alb.y) * fr) * 0.3f;
                o[2] += R->sun.z * sp * (alb.z + (1 - alb.z) * fr) * 0.3f;
            } else {
                fr = m->f0 + (1 - m->f0) * fr;
                o[0] += R->sun.x * sp * fr;
                o[1] += R->sun.y * sp * fr;
                o[2] += R->sun.z * sp * fr;
            }
        }
    }
    if (m->env > 0) {
        float ry = 2.0f * ndv * n.y - v.y, sk[3], fe = pow5(1.0f - ndv);
        sky_at(R, ry, sk);
        if (ry < 0) {
            sk[0] = R->amb_down.x;
            sk[1] = R->amb_down.y;
            sk[2] = R->amb_down.z;
        }
        fe = (m->metal > 0 ? 1.0f : m->f0 + (1 - m->f0) * fe) * m->env * ao;
        if (m->metal > 0) {
            o[0] += sk[0] * fe * alb.x;
            o[1] += sk[1] * fe * alb.y;
            o[2] += sk[2] * fe * alb.z;
        } else {
            o[0] += sk[0] * fe;
            o[1] += sk[1] * fe;
            o[2] += sk[2] * fe;
        }
    }
    if (m->emissive > 0) {
        o[0] += alb.x * m->emissive;
        o[1] += alb.y * m->emissive;
        o[2] += alb.z * m->emissive;
    }
}

static void apply_fog(const rctx* R, float dist, float dy, int mc, float* o)
{
    float x = dist * R->fog_k, f = 1.0f - 1.0f / (1.0f + x + 0.5f * x * x + 0.1667f * x * x * x), sk[3];
    if (R->fog_inv > 0) {
        float lin = (dist - R->fog_start) * R->fog_inv;
        if (lin < 0) lin = 0;
        if (lin > 1) lin = 1;
        if (lin > f) {
            f = lin * mat_table[mc].fogmul;
            o[0] += (R->fogc.x - o[0]) * f;
            o[1] += (R->fogc.y - o[1]) * f;
            o[2] += (R->fogc.z - o[2]) * f;
            return;
        }
    }
    f *= R->fog_max * mat_table[mc].fogmul;
    if (f <= 0.001f) return;
    sky_at(R, dy, sk);
    o[0] += (sk[0] - o[0]) * f;
    o[1] += (sk[1] - o[1]) * f;
    o[2] += (sk[2] - o[2]) * f;
}

static v3 pixel_dir(const rctx* R, float x, float y)
{
    const vr_camera* c = &R->s->cam;
    float nx = (x + 0.5f - R->hw) / R->focal, ny = -(y + 0.5f - R->hh) / R->focal;
    return v3add(c->fwd, v3add(v3scale(c->right, nx), v3scale(c->up, ny)));
}

static void draw_trans(const rctx* R, const rtri* t, int tx0, int ty0, int tx1, int ty1, float* th)
{
    int bx0 = t->minx > tx0 ? t->minx : tx0;
    int by0 = t->miny > ty0 ? t->miny : ty0;
    int bx1 = t->maxx < tx1 ? t->maxx : tx1;
    int by1 = t->maxy < ty1 ? t->maxy : ty1;
    const vr_mat* m = &mat_table[t->mat];
    int x, y, k;
    if (bx0 > bx1 || by0 > by1) return;
    for (y = by0; y <= by1; y++) {
        float fy = (float)(y - t->miny);
        int e[3];
        for (k = 0; k < 3; k++) e[k] = t->E0[k] + t->A[k] * 8 * (bx0 - t->minx) + t->B[k] * 8 * (y - t->miny);
        for (x = bx0; x <= bx1; x++) {
            if ((e[0] | e[1] | e[2]) >= 0) {
                size_t i = (size_t)y * (size_t)R->w + (size_t)x;
                float fx = (float)(x - t->minx);
                float iwv = t->iw + fx * t->diwx + fy * t->diwy;
                if (iwv > R->zb[i]) {
                    float w = 1.0f / iwv, col[3], a, fr, dl;
                    v3 d = pixel_dir(R, (float)x, (float)y), p, n, vv, alb;
                    float cr = (t->c[0] + fx * t->dcx[0] + fy * t->dcy[0]) * ((t->flags & TF_FLAT) ? 1.0f : w);
                    float cg = (t->c[1] + fx * t->dcx[1] + fy * t->dcy[1]) * ((t->flags & TF_FLAT) ? 1.0f : w);
                    float cb = (t->c[2] + fx * t->dcx[2] + fy * t->dcy[2]) * ((t->flags & TF_FLAT) ? 1.0f : w);
                    float* h = th + (size_t)(y - ty0) * TILE + (size_t)(x - tx0);
                    if (t->flags & TF_FLATN) n = t->fn;
                    else n = v3norm(v3make(t->n[0] + fx * t->dnx[0] + fy * t->dny[0], t->n[1] + fx * t->dnx[1] + fy * t->dny[1], t->n[2] + fx * t->dnx[2] + fy * t->dny[2]));
                    p = v3add(R->s->cam.eye, v3scale(d, w));
                    dl = v3len(d);
                    vv = v3scale(d, -1.0f / dl);
                    alb = v3make(cr * cr, cg * cg, cb * cb);
                    shade(R, p, n, vv, alb, t->mat, 1.0f, w, col);
                    fr = fabsf(v3dot(n, vv));
                    fr = pow5(1.0f - fr);
                    a = t->alpha + (1.0f - t->alpha) * fr * m->env;
                    if (a > 1) a = 1;
                    apply_fog(R, w * dl, d.y / dl, t->mat, col);
                    h[0] += (col[0] - h[0]) * a;
                    h[TILE * TILE] += (col[1] - h[TILE * TILE]) * a;
                    h[2 * TILE * TILE] += (col[2] - h[2 * TILE * TILE]) * a;
                }
            }
            for (k = 0; k < 3; k++) e[k] += 8 * t->A[k];
        }
    }
}

static uint64_t hmix(uint64_t h, const void* data, size_t words)
{
    const uint32_t* p = (const uint32_t*)data;
    i4 acc = i4_set1((int32_t)(uint32_t)h), acc2 = i4_set1((int32_t)(uint32_t)(h >> 32));
    uint32_t lanes[8];
    size_t i = 0;
    int k;
    for (; i + 4 <= words; i += 4) {
        i4 v = i4_load(p + i);
        acc = i4_add(i4_xor(acc, v), i4_or(i4_sll(acc, 5), i4_srl(acc, 27)));
        acc2 = i4_xor(i4_add(acc2, v), i4_or(i4_sll(acc2, 13), i4_srl(acc2, 19)));
    }
    i4_store(lanes, acc);
    i4_store(lanes + 4, acc2);
    for (; i < words; i++) h = (h ^ p[i]) * 0x100000001b3ULL;
    for (k = 0; k < 8; k++) h = (h ^ lanes[k]) * 0x100000001b3ULL;
    return h;
}

static void gb_tile(rctx* R, int index)
{
    vr_scene* s = R->s;
    int tx = index % R->tw, ty = index / R->tw;
    int x0 = tx * TILE, y0 = ty * TILE;
    int x1 = x0 + TILE - 1, y1 = y0 + TILE - 1;
    int c, i, y;
    if (x1 > R->w - 1) x1 = R->w - 1;
    if (y1 > R->h - 1) y1 = R->h - 1;
    for (y = y0; y <= y1; y++) memset(R->zb + (size_t)y * (size_t)R->w + x0, 0, sizeof(float) * (size_t)(x1 - x0 + 1));
    for (c = 0; c < s->nchunks; c++) {
        const tbuf* b = &s->chunks[c].op;
        if (!b->cnt || b->ntiles != R->ntiles) continue;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_gb(R, &b->t[b->idx[i]], x0, y0, x1, y1);
    }
    if (R->chr.op.cnt && R->chr.op.ntiles == R->ntiles) {
        const tbuf* b = &R->chr.op;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_gb(R, &b->t[b->idx[i]], x0, y0, x1, y1);
    }
    {
        uint64_t hh = 0xcbf29ce484222325ULL;
        for (y = y0; y <= y1; y++) {
            size_t o = (size_t)y * (size_t)R->w + (size_t)x0, n = (size_t)(x1 - x0 + 1);
            hh = hmix(hh, R->zb + o, n);
            hh = hmix(hh, R->gal + o, n);
            hh = hmix(hh, R->gn + o, n);
        }
        R->ghash[index] = hh;
        {
            int any = 0;
            for (y = y0; y <= y1 && !any; y++) {
                const float* zr = R->zb + (size_t)y * (size_t)R->w;
                int xx;
                for (xx = x0; xx <= x1; xx++)
                    if (!(zr[xx] > 0.0f)) {
                        any = 1;
                        break;
                    }
            }
            R->tsky[index] = (unsigned char)any;
        }
    }
}

static void smap_band(smap* m, int y0, int y1)
{
    size_t t;
    int x, y, res = m->res;
    for (y = y0; y < y1; y++) {
        float* r = m->d + (size_t)y * (size_t)res;
        for (x = 0; x < res; x++) r[x] = -1e30f;
    }
    for (t = 0; t < m->ntri; t++) {
        const float* p = m->proj + t * 9;
        float minx = p[0], maxx = p[0], miny = p[1], maxy = p[1], area, ia;
        int bx0, bx1, by0, by1;
        if (p[3] < minx) minx = p[3];
        if (p[6] < minx) minx = p[6];
        if (p[3] > maxx) maxx = p[3];
        if (p[6] > maxx) maxx = p[6];
        if (p[4] < miny) miny = p[4];
        if (p[7] < miny) miny = p[7];
        if (p[4] > maxy) maxy = p[4];
        if (p[7] > maxy) maxy = p[7];
        if (maxx < 0 || maxy < (float)y0 || minx > (float)res || miny > (float)y1) continue;
        bx0 = (int)floorf(minx);
        bx1 = (int)ceilf(maxx);
        by0 = (int)floorf(miny);
        by1 = (int)ceilf(maxy);
        if (bx0 < 0) bx0 = 0;
        if (by0 < y0) by0 = y0;
        if (bx1 > res - 1) bx1 = res - 1;
        if (by1 > y1 - 1) by1 = y1 - 1;
        if (bx0 > bx1 || by0 > by1) continue;
        area = (p[3] - p[0]) * (p[7] - p[1]) - (p[6] - p[0]) * (p[4] - p[1]);
        if (fabsf(area) < 1e-9f) continue;
        ia = 1.0f / area;
        for (y = by0; y <= by1; y++) {
            float py = (float)y + 0.5f;
            float* r = m->d + (size_t)y * (size_t)res;
            for (x = bx0; x <= bx1; x++) {
                float px = (float)x + 0.5f;
                float w0 = ((p[3] - px) * (p[7] - py) - (p[6] - px) * (p[4] - py)) * ia;
                float w1 = ((p[6] - px) * (p[1] - py) - (p[0] - px) * (p[7] - py)) * ia;
                float w2 = 1.0f - w0 - w1;
                if (w0 >= -1e-4f && w1 >= -1e-4f && w2 >= -1e-4f) {
                    float d = w0 * p[2] + w1 * p[5] + w2 * p[8];
                    if (d > r[x]) r[x] = d;
                }
            }
        }
    }
}

static void light_axes(v3 L, v3* au, v3* av)
{
    v3 hint = fabsf(L.y) < 0.95f ? v3make(0, 1, 0) : v3make(1, 0, 0);
    *au = v3norm(v3cross(hint, L));
    *av = v3cross(L, *au);
}

static int smap_prepare(smap* m, int res, v3 L, const v3* pts, int npts, const vr_scene* s, int clip_bounds, const v3* soup, size_t ntri)
{
    float u0 = 1e30f, u1 = -1e30f, v0 = 1e30f, v1 = -1e30f, size;
    int i;
    size_t t, need = (size_t)res * (size_t)res;
    m->al = L;
    light_axes(L, &m->au, &m->av);
    for (i = 0; i < npts; i++) {
        float u = v3dot(pts[i], m->au), v = v3dot(pts[i], m->av);
        if (u < u0) u0 = u;
        if (u > u1) u1 = u;
        if (v < v0) v0 = v;
        if (v > v1) v1 = v;
    }
    if (clip_bounds) {
        float bu0 = 1e30f, bu1 = -1e30f, bv0 = 1e30f, bv1 = -1e30f;
        for (i = 0; i < 8; i++) {
            v3 c = v3make((i & 1) ? s->map_max.x : s->map_min.x, (i & 2) ? s->map_max.y : s->map_min.y, (i & 4) ? s->map_max.z : s->map_min.z);
            float u = v3dot(c, m->au), v = v3dot(c, m->av);
            if (u < bu0) bu0 = u;
            if (u > bu1) bu1 = u;
            if (v < bv0) bv0 = v;
            if (v > bv1) bv1 = v;
        }
        if (bu0 > u0) u0 = bu0;
        if (bu1 < u1) u1 = bu1;
        if (bv0 > v0) v0 = bv0;
        if (bv1 < v1) v1 = bv1;
    }
    if (!(u1 > u0) || !(v1 > v0)) {
        m->valid = 0;
        return 0;
    }
    size = u1 - u0 > v1 - v0 ? u1 - u0 : v1 - v0;
    size *= 1.0f + 4.0f / (float)res;
    m->res = res;
    m->scale = (float)res / size;
    m->texel = size / (float)res;
    m->u0 = (u0 + u1) * 0.5f - size * 0.5f;
    m->v0 = (v0 + v1) * 0.5f - size * 0.5f;
    if (need > m->cap) {
        float* nd = (float*)vr_realloc_array(m->d, need, sizeof(float));
        if (!nd) {
            m->valid = 0;
            return 0;
        }
        m->d = nd;
        m->cap = need;
    }
    if (ntri * 9 > m->proj_cap) {
        float* np = (float*)vr_realloc_array(m->proj, ntri * 9, sizeof(float));
        if (!np) {
            m->valid = 0;
            return 0;
        }
        m->proj = np;
        m->proj_cap = ntri * 9;
    }
    for (t = 0; t < ntri * 3; t++) {
        v3 p = soup[t];
        m->proj[t * 3] = (v3dot(p, m->au) - m->u0) * m->scale;
        m->proj[t * 3 + 1] = (v3dot(p, m->av) - m->v0) * m->scale;
        m->proj[t * 3 + 2] = v3dot(p, L);
    }
    m->ntri = ntri;
    m->valid = 1;
    return 1;
}

static void frustum_pts(const rctx* R, float zn, float zf, v3* out)
{
    const vr_camera* c = &R->s->cam;
    int i;
    for (i = 0; i < 8; i++) {
        float z = (i & 4) ? zf : zn;
        float sx = (i & 1) ? 1.0f : -1.0f, sy = (i & 2) ? 1.0f : -1.0f;
        v3 d = v3add(c->fwd, v3add(v3scale(c->right, sx * R->hw / R->focal), v3scale(c->up, sy * R->hh / R->focal)));
        out[i] = v3add(c->eye, v3scale(d, z));
    }
}

static void add_jobs(rctx* R, smap* m)
{
    int nb = R->s->nthreads * 2, b, per;
    if (nb < 1) nb = 1;
    if (nb > 32) nb = 32;
    if (m->res < 512) nb = 1;
    per = (m->res + nb - 1) / nb;
    for (b = 0; b < nb && R->njobs < (int)(sizeof(R->jobs) / sizeof(R->jobs[0])); b++) {
        int y0 = b * per, y1 = (b + 1) * per;
        if (y1 > m->res) y1 = m->res;
        if (y0 >= y1) break;
        R->jobs[R->njobs].m = m;
        R->jobs[R->njobs].y0 = y0;
        R->jobs[R->njobs].y1 = y1;
        R->njobs++;
    }
}

static void prepare_shadows(rctx* R)
{
    vr_scene* s = R->s;
    const vr_camera* c = &s->cam;
    unsigned vs = 2166136261u;
    int i, res0 = R->quality >= 2 ? 1536 : (R->quality == 1 ? 1024 : 512), res1 = R->quality >= 2 ? 2048 : (R->quality == 1 ? 1536 : 1024);
    float sig[10], far, dmax = 0;
    int same;
    R->njobs = 0;
    for (i = 0; i < s->nparts; i++) {
        const vr_rpart* rp = &s->parts[i];
        if (rp->hidden || rp->tpl < 0 || rp->blades || rp->alpha < 0.99f || rp->material == 2048 || rp->radius > 1500.0f) continue;
        vs = (vs ^ (unsigned)rp->inst) * 16777619u;
        vs = (vs ^ rp->version) * 16777619u;
    }
    if (s->nterrain) {
        unsigned gb[2];
        memcpy(&gb[0], &s->opt_grass_min, 4);
        memcpy(&gb[1], &s->opt_grass_max, 4);
        vs = (vs ^ gb[0]) * 16777619u;
        vs = (vs ^ gb[1]) * 16777619u;
    }
    sig[0] = c->eye.x; sig[1] = c->eye.y; sig[2] = c->eye.z;
    sig[3] = c->fwd.x; sig[4] = c->fwd.y; sig[5] = c->fwd.z;
    if (!R->have_sl) {
        R->SL = R->L;
        R->have_sl = 1;
    }
    sig[6] = R->SL.x; sig[7] = R->SL.y; sig[8] = R->SL.z;
    sig[9] = (float)R->w / (float)R->h + (float)R->quality * 10.0f;
    same = !memcmp(sig, R->casc[1].sig, sizeof(sig));
    R->casc[1].age++;
    if (!same || (vs != R->casc[1].vsig && R->casc[1].age >= 6) || !R->casc[1].valid) {
        R->SL = R->L;
        R->bprog = -1;
        sig[6] = R->SL.x; sig[7] = R->SL.y; sig[8] = R->SL.z;
        size_t n = 0;
        v3 pts[9];
        for (i = 0; i < 8; i++) {
            v3 cpt = v3make((i & 1) ? s->map_max.x : s->map_min.x, (i & 2) ? s->map_max.y : s->map_min.y, (i & 4) ? s->map_max.z : s->map_min.z);
            float d = v3len(v3sub(cpt, c->eye));
            if (d > dmax) dmax = d;
        }
        far = dmax < 120.0f ? 120.0f : (dmax > 1500.0f ? 1500.0f : dmax);
        for (i = 0; i < s->nparts; i++) {
            const vr_rpart* rp = &s->parts[i];
            if (rp->blades && !rp->hidden) {
                n += (size_t)blade_shadow_tris(s, rp) * 3;
                continue;
            }
            if (rp->hidden || rp->tpl < 0 || rp->blades || rp->alpha < 0.99f || rp->material == 2048 || rp->radius > 1500.0f) continue;
            n += (size_t)VR_PART_MESH(s, rp)->ntri * 3;
        }
        if (soup_reserve(&R->soup, &R->soup_cap, n + 3)) {
            R->soup_n = 0;
            for (i = 0; i < s->nparts; i++) {
                const vr_rpart* rp = &s->parts[i];
                const vr_mesh* m;
                int k;
                if (rp->blades && !rp->hidden) {
                    int nb = blade_shadow_tris(s, rp);
                    m = VR_PART_MESH(s, rp);
                    for (k = 0; k < nb; k++) {
                        v3 a = rp->wp[m->idx[k * 6]], b = rp->wp[m->idx[k * 6 + 1]], tip = rp->wp[m->idx[k * 6 + 5]];
                        v3 mid = v3scale(v3add(a, b), 0.5f);
                        R->soup[R->soup_n++] = v3add(mid, v3scale(v3sub(a, mid), 2.2f));
                        R->soup[R->soup_n++] = v3add(mid, v3scale(v3sub(b, mid), 2.2f));
                        R->soup[R->soup_n++] = tip;
                    }
                    continue;
                }
                if (rp->hidden || rp->tpl < 0 || rp->blades || rp->alpha < 0.99f || rp->material == 2048 || rp->radius > 1500.0f) continue;
                m = VR_PART_MESH(s, rp);
                for (k = 0; k < m->ntri * 3; k++) R->soup[R->soup_n++] = rp->wp[m->idx[k]];
            }
            frustum_pts(R, 0.3f, 90.0f, pts);
            smap_prepare(&R->casc[0], res0, R->SL, pts, 8, s, 1, R->soup, R->soup_n / 3);
            R->casc[0].zfar = 85.0f;
            frustum_pts(R, 0.3f, far, pts);
            smap_prepare(&R->casc[1], res1, R->SL, pts, 8, s, 1, R->soup, R->soup_n / 3);
            R->casc[1].zfar = far;
            R->shadow_gen++;
            R->full_sg++;
            if (R->casc[0].valid) add_jobs(R, &R->casc[0]);
            if (R->casc[1].valid) add_jobs(R, &R->casc[1]);
        }
        memcpy(R->casc[1].sig, sig, sizeof(sig));
        R->casc[1].vsig = vs;
        R->casc[1].age = 0;
        } else if (R->bprog < 0 && v3len(v3cross(R->L, R->SL)) > 0.0012f) {
        v3 pts[8];
        frustum_pts(R, 0.3f, 90.0f, pts);
        smap_prepare(&R->cb[0], res0, R->L, pts, 8, s, 1, R->soup, R->soup_n / 3);
        R->cb[0].zfar = R->casc[0].zfar;
        frustum_pts(R, 0.3f, R->casc[1].zfar, pts);
        smap_prepare(&R->cb[1], res1, R->L, pts, 8, s, 1, R->soup, R->soup_n / 3);
        R->cb[1].zfar = R->casc[1].zfar;
        R->BL = R->L;
        R->bprog = R->cb[0].valid && R->cb[1].valid ? 0 : -1;
    } else if (R->bprog >= 0 && R->bprog < BSLICES) {
        int k;
        for (k = 0; k < 2; k++) {
            smap* m = &R->cb[k];
            int r0 = m->res * R->bprog / BSLICES, r1 = m->res * (R->bprog + 1) / BSLICES, nb = s->nthreads, b;
            if (nb < 1) nb = 1;
            for (b = 0; b < nb && R->njobs < (int)(sizeof(R->jobs) / sizeof(R->jobs[0])); b++) {
                int y0 = r0 + (r1 - r0) * b / nb, y1 = r0 + (r1 - r0) * (b + 1) / nb;
                if (y0 >= y1) continue;
                R->jobs[R->njobs].m = m;
                R->jobs[R->njobs].y0 = y0;
                R->jobs[R->njobs].y1 = y1;
                R->njobs++;
            }
        }
        R->bprog++;
    } else if (R->bprog >= BSLICES) {
        R->bprog++;
    }
    if (R->bprog > BSLICES) {
        smap t;
        for (i = 0; i < 2; i++) {
            float sg[10];
            unsigned vsg = R->casc[i].vsig, ag = R->casc[i].age;
            memcpy(sg, R->casc[i].sig, sizeof(sg));
            t = R->casc[i];
            R->casc[i] = R->cb[i];
            R->cb[i] = t;
            memcpy(R->casc[i].sig, sg, sizeof(sg));
            R->casc[i].vsig = vsg;
            R->casc[i].age = ag;
        }
        R->SL = R->BL;
        R->casc[1].sig[6] = R->SL.x;
        R->casc[1].sig[7] = R->SL.y;
        R->casc[1].sig[8] = R->SL.z;
        R->shadow_gen++;
        R->lver++;
        R->bprog = -1;
    }
}

static void prepare_char_shadow(rctx* R)
{
    vr_scene* s = R->s;
    int i;
    R->chm.valid = 0;
    if (s->ch.present && !s->ch.hidden && R->csoup_n >= 3) {
        cfr root;
        v3 pts[2];
        vr_char_get_frame(s, &root);
        pts[0] = v3sub(root.p, v3make(4.5f, 4.5f, 4.5f));
        pts[1] = v3add(root.p, v3make(4.5f, 4.5f, 4.5f));
        {
            v3 au, av, box[8];
            float uc, vc;
            light_axes(R->L, &au, &av);
            uc = v3dot(root.p, au);
            vc = v3dot(root.p, av);
            for (i = 0; i < 8; i++)
                box[i] = v3add(v3add(v3scale(au, uc + ((i & 1) ? 4.5f : -4.5f)), v3scale(av, vc + ((i & 2) ? 4.5f : -4.5f))), v3scale(R->L, v3dot(root.p, R->L)));
            smap_prepare(&R->chm, R->quality >= 1 ? 384 : 192, R->L, box, 8, s, 0, R->csoup, R->csoup_n / 3);
        }
        (void)pts;
        if (R->chm.valid) add_jobs(R, &R->chm);
    }
}

static void stage_gb(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    if (index < R->ntiles) {
        gb_tile(R, index);
        return;
    }
    index -= R->ntiles;
    if (index < R->njobs) smap_band(R->jobs[index].m, R->jobs[index].y0, R->jobs[index].y1);
}

static float ssao_tab[16][8][2];
static int ssao_tab_ready;

static void ssao_init(void)
{
    int r, k;
    if (ssao_tab_ready) return;
    for (r = 0; r < 16; r++)
        for (k = 0; k < 8; k++) {
            float ang = (float)r * 0.3927f + (float)k * 2.39996f, fr = ((float)k + 0.5f) / 6.0f;
            ssao_tab[r][k][0] = cosf(ang) * fr;
            ssao_tab[r][k][1] = sinf(ang) * fr;
        }
    ssao_tab_ready = 1;
}

static void stage_ssao(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    const vr_camera* c = &R->s->cam;
    int y2, x2, k, y0 = index * 8, y1 = y0 + 8;
    const float radius = 2.5f, r2 = radius * radius;
    const int ns = 6;
    if (y1 > R->h2) y1 = R->h2;
    for (y2 = y0; y2 < y1; y2++) {
        for (x2 = 0; x2 < R->w2; x2++) {
            int x = x2 * AO_S + AO_S / 2, y = y2 * AO_S + AO_S / 2;
            size_t i;
            float iw, z, px, py, rp, occ = 0, rot, cnt = 0;
            v3 N, Nv, P;
            if (x >= R->w) x = R->w - 1;
            if (y >= R->h) y = R->h - 1;
            i = (size_t)y * (size_t)R->w + (size_t)x;
            iw = R->zb[i];
            if (iw <= 0) {
                R->ao[(size_t)y2 * (size_t)R->w2 + (size_t)x2] = 1.0f;
                continue;
            }
            z = 1.0f / iw;
            px = ((float)x + 0.5f - R->hw) / R->focal;
            py = -((float)y + 0.5f - R->hh) / R->focal;
            P = v3make(px * z, py * z, z);
            N = unpack_nrm(R->gn[i]);
            Nv = v3make(v3dot(N, c->right), v3dot(N, c->up), v3dot(N, c->fwd));
            rp = radius * R->focal / z;
            if (rp > 90.0f) rp = 90.0f;
            if (rp < 3.0f) {
                R->ao[(size_t)y2 * (size_t)R->w2 + (size_t)x2] = 1.0f;
                continue;
            }
            rot = (float)((x2 & 3) * 4 + (y2 & 3));
            for (k = 0; k < ns; k++) {
                const float* tb = ssao_tab[(int)rot][k];
                int sx = x + (int)(tb[0] * rp), sy = y + (int)(tb[1] * rp);
                float siw, sz, vn, d2;
                v3 S, vv;
                if (sx < 0 || sy < 0 || sx >= R->w || sy >= R->h) continue;
                siw = R->zb[(size_t)sy * (size_t)R->w + (size_t)sx];
                cnt += 1.0f;
                if (siw <= 0) continue;
                sz = 1.0f / siw;
                S = v3make(((float)sx + 0.5f - R->hw) / R->focal * sz, -((float)sy + 0.5f - R->hh) / R->focal * sz, sz);
                vv = v3sub(S, P);
                d2 = v3dot(vv, vv);
                if (d2 > r2) continue;
                vn = v3dot(vv, Nv) - 0.03f * z;
                if (vn > 0) occ += vn / (d2 + 0.05f) * (1.0f - d2 / r2);
            }
            occ = cnt > 0 ? 1.0f - 1.4f * occ / cnt : 1.0f;
            if (occ < 0) occ = 0;
            R->ao[(size_t)y2 * (size_t)R->w2 + (size_t)x2] = occ;
        }
    }
}

static void stage_blur(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    int y2, x2, y0 = index * 8, y1 = y0 + 8;
    if (y1 > R->h2) y1 = R->h2;
    for (y2 = y0; y2 < y1; y2++) {
        for (x2 = 0; x2 < R->w2; x2++) {
            int xx = x2 * AO_S + AO_S / 2 < R->w ? x2 * AO_S + AO_S / 2 : R->w - 1, yy = y2 * AO_S + AO_S / 2 < R->h ? y2 * AO_S + AO_S / 2 : R->h - 1;
            float zc = R->zb[(size_t)yy * (size_t)R->w + (size_t)xx], sum = 0, wsum = 0;
            int dx, dy;
            for (dy = -1; dy <= 2; dy++) {
                int sy = y2 + dy;
                if (sy < 0 || sy >= R->h2) continue;
                for (dx = -1; dx <= 2; dx++) {
                    int sx = x2 + dx, fx, fy;
                    float zs;
                    if (sx < 0 || sx >= R->w2) continue;
                    fx = sx * AO_S + AO_S / 2 < R->w ? sx * AO_S + AO_S / 2 : R->w - 1;
                    fy = sy * AO_S + AO_S / 2 < R->h ? sy * AO_S + AO_S / 2 : R->h - 1;
                    zs = R->zb[(size_t)fy * (size_t)R->w + (size_t)fx];
                    if (fabsf(zs - zc) > zc * 0.08f) continue;
                    sum += R->ao[(size_t)sy * (size_t)R->w2 + (size_t)sx];
                    wsum += 1.0f;
                }
            }
            R->aot[(size_t)y2 * (size_t)R->w2 + (size_t)x2] = wsum > 0 ? sum / wsum : 1.0f;
        }
    }
}

#define TPX (TILE * TILE)

static void tonemap_tile(const rctx* R, const float* th, int x0, int y0, int x1, int y1)
{
    static const float bayer[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
    int y, x, k;
    float ia = 2.0f / (float)(R->w > R->h ? R->w : R->h);
    f4 one = f4_set1(1.0f), lanef = f4_setr(0, 1, 2, 3);
    for (y = y0; y <= y1; y++) {
        size_t off = (size_t)(y - y0) * TILE;
        uint32_t* dst = R->ldr + (size_t)y * (size_t)R->w;
        float vy = ((float)y - R->hh) * ia;
        f4 vy2 = f4_set1(vy * vy);
        f4 dth = f4_setr(bayer[(y & 3) * 4 + (x0 & 3)], bayer[(y & 3) * 4 + ((x0 + 1) & 3)], bayer[(y & 3) * 4 + ((x0 + 2) & 3)], bayer[(y & 3) * 4 + ((x0 + 3) & 3)]);
        dth = f4_sub(f4_mul(f4_add(dth, f4_set1(0.5f)), f4_set1(1.0f / 16.0f)), f4_set1(0.5f));
        for (x = x0; x <= x1; x += 4) {
            f4 vx = f4_mul(f4_sub(f4_add(f4_set1((float)x), lanef), f4_set1(R->hw)), f4_set1(ia));
            f4 vig = f4_max(f4_sub(one, f4_mul(f4_set1(0.22f), f4_add(f4_mul(vx, vx), vy2))), f4_set1(0.5f));
            float q[3][4];
            uint32_t px[4];
            int n = x1 - x + 1;
            vig = f4_mul(vig, f4_set1(R->exposure));
            for (k = 0; k < 3; k++) {
                f4 v = f4_max(f4_mul(f4_load(th + k * TPX + off + (size_t)(x - x0)), vig), f4_set1(0.0f));
                f4 s1, s2, s3;
                v = f4_div(f4_mul(v, f4_add(f4_mul(v, f4_set1(2.51f)), f4_set1(0.03f))), f4_add(f4_mul(v, f4_add(f4_mul(v, f4_set1(2.43f)), f4_set1(0.59f))), f4_set1(0.14f)));
                v = f4_min(v, one);
                s1 = f4_sqrt(v);
                s2 = f4_sqrt(s1);
                s3 = f4_sqrt(s2);
                v = f4_add(f4_add(f4_mul(s1, f4_set1(0.585122381f)), f4_mul(s2, f4_set1(0.783140355f))), f4_mul(s3, f4_set1(-0.368262736f)));
                f4_store(q[k], f4_mul(f4_max(v, f4_set1(0.0f)), f4_set1(255.0f)));
            }
            {
                f4 r = f4_add(f4_load(q[0]), dth), g = f4_add(f4_load(q[1]), dth), b = f4_add(f4_load(q[2]), dth);
                f4 lo = f4_set1(0.0f), hi = f4_set1(255.0f);
                i4 ri, gi, bi, li;
                r = f4_min(f4_max(r, lo), hi);
                g = f4_min(f4_max(g, lo), hi);
                b = f4_min(f4_max(b, lo), hi);
                ri = f4_to_i4(r);
                gi = f4_to_i4(g);
                bi = f4_to_i4(b);
                if (R->fxaa_on) li = f4_to_i4(f4_add(f4_add(f4_mul(r, f4_set1(0.299f)), f4_mul(g, f4_set1(0.587f))), f4_mul(b, f4_set1(0.114f))));
                else li = i4_set1(255);
                i4_store(px, i4_or(i4_or(i4_sll(li, 24), i4_sll(ri, 16)), i4_or(i4_sll(gi, 8), bi)));
            }
            if (n > 4) n = 4;
            memcpy(dst + x, px, sizeof(uint32_t) * (size_t)n);
        }
    }
}

static f4 f4_dot3(f4 ax, f4 ay, f4 az, f4 bx, f4 by, f4 bz)
{
    return f4_add(f4_add(f4_mul(ax, bx), f4_mul(ay, by)), f4_mul(az, bz));
}

static int char_near(const rctx* R, int tx, int ty)
{
    int dx, dy;
    for (dy = -1; dy <= 1; dy++)
        for (dx = -1; dx <= 1; dx++) {
            int nx = tx + dx, ny = ty + dy;
            if (nx < 0 || ny < 0 || nx >= R->tw || ny >= R->th) continue;
            if (R->tcm[ny * R->tw + nx] || R->tcp[ny * R->tw + nx]) return 1;
        }
    return 0;
}

static void stage_cmark(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    const vr_camera* c = &R->s->cam;
    const smap* m = &R->chm;
    int tx = index % R->tw, ty = index / R->tw;
    int x0 = tx * TILE, y0 = ty * TILE, x1 = x0 + TILE - 1, y1 = y0 + TILE - 1, x, y, hit = 0;
    R->tcp[index] = R->tcm[index];
    R->tcm[index] = 0;
    if (!m->valid || x1 < R->crb[0] || x0 > R->crb[2] || y1 < R->crb[1] || y0 > R->crb[3]) return;
    if (x1 > R->w - 1) x1 = R->w - 1;
    if (y1 > R->h - 1) y1 = R->h - 1;
    for (y = y0; y <= y1 + 3 && !hit; y += 4) {
        int yy = y > y1 ? y1 : y;
        float ny = -((float)yy + 0.5f - R->hh) / R->focal;
        for (x = x0; x <= x1 + 3; x += 4) {
            int xx = x > x1 ? x1 : x, iu, iv;
            float iw = R->zb[(size_t)yy * (size_t)R->w + (size_t)xx], nx, z, u, v;
            v3 p;
            if (!(iw > 0.0f)) continue;
            nx = ((float)xx + 0.5f - R->hw) / R->focal;
            z = 1.0f / iw;
            p = v3add(c->eye, v3scale(v3add(c->fwd, v3add(v3scale(c->right, nx), v3scale(c->up, ny))), z));
            u = (v3dot(p, m->au) - m->u0) * m->scale;
            v = (v3dot(p, m->av) - m->v0) * m->scale;
            if (!(u >= 0.0f && v >= 0.0f && u < (float)m->res && v < (float)m->res)) continue;
            iu = (int)u;
            iv = (int)v;
            if (m->d[(size_t)iv * (size_t)m->res + (size_t)iu] > -1e29f) {
                hit = 1;
                break;
            }
        }
    }
    R->tcm[index] = (unsigned char)hit;
}

static void stage_light(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    vr_scene* s = R->s;
    const vr_camera* c = &s->cam;
    int tx = index % R->tw, ty = index / R->tw;
    int x0 = tx * TILE, y0 = ty * TILE;
    int x1 = x0 + TILE - 1, y1 = y0 + TILE - 1;
    int x, y, i, lane, k, tsh_ok = 0;
    float th[TPX * 3];
    float ssz = R->s->place.lighting.sun_size > 0.0f ? R->s->place.lighting.sun_size : 21.0f;
    float sun_core = cosf(ssz * 0.075f * 0.0174533f), sun_edge = cosf(ssz * 0.1f * 0.0174533f);
    float halo_k = 1.0f / (ssz * 0.16f * 0.0174533f), halo_end = ssz * 1.1f * 0.0174533f, cos_out = cosf(halo_end);
    float warm = R->tsun.y < 0.35f ? (0.35f - R->tsun.y) / 0.35f : 0.0f;
    float hr = R->sun.x * 0.6f + 0.55f, hg = R->sun.y * 0.55f + 0.42f - warm * 0.12f, hb = R->sun.z * 0.5f + 0.25f - warm * 0.2f;
    const float nk = 1.0f / 511.5f, ck = 1.0f / 255.0f;
    f4 zero = f4_set1(0.0f), one = f4_set1(1.0f), half = f4_set1(0.5f);
    f4 Lx = f4_set1(R->L.x), Ly = f4_set1(R->L.y), Lz = f4_set1(R->L.z);
    i4 m10 = i4_set1(1023), m8 = i4_set1(255);
    if (x1 > R->w - 1) x1 = R->w - 1;
    if (y1 > R->h - 1) y1 = R->h - 1;
    {
        uint64_t hh = R->ghash[index] ^ R->gsig;
        if (R->tsky[index] && R->night > 0.01f) hh ^= (uint64_t)(int64_t)(R->twk * 1000.0f) * 0x9e3779b97f4a7c15ULL;
        if (R->ssao_on) {
            int ay;
            for (ay = y0 >> AO_SHIFT; ay <= (y1 >> AO_SHIFT); ay++)
                hh = hmix(hh, R->aot + (size_t)ay * (size_t)R->w2 + (size_t)(x0 >> AO_SHIFT), (size_t)((x1 >> AO_SHIFT) - (x0 >> AO_SHIFT) + 1));
        }
        if (R->trans.cnt && R->trans.ntiles == R->ntiles) {
            const tbuf* b = &R->trans;
            for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
                hh = hmix(hh, &b->t[b->idx[i]], offsetof(rtri, tex) / 4);
        }
        if (R->cache_ok && hh == R->thash[index] && !char_near(R, tx, ty) && (R->tlv[index] == R->lver || ((unsigned)index + R->frame_no) % 8u != 0u)) {
            R->tdirty[index] = 0;
            return;
        }
        tsh_ok = R->sh_ok && R->thash[index] == hh && R->tsg[index] == R->shadow_gen;
        R->thash[index] = hh;
        R->tdirty[index] = 1;
        R->tlv[index] = R->lver;
        R->tsg[index] = R->shadow_gen;
    }
    for (y = y0; y <= y1; y++) {
        float ny = -((float)y + 0.5f - R->hh) / R->focal;
        v3 base = v3add(c->fwd, v3scale(c->up, ny));
        size_t row = (size_t)y * (size_t)R->w;
        size_t toff = (size_t)(y - y0) * TILE;
        for (x = x0; x <= x1; x += 4) {
            f4 nxv = f4_mul(f4_sub(f4_add(f4_set1((float)x + 0.5f), f4_setr(0, 1, 2, 3)), f4_set1(R->hw)), f4_set1(1.0f / R->focal));
            f4 dx = f4_add(f4_set1(base.x), f4_mul(nxv, f4_set1(c->right.x)));
            f4 dy = f4_add(f4_set1(base.y), f4_mul(nxv, f4_set1(c->right.y)));
            f4 dz = f4_add(f4_set1(base.z), f4_mul(nxv, f4_set1(c->right.z)));
            f4 dl = f4_sqrt(f4_dot3(dx, dy, dz, dx, dy, dz)), idl = f4_div(one, dl);
            f4 iw = f4_load(R->zb + row + x);
            i4 geo = f4_cmpgt(iw, zero);
            int gm = i4_lane_mask(geo), nlane = x1 - x + 1;
            float o[3][4], dyl[4];
            if (nlane > 4) nlane = 4;
            f4_store(dyl, f4_mul(dy, idl));
            if (gm != 15) {
                float dxa[4], dza[4], sr[4], sg[4], sb[4];
                sky4(R, f4_mul(dy, idl), sr, sg, sb);
                f4_store(dxa, f4_mul(dx, idl));
                f4_store(dza, f4_mul(dz, idl));
                for (lane = 0; lane < 4; lane++) {
                    float cs;
                    if (gm & (1 << lane)) continue;
                    o[0][lane] = sr[lane];
                    o[1][lane] = sg[lane];
                    o[2][lane] = sb[lane];
                    if (R->night > 0.0f || R->moond.y > 0.0f) {
                        float c3[3];
                        c3[0] = o[0][lane];
                        c3[1] = o[1][lane];
                        c3[2] = o[2][lane];
                        night_sky(R, v3make(dxa[lane], dyl[lane], dza[lane]), c3);
                        o[0][lane] = c3[0];
                        o[1][lane] = c3[1];
                        o[2][lane] = c3[2];
                    }
                    cs = dxa[lane] * R->tsun.x + dyl[lane] * R->tsun.y + dza[lane] * R->tsun.z;
                    if (cs > cos_out && R->tsun.y > -0.03f) {
                        float ang = sqrtf(fmaxf(2.0f * (1.0f - cs), 0.0f));
                        float halo = (expf(-ang * halo_k) * 0.85f + expf(-ang * halo_k * 0.35f) * 0.12f) * (1.0f - smoothstepf(halo_end * 0.55f, halo_end, ang));
                        float vis = R->tsun.y < 0.0f ? 1.0f + R->tsun.y / 0.03f : 1.0f;
                        float kk;
                        if (hb < 0) hb = 0;
                        o[0][lane] += hr * halo * vis;
                        o[1][lane] += hg * halo * vis;
                        o[2][lane] += hb * halo * vis;
                        if (cs > sun_edge) {
                            kk = cs >= sun_core ? 1.0f : (cs - sun_edge) / (sun_core - sun_edge);
                            kk *= vis;
                            o[0][lane] += (R->sun.x * 1.6f + 1.25f - o[0][lane]) * kk;
                            o[1][lane] += (R->sun.y * 1.6f + 1.15f - warm * 0.1f - o[1][lane]) * kk;
                            o[2][lane] += (R->sun.z * 1.4f + 0.95f - warm * 0.25f - o[2][lane]) * kk;
                        }
                    }
                }
            }
            if (gm) {
                f4 z = f4_div(one, f4_max(iw, f4_set1(1e-20f)));
                f4 px = f4_add(f4_set1(c->eye.x), f4_mul(dx, z));
                f4 py = f4_add(f4_set1(c->eye.y), f4_mul(dy, z));
                f4 pz = f4_add(f4_set1(c->eye.z), f4_mul(dz, z));
                i4 gn = i4_load(R->gn + row + x), ga = i4_load(R->gal + row + x);
                f4 nx = f4_sub(f4_mul(i4_to_f4(i4_and(gn, m10)), f4_set1(nk)), one);
                f4 nyv = f4_sub(f4_mul(i4_to_f4(i4_and(i4_srl(gn, 10), m10)), f4_set1(nk)), one);
                f4 nz = f4_sub(f4_mul(i4_to_f4(i4_and(i4_srl(gn, 20), m10)), f4_set1(nk)), one);
                f4 ar = f4_mul(i4_to_f4(i4_and(i4_srl(ga, 16), m8)), f4_set1(ck));
                f4 ag = f4_mul(i4_to_f4(i4_and(i4_srl(ga, 8), m8)), f4_set1(ck));
                f4 ab = f4_mul(i4_to_f4(i4_and(ga, m8)), f4_set1(ck));
                f4 vx = f4_sub(zero, f4_mul(dx, idl)), vy = f4_sub(zero, f4_mul(dy, idl)), vz = f4_sub(zero, f4_mul(dz, idl));
                f4 ndl = f4_dot3(nx, nyv, nz, Lx, Ly, Lz), ndv = f4_max(f4_dot3(nx, nyv, nz, vx, vy, vz), zero);
                float ks[4], shn[4], met[4], env[4], emi[4], f0[4], fogm[4], sh[4], aov[4], ndla[4], zz[4];
                int mats[4], kmax = 0, anyenv = 0, anyem = 0, anyspec = 0, uniform;
                uint32_t gaa[4];
                float pa[4], pb[4], pc[4], na[4], nb[4], nc[4];
                f4 ksv, metv, envv, f0v, sha, kd, t, ambr, ambg, ambb, cr, cg, cb, dirv, aov4;
                i4_store(gaa, ga);
                f4_store(ndla, ndl);
                f4_store(zz, z);
                ar = f4_mul(ar, ar);
                ag = f4_mul(ag, ag);
                ab = f4_mul(ab, ab);
                f4_store(pa, px);
                f4_store(pb, py);
                f4_store(pc, pz);
                f4_store(na, nx);
                f4_store(nb, nyv);
                f4_store(nc, nz);
                uniform = (gaa[0] >> 24) == (gaa[1] >> 24) && (gaa[0] >> 24) == (gaa[2] >> 24) && (gaa[0] >> 24) == (gaa[3] >> 24);
                for (lane = 0; lane < 4; lane++) {
                    int mc = (gm & (1 << lane)) ? (int)(gaa[lane] >> 24) : M_PLASTIC;
                    const vr_mat* m;
                    if (mc >= M_COUNT) mc = M_PLASTIC;
                    if (uniform && lane > 0) mc = mats[0];
                    m = &mat_table[mc];
                    mats[lane] = mc;
                    ks[lane] = m->ks;
                    shn[lane] = (float)m->shin;
                    if (m->shin > kmax && m->ks > 0) kmax = m->shin;
                    met[lane] = m->metal;
                    env[lane] = m->env;
                    emi[lane] = m->emissive;
                    f0[lane] = m->f0;
                    fogm[lane] = m->fogmul;
                    if (m->env > 0) anyenv = 1;
                    if (m->emissive > 0) anyem = 1;
                    if (m->ks > 0 && R->spec_on) anyspec = 1;
                    aov[lane] = R->ssao_on ? R->aot[(size_t)(y >> AO_SHIFT) * (size_t)R->w2 + (size_t)((x + lane) >> AO_SHIFT)] : 1.0f;
                    sh[lane] = R->shadows_on ? 0.0f : 1.0f;
                    if (R->shadows_on && (gm & (1 << lane)) && ndla[lane] > 0) {
                        size_t pi = row + (size_t)x + (size_t)lane;
                        float iwl = 1.0f / zz[lane], sc;
                        v3 pp = v3make(pa[lane], pb[lane], pc[lane]), pn = v3make(na[lane], nb[lane], nc[lane]);
                        if (tsh_ok && R->shz[pi] == iwl) {
                            sc = R->shc[pi];
                        } else {
                            float r = -1.0f;
                            if (zz[lane] < R->casc[0].zfar) r = smap_look(&R->casc[0], pp, pn, R->pcf_on);
                            if (r < 0) r = smap_look(&R->casc[1], pp, pn, R->pcf_on);
                            sc = r >= 0 ? r : 1.0f;
                            R->shc[pi] = sc;
                            R->shz[pi] = iwl;
                        }
                        if (R->chm.valid && sc > 0) {
                            float r = smap_look(&R->chm, pp, pn, R->pcf_on);
                            if (r >= 0 && r < sc) sc = r;
                        }
                        sh[lane] = sc;
                    }
                    if (m->noise > 0 && (gm & (1 << lane))) {
                        float kk, ra[4], rg[4], rb[4];
                        v3 p;
                        p = v3make(pa[lane], pb[lane], pc[lane]);
                        kk = vnoise(v3scale(p, m->nfreq)) * 0.65f + vnoise(v3scale(p, m->nfreq * 4.1f)) * 0.35f;
                        kk = 1.0f + m->noise * noise_mul(R, mc) * (kk * 2.0f - 1.0f) + blade_noise(R, mc, p);
                        f4_store(ra, ar);
                        f4_store(rg, ag);
                        f4_store(rb, ab);
                        ra[lane] *= kk;
                        rg[lane] *= kk;
                        rb[lane] *= kk;
                        ar = f4_load(ra);
                        ag = f4_load(rg);
                        ab = f4_load(rb);
                    }
                }
                ksv = f4_load(ks);
                metv = f4_load(met);
                envv = f4_load(env);
                f0v = f4_load(f0);
                sha = f4_load(sh);
                aov4 = f4_load(aov);
                dirv = f4_mul(f4_max(ndl, zero), sha);
                kd = f4_sub(one, metv);
                t = f4_add(f4_mul(nyv, half), half);
                ambr = f4_mul(f4_add(f4_set1(R->amb_down.x), f4_mul(t, f4_set1(R->amb_up.x - R->amb_down.x))), aov4);
                ambg = f4_mul(f4_add(f4_set1(R->amb_down.y), f4_mul(t, f4_set1(R->amb_up.y - R->amb_down.y))), aov4);
                ambb = f4_mul(f4_add(f4_set1(R->amb_down.z), f4_mul(t, f4_set1(R->amb_up.z - R->amb_down.z))), aov4);
                {
                    f4 ka = f4_add(kd, f4_mul(metv, f4_set1(0.3f))), dk = f4_mul(dirv, kd);
                    cr = f4_mul(ar, f4_add(f4_mul(f4_set1(R->sun.x), dk), f4_mul(ambr, ka)));
                    cg = f4_mul(ag, f4_add(f4_mul(f4_set1(R->sun.y), dk), f4_mul(ambg, ka)));
                    cb = f4_mul(ab, f4_add(f4_mul(f4_set1(R->sun.z), dk), f4_mul(ambb, ka)));
                }
                if (anyspec && i4_any(f4_cmpgt(dirv, zero))) {
                    f4 hx = f4_add(Lx, vx), hy = f4_add(Ly, vy), hz = f4_add(Lz, vz);
                    f4 ih = f4_div(one, f4_sqrt(f4_max(f4_dot3(hx, hy, hz, hx, hy, hz), f4_set1(1e-12f))));
                    f4 ndh = f4_max(f4_mul(f4_dot3(nx, nyv, nz, hx, hy, hz), ih), zero);
                    f4 vh = f4_max(f4_mul(f4_dot3(vx, vy, vz, hx, hy, hz), ih), zero);
                    f4 shv = f4_load(shn), pw = ndh, fr, sp, fw, x2;
                    float shf[4];
                    for (k = 0; k < kmax; k++) pw = f4_select(f4_cmpgt(shv, f4_set1((float)k)), f4_mul(pw, pw), pw);
                    for (lane = 0; lane < 4; lane++) shf[lane] = (float)(1 << (int)shn[lane]) + 8.0f;
                    sp = f4_mul(f4_mul(f4_mul(pw, f4_load(shf)), f4_set1(0.04f)), f4_mul(ksv, dirv));
                    fr = f4_sub(one, vh);
                    x2 = f4_mul(fr, fr);
                    fr = f4_mul(f4_mul(x2, x2), fr);
                    fw = f4_mul(f4_add(f4_mul(f4_sub(one, f0v), fr), f0v), kd);
                    {
                        f4 m3 = f4_mul(metv, f4_set1(0.3f));
                        f4 sr = f4_add(fw, f4_mul(m3, f4_add(ar, f4_mul(f4_sub(one, ar), fr))));
                        f4 sg = f4_add(fw, f4_mul(m3, f4_add(ag, f4_mul(f4_sub(one, ag), fr))));
                        f4 sb = f4_add(fw, f4_mul(m3, f4_add(ab, f4_mul(f4_sub(one, ab), fr))));
                        cr = f4_add(cr, f4_mul(f4_mul(sp, sr), f4_set1(R->sun.x)));
                        cg = f4_add(cg, f4_mul(f4_mul(sp, sg), f4_set1(R->sun.y)));
                        cb = f4_add(cb, f4_mul(f4_mul(sp, sb), f4_set1(R->sun.z)));
                    }
                }
                if (anyenv) {
                    f4 ry = f4_sub(f4_mul(f4_mul(f4_set1(2.0f), ndv), nyv), vy);
                    f4 fe = f4_sub(one, ndv), x2 = f4_mul(fe, fe);
                    float rya[4], er[4], eg[4], eb[4];
                    fe = f4_mul(f4_mul(x2, x2), fe);
                    fe = f4_add(f4_mul(f4_sub(one, f0v), fe), f0v);
                    fe = f4_add(f4_mul(fe, kd), metv);
                    fe = f4_mul(f4_mul(fe, envv), aov4);
                    f4_store(rya, ry);
                    for (lane = 0; lane < 4; lane++) {
                        float sk[3];
                        if (env[lane] <= 0) {
                            er[lane] = eg[lane] = eb[lane] = 0;
                            continue;
                        }
                        if (rya[lane] < 0) {
                            sk[0] = R->amb_down.x;
                            sk[1] = R->amb_down.y;
                            sk[2] = R->amb_down.z;
                        } else {
                            sky_at(R, rya[lane], sk);
                        }
                        er[lane] = sk[0];
                        eg[lane] = sk[1];
                        eb[lane] = sk[2];
                    }
                    {
                        f4 tr = f4_add(kd, f4_mul(metv, ar)), tg = f4_add(kd, f4_mul(metv, ag)), tb = f4_add(kd, f4_mul(metv, ab));
                        cr = f4_add(cr, f4_mul(f4_mul(f4_load(er), fe), tr));
                        cg = f4_add(cg, f4_mul(f4_mul(f4_load(eg), fe), tg));
                        cb = f4_add(cb, f4_mul(f4_mul(f4_load(eb), fe), tb));
                    }
                }
                if (anyem) {
                    f4 em = f4_load(emi);
                    i4 full = f4_cmpgt(em, f4_set1(0.99f));
                    cr = f4_select(full, f4_mul(ar, f4_set1(1.6f)), f4_add(cr, f4_mul(ar, em)));
                    cg = f4_select(full, f4_mul(ag, f4_set1(1.6f)), f4_add(cg, f4_mul(ag, em)));
                    cb = f4_select(full, f4_mul(ab, f4_set1(1.6f)), f4_add(cb, f4_mul(ab, em)));
                }
                {
                    f4 dist = f4_mul(z, dl), xf = f4_mul(dist, f4_set1(R->fog_k)), f;
                    float fa[4], cra[4], cga[4], cba[4];
                    f = f4_sub(one, f4_div(one, f4_add(f4_add(one, xf), f4_mul(f4_mul(xf, xf), f4_add(half, f4_mul(xf, f4_set1(0.1667f)))))));
                    f = f4_mul(f4_mul(f, f4_set1(R->fog_max)), f4_load(fogm));
                    if (R->fog_inv > 0) {
                        f4 lin = f4_min(f4_max(f4_mul(f4_sub(dist, f4_set1(R->fog_start)), f4_set1(R->fog_inv)), zero), one);
                        f = f4_max(f, f4_mul(lin, f4_load(fogm)));
                    }
                    f4_store(fa, f);
                    f4_store(cra, cr);
                    f4_store(cga, cg);
                    f4_store(cba, cb);
                    {
                        float fr4[4], fg4[4], fb4[4];
                        if (R->fog_inv <= 0) sky4(R, f4_load(dyl), fr4, fg4, fb4);
                    for (lane = 0; lane < 4; lane++) {
                        float sk[3];
                        if (!(gm & (1 << lane))) continue;
                        if (fa[lane] > 0.001f) {
                            if (R->fog_inv > 0) {
                                sk[0] = R->fogc.x;
                                sk[1] = R->fogc.y;
                                sk[2] = R->fogc.z;
                            } else {
                                sk[0] = fr4[lane];
                                sk[1] = fg4[lane];
                                sk[2] = fb4[lane];
                            }
                            cra[lane] += (sk[0] - cra[lane]) * fa[lane];
                            cga[lane] += (sk[1] - cga[lane]) * fa[lane];
                            cba[lane] += (sk[2] - cba[lane]) * fa[lane];
                        }
                        o[0][lane] = cra[lane];
                        o[1][lane] = cga[lane];
                        o[2][lane] = cba[lane];
                    }
                    }
                }
            }
            for (k = 0; k < 3; k++) {
                float* dst = th + (size_t)k * TPX + toff + (size_t)(x - x0);
                if (nlane == 4) f4_store(dst, f4_load(o[k]));
                else memcpy(dst, o[k], sizeof(float) * (size_t)nlane);
            }
        }
    }
    if (R->trans.cnt && R->trans.ntiles == R->ntiles) {
        const tbuf* b = &R->trans;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_trans(R, &b->t[b->idx[i]], x0, y0, x1, y1, th);
    }
    tonemap_tile(R, th, x0, y0, x1, y1);
}

static inline float luma_at(const rctx* R, int x, int y)
{
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x >= R->w) x = R->w - 1;
    if (y >= R->h) y = R->h - 1;
    return (float)(R->ldr[(size_t)y * (size_t)R->w + (size_t)x] >> 24) * (1.0f / 255.0f);
}

static void ldr_sample(const rctx* R, float fx, float fy, float* o)
{
    int x0, y0, x1, y1, k;
    float tx, ty;
    uint32_t p00, p10, p01, p11;
    fx -= 0.5f;
    fy -= 0.5f;
    if (fx < 0) fx = 0;
    if (fy < 0) fy = 0;
    if (fx > (float)(R->w - 1)) fx = (float)(R->w - 1);
    if (fy > (float)(R->h - 1)) fy = (float)(R->h - 1);
    x0 = (int)fx;
    y0 = (int)fy;
    x1 = x0 + 1 < R->w ? x0 + 1 : x0;
    y1 = y0 + 1 < R->h ? y0 + 1 : y0;
    tx = fx - (float)x0;
    ty = fy - (float)y0;
    p00 = R->ldr[(size_t)y0 * (size_t)R->w + (size_t)x0];
    p10 = R->ldr[(size_t)y0 * (size_t)R->w + (size_t)x1];
    p01 = R->ldr[(size_t)y1 * (size_t)R->w + (size_t)x0];
    p11 = R->ldr[(size_t)y1 * (size_t)R->w + (size_t)x1];
    for (k = 0; k < 3; k++) {
        int sh = 16 - 8 * k;
        float a = (float)((p00 >> sh) & 255), b = (float)((p10 >> sh) & 255), c = (float)((p01 >> sh) & 255), d = (float)((p11 >> sh) & 255);
        o[k] = (a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty;
    }
}

static void fxaa_tile(const rctx* R, int x0, int y0, int x1, int y1)
{
    int y, x;
    for (y = y0; y <= y1; y++) {
        uint32_t* dst = R->fx + (size_t)y * (size_t)R->w;
        const uint32_t* src = R->ldr + (size_t)y * (size_t)R->w;
        const uint32_t* up = R->ldr + (size_t)(y > 0 ? y - 1 : y) * (size_t)R->w;
        const uint32_t* dn = R->ldr + (size_t)(y < R->h - 1 ? y + 1 : y) * (size_t)R->w;
        for (x = x0; x <= x1; x++) {
            if (x > 0 && x < R->w - 1) {
                uint32_t c = src[x] >> 24, mxl = c, mnl = c, t;
                t = up[x] >> 24; if (t > mxl) mxl = t; if (t < mnl) mnl = t;
                t = dn[x] >> 24; if (t > mxl) mxl = t; if (t < mnl) mnl = t;
                t = src[x - 1] >> 24; if (t > mxl) mxl = t; if (t < mnl) mnl = t;
                t = src[x + 1] >> 24; if (t > mxl) mxl = t; if (t < mnl) mnl = t;
                if ((mxl - mnl) * 8 < (mxl > 128 ? mxl : 128)) {
                    dst[x] = src[x] | 0xff000000u;
                    continue;
                }
            }
            {
                float lm = (float)(src[x] >> 24) * (1.0f / 255.0f);
                float ln = luma_at(R, x, y - 1), ls = luma_at(R, x, y + 1), le = luma_at(R, x + 1, y), lw = luma_at(R, x - 1, y);
                float mn = lm, mx = lm, lnw, lne, lsw, lse, dx, dy, red, rcp, a[3], b[3], c[3], d[3], lb;
                float cx = (float)x + 0.5f, cy = (float)y + 0.5f;
                if (ln < mn) mn = ln;
                if (ls < mn) mn = ls;
                if (le < mn) mn = le;
                if (lw < mn) mn = lw;
                if (ln > mx) mx = ln;
                if (ls > mx) mx = ls;
                if (le > mx) mx = le;
                if (lw > mx) mx = lw;
                if (mx - mn < (0.0625f > mx * 0.125f ? 0.0625f : mx * 0.125f)) {
                    dst[x] = src[x] | 0xff000000u;
                    continue;
                }
                lnw = luma_at(R, x - 1, y - 1);
                lne = luma_at(R, x + 1, y - 1);
                lsw = luma_at(R, x - 1, y + 1);
                lse = luma_at(R, x + 1, y + 1);
                dx = -((lnw + lne) - (lsw + lse));
                dy = (lnw + lsw) - (lne + lse);
                red = (lnw + lne + lsw + lse) * 0.25f * 0.125f;
                if (red < 1.0f / 128.0f) red = 1.0f / 128.0f;
                rcp = 1.0f / ((fabsf(dx) < fabsf(dy) ? fabsf(dx) : fabsf(dy)) + red);
                dx *= rcp;
                dy *= rcp;
                if (dx > 8) dx = 8;
                if (dx < -8) dx = -8;
                if (dy > 8) dy = 8;
                if (dy < -8) dy = -8;
                ldr_sample(R, cx + dx * (1.0f / 3.0f - 0.5f), cy + dy * (1.0f / 3.0f - 0.5f), a);
                ldr_sample(R, cx + dx * (2.0f / 3.0f - 0.5f), cy + dy * (2.0f / 3.0f - 0.5f), b);
                ldr_sample(R, cx - dx * 0.5f, cy - dy * 0.5f, c);
                ldr_sample(R, cx + dx * 0.5f, cy + dy * 0.5f, d);
                a[0] = (a[0] + b[0]) * 0.5f;
                a[1] = (a[1] + b[1]) * 0.5f;
                a[2] = (a[2] + b[2]) * 0.5f;
                b[0] = a[0] * 0.5f + (c[0] + d[0]) * 0.25f;
                b[1] = a[1] * 0.5f + (c[1] + d[1]) * 0.25f;
                b[2] = a[2] * 0.5f + (c[2] + d[2]) * 0.25f;
                lb = (b[0] * 0.299f + b[1] * 0.587f + b[2] * 0.114f) * (1.0f / 255.0f);
                if (lb < mn - 0.01f || lb > mx + 0.01f) {
                    b[0] = a[0];
                    b[1] = a[1];
                    b[2] = a[2];
                }
                dst[x] = 0xff000000u | ((uint32_t)(b[0] + 0.5f) << 16) | ((uint32_t)(b[1] + 0.5f) << 8) | (uint32_t)(b[2] + 0.5f);
            }
        }
    }
}

static void stage_out(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    int tx = index % R->tw, ty = index / R->tw;
    int x0 = tx * TILE, y0 = ty * TILE, x1 = x0 + TILE - 1, y1 = y0 + TILE - 1, y;
    const uint32_t* src = R->fxaa_on ? R->fx : R->ldr;
    if (x1 > R->w - 1) x1 = R->w - 1;
    if (y1 > R->h - 1) y1 = R->h - 1;
    if (R->fxaa_on) {
        int dx, dy, dirty = !R->fx_ok;
        for (dy = -1; dy <= 1 && !dirty; dy++)
            for (dx = -1; dx <= 1; dx++) {
                int nx = tx + dx, ny = ty + dy;
                if (nx < 0 || ny < 0 || nx >= R->tw || ny >= R->th) continue;
                if (R->tdirty[ny * R->tw + nx]) dirty = 1;
            }
        if (dirty) fxaa_tile(R, x0, y0, x1, y1);
    }
    for (y = y0; y <= y1; y++)
        memcpy((unsigned char*)R->out + (size_t)y * (size_t)R->stride + (size_t)x0 * 4, src + (size_t)y * (size_t)R->w + x0, sizeof(uint32_t) * (size_t)(x1 - x0 + 1));
}

static void chunk_job(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    vr_scene* s = R->s;
    int k;
    vr_chunk* ch;
    if (index == s->nchunks) {
        emit_character(R);
        tbuf_bin(&R->chr.op, R->ntiles, R->tw);
        return;
    }
    ch = &s->chunks[index];
    ch->op.n = 0;
    ch->tr.n = 0;
    for (k = ch->begin; k < ch->end; k++)
        emit_part(R, ch, &s->parts[s->order[k]]);
    tbuf_bin(&ch->op, R->ntiles, R->tw);
}

static void sort_order(int* idx, const float* keys, int n)
{
    while (n >= 24) {
        float pivot = keys[idx[n / 2]];
        int lo = 0, hi = n - 1;
        while (lo <= hi) {
            while (keys[idx[lo]] < pivot) lo++;
            while (keys[idx[hi]] > pivot) hi--;
            if (lo <= hi) {
                int t = idx[lo];
                idx[lo] = idx[hi];
                idx[hi] = t;
                lo++;
                hi--;
            }
        }
        if (hi + 1 < n - lo) {
            sort_order(idx, keys, hi + 1);
            idx += lo;
            n -= lo;
        } else {
            sort_order(idx + lo, keys, n - lo);
            n = hi + 1;
        }
    }
    {
        int i;
        for (i = 1; i < n; i++) {
            int v = idx[i], j = i - 1;
            while (j >= 0 && keys[v] < keys[idx[j]]) {
                idx[j + 1] = idx[j];
                j--;
            }
            idx[j + 1] = v;
        }
    }
}

static int tri_back_to_front(const void* a, const void* b)
{
    float ka = ((const rtri*)a)->key, kb = ((const rtri*)b)->key;
    return ka < kb ? 1 : (ka > kb ? -1 : 0);
}

static void smap_free(smap* m)
{
    free(m->d);
    free(m->proj);
    memset(m, 0, sizeof(*m));
}

void vr_raster_free(vr_scene* s)
{
    rctx* R = (rctx*)s->raster;
    int i;
    if (s->chunks) {
        for (i = 0; i < s->nchunks; i++) {
            tbuf_free(&s->chunks[i].op);
            tbuf_free(&s->chunks[i].tr);
            free(s->chunks[i].clip);
            free(s->chunks[i].wpos);
        }
        free(s->chunks);
        s->chunks = NULL;
        s->nchunks = 0;
    }
    if (R) {
        tbuf_free(&R->trans);
        tbuf_free(&R->chr.op);
        tbuf_free(&R->chr.tr);
        free(R->chr.clip);
        free(R->chr.wpos);
        free(R->zb);
        free(R->gal);
        free(R->gn);
        free(R->ldr);
        free(R->fx);
        free(R->shc);
        free(R->shz);
        free(R->ghash);
        free(R->thash);
        free(R->tdirty);
        free(R->tsky);
        free(R->tlv);
        free(R->tsg);
        free(R->tcm);
        free(R->tcp);
        free(R->cb[0].d);
        free(R->cb[0].proj);
        free(R->cb[1].d);
        free(R->cb[1].proj);
        free(R->ao);
        free(R->aot);
        free(R->soup);
        free(R->csoup);
        smap_free(&R->casc[0]);
        smap_free(&R->casc[1]);
        smap_free(&R->chm);
        free(R);
        s->raster = NULL;
    }
}

static int ensure_buffers(rctx* R)
{
    size_t n = (size_t)R->w * (size_t)R->h + 8, n2;
    R->w2 = (R->w + AO_S - 1) / AO_S;
    R->h2 = (R->h + AO_S - 1) / AO_S;
    n2 = (size_t)R->w2 * (size_t)R->h2 + 8;
    if (n > R->npx_cap) {
        free(R->zb);
        free(R->gal);
        free(R->gn);
        free(R->ldr);
        free(R->fx);
        R->zb = (float*)calloc(n, sizeof(float));
        R->gal = (uint32_t*)calloc(n, sizeof(uint32_t));
        R->gn = (uint32_t*)calloc(n, sizeof(uint32_t));
        R->ldr = (uint32_t*)calloc(n, sizeof(uint32_t));
        R->fx = (uint32_t*)calloc(n, sizeof(uint32_t));
        free(R->shc);
        free(R->shz);
        R->shc = (float*)calloc(n, sizeof(float));
        R->shz = (float*)calloc(n, sizeof(float));
        R->cache_ok = R->fx_ok = 0;
        if (!R->zb || !R->gal || !R->gn || !R->ldr || !R->fx || !R->shc || !R->shz) {
            R->npx_cap = 0;
            return 0;
        }
        R->npx_cap = n;
    }
    if (n2 > R->n2_cap) {
        free(R->ao);
        free(R->aot);
        R->ao = (float*)calloc(n2, sizeof(float));
        R->aot = (float*)calloc(n2, sizeof(float));
        if (!R->ao || !R->aot) {
            R->n2_cap = 0;
            return 0;
        }
        R->n2_cap = n2;
    }
    if (R->ntiles > R->tcap) {
        free(R->ghash);
        free(R->thash);
        free(R->tdirty);
        free(R->tsky);
        free(R->tlv);
        free(R->tsg);
        free(R->tcm);
        free(R->tcp);
        R->ghash = (uint64_t*)calloc((size_t)R->ntiles, sizeof(uint64_t));
        R->thash = (uint64_t*)calloc((size_t)R->ntiles, sizeof(uint64_t));
        R->tdirty = (unsigned char*)calloc((size_t)R->ntiles, 1);
        R->tsky = (unsigned char*)calloc((size_t)R->ntiles, 1);
        R->tlv = (unsigned*)calloc((size_t)R->ntiles, sizeof(unsigned));
        R->tsg = (unsigned*)calloc((size_t)R->ntiles, sizeof(unsigned));
        R->tcm = (unsigned char*)calloc((size_t)R->ntiles, 1);
        R->tcp = (unsigned char*)calloc((size_t)R->ntiles, 1);
        R->cache_ok = R->fx_ok = 0;
        if (!R->ghash || !R->thash || !R->tdirty || !R->tsky || !R->tlv || !R->tsg || !R->tcm || !R->tcp) {
            R->tcap = 0;
            return 0;
        }
        R->tcap = R->ntiles;
    }
    return 1;
}

int vr_render_frame(vr_scene* s, uint32_t* bgra, int w, int h, int stride)
{
    rctx* R = (rctx*)s->raster;
    int i, nvis = 0, c, per, total_tr;
    const vr_camera* cam = &s->cam;
    float tanh_, hwf, hhf, kx, ky;
    if (!R) {
        R = (rctx*)calloc(1, sizeof(rctx));
        if (!R) {
            vr_set_error("out of memory");
            return 0;
        }
        R->bprog = -1;
        s->raster = R;
    }
    if (!s->chunks) {
        s->nchunks = s->nthreads * 3;
        if (s->nchunks < 1) s->nchunks = 1;
        s->chunks = (vr_chunk*)calloc((size_t)s->nchunks, sizeof(vr_chunk));
        if (!s->chunks) {
            s->nchunks = 0;
            vr_set_error("out of memory");
            return 0;
        }
    }
    R->s = s;
    R->out = bgra;
    R->w = w;
    R->h = h;
    R->stride = stride;
    R->tw = (w + TILE - 1) / TILE;
    R->th = (h + TILE - 1) / TILE;
    R->ntiles = R->tw * R->th;
    if (w != R->lw || h != R->lh) {
        R->cache_ok = R->fx_ok = 0;
        R->lw = w;
        R->lh = h;
    }
    R->quality = s->quality < 0 ? 0 : (s->quality > 2 ? 2 : s->quality);
    R->ssao_on = s->opt_ssao >= 0 ? s->opt_ssao : R->quality >= 1;
    R->fxaa_on = s->opt_fxaa >= 0 ? s->opt_fxaa : R->quality >= 1;
    R->pcf_on = s->opt_pcf >= 0 ? s->opt_pcf : R->quality >= 1;
    R->shadows_on = s->opt_shadows;
    R->spec_on = s->opt_specular;
    R->tex_mul = s->opt_texture;
    R->grass_mul = s->opt_grass;
    R->draw_dist = s->opt_render_distance;
    if (R->opt_seen != s->opt_version) {
        R->opt_seen = s->opt_version;
        R->cache_ok = R->fx_ok = 0;
        R->light_init = 0;
    }
    if (!ensure_buffers(R)) {
        vr_set_error("out of memory");
        return 0;
    }
    tanh_ = tanf(cam->fov_deg * 0.5f * 3.14159265f / 180.0f);
    R->focal = (float)h * 0.5f / tanh_;
    R->hw = (float)w * 0.5f;
    R->hh = (float)h * 0.5f;
    if (!R->light_init || R->light_ver != s->light_version) {
        build_sky(R);
        R->lver++;
    }
    R->frame_no++;
    R->twk = (float)floor(s->time * 3.0) * 1.7f;
    ssao_init();
    hwf = R->hw;
    hhf = R->hh;
    kx = sqrtf(R->focal * R->focal + hwf * hwf);
    ky = sqrtf(R->focal * R->focal + hhf * hhf);
    for (i = 0; i < s->nparts; i++) {
        vr_rpart* rp = &s->parts[i];
        v3 d;
        float xv, yv, zv, r;
        if (rp->hidden || rp->tpl < 0) continue;
        d = v3sub(rp->center, cam->eye);
        zv = v3dot(d, cam->fwd);
        r = rp->radius;
        if (rp->blades && (s->opt_grass_max <= 0.0f || v3len(d) - r > s->opt_grass_max)) continue;
        if (zv + r < 0.05f) continue;
        if (R->draw_dist > 0 && zv - r > R->draw_dist) continue;
        xv = v3dot(d, cam->right);
        yv = v3dot(d, cam->up);
        if (fabsf(xv) * R->focal - hwf * zv > r * kx) continue;
        if (fabsf(yv) * R->focal - hhf * zv > r * ky) continue;
        s->order[nvis] = i;
        s->order_key[i] = zv - r;
        nvis++;
    }
    sort_order(s->order, s->order_key, nvis);
    per = (nvis + s->nchunks - 1) / s->nchunks;
    for (c = 0; c < s->nchunks; c++) {
        s->chunks[c].begin = c * per < nvis ? c * per : nvis;
        s->chunks[c].end = (c + 1) * per < nvis ? (c + 1) * per : nvis;
    }
    vr_pool_run(s->pool, chunk_job, R, s->nchunks + 1);
    total_tr = 0;
    for (c = 0; c < s->nchunks; c++) total_tr += s->chunks[c].tr.n;
    R->trans.n = 0;
    if (total_tr > R->trans.cap) {
        rtri* nt = (rtri*)vr_realloc_array(R->trans.t, (size_t)total_tr, sizeof(rtri));
        if (nt) {
            R->trans.t = nt;
            R->trans.cap = total_tr;
        }
    }
    if (total_tr <= R->trans.cap) {
        for (c = 0; c < s->nchunks; c++) {
            if (s->chunks[c].tr.n) memcpy(R->trans.t + R->trans.n, s->chunks[c].tr.t, sizeof(rtri) * (size_t)s->chunks[c].tr.n);
            R->trans.n += s->chunks[c].tr.n;
        }
        if (R->trans.n > 1) qsort(R->trans.t, (size_t)R->trans.n, sizeof(rtri), tri_back_to_front);
    }
    tbuf_bin(&R->trans, R->ntiles, R->tw);
   
    if (R->shadows_on) {
        prepare_shadows(R);
        prepare_char_shadow(R);
    } else {
        R->njobs = 0;
        R->chm.valid = 0;
    }
   
    vr_pool_run(s->pool, stage_gb, R, R->ntiles + R->njobs);
    if (R->ssao_on) {
        int nb = (R->h2 + 7) / 8;
        vr_pool_run(s->pool, stage_ssao, R, nb);
        vr_pool_run(s->pool, stage_blur, R, nb);
    }
    {
        float g[24];
        cfr root;
        memset(g, 0, sizeof(g));
        g[0] = cam->eye.x; g[1] = cam->eye.y; g[2] = cam->eye.z;
        g[3] = cam->fwd.x; g[4] = cam->fwd.y; g[5] = cam->fwd.z;
        g[6] = cam->up.x; g[7] = cam->up.y; g[8] = R->focal;
        g[9] = (float)w; g[10] = (float)h; g[11] = (float)s->light_hard;
        g[12] = (float)R->quality; g[13] = (float)R->full_sg; g[14] = (float)R->opt_seen;
        g[15] = (float)R->chm.valid;
        R->gsig = hmix(0x84222325cbf29ce4ULL, g, 24);
        R->sh_ok = R->cache_ok && R->gsig == R->pgsig;
        R->pgsig = R->gsig;
        R->cr[0] = R->cr[1] = 1 << 30;
        R->cr[2] = R->cr[3] = -(1 << 30);
        if (R->chm.valid) {
            vr_char_get_frame(s, &root);
        }
        if (R->chm.valid && memcmp(&root, &R->proot, sizeof(root)) != 0) {
            float depth[6], ext = (root.p.y - s->map_min.y + 6.0f) / (R->L.y > 0.05f ? R->L.y : 0.05f);
            int k, all = 0;
            if (ext > 250.0f) ext = 250.0f;
            depth[0] = 6.0f;
            depth[1] = 0.0f;
            depth[2] = -ext * 0.1f;
            depth[3] = -ext * 0.3f;
            depth[4] = -ext * 0.6f;
            depth[5] = -ext;
            R->proot = root;
            for (k = 0; k < 24; k++) {
                float sx, sy, dep, du = (k & 1) ? 4.6f : -4.6f, dv = (k & 2) ? 4.6f : -4.6f;
                v3 base = v3add(root.p, v3add(v3scale(R->chm.au, du), v3scale(R->chm.av, dv)));
                v3 p = v3add(base, v3scale(R->L, depth[k >> 2]));
                if (!vr_project(s, p, w, h, &sx, &sy, &dep)) {
                    float lo = 0.0f, hi = 1.0f;
                    int it;
                    if (!vr_project(s, base, w, h, &sx, &sy, &dep)) continue;
                    for (it = 0; it < 12; it++) {
                        float mid = (lo + hi) * 0.5f;
                        if (vr_project(s, v3add(base, v3scale(R->L, depth[k >> 2] * mid)), w, h, &sx, &sy, &dep)) lo = mid;
                        else hi = mid;
                    }
                    vr_project(s, v3add(base, v3scale(R->L, depth[k >> 2] * lo)), w, h, &sx, &sy, &dep);
                    if (sx < -1e6f) sx = -1e6f;
                    if (sx > 1e6f) sx = 1e6f;
                    if (sy < -1e6f) sy = -1e6f;
                    if (sy > 1e6f) sy = 1e6f;
                }
                if ((int)sx - 2 < R->cr[0]) R->cr[0] = (int)sx - 2;
                if ((int)sy - 2 < R->cr[1]) R->cr[1] = (int)sy - 2;
                if ((int)sx + 2 > R->cr[2]) R->cr[2] = (int)sx + 2;
                if ((int)sy + 2 > R->cr[3]) R->cr[3] = (int)sy + 2;
            }
            if (all) {
                R->cr[0] = R->cr[1] = -(1 << 30);
                R->cr[2] = R->cr[3] = 1 << 30;
            }
        }
        memcpy(R->crb, R->cr, sizeof(R->cr));
        if (R->pcr[0] < R->crb[0]) R->crb[0] = R->pcr[0];
        if (R->pcr[1] < R->crb[1]) R->crb[1] = R->pcr[1];
        if (R->pcr[2] > R->crb[2]) R->crb[2] = R->pcr[2];
        if (R->pcr[3] > R->crb[3]) R->crb[3] = R->pcr[3];
        memcpy(R->pcr, R->cr, sizeof(R->cr));
    }
    vr_pool_run(s->pool, stage_cmark, R, R->ntiles);
    vr_pool_run(s->pool, stage_light, R, R->ntiles);
    vr_pool_run(s->pool, stage_out, R, R->ntiles);
    R->cache_ok = 1;
    R->fx_ok = R->fxaa_on;
    return 1;
}
