#include "scene.h"
#include "simd.h"
#include <stdlib.h>
#include <string.h>

#define TILE 64
#define TF_FLAT 1
#define TF_TEX 2

typedef struct rtri {
    int minx, miny, maxx, maxy;
    int A[3], B[3], E0[3];
    float iw, diwx, diwy;
    float c[3], dcx[3], dcy[3];
    float u, dux, duy, v, dvx, dvy;
    float alpha;
    float fogmul;
    float key;
    int flags;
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

typedef struct rctx {
    vr_scene* s;
    uint32_t* out;
    int w, h, stride;
    int tw, th, ntiles;
    float focal;
    uint32_t* sky;
    int sky_cap;
    tbuf trans;
    vr_chunk chr;
    float fog[3];
    float fog_start, fog_inv, fog_k, fog_max;
    int fog_on;
    int shadow_on;
    int sh_x0, sh_y0, sh_x1, sh_y1;
    v3 sh_center;
    float sh_radius;
    float sh_feet;
    int sun_on;
    float sun_x, sun_y, sun_r;
    v3 sun_glow;
} rctx;

typedef struct cvert {
    float X, Y, W;
    float a[5];
} cvert;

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

static void setup_tri(const rctx* R, tbuf* dst, const cvert* v0, const cvert* v1, const cvert* v2, int nattr, int flags, float alpha, float fogmul, const vr_tex* tex)
{
    const cvert* v[3];
    int X[3], Y[3], i, minX, maxX, minY, maxY, minx, maxx, miny, maxy;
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
    t->alpha = alpha;
    t->fogmul = fogmul;
    t->tex = tex;
    t->key = 3.0f / (iw[0] + iw[1] + iw[2]);
    if (flags & TF_FLAT) {
        for (i = 0; i < 3; i++) {
            t->c[i] = v[0]->a[i];
            t->dcx[i] = t->dcy[i] = 0;
        }
    } else {
        int k;
        for (k = 0; k < 3; k++) {
            for (i = 0; i < 3; i++) a[i] = v[i]->a[k] * iw[i];
            plane3(fx, fy, a, inv_det, ox, oy, &t->c[k], &t->dcx[k], &t->dcy[k]);
        }
    }
    if (nattr > 3 && (flags & TF_TEX)) {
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

static void emit_tri(const rctx* R, tbuf* dst, const cvert* a, const cvert* b, const cvert* c, int nattr, int flags, float alpha, float fogmul, const vr_tex* tex)
{
    unsigned ca = outcode(R, a), cb = outcode(R, b), cc = outcode(R, c), any;
    cvert p0[16], p1[16];
    int n, pl, i;
    if (ca & cb & cc) return;
    any = ca | cb | cc;
    if (!any) {
        setup_tri(R, dst, a, b, c, nattr, flags, alpha, fogmul, tex);
        return;
    }
    p0[0] = *a;
    p0[1] = *b;
    p0[2] = *c;
    n = 3;
    for (pl = 0; pl < 5 && n >= 3; pl++) {
        if (!(any & (1u << pl))) continue;
        n = clip_poly(p0, n, p1, pl, (float)R->w, (float)R->h, nattr);
        if (n > 9) n = 9;
        memcpy(p0, p1, sizeof(cvert) * (size_t)n);
    }
    for (i = 1; i + 1 < n; i++) setup_tri(R, dst, &p0[0], &p0[i], &p0[i + 1], nattr, flags, alpha, fogmul, tex);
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

static void emit_part(const rctx* R, vr_chunk* ch, const vr_rpart* rp)
{
    const vr_scene* s = R->s;
    const vr_mesh* m = &s->tpl[rp->tpl];
    int i;
    int transparent = rp->alpha < 0.999f;
    tbuf* dst = transparent ? &ch->tr : &ch->op;
    cvert* cv;
    float fogmul = rp->emissive > 0 ? 0.35f : 1.0f;
    if (!chunk_reserve(ch, m->nv)) return;
    cv = (cvert*)ch->clip;
    for (i = 0; i < m->nv; i++) {
        to_clip(R, rp->wp[i], &cv[i]);
        cv[i].a[0] = rp->col[i * 3];
        cv[i].a[1] = rp->col[i * 3 + 1];
        cv[i].a[2] = rp->col[i * 3 + 2];
        if (rp->spec > 0 && s->day > 0) {
            v3 vdir = v3norm(v3sub(s->cam.eye, rp->wp[i]));
            v3 hv = v3norm(v3add(vdir, s->sun_dir));
            float nh = v3dot(rp->wn[i], hv), sp;
            if (nh > 0) {
                sp = nh * nh;
                sp *= sp;
                sp *= sp;
                sp *= sp;
                sp *= sp;
                sp *= rp->spec * s->day * 1.2f;
                cv[i].a[0] += sp * s->sun_col.x;
                cv[i].a[1] += sp * s->sun_col.y;
                cv[i].a[2] += sp * s->sun_col.z;
            }
        }
    }
    for (i = 0; i < m->ntri; i++) {
        const int* id = &m->idx[i * 3];
        const cvert* a = &cv[id[0]];
        const cvert* b = &cv[id[1]];
        const cvert* c = &cv[id[2]];
        int flags = 0;
        if (v3dot(rp->fn[i], v3sub(rp->wp[id[0]], s->cam.eye)) >= 0) continue;
        if (a->a[0] == b->a[0] && a->a[0] == c->a[0] && a->a[1] == b->a[1] && a->a[1] == c->a[1] && a->a[2] == b->a[2] && a->a[2] == c->a[2])
            flags |= TF_FLAT;
        emit_tri(R, dst, a, b, c, 3, flags, rp->alpha, fogmul, NULL);
    }
}

static void light_dyn(const vr_scene* s, v3 n, v3 base, float* out)
{
    float ndl = v3dot(n, s->sun_dir);
    v3 hemi = v3lerp(s->amb_down, s->amb_up, n.y * 0.5f + 0.5f);
    v3 lit;
    if (ndl < 0) ndl = 0;
    lit = v3add(hemi, v3scale(s->sun_col, ndl));
    out[0] = base.x * lit.x;
    out[1] = base.y * lit.y;
    out[2] = base.z * lit.z;
}

static void emit_character(rctx* R)
{
    vr_scene* s = R->s;
    vr_chunk* ch = &R->chr;
    cfr root;
    int p, i;
    ch->op.n = 0;
    ch->tr.n = 0;
    if (!s->ch.present) return;
    vr_char_get_frame(s, &root);
    if (s->ch.has_avatar) {
        const vr_mesh* m = &s->ch.avatar;
        int textured = s->ch.avatar_mats && s->ch.avatar_nmat > 0;
        const vr_tex* tx = textured ? &s->ch.avatar_mats[0] : NULL;
        cvert* cv;
        if (!chunk_reserve(ch, m->nv)) return;
        cv = (cvert*)ch->clip;
        for (i = 0; i < m->nv; i++) {
            v3 wp = cf_point(&root, m->p[i]);
            v3 wn = m->n ? v3norm(cf_rotate(&root, m->n[i])) : v3make(0, 1, 0);
            float col[3];
            light_dyn(s, wn, tx ? v3make(1, 1, 1) : v3make(0.8f, 0.8f, 0.8f), col);
            to_clip(R, wp, &cv[i]);
            cv[i].a[0] = col[0];
            cv[i].a[1] = col[1];
            cv[i].a[2] = col[2];
            cv[i].a[3] = m->uv ? m->uv[i * 2] : 0;
            cv[i].a[4] = m->uv ? m->uv[i * 2 + 1] : 0;
            ch->wpos[i] = wp;
        }
        for (i = 0; i < m->ntri; i++) {
            const int* id = &m->idx[i * 3];
            v3 a = ch->wpos[id[0]], b = ch->wpos[id[1]], c = ch->wpos[id[2]];
            v3 fn = v3cross(v3sub(b, a), v3sub(c, a));
            if (v3dot(fn, v3sub(a, s->cam.eye)) >= 0) continue;
            if (textured && m->tmat && m->tmat[i] >= 0 && m->tmat[i] < s->ch.avatar_nmat) tx = &s->ch.avatar_mats[m->tmat[i]];
            emit_tri(R, &ch->op, &cv[id[0]], &cv[id[1]], &cv[id[2]], 5, tx ? TF_TEX : 0, 1.0f, 1.0f, tx);
        }
        return;
    }
    for (p = 0; p < vr_char_part_count(s); p++) {
        cfr cf;
        v3 size, color;
        const vr_mesh* m = &s->tpl[TPL_BOX];
        cvert cv[24];
        v3 wp[24];
        vr_char_part(s, p, &cf, &size, &color);
        for (i = 0; i < m->nv && i < 24; i++) {
            v3 wn = v3norm(cf_rotate(&cf, m->n[i]));
            float col[3];
            wp[i] = cf_point(&cf, v3mul(m->p[i], size));
            light_dyn(s, wn, color, col);
            to_clip(R, wp[i], &cv[i]);
            cv[i].a[0] = col[0];
            cv[i].a[1] = col[1];
            cv[i].a[2] = col[2];
        }
        for (i = 0; i < m->ntri; i++) {
            const int* id = &m->idx[i * 3];
            v3 fn = v3cross(v3sub(wp[id[1]], wp[id[0]]), v3sub(wp[id[2]], wp[id[0]]));
            if (v3dot(fn, v3sub(wp[id[0]], s->cam.eye)) >= 0) continue;
            emit_tri(R, &ch->op, &cv[id[0]], &cv[id[1]], &cv[id[2]], 3, TF_FLAT, 1.0f, 1.0f, NULL);
        }
    }
}

static inline f4 clamp255(f4 x)
{
    return f4_min(f4_max(x, f4_set1(0.0f)), f4_set1(255.0f));
}

static inline i4 pack_bgra(f4 r, f4 g, f4 b)
{
    i4 ri = f4_to_i4(clamp255(r)), gi = f4_to_i4(clamp255(g)), bi = f4_to_i4(clamp255(b));
    return i4_or(i4_or(i4_sll(ri, 16), i4_sll(gi, 8)), i4_or(bi, i4_set1((int32_t)0xff000000u)));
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

static void draw_tri(const rctx* R, const rtri* t, int tx0, int ty0, int tx1, int ty1, float* zb, int mode)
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
    f4 fogc_r = f4_set1(R->fog[0] * 255.0f), fogc_g = f4_set1(R->fog[1] * 255.0f), fogc_b = f4_set1(R->fog[2] * 255.0f);
    f4 fstart = f4_set1(R->fog_start), finv = f4_set1(R->fog_inv), fk = f4_set1(R->fog_k), fmax = f4_set1(R->fog_max * t->fogmul);
    f4 one = f4_set1(1.0f), zero = f4_set1(0.0f), s255 = f4_set1(255.0f), four = f4_set1(4.0f);
    f4 alpha = f4_set1(t->alpha), ialpha = f4_set1(1.0f - t->alpha);
    f4 diwx = f4_set1(t->diwx);
    f4 fr = f4_set1(t->c[0] * 255.0f), fg = f4_set1(t->c[1] * 255.0f), fb = f4_set1(t->c[2] * 255.0f);
    int flat = t->flags & TF_FLAT, tex = (t->flags & TF_TEX) && t->tex && t->tex->px;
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
        float* zrow = zb + (size_t)(y - ty0) * TILE - tx0;
        uint32_t* orow = (uint32_t*)((unsigned char*)R->out + (size_t)y * (size_t)R->stride);
        int x, seen = 0;
        f4 xo = f4_add(f4_set1((float)dxp), lanef);
        f4 iwrow = f4_set1(t->iw + fy * t->diwy);
        for (x = bx0; x <= bx1; x += 4) {
            i4 inside = i4_sign_clear_mask(i4_or(i4_or(E0, E1), E2));
            int rem = bx1 - x + 1;
            if (rem < 4) inside = i4_and(inside, i4_setr(-1, rem > 1 ? -1 : 0, rem > 2 ? -1 : 0, 0));
            if (i4_any(inside)) {
                f4 iwv = f4_add(iwrow, f4_mul(xo, diwx));
                f4 zold = f4_load(zrow + x);
                i4 m = i4_and(inside, f4_cmpgt(iwv, zold));
                seen = 1;
                if (i4_any(m)) {
                    f4 w = f4_rcp(iwv), r, g, b;
                    uint32_t tmp[4];
                    uint32_t* op = orow + x;
                    i4 old, px;
                    if (flat) {
                        r = fr;
                        g = fg;
                        b = fb;
                    } else {
                        f4 ws = f4_mul(w, s255);
                        r = f4_mul(f4_add(f4_set1(t->c[0] + fy * t->dcy[0]), f4_mul(xo, f4_set1(t->dcx[0]))), ws);
                        g = f4_mul(f4_add(f4_set1(t->c[1] + fy * t->dcy[1]), f4_mul(xo, f4_set1(t->dcx[1]))), ws);
                        b = f4_mul(f4_add(f4_set1(t->c[2] + fy * t->dcy[2]), f4_mul(xo, f4_set1(t->dcx[2]))), ws);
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
                    if (R->fog_on) {
                        f4 lin = f4_min(f4_max(f4_mul(f4_sub(w, fstart), finv), zero), one);
                        f4 kw = f4_mul(w, fk);
                        f4 rat = f4_div(kw, f4_add(one, kw));
                        f4 f = f4_mul(f4_max(lin, rat), fmax);
                        r = f4_add(r, f4_mul(f4_sub(fogc_r, r), f));
                        g = f4_add(g, f4_mul(f4_sub(fogc_g, g), f));
                        b = f4_add(b, f4_mul(f4_sub(fogc_b, b), f));
                    }
                    if (rem < 4) {
                        memcpy(tmp, op, sizeof(uint32_t) * (size_t)rem);
                        op = tmp;
                    }
                    old = i4_load(op);
                    if (mode == 1) {
                        f4 orr = i4_to_f4(i4_and(i4_srl(old, 16), i4_set1(255)));
                        f4 og = i4_to_f4(i4_and(i4_srl(old, 8), i4_set1(255)));
                        f4 ob = i4_to_f4(i4_and(old, i4_set1(255)));
                        r = f4_add(f4_mul(r, alpha), f4_mul(orr, ialpha));
                        g = f4_add(f4_mul(g, alpha), f4_mul(og, ialpha));
                        b = f4_add(f4_mul(b, alpha), f4_mul(ob, ialpha));
                    } else {
                        f4_store(zrow + x, f4_select(m, iwv, zold));
                    }
                    px = pack_bgra(r, g, b);
                    i4_store(op, i4_select(m, px, old));
                    if (rem < 4) memcpy(orow + x, tmp, sizeof(uint32_t) * (size_t)rem);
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

static void shade_shadow(const rctx* R, int tx0, int ty0, int tx1, int ty1, const float* zb)
{
    const vr_camera* c = &R->s->cam;
    int x0 = tx0 > R->sh_x0 ? tx0 : R->sh_x0, x1 = tx1 < R->sh_x1 ? tx1 : R->sh_x1;
    int y0 = ty0 > R->sh_y0 ? ty0 : R->sh_y0, y1 = ty1 < R->sh_y1 ? ty1 : R->sh_y1;
    int x, y;
    float hw = (float)R->w * 0.5f, hh = (float)R->h * 0.5f, inv_f = 1.0f / R->focal;
    float inv_r = 1.0f / R->sh_radius;
    for (y = y0; y <= y1; y++) {
        uint32_t* orow = (uint32_t*)((unsigned char*)R->out + (size_t)y * (size_t)R->stride);
        const float* zrow = zb + (size_t)(y - ty0) * TILE - tx0;
        float ny = -((float)y + 0.5f - hh) * inv_f;
        for (x = x0; x <= x1; x++) {
            float iw = zrow[x], wv, nx, dx, dz, d2, dy, k, fade, m;
            v3 p;
            uint32_t px;
            unsigned rr, gg, bb;
            if (iw <= 0) continue;
            wv = 1.0f / iw;
            nx = ((float)x + 0.5f - hw) * inv_f;
            p = v3add(c->eye, v3add(v3scale(c->right, nx * wv), v3add(v3scale(c->up, ny * wv), v3scale(c->fwd, wv))));
            dy = R->sh_feet - p.y;
            if (dy < -0.4f || dy > 14.0f) continue;
            dx = p.x - R->sh_center.x;
            dz = p.z - R->sh_center.z;
            d2 = (dx * dx + dz * dz) * inv_r * inv_r;
            if (d2 >= 1.0f) continue;
            k = 1.0f - d2;
            k = k * k;
            fade = 1.0f - (dy > 0 ? dy / 14.0f : 0);
            k *= 0.6f * fade;
            px = orow[x];
            m = 1.0f - k;
            rr = (unsigned)((float)((px >> 16) & 255) * m);
            gg = (unsigned)((float)((px >> 8) & 255) * m);
            bb = (unsigned)((float)(px & 255) * m);
            orow[x] = 0xff000000u | (rr << 16) | (gg << 8) | bb;
        }
    }
}

static void shade_sun(const rctx* R, int tx0, int ty0, int tx1, int ty1, const float* zb)
{
    int x0 = (int)(R->sun_x - R->sun_r), x1 = (int)(R->sun_x + R->sun_r);
    int y0 = (int)(R->sun_y - R->sun_r), y1 = (int)(R->sun_y + R->sun_r);
    int x, y;
    float inv = 1.0f / R->sun_r;
    if (x0 < tx0) x0 = tx0;
    if (y0 < ty0) y0 = ty0;
    if (x1 > tx1) x1 = tx1;
    if (y1 > ty1) y1 = ty1;
    for (y = y0; y <= y1; y++) {
        uint32_t* orow = (uint32_t*)((unsigned char*)R->out + (size_t)y * (size_t)R->stride);
        const float* zrow = zb + (size_t)(y - ty0) * TILE - tx0;
        for (x = x0; x <= x1; x++) {
            float dx = ((float)x - R->sun_x) * inv, dy = ((float)y - R->sun_y) * inv, d = dx * dx + dy * dy, k;
            uint32_t px;
            int rr, gg, bb;
            if (d >= 1.0f || zrow[x] > 0) continue;
            k = 1.0f - d;
            k = k * k * k * 0.6f;
            if (d < 0.01f) k = 1.0f;
            px = orow[x];
            rr = (int)((px >> 16) & 255) + (int)(R->sun_glow.x * k * 255.0f);
            gg = (int)((px >> 8) & 255) + (int)(R->sun_glow.y * k * 255.0f);
            bb = (int)(px & 255) + (int)(R->sun_glow.z * k * 255.0f);
            if (rr > 255) rr = 255;
            if (gg > 255) gg = 255;
            if (bb > 255) bb = 255;
            orow[x] = 0xff000000u | ((unsigned)rr << 16) | ((unsigned)gg << 8) | (unsigned)bb;
        }
    }
}

static void tile_job(void* ctx, int index)
{
    rctx* R = (rctx*)ctx;
    vr_scene* s = R->s;
    int tx = index % R->tw, ty = index / R->tw;
    int x0 = tx * TILE, y0 = ty * TILE;
    int x1 = x0 + TILE - 1, y1 = y0 + TILE - 1;
    int c, i, y;
    float zb[TILE * TILE + 8];
    if (x1 > R->w - 1) x1 = R->w - 1;
    if (y1 > R->h - 1) y1 = R->h - 1;
    memset(zb, 0, sizeof(zb));
    for (y = y0; y <= y1; y++) {
        uint32_t* orow = (uint32_t*)((unsigned char*)R->out + (size_t)y * (size_t)R->stride);
        uint32_t sk = R->sky[y];
        int x;
        for (x = x0; x <= x1; x++) orow[x] = sk;
    }
    for (c = 0; c < s->nchunks; c++) {
        const tbuf* b = &s->chunks[c].op;
        if (!b->cnt || b->ntiles != R->ntiles) continue;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_tri(R, &b->t[b->idx[i]], x0, y0, x1, y1, zb, 0);
    }
    if (R->sun_on && R->sun_x + R->sun_r >= (float)x0 && R->sun_x - R->sun_r <= (float)x1 && R->sun_y + R->sun_r >= (float)y0 && R->sun_y - R->sun_r <= (float)y1)
        shade_sun(R, x0, y0, x1, y1, zb);
    if (R->shadow_on && R->sh_x1 >= x0 && R->sh_x0 <= x1 && R->sh_y1 >= y0 && R->sh_y0 <= y1)
        shade_shadow(R, x0, y0, x1, y1, zb);
    if (R->chr.op.cnt && R->chr.op.ntiles == R->ntiles) {
        const tbuf* b = &R->chr.op;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_tri(R, &b->t[b->idx[i]], x0, y0, x1, y1, zb, 0);
    }
    if (R->trans.cnt && R->trans.ntiles == R->ntiles) {
        const tbuf* b = &R->trans;
        for (i = b->cnt[index]; i < b->cnt[index + 1]; i++)
            draw_tri(R, &b->t[b->idx[i]], x0, y0, x1, y1, zb, 1);
    }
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

static uint32_t pack1(v3 c)
{
    int r = (int)(c.x * 255.0f + 0.5f), g = (int)(c.y * 255.0f + 0.5f), b = (int)(c.z * 255.0f + 0.5f);
    if (r < 0) r = 0;
    if (g < 0) g = 0;
    if (b < 0) b = 0;
    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;
    return 0xff000000u | ((unsigned)r << 16) | ((unsigned)g << 8) | (unsigned)b;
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
        free(R->sky);
        free(R);
        s->raster = NULL;
    }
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
    tanh_ = tanf(cam->fov_deg * 0.5f * 3.14159265f / 180.0f);
    R->focal = (float)h * 0.5f / tanh_;
    if (h > R->sky_cap) {
        uint32_t* ns = (uint32_t*)vr_realloc_array(R->sky, (size_t)h, sizeof(uint32_t));
        if (!ns) {
            vr_set_error("out of memory");
            return 0;
        }
        R->sky = ns;
        R->sky_cap = h;
    }
    for (i = 0; i < h; i++) {
        float ny = -((float)i + 0.5f - (float)h * 0.5f) / R->focal;
        v3 d = v3norm(v3add(cam->fwd, v3scale(cam->up, ny)));
        v3 col;
        if (d.y >= 0) {
            float t = sqrtf(d.y);
            if (t > 1) t = 1;
            col = v3lerp(s->sky_horizon, s->sky_zenith, t);
        } else {
            float t = -d.y * 3.0f;
            if (t > 1) t = 1;
            col = v3lerp(s->sky_horizon, v3scale(s->sky_horizon, 0.8f), t);
        }
        R->sky[i] = pack1(col);
    }
    R->fog[0] = s->fog_color.x;
    R->fog[1] = s->fog_color.y;
    R->fog[2] = s->fog_color.z;
    R->fog_start = s->fog_start;
    R->fog_inv = s->fog_inv_range;
    R->fog_k = s->fog_k;
    R->fog_max = s->fog_max;
    R->fog_on = (s->fog_inv_range > 0 || s->fog_k > 0) && s->fog_max > 0;
    hwf = (float)w * 0.5f;
    hhf = (float)h * 0.5f;
    {
        float sx, sy, dep;
        R->sun_on = 0;
        if (s->day > 0.02f && s->sun_dir.y > -0.05f && vr_project(s, v3add(cam->eye, v3scale(s->sun_dir, 1000.0f)), w, h, &sx, &sy, &dep)) {
            R->sun_on = 1;
            R->sun_x = sx;
            R->sun_y = sy;
            R->sun_r = (float)h * 0.14f;
            R->sun_glow = v3scale(v3make(1.0f, 0.93f, 0.78f), s->day);
        }
    }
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
        if (zv + r < 0.05f) continue;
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
    R->shadow_on = 0;
    if (s->ch.present) {
        cfr root;
        float sx, sy, dep;
        vr_char_get_frame(s, &root);
        R->sh_center = root.p;
        R->sh_radius = 1.9f;
        R->sh_feet = root.p.y - s->ch.feet;
        if (vr_project(s, v3make(root.p.x, R->sh_feet, root.p.z), w, h, &sx, &sy, &dep) && dep > 0.1f) {
            float rad = R->sh_radius * R->focal / dep * 2.5f + 4.0f;
            if (rad > (float)(w + h)) rad = (float)(w + h);
            R->sh_x0 = (int)(sx - rad);
            R->sh_x1 = (int)(sx + rad);
            R->sh_y0 = (int)(sy - rad);
            R->sh_y1 = (int)(sy + rad);
            if (R->sh_x0 < 0) R->sh_x0 = 0;
            if (R->sh_y0 < 0) R->sh_y0 = 0;
            if (R->sh_x1 > w - 1) R->sh_x1 = w - 1;
            if (R->sh_y1 > h - 1) R->sh_y1 = h - 1;
            R->shadow_on = R->sh_x0 <= R->sh_x1 && R->sh_y0 <= R->sh_y1;
        }
    }
    vr_pool_run(s->pool, tile_job, R, R->ntiles);
    return 1;
}
