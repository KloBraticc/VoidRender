#include "scene.h"
#include <stdlib.h>
#include <string.h>

void vr_mesh_free(vr_mesh* m)
{
    if (!m) return;
    free(m->p);
    free(m->n);
    free(m->uv);
    free(m->idx);
    free(m->tmat);
    if (m->mats) {
        int i;
        for (i = 0; i < m->nmat; i++) free(m->mats[i]);
        free(m->mats);
    }
    if (m->grps) {
        int i;
        for (i = 0; i < m->ngrp; i++) free(m->grps[i]);
        free(m->grps);
    }
    free(m->vgrp);
    memset(m, 0, sizeof(*m));
}

typedef struct {
    vr_mesh* m;
    int capv;
    int capi;
} mbuild;

static int mb_vert(mbuild* b, v3 p, v3 n)
{
    vr_mesh* m = b->m;
    if (m->nv >= b->capv) {
        int nc = b->capv ? b->capv * 2 : 64;
        v3* np = (v3*)vr_realloc_array(m->p, (size_t)nc, sizeof(v3));
        v3* nn;
        if (!np) return -1;
        m->p = np;
        nn = (v3*)vr_realloc_array(m->n, (size_t)nc, sizeof(v3));
        if (!nn) return -1;
        m->n = nn;
        b->capv = nc;
    }
    m->p[m->nv] = p;
    m->n[m->nv] = n;
    return m->nv++;
}

static int mb_tri(mbuild* b, int a, int c, int d)
{
    vr_mesh* m = b->m;
    if (a < 0 || c < 0 || d < 0) return 0;
    if (m->ntri * 3 + 3 > b->capi) {
        int nc = b->capi ? b->capi * 2 : 96;
        int* ni = (int*)vr_realloc_array(m->idx, (size_t)nc, sizeof(int));
        if (!ni) return 0;
        m->idx = ni;
        b->capi = nc;
    }
    m->idx[m->ntri * 3] = a;
    m->idx[m->ntri * 3 + 1] = c;
    m->idx[m->ntri * 3 + 2] = d;
    m->ntri++;
    return 1;
}

static void mb_face(mbuild* b, const v3* pts, int n, v3 normal)
{
    int base[8], i;
    for (i = 0; i < n && i < 8; i++) base[i] = mb_vert(b, pts[i], normal);
    for (i = 1; i + 1 < n; i++) mb_tri(b, base[0], base[i], base[i + 1]);
}

static void fix_winding(vr_mesh* m)
{
    int t;
    for (t = 0; t < m->ntri; t++) {
        int* id = &m->idx[t * 3];
        v3 a = m->p[id[0]], b = m->p[id[1]], c = m->p[id[2]];
        v3 n = v3cross(v3sub(b, a), v3sub(c, a));
        v3 ref = v3add(v3add(m->n[id[0]], m->n[id[1]]), m->n[id[2]]);
        if (v3dot(n, ref) < 0) {
            int k = id[1];
            id[1] = id[2];
            id[2] = k;
        }
    }
}

static v3 face_normal(const v3* p)
{
    return v3norm(v3cross(v3sub(p[1], p[0]), v3sub(p[2], p[0])));
}

static void build_box(vr_mesh* m)
{
    mbuild b = { m, 0, 0 };
    static const float f[6][4][3] = {
        { {0.5f,-0.5f,-0.5f},{0.5f,0.5f,-0.5f},{0.5f,0.5f,0.5f},{0.5f,-0.5f,0.5f} },
        { {-0.5f,-0.5f,0.5f},{-0.5f,0.5f,0.5f},{-0.5f,0.5f,-0.5f},{-0.5f,-0.5f,-0.5f} },
        { {-0.5f,0.5f,-0.5f},{-0.5f,0.5f,0.5f},{0.5f,0.5f,0.5f},{0.5f,0.5f,-0.5f} },
        { {-0.5f,-0.5f,0.5f},{-0.5f,-0.5f,-0.5f},{0.5f,-0.5f,-0.5f},{0.5f,-0.5f,0.5f} },
        { {-0.5f,-0.5f,0.5f},{0.5f,-0.5f,0.5f},{0.5f,0.5f,0.5f},{-0.5f,0.5f,0.5f} },
        { {0.5f,-0.5f,-0.5f},{-0.5f,-0.5f,-0.5f},{-0.5f,0.5f,-0.5f},{0.5f,0.5f,-0.5f} }
    };
    static const float nrm[6][3] = { {1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1} };
    int i, k;
    for (i = 0; i < 6; i++) {
        v3 pts[4];
        for (k = 0; k < 4; k++) pts[k] = v3make(f[i][k][0], f[i][k][1], f[i][k][2]);
        mb_face(&b, pts, 4, v3make(nrm[i][0], nrm[i][1], nrm[i][2]));
    }
}

static void build_poly(vr_mesh* m, const v3* corners, const int* faces, const int* fsz, int nfaces)
{
    mbuild b = { m, 0, 0 };
    int i, k, o = 0;
    v3 center = v3make(0, 0, 0);
    for (i = 0; i < nfaces; i++) {
        v3 pts[4];
        v3 n, c = v3make(0, 0, 0);
        for (k = 0; k < fsz[i]; k++) {
            pts[k] = corners[faces[o + k]];
            c = v3add(c, pts[k]);
        }
        n = face_normal(pts);
        c = v3scale(c, 1.0f / (float)fsz[i]);
        if (v3dot(n, v3sub(c, center)) < 0) n = v3scale(n, -1);
        mb_face(&b, pts, fsz[i], n);
        o += fsz[i];
    }
}

static void build_wedge(vr_mesh* m)
{
    v3 c[6] = {
        {-0.5f,-0.5f,-0.5f},{0.5f,-0.5f,-0.5f},{0.5f,-0.5f,0.5f},{-0.5f,-0.5f,0.5f},
        {-0.5f,0.5f,0.5f},{0.5f,0.5f,0.5f}
    };
    static const int faces[] = { 0,1,2,3, 3,2,5,4, 0,4,5,1, 0,3,4, 1,5,2 };
    static const int fsz[] = { 4, 4, 4, 3, 3 };
    build_poly(m, c, faces, fsz, 5);
}

static void build_cornerwedge(vr_mesh* m)
{
    v3 c[5] = {
        {-0.5f,-0.5f,-0.5f},{0.5f,-0.5f,-0.5f},{0.5f,-0.5f,0.5f},{-0.5f,-0.5f,0.5f},
        {0.5f,0.5f,-0.5f}
    };
    static const int faces[] = { 0,1,2,3, 1,2,4, 0,1,4, 0,3,4, 3,2,4 };
    static const int fsz[] = { 4, 3, 3, 3, 3 };
    build_poly(m, c, faces, fsz, 5);
}

static void build_sphere(vr_mesh* m, int nlat, int nlon)
{
    mbuild b = { m, 0, 0 };
    int i, j;
    for (i = 0; i <= nlat; i++) {
        float th = (float)i / (float)nlat * 3.14159265f;
        for (j = 0; j <= nlon; j++) {
            float ph = (float)j / (float)nlon * 6.2831853f;
            v3 n = v3make(sinf(th) * cosf(ph), cosf(th), sinf(th) * sinf(ph));
            mb_vert(&b, v3scale(n, 0.5f), n);
        }
    }
    for (i = 0; i < nlat; i++) {
        for (j = 0; j < nlon; j++) {
            int a = i * (nlon + 1) + j, c = a + nlon + 1;
            if (i > 0) mb_tri(&b, a, a + 1, c);
            if (i < nlat - 1) mb_tri(&b, a + 1, c + 1, c);
        }
    }
}

static void build_cylinder(vr_mesh* m, int seg, int axis)
{
    mbuild b = { m, 0, 0 };
    int i, side0, cap;
    v3 ax;
    for (i = 0; i <= seg; i++) {
        float a = (float)i / (float)seg * 6.2831853f;
        float c = cosf(a) * 0.5f, s = sinf(a) * 0.5f;
        v3 p0, p1, n;
        if (axis == 0) {
            p0 = v3make(-0.5f, c, s);
            p1 = v3make(0.5f, c, s);
            n = v3make(0, c * 2, s * 2);
        } else {
            p0 = v3make(c, -0.5f, s);
            p1 = v3make(c, 0.5f, s);
            n = v3make(c * 2, 0, s * 2);
        }
        mb_vert(&b, p0, n);
        mb_vert(&b, p1, n);
    }
    side0 = 0;
    for (i = 0; i < seg; i++) {
        int a = side0 + i * 2;
        mb_tri(&b, a, a + 1, a + 3);
        mb_tri(&b, a, a + 3, a + 2);
    }
    for (cap = 0; cap < 2; cap++) {
        float sgn = cap ? 0.5f : -0.5f;
        int center, first;
        ax = axis == 0 ? v3make(sgn * 2, 0, 0) : v3make(0, sgn * 2, 0);
        center = mb_vert(&b, v3scale(ax, 0.5f), ax);
        first = m->nv;
        for (i = 0; i < seg; i++) {
            float a = (float)i / (float)seg * 6.2831853f;
            float c = cosf(a) * 0.5f, s = sinf(a) * 0.5f;
            v3 p = axis == 0 ? v3make(sgn, c, s) : v3make(c, sgn, s);
            mb_vert(&b, p, ax);
        }
        for (i = 0; i < seg; i++)
            mb_tri(&b, center, first + i, first + (i + 1) % seg);
    }
    m->smooth = 1;
}

int vr_build_templates(vr_scene* s)
{
    int i;
    build_box(&s->tpl[TPL_BOX]);
    build_wedge(&s->tpl[TPL_WEDGE]);
    build_cornerwedge(&s->tpl[TPL_CORNERWEDGE]);
    build_sphere(&s->tpl[TPL_SPHERE], 10, 16);
    s->tpl[TPL_SPHERE].smooth = 1;
    build_cylinder(&s->tpl[TPL_CYLX], 18, 0);
    build_cylinder(&s->tpl[TPL_CYLY], 18, 1);
    for (i = 0; i < TPL_COUNT; i++) {
        if (!s->tpl[i].p || !s->tpl[i].idx) {
            vr_set_error("out of memory");
            return 0;
        }
        fix_winding(&s->tpl[i]);
    }
    return 1;
}

static int in_workspace(const vr_scene* s, int idx)
{
    int guard = 0;
    const vr_place* pl = &s->place;
    while (idx >= 0 && guard++ < 4096) {
        if (!pl->inst[idx].alive) return 0;
        if (idx == s->workspace) return 1;
        idx = pl->inst[idx].parent;
    }
    return 0;
}

static void part_shape(const vr_scene* s, const vr_inst* in, int* tpl, v3* dims, v3* offset)
{
    int c, guard = 0;
    const vr_place* pl = &s->place;
    *offset = v3make(0, 0, 0);
    *dims = in->size;
    *tpl = TPL_BOX;
    for (c = in->first_child; c >= 0 && guard++ < 4096; c = pl->inst[c].next_sibling) {
        const vr_inst* m = &pl->inst[c];
        if (!m->alive || m->kind != VK_MESH) continue;
        *offset = m->moffset;
        switch (m->mesh_type) {
        case 3: *tpl = TPL_SPHERE; *dims = v3mul(in->size, m->mscale); break;
        case 4: *tpl = TPL_CYLY; *dims = v3mul(in->size, m->mscale); break;
        case 0: *tpl = TPL_CYLY; *dims = v3mul(in->size, m->mscale); break;
        case 2: *tpl = TPL_WEDGE; *dims = v3mul(in->size, m->mscale); break;
        case 11: *tpl = TPL_CORNERWEDGE; *dims = v3mul(in->size, m->mscale); break;
        case 5: *tpl = TPL_BOX; *dims = in->size; *offset = v3make(0, 0, 0); break;
        default: *tpl = TPL_BOX; *dims = v3mul(in->size, m->mscale); break;
        }
        return;
    }
    switch (in->shape) {
    case VS_BALL:
    {
        float d = in->size.x;
        if (in->size.y < d) d = in->size.y;
        if (in->size.z < d) d = in->size.z;
        *tpl = TPL_SPHERE;
        *dims = v3make(d, d, d);
        break;
    }
    case VS_CYLINDER:
    {
        float d = in->size.y < in->size.z ? in->size.y : in->size.z;
        *tpl = TPL_CYLX;
        *dims = v3make(in->size.x, d, d);
        break;
    }
    case VS_WEDGE: *tpl = TPL_WEDGE; break;
    case VS_CORNERWEDGE: *tpl = TPL_CORNERWEDGE; break;
    default: break;
    }
}

void vr_parts_free(vr_scene* s)
{
    int i;
    if (s->parts) {
        for (i = 0; i < s->nparts; i++) {
            free(s->parts[i].wp);
            free(s->parts[i].wn);
            free(s->parts[i].col);
            free(s->parts[i].fn);
            if (s->parts[i].mesh) {
                free(s->parts[i].mesh->idx);
                free((void*)s->parts[i].mesh);
            }
        }
        free(s->parts);
        s->parts = NULL;
    }
    s->nparts = 0;
    s->nterrain = 0;
}

int vr_build_parts(vr_scene* s)
{
    int i, n = 0;
    vr_place* pl = &s->place;
    vr_parts_free(s);
    free(s->order);
    free(s->order_key);
    s->order = NULL;
    s->order_key = NULL;
    s->nparts = 0;
    for (i = 0; i < pl->count; i++)
        if (pl->inst[i].kind == VK_PART) n++;
    s->parts = (vr_rpart*)calloc((size_t)(n ? n : 1), sizeof(vr_rpart));
    s->order = (int*)malloc(sizeof(int) * (size_t)(n ? n : 1));
    s->order_key = (float*)malloc(sizeof(float) * (size_t)(n ? n : 1));
    if (!s->parts || !s->order || !s->order_key) {
        vr_set_error("out of memory");
        return 0;
    }
    for (i = 0; i < pl->count; i++) {
        vr_rpart* rp;
        if (pl->inst[i].kind != VK_PART) continue;
        rp = &s->parts[s->nparts++];
        rp->inst = i;
        rp->version = pl->inst[i].version + 1u;
        rp->tpl = -1;
    }
    n = s->nparts;
    vr_terrain_build(s);
    s->nterrain = s->nparts - n;
    if (s->nterrain > 0) {
        int* no = (int*)vr_realloc_array(s->order, (size_t)s->nparts, sizeof(int));
        float* nk;
        if (!no) return 0;
        s->order = no;
        nk = (float*)vr_realloc_array(s->order_key, (size_t)s->nparts, sizeof(float));
        if (!nk) return 0;
        s->order_key = nk;
    }
    return 1;
}

typedef struct {
    uint32_t key;
    int part;
} gentry;

typedef struct {
    gentry* e;
    int n;
    int* big;
    int nbig;
    float cs;
} ogrid;

static uint32_t ghash(int x, int y, int z)
{
    return (uint32_t)x * 73856093u ^ (uint32_t)y * 19349663u ^ (uint32_t)z * 83492791u;
}

static int gcmp(const void* a, const void* b)
{
    uint32_t ka = ((const gentry*)a)->key, kb = ((const gentry*)b)->key;
    return ka < kb ? -1 : ka > kb;
}

static int occluder_ok(const vr_scene* s, const vr_rpart* rp)
{
    const vr_inst* in = &s->place.inst[rp->inst];
    return !rp->terrain && !rp->hidden && in->transparency < 0.5f && rp->tpl >= 0;
}

static void grid_build(const vr_scene* s, ogrid* g)
{
    int i, cap = 0;
    memset(g, 0, sizeof(*g));
    g->cs = 8.0f;
    for (i = 0; i < s->nparts; i++) {
        const vr_rpart* rp = &s->parts[i];
        int x0, y0, z0, x1, y1, z1, x, y, z;
        long cells;
        if (!occluder_ok(s, rp)) continue;
        x0 = (int)floorf(rp->bmin.x / g->cs); x1 = (int)floorf(rp->bmax.x / g->cs);
        y0 = (int)floorf(rp->bmin.y / g->cs); y1 = (int)floorf(rp->bmax.y / g->cs);
        z0 = (int)floorf(rp->bmin.z / g->cs); z1 = (int)floorf(rp->bmax.z / g->cs);
        cells = (long)(x1 - x0 + 1) * (long)(y1 - y0 + 1) * (long)(z1 - z0 + 1);
        if (cells > 256 || cells <= 0) {
            int* nb = (int*)vr_realloc_array(g->big, (size_t)g->nbig + 1, sizeof(int));
            if (!nb) continue;
            g->big = nb;
            g->big[g->nbig++] = i;
            continue;
        }
        for (x = x0; x <= x1; x++)
            for (y = y0; y <= y1; y++)
                for (z = z0; z <= z1; z++) {
                    if (g->n >= cap) {
                        int nc = cap ? cap * 2 : 1024;
                        gentry* ne = (gentry*)vr_realloc_array(g->e, (size_t)nc, sizeof(gentry));
                        if (!ne) return;
                        g->e = ne;
                        cap = nc;
                    }
                    g->e[g->n].key = ghash(x, y, z);
                    g->e[g->n].part = i;
                    g->n++;
                }
    }
    if (g->n) qsort(g->e, (size_t)g->n, sizeof(gentry), gcmp);
}

static void grid_free(ogrid* g)
{
    free(g->e);
    free(g->big);
    memset(g, 0, sizeof(*g));
}

static int point_in_part(const vr_scene* s, int pi, v3 q)
{
    const vr_rpart* rp = &s->parts[pi];
    const vr_inst* in = &s->place.inst[rp->inst];
    v3 l;
    if (q.x < rp->bmin.x || q.y < rp->bmin.y || q.z < rp->bmin.z || q.x > rp->bmax.x || q.y > rp->bmax.y || q.z > rp->bmax.z) return 0;
    l = cf_inv_rotate(&in->cf, v3sub(q, in->cf.p));
    return fabsf(l.x) < in->size.x * 0.5f && fabsf(l.y) < in->size.y * 0.5f && fabsf(l.z) < in->size.z * 0.5f;
}

static int grid_hit(const vr_scene* s, const ogrid* g, v3 q, int self)
{
    int lo = 0, hi = g->n, i;
    uint32_t key = ghash((int)floorf(q.x / g->cs), (int)floorf(q.y / g->cs), (int)floorf(q.z / g->cs));
    for (i = 0; i < g->nbig; i++)
        if (g->big[i] != self && point_in_part(s, g->big[i], q)) return 1;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (g->e[mid].key < key) lo = mid + 1;
        else hi = mid;
    }
    for (i = lo; i < g->n && g->e[i].key == key; i++)
        if (g->e[i].part != self && point_in_part(s, g->e[i].part, q)) return 1;
    return 0;
}

static void material_tweak(int material, v3* base, float* spec, float* emissive, float* mult)
{
    *spec = 0.0f;
    *emissive = 0.0f;
    *mult = 1.0f;
    switch (material) {
    case 272: *spec = 0.08f; break;
    case 288: *emissive = 1.0f; break;
    case 512: case 528: *mult = 0.92f; break;
    case 784: *spec = 0.15f; break;
    case 800: case 816: case 832: case 848: case 864: case 880: case 896: case 912: case 788: case 820: case 836: *mult = 0.9f; break;
    case 1040: *mult = 0.8f; *spec = 0.2f; break;
    case 1056: case 1088: *mult = 0.85f; *spec = 0.45f; break;
    case 1072: *mult = 0.9f; *spec = 0.35f; break;
    case 1280: case 1284: *mult = 0.93f; break;
    case 1296: *mult = 1.0f; break;
    case 1312: *mult = 0.92f; break;
    case 1328: *mult = 1.05f; *spec = 0.1f; break;
    case 1536: case 1552: *spec = 0.4f; break;
    case 1568: *spec = 0.6f; break;
    default: break;
    }
    (void)base;
}

static void light_vertex(v3 base, float ao, float mult, float* out)
{
    float k = sqrtf(ao * mult);
    out[0] = powf(base.x > 0 ? base.x : 0, 1.1f) * k;
    out[1] = powf(base.y > 0 ? base.y : 0, 1.1f) * k;
    out[2] = powf(base.z > 0 ? base.z : 0, 1.1f) * k;
}

static void rebuild_part(vr_scene* s, vr_rpart* rp, const ogrid* grid)
{
    vr_inst* in = &s->place.inst[rp->inst];
    const vr_mesh* m;
    int tpl, i;
    v3 dims, off, bmin, bmax;
    float spec, emissive, mult;
    rp->version = in->version;
    rp->hidden = !in->alive || rp->inst == s->camera_part || !in_workspace(s, rp->inst) || in->transparency >= 0.999f;
    part_shape(s, in, &tpl, &dims, &off);
    if (dims.x <= 0 || dims.y <= 0 || dims.z <= 0 || !(dims.x < 1e6f && dims.y < 1e6f && dims.z < 1e6f)) rp->hidden = 1;
    if (rp->tpl != tpl) {
        free(rp->wp);
        free(rp->wn);
        free(rp->col);
        free(rp->fn);
        m = &s->tpl[tpl];
        rp->wp = (v3*)malloc(sizeof(v3) * (size_t)m->nv);
        rp->wn = (v3*)malloc(sizeof(v3) * (size_t)m->nv);
        rp->col = (float*)malloc(sizeof(float) * 3 * (size_t)m->nv);
        rp->fn = (v3*)malloc(sizeof(v3) * (size_t)m->ntri);
        if (!rp->wp || !rp->wn || !rp->col || !rp->fn) {
            free(rp->wp); free(rp->wn); free(rp->col); free(rp->fn);
            rp->wp = rp->wn = rp->fn = NULL;
            rp->col = NULL;
            rp->tpl = -1;
            rp->hidden = 1;
            return;
        }
        rp->tpl = tpl;
        rp->nv = m->nv;
    }
    m = &s->tpl[rp->tpl];
    bmin = v3make(1e30f, 1e30f, 1e30f);
    bmax = v3make(-1e30f, -1e30f, -1e30f);
    for (i = 0; i < m->nv; i++) {
        v3 lp = v3add(off, v3mul(m->p[i], dims));
        v3 ln = v3make(m->n[i].x / dims.x, m->n[i].y / dims.y, m->n[i].z / dims.z);
        v3 w = cf_point(&in->cf, lp);
        rp->wp[i] = w;
        rp->wn[i] = v3norm(cf_rotate(&in->cf, ln));
        if (w.x < bmin.x) bmin.x = w.x;
        if (w.y < bmin.y) bmin.y = w.y;
        if (w.z < bmin.z) bmin.z = w.z;
        if (w.x > bmax.x) bmax.x = w.x;
        if (w.y > bmax.y) bmax.y = w.y;
        if (w.z > bmax.z) bmax.z = w.z;
    }
    for (i = 0; i < m->ntri; i++) {
        const int* id = &m->idx[i * 3];
        rp->fn[i] = v3norm(v3cross(v3sub(rp->wp[id[1]], rp->wp[id[0]]), v3sub(rp->wp[id[2]], rp->wp[id[0]])));
    }
    rp->bmin = bmin;
    rp->bmax = bmax;
    rp->center = v3scale(v3add(bmin, bmax), 0.5f);
    rp->radius = v3len(v3sub(bmax, rp->center));
    rp->alpha = 1.0f - in->transparency;
    if (rp->alpha < 0) rp->alpha = 0;
    if (rp->alpha > 1) rp->alpha = 1;
    rp->material = in->material;
    material_tweak(in->material, &in->color, &spec, &emissive, &mult);
    if (in->material == 1568 && rp->alpha < 1.0f) rp->alpha *= 0.85f;
    rp->spec = spec;
    rp->emissive = emissive;
    for (i = 0; i < m->nv; i++) {
        float ao = 1.0f;
        if (grid && !rp->hidden) {
            v3 n = rp->wn[i], t1, t2, p = rp->wp[i];
            int hits = 0, k;
            t1 = fabsf(n.y) < 0.9f ? v3norm(v3cross(n, v3make(0, 1, 0))) : v3norm(v3cross(n, v3make(1, 0, 0)));
            t2 = v3cross(n, t1);
            for (k = 0; k < 5; k++) {
                v3 d = n;
                if (k == 1) d = v3add(n, t1);
                else if (k == 2) d = v3sub(n, t1);
                else if (k == 3) d = v3add(n, t2);
                else if (k == 4) d = v3sub(n, t2);
                d = v3scale(v3norm(d), 0.7f);
                if (grid_hit(s, grid, v3add(p, d), (int)(rp - s->parts))) hits++;
            }
            ao = 1.0f - 0.1f * (float)hits;
            if (ao < 0.6f) ao = 0.6f;
        }
        light_vertex(in->color, emissive > 0 ? 1.0f : ao, mult, &rp->col[i * 3]);
    }
}

void vr_update_parts(vr_scene* s)
{
    int i, any_static = 0;
    ogrid grid;
    static const ogrid* none = NULL;
    for (i = 0; i < s->nparts; i++) {
        vr_rpart* rp = &s->parts[i];
        if (rp->terrain) continue;
        if (rp->version != s->place.inst[rp->inst].version || rp->tpl < 0) {
            if (rp->tpl >= 0) rp->dynamic = 1;
            else any_static = 1;
        }
    }
    if (any_static) {
        for (i = 0; i < s->nparts; i++)
            if (!s->parts[i].terrain && s->parts[i].tpl < 0) rebuild_part(s, &s->parts[i], none);
        grid_build(s, &grid);
        for (i = 0; i < s->nparts; i++) {
            vr_rpart* rp = &s->parts[i];
            if (!rp->terrain && !rp->dynamic) rebuild_part(s, rp, &grid);
        }
        for (i = 0; i < s->nparts; i++) {
            vr_rpart* rp = &s->parts[i];
            if (!rp->terrain && rp->dynamic && rp->version != s->place.inst[rp->inst].version) rebuild_part(s, rp, &grid);
        }
        grid_free(&grid);
        return;
    }
    for (i = 0; i < s->nparts; i++) {
        vr_rpart* rp = &s->parts[i];
        if (!rp->terrain && rp->version != s->place.inst[rp->inst].version) rebuild_part(s, rp, NULL);
    }
}

static int ray_tri(v3 o, v3 d, v3 a, v3 b, v3 c, float* t)
{
    v3 e1 = v3sub(b, a), e2 = v3sub(c, a);
    v3 pv = v3cross(d, e2);
    float det = v3dot(e1, pv), inv, u, v;
    v3 tv, qv;
    if (fabsf(det) < 1e-9f) return 0;
    inv = 1.0f / det;
    tv = v3sub(o, a);
    u = v3dot(tv, pv) * inv;
    if (u < 0 || u > 1) return 0;
    qv = v3cross(tv, e1);
    v = v3dot(d, qv) * inv;
    if (v < 0 || u + v > 1) return 0;
    *t = v3dot(e2, qv) * inv;
    return *t > 0;
}

static int ray_aabb(v3 o, v3 inv, v3 bmin, v3 bmax, float maxt)
{
    float t0 = 0, t1 = maxt, a, b, tmp;
    a = (bmin.x - o.x) * inv.x; b = (bmax.x - o.x) * inv.x;
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (a > t0) t0 = a;
    if (b < t1) t1 = b;
    if (t0 > t1) return 0;
    a = (bmin.y - o.y) * inv.y; b = (bmax.y - o.y) * inv.y;
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (a > t0) t0 = a;
    if (b < t1) t1 = b;
    if (t0 > t1) return 0;
    a = (bmin.z - o.z) * inv.z; b = (bmax.z - o.z) * inv.z;
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (a > t0) t0 = a;
    if (b < t1) t1 = b;
    return t0 <= t1;
}

int vr_raycast(const vr_scene* s, v3 o, v3 d, float maxt, int mode, float* out_t, v3* out_n, int* out_part)
{
    int i, t, hit = 0;
    float best = maxt;
    v3 inv = v3make(fabsf(d.x) > 1e-12f ? 1.0f / d.x : 1e30f, fabsf(d.y) > 1e-12f ? 1.0f / d.y : 1e30f, fabsf(d.z) > 1e-12f ? 1.0f / d.z : 1e30f);
    for (i = 0; i < s->nparts; i++) {
        const vr_rpart* rp = &s->parts[i];
        const vr_mesh* m;
        if (rp->hidden || rp->tpl < 0 || rp->blades) continue;
        if (mode == 0 && (!s->place.inst[rp->inst].cancollide || rp->alpha < 0.2f)) continue;
        if (mode == 1 && rp->alpha < 0.6f) continue;
        if (!ray_aabb(o, inv, rp->bmin, rp->bmax, best)) continue;
        m = VR_PART_MESH(s, rp);
        for (t = 0; t < m->ntri; t++) {
            const int* id = &m->idx[t * 3];
            float tt;
            if (ray_tri(o, d, rp->wp[id[0]], rp->wp[id[1]], rp->wp[id[2]], &tt) && tt < best) {
                best = tt;
                hit = 1;
                if (out_n) *out_n = rp->fn[t];
                if (out_part) *out_part = i;
            }
        }
    }
    if (hit && out_t) *out_t = best;
    return hit;
}
