#include "scene.h"
#include <stdlib.h>
#include <string.h>

#define TV 4.0f
#define TGROUP 8
#define BCELL 16.0f
#define BDENSITY 2.2f

static const unsigned char tcolor[23][3] = {
    {0,0,0},{12,84,92},{111,126,62},{88,89,86},{152,152,152},{138,97,73},{207,203,167},{172,148,108},{99,100,102},{221,228,229},{235,253,255},{148,124,95},
    {121,112,98},{75,74,74},{140,130,104},{255,24,67},{80,84,84},{134,134,118},{204,210,223},{106,134,64},{255,255,254},{255,243,192},{143,144,135}
};

typedef struct tgrid {
    int x0, y0, z0, nx, ny, nz;
    unsigned char* mat;
    unsigned char* occ;
} tgrid;

static int i32be(const unsigned char* p, int col)
{
    return (int)((uint32_t)p[col] << 24 | (uint32_t)p[col + 3] << 16 | (uint32_t)p[col + 6] << 8 | (uint32_t)p[col + 9]);
}

static int grid_walk(const unsigned char* b, size_t n, tgrid* g, int fill)
{
    size_t pos = 2;
    int side, cx = 0, cy = 0, cz = 0, any = 0;
    long cv;
    if (n < 2 || b[0] != 1 || b[1] > 6) return 0;
    side = 1 << b[1];
    cv = (long)side * side * side;
    while (pos < n) {
        long filled = 0;
        if (pos + 12 > n) return 0;
        cx += i32be(b, (int)pos);
        cy += i32be(b, (int)pos + 1);
        cz += i32be(b, (int)pos + 2);
        pos += 12;
        if (cx < -4096 || cx > 4096 || cy < -4096 || cy > 4096 || cz < -4096 || cz > 4096) return 0;
        if (!fill) {
            int ax = cx * side, ay = cy * side, az = cz * side;
            if (!any) {
                g->x0 = ax; g->y0 = ay; g->z0 = az;
                g->nx = ax + side; g->ny = ay + side; g->nz = az + side;
                any = 1;
            } else {
                if (ax < g->x0) g->x0 = ax;
                if (ay < g->y0) g->y0 = ay;
                if (az < g->z0) g->z0 = az;
                if (ax + side > g->nx) g->nx = ax + side;
                if (ay + side > g->ny) g->ny = ay + side;
                if (az + side > g->nz) g->nz = az + side;
            }
        }
        while (filled < cv) {
            int flag, m, o = 255;
            long run = 1, k;
            if (pos >= n) return 0;
            flag = b[pos++];
            m = flag & 63;
            if (flag & 64) {
                if (pos >= n) return 0;
                o = b[pos++];
            }
            if (flag & 128) {
                int len;
                if (pos >= n) return 0;
                len = b[pos++];
                if (len == 0) {
                    if (pos >= n) return 0;
                    pos++;
                } else run = len + 1;
            }
            if (run > cv - filled) return 0;
            if (fill && m > 1 && m < 23 && o > 0) {
                for (k = 0; k < run; k++) {
                    long cell = filled + k;
                    int x = cx * side + (int)(cell % side) - g->x0;
                    int z = cz * side + (int)(cell / side % side) - g->z0;
                    int y = cy * side + (int)(cell / ((long)side * side)) - g->y0;
                    size_t at = ((size_t)y * g->nz + z) * g->nx + x;
                    g->mat[at] = (unsigned char)m;
                    g->occ[at] = (unsigned char)o;
                }
            }
            filled += run;
        }
    }
    return fill ? 1 : any;
}

static int grid_decode(const unsigned char* b, size_t n, tgrid* g)
{
    size_t cells;
    memset(g, 0, sizeof(*g));
    if (!grid_walk(b, n, g, 0)) return 0;
    g->nx -= g->x0;
    g->ny -= g->y0;
    g->nz -= g->z0;
    cells = (size_t)g->nx * g->ny * g->nz;
    if (cells > (size_t)64 * 1024 * 1024) return 0;
    g->mat = (unsigned char*)calloc(cells, 1);
    g->occ = (unsigned char*)calloc(cells, 1);
    if (!g->mat || !g->occ || !grid_walk(b, n, g, 1)) {
        free(g->mat);
        free(g->occ);
        memset(g, 0, sizeof(*g));
        return 0;
    }
    return 1;
}

static float dens(const tgrid* g, int x, int y, int z)
{
    if (x < 0 || y < 0 || z < 0 || x >= g->nx || y >= g->ny || z >= g->nz) return 0.0f;
    return g->occ[((size_t)y * g->nz + z) * g->nx + x] * (1.0f / 255.0f);
}

static int matat(const tgrid* g, int x, int y, int z)
{
    if (x < 0 || y < 0 || z < 0 || x >= g->nx || y >= g->ny || z >= g->nz) return 0;
    return g->mat[((size_t)y * g->nz + z) * g->nx + x];
}

static int part_material(int m)
{
    switch (m) {
    case 2: return 1280;
    case 19: return 1284;
    case 6: return 1296;
    case 9: case 10: case 18: return 1536;
    case 7: return 512;
    default: return 848;
    }
}

typedef struct tbuild {
    v3* p;
    v3* n;
    float* c;
    int* mat;
    int nv, cap;
    int* idx;
    int ni, icap;
} tbuild;

static int tb_vert(tbuild* b, v3 p, v3 n, const float* c, int mat)
{
    if (b->nv >= b->cap) {
        int nc = b->cap ? b->cap * 2 : 1024;
        v3* np_ = (v3*)vr_realloc_array(b->p, (size_t)nc, sizeof(v3));
        v3* nn;
        float* ncol;
        int* nm;
        if (!np_) return -1;
        b->p = np_;
        nn = (v3*)vr_realloc_array(b->n, (size_t)nc, sizeof(v3));
        if (!nn) return -1;
        b->n = nn;
        ncol = (float*)vr_realloc_array(b->c, (size_t)nc * 3, sizeof(float));
        if (!ncol) return -1;
        b->c = ncol;
        nm = (int*)vr_realloc_array(b->mat, (size_t)nc, sizeof(int));
        if (!nm) return -1;
        b->mat = nm;
        b->cap = nc;
    }
    b->p[b->nv] = p;
    b->n[b->nv] = n;
    b->c[b->nv * 3] = c[0];
    b->c[b->nv * 3 + 1] = c[1];
    b->c[b->nv * 3 + 2] = c[2];
    b->mat[b->nv] = mat;
    return b->nv++;
}

static int tb_tri(tbuild* b, int a, int c, int d)
{
    if (b->ni + 3 > b->icap) {
        int nc = b->icap ? b->icap * 2 : 3072;
        int* ni = (int*)vr_realloc_array(b->idx, (size_t)nc, sizeof(int));
        if (!ni) return 0;
        b->idx = ni;
        b->icap = nc;
    }
    b->idx[b->ni++] = a;
    b->idx[b->ni++] = c;
    b->idx[b->ni++] = d;
    return 1;
}

static void tb_free(tbuild* b)
{
    free(b->p);
    free(b->n);
    free(b->c);
    free(b->mat);
    free(b->idx);
    memset(b, 0, sizeof(*b));
}

static void lit_color(int m, float* out)
{
    int i;
    for (i = 0; i < 3; i++) out[i] = powf(tcolor[m][i] / 255.0f, 1.1f);
}

static uint32_t rng_next(uint32_t* s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static float rng_unit(uint32_t* s)
{
    return (float)(rng_next(s) >> 8) * (1.0f / 16777216.0f);
}

static vr_rpart* add_part(vr_scene* s, int terrain_inst)
{
    vr_rpart* np_ = (vr_rpart*)vr_realloc_array(s->parts, (size_t)s->nparts + 1, sizeof(vr_rpart));
    vr_rpart* rp;
    if (!np_) return NULL;
    s->parts = np_;
    rp = &s->parts[s->nparts];
    memset(rp, 0, sizeof(*rp));
    rp->inst = terrain_inst;
    rp->tpl = TPL_BOX;
    rp->alpha = 1.0f;
    rp->terrain = 1;
    return rp;
}

static int finish_part(vr_scene* s, vr_rpart* rp, const tbuild* b, const int* tris, int ntri, int material)
{
    int* remap = (int*)malloc(sizeof(int) * (size_t)b->nv);
    vr_mesh* m;
    int i, nv = 0;
    v3 bmin = v3make(1e30f, 1e30f, 1e30f), bmax = v3make(-1e30f, -1e30f, -1e30f);
    if (!remap) return 0;
    for (i = 0; i < b->nv; i++) remap[i] = -1;
    for (i = 0; i < ntri * 3; i++) {
        int v = b->idx[tris[i / 3] * 3 + i % 3];
        if (remap[v] < 0) remap[v] = nv++;
    }
    m = (vr_mesh*)calloc(1, sizeof(vr_mesh));
    if (!m) { free(remap); return 0; }
    m->nv = nv;
    m->ntri = ntri;
    m->idx = (int*)malloc(sizeof(int) * (size_t)ntri * 3);
    rp->wp = (v3*)malloc(sizeof(v3) * (size_t)nv);
    rp->wn = (v3*)malloc(sizeof(v3) * (size_t)nv);
    rp->col = (float*)malloc(sizeof(float) * 3 * (size_t)nv);
    rp->fn = (v3*)malloc(sizeof(v3) * (size_t)ntri);
    rp->mesh = m;
    rp->nv = nv;
    if (!m->idx || !rp->wp || !rp->wn || !rp->col || !rp->fn) {
        free(remap);
        rp->hidden = 1;
        return 0;
    }
    for (i = 0; i < b->nv; i++) {
        int r = remap[i];
        if (r < 0) continue;
        rp->wp[r] = b->p[i];
        rp->wn[r] = b->n[i];
        rp->col[r * 3] = b->c[i * 3];
        rp->col[r * 3 + 1] = b->c[i * 3 + 1];
        rp->col[r * 3 + 2] = b->c[i * 3 + 2];
        if (b->p[i].x < bmin.x) bmin.x = b->p[i].x;
        if (b->p[i].y < bmin.y) bmin.y = b->p[i].y;
        if (b->p[i].z < bmin.z) bmin.z = b->p[i].z;
        if (b->p[i].x > bmax.x) bmax.x = b->p[i].x;
        if (b->p[i].y > bmax.y) bmax.y = b->p[i].y;
        if (b->p[i].z > bmax.z) bmax.z = b->p[i].z;
    }
    for (i = 0; i < ntri; i++) {
        int k;
        for (k = 0; k < 3; k++) m->idx[i * 3 + k] = remap[b->idx[tris[i] * 3 + k]];
        rp->fn[i] = v3norm(v3cross(v3sub(rp->wp[m->idx[i * 3 + 1]], rp->wp[m->idx[i * 3]]), v3sub(rp->wp[m->idx[i * 3 + 2]], rp->wp[m->idx[i * 3]])));
    }
    free(remap);
    rp->bmin = bmin;
    rp->bmax = bmax;
    rp->center = v3scale(v3add(bmin, bmax), 0.5f);
    rp->radius = v3len(v3sub(bmax, rp->center));
    rp->material = material;
    s->nparts++;
    return 1;
}

static v3 grad(const tgrid* g, v3 q)
{
    int x = (int)floorf(q.x), y = (int)floorf(q.y), z = (int)floorf(q.z);
    float fx = q.x - x, fy = q.y - y, fz = q.z - z;
    v3 r = v3make(0, 0, 0);
    int dx, dy, dz;
    for (dx = 0; dx < 2; dx++)
        for (dy = 0; dy < 2; dy++)
            for (dz = 0; dz < 2; dz++) {
                int X = x + dx, Y = y + dy, Z = z + dz;
                float w = (dx ? fx : 1 - fx) * (dy ? fy : 1 - fy) * (dz ? fz : 1 - fz);
                r.x += w * (dens(g, X + 1, Y, Z) - dens(g, X - 1, Y, Z));
                r.y += w * (dens(g, X, Y + 1, Z) - dens(g, X, Y - 1, Z));
                r.z += w * (dens(g, X, Y, Z + 1) - dens(g, X, Y, Z - 1));
            }
    return v3norm(v3scale(r, -1.0f));
}

static int mesh_grid(vr_scene* s, const tgrid* g, int terrain_inst, tbuild* b, int** out_group, int* out_gx, int* out_gz)
{
    int cx = g->nx + 1, cy = g->ny + 1, cz = g->nz + 1;
    size_t ncell = (size_t)cx * cy * cz;
    int* cv = (int*)malloc(sizeof(int) * ncell);
    int x, y, z, gx, gz;
    int* tgroup;
    int tcap = 0, nt = 0;
    (void)s;
    (void)terrain_inst;
    if (!cv) return 0;
    for (y = 0; y < cy; y++)
        for (z = 0; z < cz; z++)
            for (x = 0; x < cx; x++) {
                float d[8];
                int k, inside = 0, best = 0;
                float bo = 0;
                v3 acc = v3make(0, 0, 0);
                int ne = 0;
                static const int e[12][2] = { {0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7} };
                cv[((size_t)y * cz + z) * cx + x] = -1;
                for (k = 0; k < 8; k++) {
                    int X = x - 1 + (k & 1), Y = y - 1 + ((k >> 2) & 1), Z = z - 1 + ((k >> 1) & 1);
                    d[k] = dens(g, X, Y, Z);
                    if (d[k] >= 0.5f) inside |= 1 << k;
                    if (d[k] > bo) { bo = d[k]; best = matat(g, X, Y, Z); }
                }
                if (inside == 0 || inside == 255) continue;
                for (k = 0; k < 12; k++) {
                    int a = e[k][0], c = e[k][1];
                    if (((inside >> a) & 1) != ((inside >> c) & 1)) {
                        float t = (0.5f - d[a]) / (d[c] - d[a]);
                        v3 pa = v3make((float)(a & 1), (float)((a >> 2) & 1), (float)((a >> 1) & 1));
                        v3 pc = v3make((float)(c & 1), (float)((c >> 2) & 1), (float)((c >> 1) & 1));
                        acc = v3add(acc, v3lerp(pa, pc, t));
                        ne++;
                    }
                }
                {
                    v3 q = v3add(v3make((float)x - 1, (float)y - 1, (float)z - 1), v3scale(acc, 1.0f / (float)ne));
                    v3 wp = v3make((g->x0 + q.x) * TV + TV * 0.5f, (g->y0 + q.y) * TV + TV * 0.5f, (g->z0 + q.z) * TV + TV * 0.5f);
                    float col[3];
                    if (best < 2 || best > 22) best = 2;
                    lit_color(best, col);
                    cv[((size_t)y * cz + z) * cx + x] = tb_vert(b, wp, grad(g, q), col, best);
                }
            }
    gx = (g->nx + TGROUP - 1) / TGROUP;
    gz = (g->nz + TGROUP - 1) / TGROUP;
    tgroup = NULL;
    for (y = -1; y < g->ny; y++)
        for (z = -1; z < g->nz; z++)
            for (x = -1; x < g->nx; x++) {
                int axis;
                int s0 = dens(g, x, y, z) >= 0.5f;
                for (axis = 0; axis < 3; axis++) {
                    int X = x + (axis == 0), Y = y + (axis == 1), Z = z + (axis == 2);
                    int s1 = dens(g, X, Y, Z) >= 0.5f;
                    int q[4], k, ok = 1;
                    if (s0 == s1) continue;
                    for (k = 0; k < 4; k++) {
                        int a = k & 1, c = k >> 1;
                        int ux, uy, uz;
                        if (axis == 0) { ux = X; uy = y + a; uz = z + c; }
                        else if (axis == 1) { ux = x + a; uz = z + c; uy = Y; }
                        else { ux = x + a; uy = y + c; uz = Z; }
                        if (ux < 0 || uy < 0 || uz < 0 || ux >= cx || uy >= cy || uz >= cz) { ok = 0; break; }
                        q[k] = cv[((size_t)uy * cz + uz) * cx + ux];
                        if (q[k] < 0) { ok = 0; break; }
                    }
                    if (!ok) continue;
                    {
                        v3 out = axis == 0 ? v3make(s0 ? 1.0f : -1.0f, 0, 0) : axis == 1 ? v3make(0, s0 ? 1.0f : -1.0f, 0) : v3make(0, 0, s0 ? 1.0f : -1.0f);
                        int a0 = q[0], a1 = q[1], a2 = q[3], a3 = q[2];
                        v3 fn = v3cross(v3sub(b->p[a1], b->p[a0]), v3sub(b->p[a2], b->p[a0]));
                        int grp = ((z < 0 ? 0 : z) / TGROUP) * gx + ((x < 0 ? 0 : x) / TGROUP);
                        if (v3dot(fn, out) < 0) { int t = a1; a1 = a3; a3 = t; }
                        if (!tb_tri(b, a0, a1, a2) || !tb_tri(b, a0, a2, a3)) { free(cv); free(tgroup); return 0; }
                        if (nt + 2 > tcap) {
                            int nc = tcap ? tcap * 2 : 4096;
                            int* ng = (int*)vr_realloc_array(tgroup, (size_t)nc, sizeof(int));
                            if (!ng) { free(cv); free(tgroup); return 0; }
                            tgroup = ng;
                            tcap = nc;
                        }
                        tgroup[nt++] = grp;
                        tgroup[nt++] = grp;
                    }
                }
            }
    free(cv);
    *out_group = tgroup;
    *out_gx = gx;
    *out_gz = gz;
    return 1;
}

static void relax_mesh(tbuild* b)
{
    v3* sum = (v3*)calloc((size_t)b->nv, sizeof(v3));
    int* cnt = (int*)calloc((size_t)b->nv, sizeof(int));
    int it, i, k;
    if (!sum || !cnt) { free(sum); free(cnt); return; }
    for (it = 0; it < 3; it++) {
        memset(sum, 0, sizeof(v3) * (size_t)b->nv);
        memset(cnt, 0, sizeof(int) * (size_t)b->nv);
        for (i = 0; i < b->ni; i += 3)
            for (k = 0; k < 3; k++) {
                int a = b->idx[i + k], c = b->idx[i + (k + 1) % 3];
                sum[a] = v3add(sum[a], b->p[c]);
                cnt[a]++;
                sum[c] = v3add(sum[c], b->p[a]);
                cnt[c]++;
            }
        for (i = 0; i < b->nv; i++)
            if (cnt[i]) b->p[i] = v3lerp(b->p[i], v3scale(sum[i], 1.0f / (float)cnt[i]), 0.5f);
    }
    memset(sum, 0, sizeof(v3) * (size_t)b->nv);
    for (i = 0; i < b->ni; i += 3) {
        v3 fn = v3cross(v3sub(b->p[b->idx[i + 1]], b->p[b->idx[i]]), v3sub(b->p[b->idx[i + 2]], b->p[b->idx[i]]));
        for (k = 0; k < 3; k++) sum[b->idx[i + k]] = v3add(sum[b->idx[i + k]], fn);
    }
    for (i = 0; i < b->nv; i++)
        b->n[i] = v3norm(v3add(v3norm(sum[i]), v3scale(b->n[i], 0.25f)));
    free(sum);
    free(cnt);
}

static int build_blades(vr_scene* s, const tbuild* b, int terrain_inst)
{
    v3 mn = v3make(1e30f, 1e30f, 1e30f), mx = v3make(-1e30f, -1e30f, -1e30f);
    int i, bx, bz, nb, ntri = b->ni / 3;
    int* cell;
    int* order;
    int* start;
    uint32_t seed = 0x9e3779b9u;
    tbuild bl;
    for (i = 0; i < b->nv; i++) {
        if (b->p[i].x < mn.x) mn.x = b->p[i].x;
        if (b->p[i].z < mn.z) mn.z = b->p[i].z;
        if (b->p[i].x > mx.x) mx.x = b->p[i].x;
        if (b->p[i].z > mx.z) mx.z = b->p[i].z;
    }
    if (mn.x > mx.x) return 1;
    bx = (int)((mx.x - mn.x) / BCELL) + 1;
    bz = (int)((mx.z - mn.z) / BCELL) + 1;
    nb = bx * bz;
    memset(&bl, 0, sizeof(bl));
    cell = (int*)malloc(sizeof(int) * (size_t)(ntri ? ntri : 1));
    order = (int*)malloc(sizeof(int) * (size_t)(ntri ? ntri : 1));
    start = (int*)calloc((size_t)nb + 1, sizeof(int));
    if (!cell || !order || !start) { free(cell); free(order); free(start); return 0; }
    for (i = 0; i < ntri; i++) {
        const int* id = &b->idx[i * 3];
        v3 c = v3scale(v3add(v3add(b->p[id[0]], b->p[id[1]]), b->p[id[2]]), 1.0f / 3.0f);
        int ix = (int)((c.x - mn.x) / BCELL), iz = (int)((c.z - mn.z) / BCELL);
        if (ix >= bx) ix = bx - 1;
        if (iz >= bz) iz = bz - 1;
        cell[i] = iz * bx + ix;
        start[cell[i] + 1]++;
    }
    for (i = 0; i < nb; i++) start[i + 1] += start[i];
    {
        int* fill = (int*)malloc(sizeof(int) * (size_t)nb);
        if (!fill) { free(cell); free(order); free(start); return 0; }
        memcpy(fill, start, sizeof(int) * (size_t)nb);
        for (i = 0; i < ntri; i++) order[fill[cell[i]]++] = i;
        free(fill);
    }
    for (i = 0; i < nb; i++) {
        int k, nbt = 0;
        int* tris;
        bl.nv = 0;
        bl.ni = 0;
        for (k = start[i]; k < start[i + 1]; k++) {
            const int* id = &b->idx[order[k] * 3];
            v3 a = b->p[id[0]], c = b->p[id[1]], d = b->p[id[2]];
            v3 fn = v3cross(v3sub(c, a), v3sub(d, a));
            float area = v3len(fn) * 0.5f;
            v3 n = v3norm(fn);
            float want;
            int cnt, j, m = b->mat[id[0]];
            if (m != 2 && m != 19) continue;
            if (n.y < 0.55f) continue;
            want = area * BDENSITY;
            cnt = (int)want;
            if (rng_unit(&seed) < want - (float)cnt) cnt++;
            for (j = 0; j < cnt; j++) {
                float u = rng_unit(&seed), v = rng_unit(&seed), ang = rng_unit(&seed) * 6.2831853f;
                float h = 1.3f + rng_unit(&seed) * 1.5f, w = 0.11f + rng_unit(&seed) * 0.08f;
                float lean = 0.35f + rng_unit(&seed) * 0.75f, lang = rng_unit(&seed) * 6.2831853f;
                float shade = 0.8f + rng_unit(&seed) * 0.35f, dry = rng_unit(&seed);
                v3 base, side, tip, mid, ln;
                float cb[3], ct[3], cm[3];
                int v0, v1, v2, v3_;
                if (u + v > 1) { u = 1 - u; v = 1 - v; }
                base = v3add(a, v3add(v3scale(v3sub(c, a), u), v3scale(v3sub(d, a), v)));
                base.y -= 0.15f;
                side = v3make(cosf(ang) * w, 0, sinf(ang) * w);
                tip = v3add(base, v3make(cosf(lang) * lean, h, sinf(lang) * lean));
                mid = v3add(base, v3make(cosf(lang) * lean * 0.3f, h * 0.55f, sinf(lang) * lean * 0.3f));
                mid = v3add(mid, v3scale(side, 0.55f));
                ln = v3norm(v3add(n, v3make(cosf(lang) * 0.35f, 0.4f, sinf(lang) * 0.35f)));
                lit_color(m, cb);
                lit_color(m, ct);
                if (dry > 0.82f) { ct[0] *= 1.35f; ct[1] *= 1.12f; ct[2] *= 0.7f; }
                else if (dry < 0.2f) { ct[0] *= 0.8f; ct[1] *= 1.02f; ct[2] *= 0.85f; }
                cb[0] *= 0.32f * shade; cb[1] *= 0.38f * shade; cb[2] *= 0.3f * shade;
                ct[0] *= 1.08f * shade; ct[1] *= 1.12f * shade; ct[2] *= 0.9f * shade;
                cm[0] = (cb[0] + ct[0] * 2.0f) / 3.0f; cm[1] = (cb[1] + ct[1] * 2.0f) / 3.0f; cm[2] = (cb[2] + ct[2] * 2.0f) / 3.0f;
                v0 = tb_vert(&bl, v3sub(base, side), ln, cb, m);
                v1 = tb_vert(&bl, v3add(base, side), ln, cb, m);
                v2 = tb_vert(&bl, mid, ln, cm, m);
                v3_ = tb_vert(&bl, tip, ln, ct, m);
                if (v0 < 0 || v1 < 0 || v2 < 0 || v3_ < 0 || !tb_tri(&bl, v0, v1, v2) || !tb_tri(&bl, v0, v2, v3_)) { tb_free(&bl); free(cell); free(order); free(start); return 0; }
                nbt += 2;
            }
        }
        if (!nbt) continue;
        tris = (int*)malloc(sizeof(int) * (size_t)nbt);
        if (!tris) break;
        {
            int nbl = nbt / 2;
            int* perm = (int*)malloc(sizeof(int) * (size_t)(nbl ? nbl : 1));
            if (!perm) { free(tris); break; }
            for (k = 0; k < nbl; k++) perm[k] = k;
            for (k = nbl - 1; k > 0; k--) {
                int r = (int)(rng_next(&seed) % (uint32_t)(k + 1)), t = perm[k];
                perm[k] = perm[r];
                perm[r] = t;
            }
            for (k = 0; k < nbl; k++) {
                tris[k * 2] = perm[k] * 2;
                tris[k * 2 + 1] = perm[k] * 2 + 1;
            }
            free(perm);
        }
        {
            vr_rpart* rp = add_part(s, terrain_inst);
            if (!rp) { free(tris); break; }
            rp->blades = 1;
            finish_part(s, rp, &bl, tris, nbt, 1280);
        }
        free(tris);
    }
    tb_free(&bl);
    free(cell);
    free(order);
    free(start);
    return 1;
}

int vr_terrain_build(vr_scene* s)
{
    int ti = -1, i, gx, gz, ok = 1;
    tgrid g;
    tbuild b;
    int* tgroup = NULL;
    int* tris;
    if (!s->place.smooth_grid || s->place.smooth_grid_len < 3) return 1;
    for (i = 0; i < s->place.count; i++)
        if (s->place.inst[i].alive && !strcmp(s->place.inst[i].cls, "Terrain")) { ti = i; break; }
    if (ti < 0) return 1;
    if (!grid_decode(s->place.smooth_grid, s->place.smooth_grid_len, &g)) {
        vr_log("terrain grid could not be decoded");
        return 1;
    }
    memset(&b, 0, sizeof(b));
    if (!mesh_grid(s, &g, ti, &b, &tgroup, &gx, &gz)) {
        free(g.mat);
        free(g.occ);
        tb_free(&b);
        return 1;
    }
    relax_mesh(&b);
    tris = (int*)malloc(sizeof(int) * (size_t)(b.ni / 3 + 1));
    if (tris) {
        int grp, ntri = b.ni / 3;
        for (grp = 0; grp < gx * gz && ok; grp++) {
            int n = 0, t, mat = 1280, counts[23];
            memset(counts, 0, sizeof(counts));
            for (t = 0; t < ntri; t++)
                if (tgroup[t] == grp) {
                    tris[n++] = t;
                    counts[b.mat[b.idx[t * 3]]]++;
                }
            if (!n) continue;
            {
                int best = 2, k;
                for (k = 2; k < 23; k++) if (counts[k] > counts[best]) best = k;
                mat = part_material(best);
            }
            {
                vr_rpart* rp = add_part(s, ti);
                if (!rp || !finish_part(s, rp, &b, tris, n, mat)) ok = 0;
            }
        }
        free(tris);
    }
    if (ok) build_blades(s, &b, ti);
    vr_log("terrain built %d voxels wide with %d triangles", g.nx, b.ni / 3);
    free(tgroup);
    free(g.mat);
    free(g.occ);
    tb_free(&b);
    return 1;
}
