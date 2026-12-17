#include "vr_internal.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
size_t ZSTD_decompress(void* dst, size_t dst_cap, const void* src, size_t src_size);
unsigned ZSTD_isError(size_t code);

typedef struct {
    const unsigned char* p;
    size_t n;
    size_t i;
    int bad;
} rd;

static int rd_need(rd* r, size_t k)
{
    if (r->bad || k > r->n - r->i) {
        r->bad = 1;
        return 0;
    }
    return 1;
}

static uint32_t rd_u32(rd* r)
{
    uint32_t v;
    if (!rd_need(r, 4)) return 0;
    v = (uint32_t)r->p[r->i] | ((uint32_t)r->p[r->i + 1] << 8) | ((uint32_t)r->p[r->i + 2] << 16) | ((uint32_t)r->p[r->i + 3] << 24);
    r->i += 4;
    return v;
}

static unsigned rd_u8(rd* r)
{
    if (!rd_need(r, 1)) return 0;
    return r->p[r->i++];
}

static float rd_f32(rd* r)
{
    uint32_t u = rd_u32(r);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

static char* rd_string(rd* r, size_t* out_len)
{
    uint32_t len = rd_u32(r);
    char* s;
    if (!rd_need(r, len)) return NULL;
    s = vr_strndup((const char*)r->p + r->i, len);
    r->i += len;
    if (out_len) *out_len = len;
    return s;
}

static int rd_interleaved(rd* r, int count, int width, uint32_t* out)
{
    size_t total = (size_t)count * (size_t)width;
    int i, b;
    const unsigned char* src;
    if (!rd_need(r, total)) return 0;
    src = r->p + r->i;
    for (i = 0; i < count; i++) {
        uint32_t v = 0;
        for (b = 0; b < width; b++)
            v = (v << 8) | src[(size_t)b * count + i];
        out[i] = v;
    }
    r->i += total;
    return 1;
}

static int32_t unzig(uint32_t v) { return (int32_t)((v >> 1) ^ (uint32_t)(-(int32_t)(v & 1))); }

static float rbxfloat(uint32_t v)
{
    uint32_t u = (v >> 1) | (v << 31);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

int vr_lz4_decompress(const unsigned char* src, size_t src_len, unsigned char* dst, size_t dst_len)
{
    size_t si = 0, di = 0;
    while (si < src_len) {
        unsigned token = src[si++];
        size_t lit = token >> 4, mlen, off, k;
        if (lit == 15) {
            unsigned b;
            do {
                if (si >= src_len) return 0;
                b = src[si++];
                lit += b;
            } while (b == 255);
        }
        if (lit > src_len - si || lit > dst_len - di) return 0;
        memcpy(dst + di, src + si, lit);
        si += lit;
        di += lit;
        if (si >= src_len) break;
        if (src_len - si < 2) return 0;
        off = (size_t)src[si] | ((size_t)src[si + 1] << 8);
        si += 2;
        if (off == 0 || off > di) return 0;
        mlen = (token & 15) + 4;
        if ((token & 15) == 15) {
            unsigned b;
            do {
                if (si >= src_len) return 0;
                b = src[si++];
                mlen += b;
            } while (b == 255);
        }
        if (mlen > dst_len - di) return 0;
        for (k = 0; k < mlen; k++, di++)
            dst[di] = dst[di - off];
    }
    return di == dst_len;
}

typedef struct {
    char* name;
    int count;
    int* idx;
} rclass;

typedef struct {
    int* keys;
    int* vals;
    int cap;
} refmap;

static void refmap_put(refmap* m, int key, int val)
{
    unsigned h = ((unsigned)key * 2654435761u) & (unsigned)(m->cap - 1);
    while (m->keys[h] != -1 && m->keys[h] != key)
        h = (h + 1) & (unsigned)(m->cap - 1);
    m->keys[h] = key;
    m->vals[h] = val;
}

static int refmap_get(const refmap* m, int key)
{
    unsigned h = ((unsigned)key * 2654435761u) & (unsigned)(m->cap - 1);
    while (m->keys[h] != -1) {
        if (m->keys[h] == key) return m->vals[h];
        h = (h + 1) & (unsigned)(m->cap - 1);
    }
    return -1;
}

static int ieq(const char* a, const char* b)
{
    while (*a && *b) {
        int ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca += 32;
        if (cb >= 'A' && cb <= 'Z') cb += 32;
        if (ca != cb) return 0;
        a++;
        b++;
    }
    return *a == *b;
}

static void apply_lighting(vr_place* pl, vr_inst* in, const char* prop, int type, const void* val)
{
    vr_lighting* L = &pl->lighting;
    if (!strcmp(in->cls, "Atmosphere")) {
        L->has_atmo = 1;
        if (type == 0x0C && !strcmp(prop, "Color")) L->atmo_color = *(const v3*)val;
        else if (type == 0x0C && !strcmp(prop, "Decay")) L->atmo_decay = *(const v3*)val;
        else if (type == 0x04 && !strcmp(prop, "Density")) L->atmo_density = *(const float*)val;
        else if (type == 0x04 && !strcmp(prop, "Haze")) L->atmo_haze = *(const float*)val;
        return;
    }
    if (type == 0x0C) {
        const v3* c = (const v3*)val;
        if (!strcmp(prop, "Ambient")) L->ambient = *c;
        else if (!strcmp(prop, "OutdoorAmbient")) L->outdoor_ambient = *c;
        else if (!strcmp(prop, "FogColor")) L->fog_color = *c;
    } else if (type == 0x04) {
        float f = *(const float*)val;
        if (!strcmp(prop, "ClockTime")) L->clock_time = f;
        else if (!strcmp(prop, "FogEnd")) L->fog_end = f;
        else if (!strcmp(prop, "FogStart")) L->fog_start = f;
        else if (!strcmp(prop, "Brightness")) L->brightness = f;
        else if (!strcmp(prop, "GeographicLatitude")) L->latitude = f;
        else if (!strcmp(prop, "ExposureCompensation")) L->exposure = f;
    } else if (type == 0x01) {
        const char* s = (const char*)val;
        if (!strcmp(prop, "TimeOfDay")) {
            char* e;
            long h = strtol(s, &e, 10), m = 0, sec = 0;
            if (e != s) {
                if (*e == ':') m = strtol(e + 1, &e, 10);
                if (*e == ':') sec = strtol(e + 1, &e, 10);
                L->clock_time = (float)h + (float)m / 60.0f + (float)sec / 3600.0f;
            }
        }
    }
}

static int parse_prop(vr_place* pl, rd* r, rclass* classes, int nclasses, char** sstr, int nsstr)
{
    uint32_t cid = rd_u32(r);
    char* prop;
    unsigned type;
    rclass* c;
    int n, i;
    uint32_t* tmp = NULL;
    if (r->bad || cid >= (uint32_t)nclasses) return 1;
    c = &classes[cid];
    prop = rd_string(r, NULL);
    if (!prop) return 1;
    type = rd_u8(r);
    n = c->count;
    if (n <= 0) { free(prop); return 1; }
    tmp = (uint32_t*)malloc(sizeof(uint32_t) * (size_t)n * 3 + 16);
    if (!tmp) { free(prop); return 0; }
    switch (type) {
    case 0x01:
        for (i = 0; i < n && !r->bad; i++) {
            size_t len = 0;
            char* s = rd_string(r, &len);
            vr_inst* in;
            if (!s) break;
            in = &pl->inst[c->idx[i]];
            if (!strcmp(prop, "Name")) {
                free(in->name);
                in->name = s;
                s = NULL;
            } else if (!strcmp(prop, "Source")) {
                free(in->source);
                in->source = s;
                s = NULL;
            } else if (!strcmp(prop, "SmoothGrid") && !strcmp(in->cls, "Terrain") && !pl->smooth_grid) {
                pl->smooth_grid = (unsigned char*)s;
                pl->smooth_grid_len = len;
                s = NULL;
            } else if (in->kind == VK_LIGHTING || !strcmp(in->cls, "Atmosphere")) {
                apply_lighting(pl, in, prop, 1, s);
            }
            free(s);
        }
        break;
    case 0x02:
        if (rd_need(r, (size_t)n)) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                int b = r->p[r->i + (size_t)i] != 0;
                if (!strcmp(prop, "Anchored")) in->anchored = b;
                else if (!strcmp(prop, "CanCollide")) in->cancollide = b;
                else if (!strcmp(prop, "Disabled")) in->disabled = b;
                else if (!strcmp(prop, "Enabled")) in->disabled = !b;
            }
            r->i += (size_t)n;
        }
        break;
    case 0x04:
        if (rd_interleaved(r, n, 4, tmp)) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                float f = rbxfloat(tmp[i]);
                if (!strcmp(prop, "Transparency")) in->transparency = f;
                else if (!strcmp(prop, "Time")) in->time_val = f;
                else if (!strcmp(prop, "Weight")) {
                    in->weight = f;
                    in->has_weight = 1;
                }
                else if (!strcmp(prop, "SunAngularSize") && in->kind == VK_SKY) {
                    if (f > 0.0f && f < 60.0f) pl->lighting.sun_size = f;
                }
                else if (in->kind == VK_LIGHTING || !strcmp(in->cls, "Atmosphere")) apply_lighting(pl, in, prop, 4, &f);
            }
        }
        break;
    case 0x0B:
        if (rd_interleaved(r, n, 4, tmp) && !strcmp(prop, "BrickColor")) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                in->brickcolor = (int)tmp[i];
                if (!in->has_color3) in->color = vr_brickcolor((int)tmp[i]);
            }
        }
        break;
    case 0x0C:
        if (rd_interleaved(r, n, 4, tmp) && rd_interleaved(r, n, 4, tmp + n) && rd_interleaved(r, n, 4, tmp + 2 * n)) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                v3 col = v3make(rbxfloat(tmp[i]), rbxfloat(tmp[n + i]), rbxfloat(tmp[2 * n + i]));
                if (in->kind == VK_LIGHTING || !strcmp(in->cls, "Atmosphere")) apply_lighting(pl, in, prop, 0x0C, &col);
                else if (!strcmp(prop, "Color")) { in->color = col; in->has_color3 = 1; }
            }
        }
        break;
    case 0x0E:
        if (rd_interleaved(r, n, 4, tmp) && rd_interleaved(r, n, 4, tmp + n) && rd_interleaved(r, n, 4, tmp + 2 * n)) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                v3 v = v3make(rbxfloat(tmp[i]), rbxfloat(tmp[n + i]), rbxfloat(tmp[2 * n + i]));
                if (ieq(prop, "size") && in->kind == VK_PART) in->size = v;
                else if (!strcmp(prop, "Scale") && in->kind == VK_MESH) in->mscale = v;
                else if (!strcmp(prop, "Offset") && in->kind == VK_MESH) in->moffset = v;
            }
        }
        break;
    case 0x10:
    {
        cfr* cfs = (cfr*)malloc(sizeof(cfr) * (size_t)n);
        if (!cfs) break;
        for (i = 0; i < n && !r->bad; i++) {
            unsigned id = rd_u8(r);
            cfr cf = cf_identity();
            if (id == 0) {
                int k;
                for (k = 0; k < 9; k++) cf.r[k] = rd_f32(r);
            } else {
                static const float nv[6][3] = { {1,0,0},{0,1,0},{0,0,1},{-1,0,0},{0,-1,0},{0,0,-1} };
                unsigned a = (id - 1) / 6, b = (id - 1) % 6;
                v3 cx, cy, cz;
                if (a > 5) a = 0;
                cx = v3make(nv[a][0], nv[a][1], nv[a][2]);
                cy = v3make(nv[b][0], nv[b][1], nv[b][2]);
                cz = v3cross(cx, cy);
                cf.r[0] = cx.x; cf.r[3] = cx.y; cf.r[6] = cx.z;
                cf.r[1] = cy.x; cf.r[4] = cy.y; cf.r[7] = cy.z;
                cf.r[2] = cz.x; cf.r[5] = cz.y; cf.r[8] = cz.z;
            }
            cfs[i] = cf;
        }
        if (!r->bad && rd_interleaved(r, n, 4, tmp) && rd_interleaved(r, n, 4, tmp + n) && rd_interleaved(r, n, 4, tmp + 2 * n)) {
            if (!strcmp(prop, "CFrame")) {
                for (i = 0; i < n; i++) {
                    vr_inst* in = &pl->inst[c->idx[i]];
                    in->cf = cfs[i];
                    in->cf.p = v3make(rbxfloat(tmp[i]), rbxfloat(tmp[n + i]), rbxfloat(tmp[2 * n + i]));
                }
            }
        }
        free(cfs);
        break;
    }
    case 0x12:
        if (rd_interleaved(r, n, 4, tmp)) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                if (!strcmp(prop, "Material")) in->material = (int)tmp[i];
                else if (!strcmp(prop, "EasingStyle")) in->ease_style = (int)tmp[i];
                else if (!strcmp(prop, "EasingDirection")) in->ease_dir = (int)tmp[i];
                else if (!strcmp(prop, "MeshType") && in->kind == VK_MESH) in->mesh_type = (int)tmp[i];
                else if (ieq(prop, "shape") && in->kind == VK_PART && !strcmp(in->cls, "Part")) {
                    switch (tmp[i]) {
                    case 0: in->shape = VS_BALL; break;
                    case 2: in->shape = VS_CYLINDER; break;
                    case 3: in->shape = VS_WEDGE; break;
                    case 4: in->shape = VS_CORNERWEDGE; break;
                    default: in->shape = VS_BLOCK; break;
                    }
                }
            }
        }
        break;
    case 0x1A:
        if (rd_need(r, (size_t)n * 3)) {
            const unsigned char* b = r->p + r->i;
            if (!strcmp(prop, "Color3uint8")) {
                for (i = 0; i < n; i++) {
                    vr_inst* in = &pl->inst[c->idx[i]];
                    in->color = v3make(b[i] / 255.0f, b[n + i] / 255.0f, b[2 * n + i] / 255.0f);
                    in->has_color3 = 1;
                }
            }
            r->i += (size_t)n * 3;
        }
        break;
    case 0x1C:
        if (rd_interleaved(r, n, 4, tmp) && !strcmp(prop, "Source")) {
            for (i = 0; i < n; i++) {
                vr_inst* in = &pl->inst[c->idx[i]];
                if (tmp[i] < (uint32_t)nsstr && sstr[tmp[i]]) {
                    free(in->source);
                    in->source = vr_strdup(sstr[tmp[i]]);
                }
            }
        }
        break;
    default:
        break;
    }
    free(tmp);
    free(prop);
    return 1;
}

int vr_place_load(vr_place* pl, const unsigned char* data, size_t size)
{
    static const unsigned char magic[14] = { '<', 'r', 'o', 'b', 'l', 'o', 'x', '!', 0x89, 0xff, 0x0d, 0x0a, 0x1a, 0x0a };
    rd r;
    uint32_t nclasses, ninst;
    rclass* classes = NULL;
    char** sstr = NULL;
    int nsstr = 0;
    refmap map;
    unsigned char* buf = NULL;
    size_t bufcap = 0;
    int ok = 0, saw_end = 0;
    uint32_t i;
    memset(&map, 0, sizeof(map));
    memset(pl, 0, sizeof(*pl));
    pl->lighting.ambient = v3make(0.27f, 0.27f, 0.27f);
    pl->lighting.outdoor_ambient = v3make(0.5f, 0.5f, 0.5f);
    pl->lighting.fog_color = v3make(0.75f, 0.75f, 0.75f);
    pl->lighting.clock_time = 14.0f;
    pl->lighting.latitude = 41.733f;
    pl->lighting.fog_start = 0.0f;
    pl->lighting.fog_end = 100000.0f;
    pl->lighting.brightness = 2.0f;
    pl->lighting.sun_size = 21.0f;
    pl->lighting.atmo_density = 0.3f;
    pl->lighting.atmo_color = v3make(199 / 255.0f, 170 / 255.0f, 107 / 255.0f);
    pl->lighting.atmo_decay = v3make(92 / 255.0f, 60 / 255.0f, 13 / 255.0f);
    if (!data || size < 32 || memcmp(data, magic, 14) != 0) {
        if (data && size >= 9 && memcmp(data, "<roblox ", 8) == 0)
            vr_set_error("XML place files are not supported, save the place as binary rbxl");
        else
            vr_set_error("not a binary Roblox place file");
        return 0;
    }
    r.p = data;
    r.n = size;
    r.i = 16;
    r.bad = 0;
    nclasses = rd_u32(&r);
    ninst = rd_u32(&r);
    r.i = 32;
    if (nclasses > 100000 || ninst > 10000000) {
        vr_set_error("place header is corrupt");
        return 0;
    }
    classes = (rclass*)calloc(nclasses ? nclasses : 1, sizeof(rclass));
    map.cap = 16;
    while ((uint32_t)map.cap < ninst * 2 + 16) map.cap <<= 1;
    map.keys = (int*)malloc(sizeof(int) * (size_t)map.cap);
    map.vals = (int*)malloc(sizeof(int) * (size_t)map.cap);
    if (!classes || !map.keys || !map.vals) {
        vr_set_error("out of memory");
        goto done;
    }
    memset(map.keys, 0xff, sizeof(int) * (size_t)map.cap);
    while (r.i + 16 <= r.n) {
        char name[5];
        uint32_t clen, ulen;
        const unsigned char* body;
        size_t blen;
        rd c;
        memcpy(name, r.p + r.i, 4);
        name[4] = 0;
        r.i += 4;
        clen = rd_u32(&r);
        ulen = rd_u32(&r);
        r.i += 4;
        if (clen == 0) {
            if (!rd_need(&r, ulen)) break;
            body = r.p + r.i;
            blen = ulen;
            r.i += ulen;
        } else {
            if (!rd_need(&r, clen)) break;
            if (ulen > 256u * 1024u * 1024u) break;
            if (bufcap < ulen + 1) {
                unsigned char* nb = (unsigned char*)realloc(buf, ulen + 1);
                if (!nb) break;
                buf = nb;
                bufcap = ulen + 1;
            }
            if (clen >= 4 && r.p[r.i] == 0x28 && r.p[r.i + 1] == 0xB5 && r.p[r.i + 2] == 0x2F && r.p[r.i + 3] == 0xFD) {
                size_t got = ZSTD_decompress(buf, ulen, r.p + r.i, clen);
                if (ZSTD_isError(got) || got != ulen) {
                    vr_set_error("zstd chunk failed to decompress");
                    goto done;
                }
            } else if (!vr_lz4_decompress(r.p + r.i, clen, buf, ulen)) {
                vr_set_error("lz4 chunk failed to decompress");
                goto done;
            }
            body = buf;
            blen = ulen;
            r.i += clen;
        }
        c.p = body;
        c.n = blen;
        c.i = 0;
        c.bad = 0;
        if (!strcmp(name, "INST")) {
            uint32_t cid = rd_u32(&c);
            char* cname = rd_string(&c, NULL);
            unsigned fmt = rd_u8(&c);
            uint32_t cnt = rd_u32(&c);
            uint32_t* refs;
            int32_t acc = 0;
            if (!cname || c.bad || cid >= nclasses || cnt > ninst || classes[cid].name) {
                free(cname);
                continue;
            }
            refs = (uint32_t*)malloc(sizeof(uint32_t) * (cnt + 1));
            classes[cid].idx = (int*)malloc(sizeof(int) * (cnt + 1));
            if (!refs || !classes[cid].idx || !rd_interleaved(&c, (int)cnt, 4, refs)) {
                free(refs);
                free(cname);
                continue;
            }
            (void)fmt;
            classes[cid].name = cname;
            classes[cid].count = (int)cnt;
            for (i = 0; i < cnt; i++) {
                int idx;
                acc += unzig(refs[i]);
                idx = vr_place_new_inst(pl, cname, cname, -1);
                if (idx < 0) break;
                classes[cid].idx[i] = idx;
                refmap_put(&map, acc, idx);
            }
            if (i < cnt) classes[cid].count = (int)i;
            free(refs);
        } else if (!strcmp(name, "SSTR")) {
            uint32_t cnt;
            rd_u32(&c);
            cnt = rd_u32(&c);
            if (cnt > 1000000) continue;
            sstr = (char**)calloc(cnt + 1, sizeof(char*));
            if (!sstr) continue;
            nsstr = (int)cnt;
            for (i = 0; i < cnt && !c.bad; i++) {
                if (!rd_need(&c, 16)) break;
                c.i += 16;
                sstr[i] = rd_string(&c, NULL);
            }
        } else if (!strcmp(name, "PROP")) {
            if (!parse_prop(pl, &c, classes, (int)nclasses, sstr, nsstr)) {
                vr_set_error("out of memory");
                goto done;
            }
        } else if (!strcmp(name, "PRNT")) {
            uint32_t cnt;
            uint32_t *ch, *pa;
            int32_t ac = 0, ap = 0;
            rd_u8(&c);
            cnt = rd_u32(&c);
            if (c.bad || cnt > ninst * 2 + 16) continue;
            ch = (uint32_t*)malloc(sizeof(uint32_t) * (cnt + 1));
            pa = (uint32_t*)malloc(sizeof(uint32_t) * (cnt + 1));
            if (ch && pa && rd_interleaved(&c, (int)cnt, 4, ch) && rd_interleaved(&c, (int)cnt, 4, pa)) {
                for (i = 0; i < cnt; i++) {
                    int ci, pi;
                    ac += unzig(ch[i]);
                    ap += unzig(pa[i]);
                    ci = refmap_get(&map, ac);
                    pi = ap < 0 ? -1 : refmap_get(&map, ap);
                    if (ci >= 0 && ci != pi) vr_place_set_parent(pl, ci, pi);
                }
            }
            free(ch);
            free(pa);
        } else if (!strcmp(name, "END")) {
            saw_end = 1;
            break;
        }
    }
    if (pl->count == 0) {
        vr_set_error("place file contains no instances");
        goto done;
    }
    (void)saw_end;
    ok = 1;
done:
    if (classes) {
        for (i = 0; i < nclasses; i++) {
            free(classes[i].name);
            free(classes[i].idx);
        }
        free(classes);
    }
    if (sstr) {
        int k;
        for (k = 0; k < nsstr; k++) free(sstr[k]);
        free(sstr);
    }
    free(map.keys);
    free(map.vals);
    free(buf);
    if (!ok) vr_place_free(pl);
    return ok;
}
