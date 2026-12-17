#include "scene.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    const unsigned char* src;
    size_t len;
    size_t pos;
    uint32_t bitbuf;
    int bitcnt;
    unsigned char* out;
    size_t olen;
    size_t ocap;
    int err;
} inflater;

typedef struct {
    uint16_t count[16];
    uint16_t sym[320];
} huff;

static int in_bits(inflater* z, int n)
{
    uint32_t v;
    while (z->bitcnt < n) {
        if (z->pos >= z->len) {
            z->err = 1;
            return 0;
        }
        z->bitbuf |= (uint32_t)z->src[z->pos++] << z->bitcnt;
        z->bitcnt += 8;
    }
    v = z->bitbuf & ((1u << n) - 1u);
    z->bitbuf >>= n;
    z->bitcnt -= n;
    return (int)v;
}

static int huff_build(huff* h, const uint8_t* lens, int n)
{
    uint16_t offs[16];
    int i;
    memset(h->count, 0, sizeof(h->count));
    for (i = 0; i < n; i++) h->count[lens[i]]++;
    h->count[0] = 0;
    offs[1] = 0;
    for (i = 1; i < 15; i++) offs[i + 1] = (uint16_t)(offs[i] + h->count[i]);
    for (i = 0; i < n; i++)
        if (lens[i]) h->sym[offs[lens[i]]++] = (uint16_t)i;
    return 1;
}

static int huff_decode(inflater* z, const huff* h)
{
    int code = 0, first = 0, index = 0, len;
    for (len = 1; len < 16; len++) {
        int count;
        code |= in_bits(z, 1);
        if (z->err) return -1;
        count = h->count[len];
        if (code - count < first) return h->sym[index + (code - first)];
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    z->err = 1;
    return -1;
}

static int out_byte(inflater* z, unsigned char b)
{
    if (z->olen >= z->ocap) {
        size_t nc = z->ocap ? z->ocap * 2 : 65536;
        unsigned char* no;
        if (nc > (size_t)512 * 1024 * 1024) {
            z->err = 1;
            return 0;
        }
        no = (unsigned char*)realloc(z->out, nc);
        if (!no) {
            z->err = 1;
            return 0;
        }
        z->out = no;
        z->ocap = nc;
    }
    z->out[z->olen++] = b;
    return 1;
}

static int inflate_block(inflater* z, const huff* lit, const huff* dist)
{
    static const uint16_t lbase[29] = { 3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258 };
    static const uint8_t lext[29] = { 0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0 };
    static const uint16_t dbase[30] = { 1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577 };
    static const uint8_t dext[30] = { 0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13 };
    for (;;) {
        int sym = huff_decode(z, lit);
        if (z->err || sym < 0) return 0;
        if (sym < 256) {
            if (!out_byte(z, (unsigned char)sym)) return 0;
        } else if (sym == 256) {
            return 1;
        } else {
            int len, ds, d, k;
            sym -= 257;
            if (sym >= 29) return 0;
            len = lbase[sym] + in_bits(z, lext[sym]);
            ds = huff_decode(z, dist);
            if (z->err || ds < 0 || ds >= 30) return 0;
            d = dbase[ds] + in_bits(z, dext[ds]);
            if (z->err || (size_t)d > z->olen) return 0;
            for (k = 0; k < len; k++)
                if (!out_byte(z, z->out[z->olen - (size_t)d])) return 0;
        }
    }
}

static int zlib_inflate(const unsigned char* src, size_t len, unsigned char** out, size_t* olen)
{
    inflater z;
    int last;
    memset(&z, 0, sizeof(z));
    if (len < 2 || (src[0] & 15) != 8 || ((src[0] << 8) | src[1]) % 31 != 0 || (src[1] & 32)) return 0;
    z.src = src;
    z.len = len;
    z.pos = 2;
    do {
        int type;
        last = in_bits(&z, 1);
        type = in_bits(&z, 2);
        if (z.err) break;
        if (type == 0) {
            unsigned n, nn;
            z.bitbuf = 0;
            z.bitcnt = 0;
            if (z.pos + 4 > z.len) { z.err = 1; break; }
            n = z.src[z.pos] | (z.src[z.pos + 1] << 8);
            nn = z.src[z.pos + 2] | (z.src[z.pos + 3] << 8);
            z.pos += 4;
            if ((n ^ 0xffffu) != nn || z.pos + n > z.len) { z.err = 1; break; }
            while (n--) if (!out_byte(&z, z.src[z.pos++])) break;
        } else if (type == 1) {
            uint8_t l[320];
            huff lit, dist;
            int i;
            for (i = 0; i < 144; i++) l[i] = 8;
            for (; i < 256; i++) l[i] = 9;
            for (; i < 280; i++) l[i] = 7;
            for (; i < 288; i++) l[i] = 8;
            huff_build(&lit, l, 288);
            for (i = 0; i < 30; i++) l[i] = 5;
            huff_build(&dist, l, 30);
            if (!inflate_block(&z, &lit, &dist)) { z.err = 1; break; }
        } else if (type == 2) {
            static const uint8_t order[19] = { 16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15 };
            uint8_t cl[19], l[320];
            huff ch, lit, dist;
            int hlit = in_bits(&z, 5) + 257, hdist = in_bits(&z, 5) + 1, hclen = in_bits(&z, 4) + 4, i, n = 0;
            if (z.err || hlit > 286 || hdist > 30) { z.err = 1; break; }
            memset(cl, 0, sizeof(cl));
            for (i = 0; i < hclen; i++) cl[order[i]] = (uint8_t)in_bits(&z, 3);
            huff_build(&ch, cl, 19);
            while (n < hlit + hdist && !z.err) {
                int sym = huff_decode(&z, &ch), rep = 0;
                uint8_t val = 0;
                if (sym < 0) { z.err = 1; break; }
                if (sym < 16) {
                    l[n++] = (uint8_t)sym;
                    continue;
                }
                if (sym == 16) {
                    if (n == 0) { z.err = 1; break; }
                    val = l[n - 1];
                    rep = 3 + in_bits(&z, 2);
                } else if (sym == 17) {
                    rep = 3 + in_bits(&z, 3);
                } else {
                    rep = 11 + in_bits(&z, 7);
                }
                if (n + rep > hlit + hdist) { z.err = 1; break; }
                while (rep--) l[n++] = val;
            }
            if (z.err) break;
            huff_build(&lit, l, hlit);
            huff_build(&dist, l + hlit, hdist);
            if (!inflate_block(&z, &lit, &dist)) { z.err = 1; break; }
        } else {
            z.err = 1;
        }
    } while (!last && !z.err);
    if (z.err) {
        free(z.out);
        return 0;
    }
    *out = z.out;
    *olen = z.olen;
    return 1;
}

static uint32_t be32(const unsigned char* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int paeth(int a, int b, int c)
{
    int p = a + b - c, pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    if (pa <= pb && pa <= pc) return a;
    if (pb <= pc) return b;
    return c;
}

int vr_load_png(const char* path, vr_tex* t)
{
    size_t size = 0, pos = 8, idat_len = 0, raw_len = 0;
    unsigned char* data = vr_read_file(path, &size);
    unsigned char *idat = NULL, *raw = NULL;
    unsigned char pal[256 * 4];
    uint32_t w = 0, h = 0;
    int depth = 0, ctype = 0, interlace = 0, channels, bpp, ok = 0, npal = 0;
    size_t stride, y, x;
    static const unsigned char sig[8] = { 137, 80, 78, 71, 13, 10, 26, 10 };
    memset(pal, 255, sizeof(pal));
    memset(t, 0, sizeof(*t));
    if (!data) {
        vr_set_error("could not read texture file");
        return 0;
    }
    if (size < 8 || memcmp(data, sig, 8) != 0) {
        vr_set_error("texture is not a PNG file");
        goto done;
    }
    while (pos + 12 <= size) {
        uint32_t len = be32(data + pos);
        const unsigned char* type = data + pos + 4;
        const unsigned char* body = data + pos + 8;
        if (len > size - pos - 12) break;
        if (!memcmp(type, "IHDR", 4) && len >= 13) {
            w = be32(body);
            h = be32(body + 4);
            depth = body[8];
            ctype = body[9];
            interlace = body[12];
        } else if (!memcmp(type, "PLTE", 4)) {
            uint32_t i;
            npal = (int)(len / 3);
            if (npal > 256) npal = 256;
            for (i = 0; i < (uint32_t)npal; i++) {
                pal[i * 4] = body[i * 3];
                pal[i * 4 + 1] = body[i * 3 + 1];
                pal[i * 4 + 2] = body[i * 3 + 2];
                pal[i * 4 + 3] = 255;
            }
        } else if (!memcmp(type, "tRNS", 4)) {
            uint32_t i;
            for (i = 0; i < len && i < 256; i++) pal[i * 4 + 3] = body[i];
        } else if (!memcmp(type, "IDAT", 4)) {
            unsigned char* ni = (unsigned char*)realloc(idat, idat_len + len + 1);
            if (!ni) {
                vr_set_error("out of memory");
                goto done;
            }
            idat = ni;
            memcpy(idat + idat_len, body, len);
            idat_len += len;
        } else if (!memcmp(type, "IEND", 4)) {
            break;
        }
        pos += 12 + (size_t)len;
    }
    if (w == 0 || h == 0 || w > 8192 || h > 8192 || !idat) {
        vr_set_error("PNG header is invalid or the image is too large");
        goto done;
    }
    if (interlace) {
        vr_set_error("interlaced PNG textures are not supported");
        goto done;
    }
    switch (ctype) {
    case 0: channels = 1; break;
    case 2: channels = 3; break;
    case 3: channels = 1; break;
    case 4: channels = 2; break;
    case 6: channels = 4; break;
    default: vr_set_error("PNG color type is not supported"); goto done;
    }
    if (!(depth == 8 || depth == 16 || (ctype == 3 && (depth == 1 || depth == 2 || depth == 4)) || (ctype == 0 && depth < 8 && (depth == 1 || depth == 2 || depth == 4)))) {
        vr_set_error("PNG bit depth is not supported");
        goto done;
    }
    if (!zlib_inflate(idat, idat_len, &raw, &raw_len)) {
        vr_set_error("PNG image data is corrupt");
        goto done;
    }
    bpp = (channels * depth + 7) / 8;
    stride = ((size_t)w * (size_t)channels * (size_t)depth + 7) / 8;
    if (raw_len < (stride + 1) * (size_t)h) {
        vr_set_error("PNG image data is truncated");
        goto done;
    }
    for (y = 0; y < h; y++) {
        unsigned char* row = raw + y * (stride + 1);
        unsigned char* cur = row + 1;
        unsigned char* prev = y ? raw + (y - 1) * (stride + 1) + 1 : NULL;
        int ft = row[0];
        size_t i;
        for (i = 0; i < stride; i++) {
            int a = i >= (size_t)bpp ? cur[i - (size_t)bpp] : 0;
            int b = prev ? prev[i] : 0;
            int c = (prev && i >= (size_t)bpp) ? prev[i - (size_t)bpp] : 0;
            switch (ft) {
            case 0: break;
            case 1: cur[i] = (unsigned char)(cur[i] + a); break;
            case 2: cur[i] = (unsigned char)(cur[i] + b); break;
            case 3: cur[i] = (unsigned char)(cur[i] + ((a + b) >> 1)); break;
            case 4: cur[i] = (unsigned char)(cur[i] + paeth(a, b, c)); break;
            default: vr_set_error("PNG filter type is invalid"); goto done;
            }
        }
    }
    t->px = (uint32_t*)malloc(sizeof(uint32_t) * (size_t)w * (size_t)h);
    if (!t->px) {
        vr_set_error("out of memory");
        goto done;
    }
    t->w = (int)w;
    t->h = (int)h;
    for (y = 0; y < h; y++) {
        const unsigned char* row = raw + y * (stride + 1) + 1;
        for (x = 0; x < w; x++) {
            unsigned r, g, b, a = 255;
            if (depth < 8) {
                size_t bit = x * (size_t)depth;
                unsigned v = (row[bit >> 3] >> (8 - depth - (bit & 7))) & ((1u << depth) - 1u);
                if (ctype == 3) {
                    r = pal[v * 4]; g = pal[v * 4 + 1]; b = pal[v * 4 + 2]; a = pal[v * 4 + 3];
                } else {
                    r = g = b = v * 255u / ((1u << depth) - 1u);
                }
            } else {
                size_t step = depth == 16 ? 2 : 1;
                const unsigned char* p = row + x * (size_t)channels * step;
                switch (ctype) {
                case 0: r = g = b = p[0]; break;
                case 4: r = g = b = p[0]; a = p[step]; break;
                case 3: r = pal[p[0] * 4]; g = pal[p[0] * 4 + 1]; b = pal[p[0] * 4 + 2]; a = pal[p[0] * 4 + 3]; break;
                case 6: r = p[0]; g = p[step]; b = p[2 * step]; a = p[3 * step]; break;
                default: r = p[0]; g = p[step]; b = p[2 * step]; break;
                }
            }
            t->px[y * w + x] = (a << 24) | (r << 16) | (g << 8) | b;
        }
    }
    ok = 1;
done:
    if (!ok) {
        free(t->px);
        t->px = NULL;
        t->w = t->h = 0;
    }
    free(raw);
    free(idat);
    free(data);
    return ok;
}

typedef struct {
    int v, t, n;
    int out;
} okey;

static const char* skip_ws(const char* p)
{
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static int parse_index(const char** pp, int count)
{
    const char* p = *pp;
    char* end;
    long v = strtol(p, &end, 10);
    if (end == p) return -1;
    *pp = end;
    if (v < 0) v = count + v;
    else v = v - 1;
    if (v < 0 || v >= count) return -1;
    return (int)v;
}

int vr_load_obj(const char* path, vr_mesh* m)
{
    size_t size = 0;
    char* text = (char*)vr_read_file(path, &size);
    char* line;
    v3 *pos = NULL, *nrm = NULL;
    float* tc = NULL;
    int np = 0, nn = 0, nt = 0, cp = 0, cn = 0, ct = 0;
    okey* keys = NULL;
    int nkeys = 0, keycap = 0;
    int* table = NULL;
    int tcap = 0;
    int capv = 0, capi = 0, ok = 0, cur = -1, curg = -1;
    memset(m, 0, sizeof(*m));
    if (!text) {
        vr_set_error("could not read avatar OBJ file");
        return 0;
    }
    line = text;
    while (line && *line) {
        char* next = strchr(line, '\n');
        const char* p;
        if (next) *next++ = 0;
        p = skip_ws(line);
        if (p[0] == 'v' && (p[1] == ' ' || p[1] == '\t')) {
            v3 v;
            char* e;
            v.x = strtof(p + 2, &e);
            v.y = strtof(e, &e);
            v.z = strtof(e, &e);
            if (np >= cp) {
                int nc = cp ? cp * 2 : 1024;
                v3* nv = (v3*)vr_realloc_array(pos, (size_t)nc, sizeof(v3));
                if (!nv) goto fail;
                pos = nv;
                cp = nc;
            }
            if (!(v.x == v.x) || !(v.y == v.y) || !(v.z == v.z)) v = v3make(0, 0, 0);
            pos[np++] = v;
        } else if (p[0] == 'v' && p[1] == 'n') {
            v3 v;
            char* e;
            v.x = strtof(p + 2, &e);
            v.y = strtof(e, &e);
            v.z = strtof(e, &e);
            if (nn >= cn) {
                int nc = cn ? cn * 2 : 1024;
                v3* nv = (v3*)vr_realloc_array(nrm, (size_t)nc, sizeof(v3));
                if (!nv) goto fail;
                nrm = nv;
                cn = nc;
            }
            nrm[nn++] = v3norm(v);
        } else if (p[0] == 'v' && p[1] == 't') {
            char* e;
            float u = strtof(p + 2, &e), v = strtof(e, &e);
            if (nt >= ct) {
                int nc = ct ? ct * 2 : 1024;
                float* nv = (float*)vr_realloc_array(tc, (size_t)nc * 2, sizeof(float));
                if (!nv) goto fail;
                tc = nv;
                ct = nc;
            }
            tc[nt * 2] = u;
            tc[nt * 2 + 1] = v;
            nt++;
        } else if ((p[0] == 'g' || p[0] == 'o') && (p[1] == ' ' || p[1] == '\t')) {
            const char* n = skip_ws(p + 2);
            size_t len = strcspn(n, " \t\r");
            char** ng = (char**)vr_realloc_array(m->grps, (size_t)m->ngrp + 1, sizeof(char*));
            char* copy;
            if (!ng) goto fail;
            m->grps = ng;
            copy = (char*)malloc(len + 1);
            if (!copy) goto fail;
            memcpy(copy, n, len);
            copy[len] = 0;
            m->grps[m->ngrp] = copy;
            curg = m->ngrp++;
        } else if (!strncmp(p, "usemtl", 6) && (p[6] == ' ' || p[6] == '\t')) {
            const char* n = skip_ws(p + 6);
            size_t len = strcspn(n, " \t\r");
            int j;
            cur = -1;
            for (j = 0; j < m->nmat; j++)
                if (strlen(m->mats[j]) == len && !strncmp(m->mats[j], n, len)) cur = j;
            if (cur < 0) {
                char** nm = (char**)vr_realloc_array(m->mats, (size_t)m->nmat + 1, sizeof(char*));
                char* copy;
                if (!nm) goto fail;
                m->mats = nm;
                copy = (char*)malloc(len + 1);
                if (!copy) goto fail;
                memcpy(copy, n, len);
                copy[len] = 0;
                m->mats[m->nmat] = copy;
                cur = m->nmat++;
            }
        } else if (p[0] == 'f' && (p[1] == ' ' || p[1] == '\t')) {
            int corner[64], nc = 0, i;
            p += 2;
            for (;;) {
                int vi, ti = -1, ni = -1, h, k;
                p = skip_ws(p);
                if (!*p || *p == '\r' || *p == '#') break;
                vi = parse_index(&p, np);
                if (vi < 0) goto fail_fmt;
                if (*p == '/') {
                    p++;
                    if (*p != '/') {
                        ti = parse_index(&p, nt);
                        if (ti < 0) goto fail_fmt;
                    }
                    if (*p == '/') {
                        p++;
                        ni = parse_index(&p, nn);
                        if (ni < 0) goto fail_fmt;
                    }
                }
                while (*p && *p != ' ' && *p != '\t' && *p != '\r') p++;
                if (tcap == 0) {
                    tcap = 1 << 16;
                    table = (int*)malloc(sizeof(int) * (size_t)tcap);
                    if (!table) goto fail;
                    memset(table, 0xff, sizeof(int) * (size_t)tcap);
                }
                h = (int)(((unsigned)vi * 2654435761u ^ (unsigned)(ti + 1) * 40503u ^ (unsigned)(ni + 1) * 9973u) & (unsigned)(tcap - 1));
                k = -1;
                while (table[h] >= 0) {
                    okey* q = &keys[table[h]];
                    if (q->v == vi && q->t == ti && q->n == ni) {
                        k = q->out;
                        break;
                    }
                    h = (h + 1) & (tcap - 1);
                }
                if (k < 0) {
                    if (nkeys >= keycap) {
                        int ncap = keycap ? keycap * 2 : 4096;
                        okey* nk = (okey*)vr_realloc_array(keys, (size_t)ncap, sizeof(okey));
                        if (!nk) goto fail;
                        keys = nk;
                        keycap = ncap;
                    }
                    if (m->nv >= capv) {
                        int ncv = capv ? capv * 2 : 4096;
                        v3* a = (v3*)vr_realloc_array(m->p, (size_t)ncv, sizeof(v3));
                        v3* b;
                        float* c;
                        if (!a) goto fail;
                        m->p = a;
                        b = (v3*)vr_realloc_array(m->n, (size_t)ncv, sizeof(v3));
                        if (!b) goto fail;
                        m->n = b;
                        c = (float*)vr_realloc_array(m->uv, (size_t)ncv * 2, sizeof(float));
                        if (!c) goto fail;
                        m->uv = c;
                        {
                            int* gg = (int*)vr_realloc_array(m->vgrp, (size_t)ncv, sizeof(int));
                            if (!gg) goto fail;
                            m->vgrp = gg;
                        }
                        capv = ncv;
                    }
                    k = m->nv++;
                    m->p[k] = pos[vi];
                    m->n[k] = ni >= 0 ? nrm[ni] : v3make(0, 0, 0);
                    m->uv[k * 2] = ti >= 0 ? tc[ti * 2] : 0;
                    m->uv[k * 2 + 1] = ti >= 0 ? tc[ti * 2 + 1] : 0;
                    m->vgrp[k] = curg;
                    keys[nkeys].v = vi;
                    keys[nkeys].t = ti;
                    keys[nkeys].n = ni;
                    keys[nkeys].out = k;
                    table[h] = nkeys++;
                    if (nkeys * 2 > tcap) {
                        int ntc = tcap * 2, j;
                        int* nt2 = (int*)malloc(sizeof(int) * (size_t)ntc);
                        if (!nt2) goto fail;
                        memset(nt2, 0xff, sizeof(int) * (size_t)ntc);
                        for (j = 0; j < nkeys; j++) {
                            okey* q = &keys[j];
                            int hh = (int)(((unsigned)q->v * 2654435761u ^ (unsigned)(q->t + 1) * 40503u ^ (unsigned)(q->n + 1) * 9973u) & (unsigned)(ntc - 1));
                            while (nt2[hh] >= 0) hh = (hh + 1) & (ntc - 1);
                            nt2[hh] = j;
                        }
                        free(table);
                        table = nt2;
                        tcap = ntc;
                    }
                }
                if (nc < 64) corner[nc++] = k;
            }
            for (i = 1; i + 1 < nc; i++) {
                if (m->ntri * 3 + 3 > capi) {
                    int nci = capi ? capi * 2 : 8192;
                    int* ni2 = (int*)vr_realloc_array(m->idx, (size_t)nci, sizeof(int));
                    int* nt3;
                    if (!ni2) goto fail;
                    m->idx = ni2;
                    nt3 = (int*)vr_realloc_array(m->tmat, (size_t)nci / 3 + 1, sizeof(int));
                    if (!nt3) goto fail;
                    m->tmat = nt3;
                    capi = nci;
                }
                m->idx[m->ntri * 3] = corner[0];
                m->idx[m->ntri * 3 + 1] = corner[i];
                m->idx[m->ntri * 3 + 2] = corner[i + 1];
                m->tmat[m->ntri] = cur < 0 ? 0 : cur;
                m->ntri++;
            }
        }
        line = next;
    }
    if (m->nv == 0 || m->ntri == 0) {
        vr_set_error("avatar OBJ has no faces");
        goto out;
    }
    {
        int i;
        int need = 0;
        for (i = 0; i < m->nv; i++)
            if (v3dot(m->n[i], m->n[i]) < 0.5f) need = 1;
        if (need) {
            for (i = 0; i < m->nv; i++) m->n[i] = v3make(0, 0, 0);
            for (i = 0; i < m->ntri; i++) {
                int* id = &m->idx[i * 3];
                v3 fn = v3cross(v3sub(m->p[id[1]], m->p[id[0]]), v3sub(m->p[id[2]], m->p[id[0]]));
                int k;
                for (k = 0; k < 3; k++) m->n[id[k]] = v3add(m->n[id[k]], fn);
            }
            for (i = 0; i < m->nv; i++) m->n[i] = v3norm(m->n[i]);
        }
    }
    m->smooth = 1;
    ok = 1;
    goto out;
fail_fmt:
    vr_set_error("avatar OBJ has an invalid face");
    goto out;
fail:
    vr_set_error("out of memory while reading avatar OBJ");
out:
    if (!ok) vr_mesh_free(m);
    free(pos);
    free(nrm);
    free(tc);
    free(keys);
    free(table);
    free(text);
    return ok;
}
