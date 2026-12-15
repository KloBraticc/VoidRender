#ifndef VR_VMATH_H
#define VR_VMATH_H

#include <math.h>

typedef struct { float x, y, z; } v3;
typedef struct { float r[9]; v3 p; } cfr;

static inline v3 v3make(float x, float y, float z) { v3 v; v.x = x; v.y = y; v.z = z; return v; }
static inline v3 v3add(v3 a, v3 b) { return v3make(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline v3 v3sub(v3 a, v3 b) { return v3make(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline v3 v3mul(v3 a, v3 b) { return v3make(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline v3 v3scale(v3 a, float s) { return v3make(a.x * s, a.y * s, a.z * s); }
static inline float v3dot(v3 a, v3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline v3 v3cross(v3 a, v3 b) { return v3make(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline float v3len(v3 a) { return sqrtf(v3dot(a, a)); }
static inline v3 v3norm(v3 a) { float l = v3len(a); return l > 1e-12f ? v3scale(a, 1.0f / l) : v3make(0, 1, 0); }
static inline v3 v3lerp(v3 a, v3 b, float t) { return v3make(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t); }

static inline cfr cf_identity(void)
{
    cfr c;
    int i;
    for (i = 0; i < 9; i++) c.r[i] = (i % 4 == 0) ? 1.0f : 0.0f;
    c.p = v3make(0, 0, 0);
    return c;
}

static inline v3 cf_rotate(const cfr* c, v3 v)
{
    return v3make(c->r[0] * v.x + c->r[1] * v.y + c->r[2] * v.z,
                  c->r[3] * v.x + c->r[4] * v.y + c->r[5] * v.z,
                  c->r[6] * v.x + c->r[7] * v.y + c->r[8] * v.z);
}

static inline v3 cf_point(const cfr* c, v3 v) { return v3add(cf_rotate(c, v), c->p); }

static inline v3 cf_inv_rotate(const cfr* c, v3 v)
{
    return v3make(c->r[0] * v.x + c->r[3] * v.y + c->r[6] * v.z,
                  c->r[1] * v.x + c->r[4] * v.y + c->r[7] * v.z,
                  c->r[2] * v.x + c->r[5] * v.y + c->r[8] * v.z);
}

static inline cfr cf_mul(const cfr* a, const cfr* b)
{
    cfr c;
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            c.r[i * 3 + j] = a->r[i * 3 + 0] * b->r[0 * 3 + j] + a->r[i * 3 + 1] * b->r[1 * 3 + j] + a->r[i * 3 + 2] * b->r[2 * 3 + j];
    c.p = cf_point(a, b->p);
    return c;
}

static inline cfr cf_inverse(const cfr* a)
{
    cfr c;
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            c.r[i * 3 + j] = a->r[j * 3 + i];
    c.p = v3scale(cf_rotate(&c, a->p), -1.0f);
    return c;
}

static inline v3 cf_col(const cfr* c, int i) { return v3make(c->r[i], c->r[3 + i], c->r[6 + i]); }

static inline cfr cf_from_euler_xyz(float rx, float ry, float rz)
{
    float cx = cosf(rx), sx = sinf(rx), cy = cosf(ry), sy = sinf(ry), cz = cosf(rz), sz = sinf(rz);
    cfr c;
    c.r[0] = cy * cz; c.r[1] = -cy * sz; c.r[2] = sy;
    c.r[3] = cz * sx * sy + cx * sz; c.r[4] = cx * cz - sx * sy * sz; c.r[5] = -cy * sx;
    c.r[6] = sx * sz - cx * cz * sy; c.r[7] = cz * sx + cx * sy * sz; c.r[8] = cx * cy;
    c.p = v3make(0, 0, 0);
    return c;
}

static inline void cf_orthonormalize(cfr* c)
{
    v3 x = v3norm(cf_col(c, 0));
    v3 y = cf_col(c, 1);
    v3 z;
    y = v3norm(v3sub(y, v3scale(x, v3dot(x, y))));
    z = v3cross(x, y);
    c->r[0] = x.x; c->r[3] = x.y; c->r[6] = x.z;
    c->r[1] = y.x; c->r[4] = y.y; c->r[7] = y.z;
    c->r[2] = z.x; c->r[5] = z.y; c->r[8] = z.z;
}

static inline void cf_to_quat(const cfr* c, float q[4])
{
    float t = c->r[0] + c->r[4] + c->r[8];
    if (t > 0) {
        float s = sqrtf(t + 1.0f) * 2.0f;
        q[3] = 0.25f * s; q[0] = (c->r[7] - c->r[5]) / s; q[1] = (c->r[2] - c->r[6]) / s; q[2] = (c->r[3] - c->r[1]) / s;
    } else if (c->r[0] > c->r[4] && c->r[0] > c->r[8]) {
        float s = sqrtf(1.0f + c->r[0] - c->r[4] - c->r[8]) * 2.0f;
        q[3] = (c->r[7] - c->r[5]) / s; q[0] = 0.25f * s; q[1] = (c->r[1] + c->r[3]) / s; q[2] = (c->r[2] + c->r[6]) / s;
    } else if (c->r[4] > c->r[8]) {
        float s = sqrtf(1.0f + c->r[4] - c->r[0] - c->r[8]) * 2.0f;
        q[3] = (c->r[2] - c->r[6]) / s; q[0] = (c->r[1] + c->r[3]) / s; q[1] = 0.25f * s; q[2] = (c->r[5] + c->r[7]) / s;
    } else {
        float s = sqrtf(1.0f + c->r[8] - c->r[0] - c->r[4]) * 2.0f;
        q[3] = (c->r[3] - c->r[1]) / s; q[0] = (c->r[2] + c->r[6]) / s; q[1] = (c->r[5] + c->r[7]) / s; q[2] = 0.25f * s;
    }
}

static inline void cf_from_quat(cfr* c, const float q[4])
{
    float x = q[0], y = q[1], z = q[2], w = q[3];
    c->r[0] = 1 - 2 * (y * y + z * z); c->r[1] = 2 * (x * y - z * w); c->r[2] = 2 * (x * z + y * w);
    c->r[3] = 2 * (x * y + z * w); c->r[4] = 1 - 2 * (x * x + z * z); c->r[5] = 2 * (y * z - x * w);
    c->r[6] = 2 * (x * z - y * w); c->r[7] = 2 * (y * z + x * w); c->r[8] = 1 - 2 * (x * x + y * y);
}

static inline cfr cf_lerp(const cfr* a, const cfr* b, float t)
{
    float qa[4], qb[4], q[4], d, l;
    int i;
    cfr c;
    cf_to_quat(a, qa);
    cf_to_quat(b, qb);
    d = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
    if (d < 0) { for (i = 0; i < 4; i++) qb[i] = -qb[i]; d = -d; }
    if (d > 0.9995f) {
        for (i = 0; i < 4; i++) q[i] = qa[i] + (qb[i] - qa[i]) * t;
    } else {
        float th = acosf(d), s = sinf(th);
        float wa = sinf((1 - t) * th) / s, wb = sinf(t * th) / s;
        for (i = 0; i < 4; i++) q[i] = qa[i] * wa + qb[i] * wb;
    }
    l = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (l < 1e-9f) l = 1;
    for (i = 0; i < 4; i++) q[i] /= l;
    cf_from_quat(&c, q);
    c.p = v3lerp(a->p, b->p, t);
    return c;
}

#endif
