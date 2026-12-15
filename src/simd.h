#ifndef VR_SIMD_H
#define VR_SIMD_H

#include <stdint.h>
#include <string.h>
#include "platform.h"

#if defined(VR_SSE2) && !defined(VR_NO_SIMD)
#include <emmintrin.h>

typedef __m128 f4;
typedef __m128i i4;

static inline f4 f4_set1(float a) { return _mm_set1_ps(a); }
static inline f4 f4_setr(float a, float b, float c, float d) { return _mm_setr_ps(a, b, c, d); }
static inline f4 f4_add(f4 a, f4 b) { return _mm_add_ps(a, b); }
static inline f4 f4_sub(f4 a, f4 b) { return _mm_sub_ps(a, b); }
static inline f4 f4_mul(f4 a, f4 b) { return _mm_mul_ps(a, b); }
static inline f4 f4_div(f4 a, f4 b) { return _mm_div_ps(a, b); }
static inline f4 f4_min(f4 a, f4 b) { return _mm_min_ps(a, b); }
static inline f4 f4_max(f4 a, f4 b) { return _mm_max_ps(a, b); }
static inline f4 f4_load(const float* p) { return _mm_loadu_ps(p); }
static inline void f4_store(float* p, f4 a) { _mm_storeu_ps(p, a); }
static inline i4 f4_cmpgt(f4 a, f4 b) { return _mm_castps_si128(_mm_cmpgt_ps(a, b)); }
static inline f4 f4_select(i4 m, f4 a, f4 b) { f4 fm = _mm_castsi128_ps(m); return _mm_or_ps(_mm_and_ps(fm, a), _mm_andnot_ps(fm, b)); }
static inline f4 f4_sqrt(f4 a) { return _mm_sqrt_ps(a); }
static inline f4 f4_rcp(f4 a) { f4 r = _mm_rcp_ps(a); return _mm_sub_ps(_mm_add_ps(r, r), _mm_mul_ps(_mm_mul_ps(r, r), a)); }
static inline i4 i4_set1(int32_t a) { return _mm_set1_epi32(a); }
static inline i4 i4_setr(int32_t a, int32_t b, int32_t c, int32_t d) { return _mm_setr_epi32(a, b, c, d); }
static inline i4 i4_add(i4 a, i4 b) { return _mm_add_epi32(a, b); }
static inline i4 i4_or(i4 a, i4 b) { return _mm_or_si128(a, b); }
static inline i4 i4_xor(i4 a, i4 b) { return _mm_xor_si128(a, b); }
static inline i4 i4_and(i4 a, i4 b) { return _mm_and_si128(a, b); }
static inline i4 i4_andnot(i4 a, i4 b) { return _mm_andnot_si128(a, b); }
static inline i4 i4_sign_clear_mask(i4 a) { return _mm_cmpgt_epi32(a, _mm_set1_epi32(-1)); }
static inline int i4_any(i4 m) { return _mm_movemask_epi8(m) != 0; }
static inline int i4_all(i4 m) { return _mm_movemask_epi8(m) == 0xffff; }
static inline i4 i4_load(const uint32_t* p) { return _mm_loadu_si128((const __m128i*)p); }
static inline void i4_store(uint32_t* p, i4 a) { _mm_storeu_si128((__m128i*)p, a); }
static inline i4 i4_select(i4 m, i4 a, i4 b) { return _mm_or_si128(_mm_and_si128(m, a), _mm_andnot_si128(m, b)); }
static inline i4 f4_to_i4(f4 a) { return _mm_cvtps_epi32(a); }
static inline f4 i4_to_f4(i4 a) { return _mm_cvtepi32_ps(a); }
static inline i4 i4_sll(i4 a, int n) { return _mm_sll_epi32(a, _mm_cvtsi32_si128(n)); }
static inline i4 i4_srl(i4 a, int n) { return _mm_srl_epi32(a, _mm_cvtsi32_si128(n)); }
static inline int i4_lane_mask(i4 m) { return _mm_movemask_ps(_mm_castsi128_ps(m)); }

#else

#include <math.h>

typedef struct { float v[4]; } f4;
typedef struct { int32_t v[4]; } i4;

static inline f4 f4_set1(float a) { f4 r; r.v[0] = r.v[1] = r.v[2] = r.v[3] = a; return r; }
static inline f4 f4_setr(float a, float b, float c, float d) { f4 r; r.v[0] = a; r.v[1] = b; r.v[2] = c; r.v[3] = d; return r; }
#define VR_F4_OP(name, expr) static inline f4 name(f4 a, f4 b) { f4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (expr); return r; }
VR_F4_OP(f4_add, a.v[i] + b.v[i])
VR_F4_OP(f4_sub, a.v[i] - b.v[i])
VR_F4_OP(f4_mul, a.v[i] * b.v[i])
VR_F4_OP(f4_div, a.v[i] / b.v[i])
VR_F4_OP(f4_min, a.v[i] < b.v[i] ? a.v[i] : b.v[i])
VR_F4_OP(f4_max, a.v[i] > b.v[i] ? a.v[i] : b.v[i])
static inline f4 f4_load(const float* p) { f4 r; memcpy(r.v, p, 16); return r; }
static inline void f4_store(float* p, f4 a) { memcpy(p, a.v, 16); }
static inline i4 f4_cmpgt(f4 a, f4 b) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = a.v[i] > b.v[i] ? -1 : 0; return r; }
static inline f4 f4_select(i4 m, f4 a, f4 b) { f4 r; int i; for (i = 0; i < 4; i++) r.v[i] = m.v[i] ? a.v[i] : b.v[i]; return r; }
static inline f4 f4_sqrt(f4 a) { f4 r; int i; for (i = 0; i < 4; i++) r.v[i] = sqrtf(a.v[i]); return r; }
static inline f4 f4_rcp(f4 a) { f4 r; int i; for (i = 0; i < 4; i++) r.v[i] = 1.0f / a.v[i]; return r; }
static inline i4 i4_set1(int32_t a) { i4 r; r.v[0] = r.v[1] = r.v[2] = r.v[3] = a; return r; }
static inline i4 i4_setr(int32_t a, int32_t b, int32_t c, int32_t d) { i4 r; r.v[0] = a; r.v[1] = b; r.v[2] = c; r.v[3] = d; return r; }
#define VR_I4_OP(name, expr) static inline i4 name(i4 a, i4 b) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (expr); return r; }
VR_I4_OP(i4_add, (int32_t)((uint32_t)a.v[i] + (uint32_t)b.v[i]))
VR_I4_OP(i4_or, a.v[i] | b.v[i])
VR_I4_OP(i4_xor, a.v[i] ^ b.v[i])
VR_I4_OP(i4_and, a.v[i] & b.v[i])
VR_I4_OP(i4_andnot, ~a.v[i] & b.v[i])
static inline i4 i4_sign_clear_mask(i4 a) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = a.v[i] >= 0 ? -1 : 0; return r; }
static inline int i4_any(i4 m) { return (m.v[0] | m.v[1] | m.v[2] | m.v[3]) != 0; }
static inline int i4_all(i4 m) { return (m.v[0] & m.v[1] & m.v[2] & m.v[3]) == -1; }
static inline i4 i4_load(const uint32_t* p) { i4 r; memcpy(r.v, p, 16); return r; }
static inline void i4_store(uint32_t* p, i4 a) { memcpy(p, a.v, 16); }
static inline i4 i4_select(i4 m, i4 a, i4 b) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (m.v[i] & a.v[i]) | (~m.v[i] & b.v[i]); return r; }
static inline i4 f4_to_i4(f4 a) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (int32_t)lrintf(a.v[i]); return r; }
static inline f4 i4_to_f4(i4 a) { f4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (float)a.v[i]; return r; }
static inline i4 i4_sll(i4 a, int n) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (int32_t)((uint32_t)a.v[i] << n); return r; }
static inline i4 i4_srl(i4 a, int n) { i4 r; int i; for (i = 0; i < 4; i++) r.v[i] = (int32_t)((uint32_t)a.v[i] >> n); return r; }
static inline int i4_lane_mask(i4 m) { int r = 0, i; for (i = 0; i < 4; i++) if (m.v[i]) r |= 1 << i; return r; }

#endif

#endif
