// ============================================================================
//  LUX_ENGINE v3.0 — lux_math.h
//  High-precision vector/matrix math, Q16.16 fixed-point, splines, Bezier
//  solvers, polynomial easing functions, and deterministic PRNG.
// ============================================================================

#pragma once

#include <stdint.h>
#include "lux_config.h"

// ============================================================================
// CONSTANTS
// ============================================================================
#define LUX_PI          3.14159265358979323846f
#define LUX_TWO_PI      6.28318530717958647692f
#define LUX_HALF_PI     1.57079632679489661923f
#define LUX_DEG_TO_RAD  0.01745329251994329577f
#define LUX_RAD_TO_DEG  57.2957795130823208768f

// ============================================================================
// TYPES
// ============================================================================
typedef int32_t lux_q16_t;

struct LuxVec2 {
    float x;
    float y;
};

struct LuxVec3 {
    float x;
    float y;
    float z;
};

struct LuxMat3 {
    float m[3][3];
};

struct LuxBezier {
    float x1;
    float y1;
    float x2;
    float y2;
};

struct LuxPrng {
    uint32_t state;
};

// ============================================================================
// SCALAR & FIXED-POINT HELPERS
// ============================================================================
float lux_clampf(float v, float lo, float hi);
float lux_clamp01(float v);
float lux_absf(float v);
float lux_lerpf(float a, float b, float t);
float lux_inv_lerpf(float a, float b, float v);
float lux_remapf(float v, float in_lo, float in_hi, float out_lo, float out_hi);
float lux_min2f(float a, float b);
float lux_max2f(float a, float b);
float lux_min3f(float a, float b, float c);
float lux_max3f(float a, float b, float c);
float lux_safe_cbrtf(float x);
float lux_safe_sqrtf(float x);
float lux_wrap_angle_rad(float rad);
float lux_wrap_angle_deg(float deg);
bool  lux_isfinitef(float v);

// Q16.16 Fixed-Point Arithmetic
lux_q16_t lux_float_to_q16(float v);
float     lux_q16_to_float(lux_q16_t q);
lux_q16_t lux_q16_mul(lux_q16_t a, lux_q16_t b);
lux_q16_t lux_q16_div(lux_q16_t a, lux_q16_t b);
lux_q16_t lux_q16_lerp(lux_q16_t a, lux_q16_t b, lux_q16_t t);
lux_q16_t lux_q16_clamp(lux_q16_t v, lux_q16_t lo, lux_q16_t hi);
uint32_t  lux_isqrt32(uint32_t n);

// ============================================================================
// VECTOR & MATRIX ALGEBRA
// ============================================================================
LuxVec3 lux_vec3_make(float x, float y, float z);
LuxVec3 lux_vec3_add(const LuxVec3& a, const LuxVec3& b);
LuxVec3 lux_vec3_sub(const LuxVec3& a, const LuxVec3& b);
LuxVec3 lux_vec3_scale(const LuxVec3& v, float s);
LuxVec3 lux_vec3_mul(const LuxVec3& a, const LuxVec3& b);
LuxVec3 lux_vec3_lerp(const LuxVec3& a, const LuxVec3& b, float t);
LuxVec3 lux_vec3_clamp01(const LuxVec3& v);
float   lux_vec3_dot(const LuxVec3& a, const LuxVec3& b);
LuxVec3 lux_vec3_cross(const LuxVec3& a, const LuxVec3& b);
float   lux_vec3_len(const LuxVec3& v);
LuxVec3 lux_vec3_norm(const LuxVec3& v);

LuxMat3 lux_mat3_identity();
LuxVec3 lux_mat3_mul_vec3(const LuxMat3& A, const LuxVec3& v);
LuxMat3 lux_mat3_mul(const LuxMat3& A, const LuxMat3& B);
LuxMat3 lux_mat3_transpose(const LuxMat3& A);
float   lux_mat3_det(const LuxMat3& A);
bool    lux_mat3_inverse(const LuxMat3& A, LuxMat3& out_inv);
float   lux_mat3_frobenius_norm(const LuxMat3& A);
LuxMat3 lux_mat3_sub(const LuxMat3& A, const LuxMat3& B);

// ============================================================================
// SPLINES, BEZIER SOLVERS & EASING ENGINE
// ============================================================================
float lux_bezier_eval(const LuxBezier& c, float x);
float lux_hermite_eval(float p0, float m0, float p1, float m1, float t);
float lux_catmull_rom_eval(float p0, float p1, float p2, float p3, float t);
float lux_bspline_eval(float p0, float p1, float p2, float p3, float t);

float lux_ease_eval(LuxEasingMode mode, float t);
float lux_ease_derivative(LuxEasingMode mode, float t);
const char* lux_ease_name(LuxEasingMode mode);

// ============================================================================
// PERCEPTUAL GAMMA LUT & INTERPOLATION
// ============================================================================
extern const uint8_t LUX_MACBOOK_GAMMA8[256];
float lux_gamma8_sample_interp(float val01);
bool  lux_gamma8_verify_monotonic();

// ============================================================================
// PRNG & CHECKSUMS
// ============================================================================
void     lux_prng_seed(LuxPrng& rng, uint32_t seed);
uint32_t lux_prng_next_u32(LuxPrng& rng);
float    lux_prng_unit(LuxPrng& rng);
float    lux_prng_tpdf(LuxPrng& rng);
uint32_t lux_crc32(const void* data, size_t len);
