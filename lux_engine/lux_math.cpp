// ============================================================================
//  LUX_ENGINE v3.0 — lux_math.cpp
//  Implementations for scalar, Q16.16 fixed-point, Vec3/Mat3 algebra,
//  splines, cubic Bezier solver, easing curves, PRNG, and CRC32.
// ============================================================================

#include "lux_math.h"
#include <math.h>

// ============================================================================
// SCALAR & IEEE-754 SAFE UTILITIES
// ============================================================================

float lux_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float lux_clamp01(float v) {
    if (v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    return v;
}

float lux_absf(float v) {
    return v < 0.0f ? -v : v;
}

float lux_lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

float lux_inv_lerpf(float a, float b, float v) {
    float denom = b - a;
    if (lux_absf(denom) < 1e-7f) return 0.0f;
    return lux_clamp01((v - a) / denom);
}

float lux_remapf(float v, float in_lo, float in_hi, float out_lo, float out_hi) {
    float t = lux_inv_lerpf(in_lo, in_hi, v);
    return lux_lerpf(out_lo, out_hi, t);
}

float lux_min2f(float a, float b) {
    return (a < b) ? a : b;
}

float lux_max2f(float a, float b) {
    return (a > b) ? a : b;
}

float lux_min3f(float a, float b, float c) {
    float t = (a < b) ? a : b;
    return (t < c) ? t : c;
}

float lux_max3f(float a, float b, float c) {
    float t = (a > b) ? a : b;
    return (t > c) ? t : c;
}

float lux_safe_cbrtf(float x) {
    if (x >= 0.0f) return cbrtf(x);
    return -cbrtf(-x);
}

float lux_safe_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
    return sqrtf(x);
}

float lux_wrap_angle_rad(float rad) {
    while (rad > LUX_PI)  rad -= LUX_TWO_PI;
    while (rad < -LUX_PI) rad += LUX_TWO_PI;
    return rad;
}

float lux_wrap_angle_deg(float deg) {
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    return deg;
}

bool lux_isfinitef(float v) {
    return !isnan(v) && !isinf(v);
}

// ============================================================================
// Q16.16 FIXED-POINT ARITHMETIC
// ============================================================================

lux_q16_t lux_float_to_q16(float v) {
    float scaled = v * 65536.0f;
    if (scaled >= 2147483520.0f) return 0x7FFFFFFF;
    if (scaled <= -2147483648.0f) return (lux_q16_t)0x80000000;
    return (lux_q16_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

float lux_q16_to_float(lux_q16_t q) {
    return (float)q * (1.0f / 65536.0f);
}

lux_q16_t lux_q16_mul(lux_q16_t a, lux_q16_t b) {
    int64_t prod = (int64_t)a * (int64_t)b;
    return (lux_q16_t)(prod >> 16);
}

lux_q16_t lux_q16_div(lux_q16_t a, lux_q16_t b) {
    if (b == 0) return (a >= 0) ? 0x7FFFFFFF : (lux_q16_t)0x80000000;
    int64_t num = ((int64_t)a) << 16;
    return (lux_q16_t)(num / (int64_t)b);
}

lux_q16_t lux_q16_lerp(lux_q16_t a, lux_q16_t b, lux_q16_t t) {
    int64_t diff = (int64_t)b - (int64_t)a;
    return (lux_q16_t)((int64_t)a + ((diff * (int64_t)t) >> 16));
}

lux_q16_t lux_q16_clamp(lux_q16_t v, lux_q16_t lo, lux_q16_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

uint32_t lux_isqrt32(uint32_t n) {
    uint32_t res = 0u;
    uint32_t bit = 1uL << 30;
    while (bit > n) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

// ============================================================================
// 3-D VECTOR & 3x3 MATRIX ALGEBRA
// ============================================================================

LuxVec3 lux_vec3_make(float x, float y, float z) {
    LuxVec3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

LuxVec3 lux_vec3_add(const LuxVec3& a, const LuxVec3& b) {
    return { a.x + b.x, a.y + b.y, a.z + b.z };
}

LuxVec3 lux_vec3_sub(const LuxVec3& a, const LuxVec3& b) {
    return { a.x - b.x, a.y - b.y, a.z - b.z };
}

LuxVec3 lux_vec3_scale(const LuxVec3& v, float s) {
    return { v.x * s, v.y * s, v.z * s };
}

LuxVec3 lux_vec3_mul(const LuxVec3& a, const LuxVec3& b) {
    return { a.x * b.x, a.y * b.y, a.z * b.z };
}

LuxVec3 lux_vec3_lerp(const LuxVec3& a, const LuxVec3& b, float t) {
    return {
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t
    };
}

LuxVec3 lux_vec3_clamp01(const LuxVec3& v) {
    return { lux_clamp01(v.x), lux_clamp01(v.y), lux_clamp01(v.z) };
}

float lux_vec3_dot(const LuxVec3& a, const LuxVec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

LuxVec3 lux_vec3_cross(const LuxVec3& a, const LuxVec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

float lux_vec3_len(const LuxVec3& v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

LuxVec3 lux_vec3_norm(const LuxVec3& v) {
    float l = lux_vec3_len(v);
    if (l < 1e-8f) return { 0.0f, 0.0f, 0.0f };
    float inv = 1.0f / l;
    return { v.x * inv, v.y * inv, v.z * inv };
}

LuxMat3 lux_mat3_identity() {
    LuxMat3 I = {{
        { 1.0f, 0.0f, 0.0f },
        { 0.0f, 1.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f }
    }};
    return I;
}

LuxVec3 lux_mat3_mul_vec3(const LuxMat3& A, const LuxVec3& v) {
    LuxVec3 out;
    out.x = A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z;
    out.y = A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z;
    out.z = A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z;
    return out;
}

LuxMat3 lux_mat3_mul(const LuxMat3& A, const LuxMat3& B) {
    LuxMat3 C;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            C.m[r][c] = A.m[r][0] * B.m[0][c] +
                        A.m[r][1] * B.m[1][c] +
                        A.m[r][2] * B.m[2][c];
        }
    }
    return C;
}

LuxMat3 lux_mat3_transpose(const LuxMat3& A) {
    LuxMat3 T;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            T.m[r][c] = A.m[c][r];
        }
    }
    return T;
}

float lux_mat3_det(const LuxMat3& A) {
    float c00 = A.m[1][1] * A.m[2][2] - A.m[1][2] * A.m[2][1];
    float c01 = A.m[1][0] * A.m[2][2] - A.m[1][2] * A.m[2][0];
    float c02 = A.m[1][0] * A.m[2][1] - A.m[1][1] * A.m[2][0];
    return A.m[0][0] * c00 - A.m[0][1] * c01 + A.m[0][2] * c02;
}

bool lux_mat3_inverse(const LuxMat3& A, LuxMat3& out_inv) {
    float c00 =  (A.m[1][1] * A.m[2][2] - A.m[1][2] * A.m[2][1]);
    float c01 = -(A.m[1][0] * A.m[2][2] - A.m[1][2] * A.m[2][0]);
    float c02 =  (A.m[1][0] * A.m[2][1] - A.m[1][1] * A.m[2][0]);

    float det = A.m[0][0] * c00 + A.m[0][1] * c01 + A.m[0][2] * c02;
    if (lux_absf(det) < 1e-12f) {
        return false;
    }

    float inv_det = 1.0f / det;
    out_inv.m[0][0] = c00 * inv_det;
    out_inv.m[0][1] = -(A.m[0][1] * A.m[2][2] - A.m[0][2] * A.m[2][1]) * inv_det;
    out_inv.m[0][2] =  (A.m[0][1] * A.m[1][2] - A.m[0][2] * A.m[1][1]) * inv_det;

    out_inv.m[1][0] = c01 * inv_det;
    out_inv.m[1][1] =  (A.m[0][0] * A.m[2][2] - A.m[0][2] * A.m[2][0]) * inv_det;
    out_inv.m[1][2] = -(A.m[0][0] * A.m[1][2] - A.m[0][2] * A.m[1][0]) * inv_det;

    out_inv.m[2][0] = c02 * inv_det;
    out_inv.m[2][1] = -(A.m[0][0] * A.m[2][1] - A.m[0][1] * A.m[2][0]) * inv_det;
    out_inv.m[2][2] =  (A.m[0][0] * A.m[1][1] - A.m[0][1] * A.m[1][0]) * inv_det;
    return true;
}

float lux_mat3_frobenius_norm(const LuxMat3& A) {
    float s = 0.0f;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            s += A.m[r][c] * A.m[r][c];
        }
    }
    return sqrtf(s);
}

LuxMat3 lux_mat3_sub(const LuxMat3& A, const LuxMat3& B) {
    LuxMat3 D;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            D.m[r][c] = A.m[r][c] - B.m[r][c];
        }
    }
    return D;
}

// ============================================================================
// SPLINES & CUBIC BEZIER SOLVER
// ============================================================================

static float bezier_x(const LuxBezier& c, float u) {
    float inv = 1.0f - u;
    return 3.0f * inv * inv * u * c.x1 + 3.0f * inv * u * u * c.x2 + u * u * u;
}

static float bezier_dx(const LuxBezier& c, float u) {
    float inv = 1.0f - u;
    return 3.0f * inv * inv * c.x1 +
           6.0f * inv * u * (c.x2 - c.x1) +
           3.0f * u * u * (1.0f - c.x2);
}

static float bezier_y(const LuxBezier& c, float u) {
    float inv = 1.0f - u;
    return 3.0f * inv * inv * u * c.y1 + 3.0f * inv * u * u * c.y2 + u * u * u;
}

float lux_bezier_eval(const LuxBezier& c, float x) {
    x = lux_clamp01(x);
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;

    float u = x;
    for (int iter = 0; iter < 6; iter++) {
        float err = bezier_x(c, u) - x;
        if (lux_absf(err) < 1e-5f) break;
        float slope = bezier_dx(c, u);
        if (lux_absf(slope) < 1e-5f) break;
        u = lux_clamp01(u - err / slope);
    }

    if (lux_absf(bezier_x(c, u) - x) > 1e-4f) {
        float lo = 0.0f;
        float hi = 1.0f;
        for (int iter = 0; iter < 14; iter++) {
            u = 0.5f * (lo + hi);
            if (bezier_x(c, u) < x) lo = u;
            else                    hi = u;
        }
    }
    return lux_clamp01(bezier_y(c, u));
}

float lux_hermite_eval(float p0, float m0, float p1, float m1, float t) {
    t = lux_clamp01(t);
    float t2 = t * t;
    float t3 = t2 * t;
    float h00 =  2.0f * t3 - 3.0f * t2 + 1.0f;
    float h10 =         t3 - 2.0f * t2 + t;
    float h01 = -2.0f * t3 + 3.0f * t2;
    float h11 =         t3 -        t2;
    return h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1;
}

float lux_catmull_rom_eval(float p0, float p1, float p2, float p3, float t) {
    t = lux_clamp01(t);
    float t2 = t * t;
    float t3 = t2 * t;
    return 0.5f * ((2.0f * p1) +
                   (-p0 + p2) * t +
                   (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
                   (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
}

float lux_bspline_eval(float p0, float p1, float p2, float p3, float t) {
    t = lux_clamp01(t);
    float t2 = t * t;
    float t3 = t2 * t;
    float w0 = (1.0f - 3.0f * t + 3.0f * t2 - t3) / 6.0f;
    float w1 = (4.0f - 6.0f * t2 + 3.0f * t3) / 6.0f;
    float w2 = (1.0f + 3.0f * t + 3.0f * t2 - 3.0f * t3) / 6.0f;
    float w3 = t3 / 6.0f;
    return w0 * p0 + w1 * p1 + w2 * p2 + w3 * p3;
}

// ============================================================================
// EASING CURVE LIBRARY & ANALYTICAL DERIVATIVES
// ============================================================================

float lux_ease_eval(LuxEasingMode mode, float t) {
    t = lux_clamp01(t);
    switch (mode) {
        case LUX_EASE_LINEAR:
            return t;

        case LUX_EASE_SMOOTHSTEP:
            return t * t * (3.0f - 2.0f * t);

        case LUX_EASE_QUINTIC:
            return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);

        case LUX_EASE_SEPTIC: {
            float t4 = t * t * t * t;
            return t4 * (35.0f - 84.0f * t + 70.0f * t * t - 20.0f * t * t * t);
        }

        case LUX_EASE_COSINE:
            return 0.5f * (1.0f - cosf(LUX_PI * t));

        case LUX_EASE_QUAD_IO:
            if (t < 0.5f) return 2.0f * t * t;
            return 1.0f - 2.0f * (1.0f - t) * (1.0f - t);

        case LUX_EASE_CUBIC_IO:
            if (t < 0.5f) return 4.0f * t * t * t;
            return 1.0f - 4.0f * (1.0f - t) * (1.0f - t) * (1.0f - t);

        case LUX_EASE_QUART_IO: {
            if (t < 0.5f) return 8.0f * t * t * t * t;
            float u = 1.0f - t;
            return 1.0f - 8.0f * u * u * u * u;
        }

        case LUX_EASE_EXP_IO: {
            if (t <= 0.0f) return 0.0f;
            if (t >= 1.0f) return 1.0f;
            float raw;
            if (t < 0.5f) raw = 0.5f * powf(2.0f, 20.0f * t - 10.0f);
            else          raw = 1.0f - 0.5f * powf(2.0f, -20.0f * t + 10.0f);
            // Normalize endpoints since pow(2, -10) = 1/1024 != 0
            float lo = 0.5f * powf(2.0f, -10.0f);
            float hi = 1.0f - lo;
            return lux_clamp01((raw - lo) / (hi - lo));
        }

        case LUX_EASE_CIRC_IO:
            if (t < 0.5f) return 0.5f * (1.0f - lux_safe_sqrtf(1.0f - 4.0f * t * t));
            return 0.5f * (lux_safe_sqrtf(1.0f - (-2.0f * t + 2.0f) * (-2.0f * t + 2.0f)) + 1.0f);

        case LUX_EASE_BEZIER_CSS: {
            static const LuxBezier css = { 0.42f, 0.0f, 0.58f, 1.0f };
            return lux_bezier_eval(css, t);
        }

        case LUX_EASE_BEZIER_MAC: {
            static const LuxBezier mac = { 0.37f, 0.0f, 0.63f, 1.0f };
            return lux_bezier_eval(mac, t);
        }

        default:
            return t * t * (3.0f - 2.0f * t);
    }
}

float lux_ease_derivative(LuxEasingMode mode, float t) {
    t = lux_clamp01(t);
    switch (mode) {
        case LUX_EASE_LINEAR:
            return 1.0f;
        case LUX_EASE_SMOOTHSTEP:
            return 6.0f * t * (1.0f - t);
        case LUX_EASE_QUINTIC:
            return 30.0f * t * t * (1.0f - t) * (1.0f - t);
        case LUX_EASE_SEPTIC: {
            float u = 1.0f - t;
            return 140.0f * t * t * t * u * u * u;
        }
        case LUX_EASE_COSINE:
            return 0.5f * LUX_PI * sinf(LUX_PI * t);
        default: {
            const float h = 0.001f;
            float t0 = lux_clamp01(t - h);
            float t1 = lux_clamp01(t + h);
            float dt = t1 - t0;
            if (dt < 1e-6f) return 0.0f;
            return (lux_ease_eval(mode, t1) - lux_ease_eval(mode, t0)) / dt;
        }
    }
}

const char* lux_ease_name(LuxEasingMode mode) {
    switch (mode) {
        case LUX_EASE_LINEAR:     return "linear";
        case LUX_EASE_SMOOTHSTEP: return "smoothstep";
        case LUX_EASE_QUINTIC:    return "quintic";
        case LUX_EASE_SEPTIC:     return "septic";
        case LUX_EASE_COSINE:     return "cosine";
        case LUX_EASE_QUAD_IO:    return "quad_io";
        case LUX_EASE_CUBIC_IO:   return "cubic_io";
        case LUX_EASE_QUART_IO:   return "quart_io";
        case LUX_EASE_EXP_IO:     return "exp_io";
        case LUX_EASE_CIRC_IO:    return "circ_io";
        case LUX_EASE_BEZIER_CSS: return "bezier_css";
        case LUX_EASE_BEZIER_MAC: return "bezier_mac";
        case LUX_EASE_NEURAL:     return "neural_mlp";
        default:                  return "unknown";
    }
}

// ============================================================================
// PERCEPTUAL GAMMA8 TABLE & INTERPOLATION
// ============================================================================

const uint8_t LUX_MACBOOK_GAMMA8[256] = {
      0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
      0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  1,  1,  1,
      1,  1,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,  2,  2,  2,  2,
      2,  3,  3,  3,  3,  3,  3,  3,  4,  4,  4,  4,  4,  5,  5,  5,
      5,  6,  6,  6,  6,  7,  7,  7,  7,  8,  8,  8,  9,  9,  9, 10,
     10, 10, 11, 11, 11, 12, 12, 13, 13, 13, 14, 14, 15, 15, 16, 16,
     17, 17, 18, 18, 19, 19, 20, 20, 21, 21, 22, 22, 23, 24, 24, 25,
     25, 26, 27, 27, 28, 29, 29, 30, 31, 32, 32, 33, 34, 35, 35, 36,
     37, 38, 39, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 50,
     51, 52, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 66, 67, 68,
     69, 70, 72, 73, 74, 75, 77, 78, 79, 81, 82, 83, 85, 86, 87, 89,
     90, 92, 93, 95, 96, 98, 99,101,102,104,105,107,109,110,112,114,
    115,117,119,120,122,124,126,127,129,131,133,135,137,138,140,142,
    144,146,148,150,152,154,156,158,160,162,164,167,169,171,173,175,
    177,180,182,184,186,189,191,193,196,198,200,203,205,208,210,213,
    215,218,220,223,225,228,231,233,236,239,241,244,247,249,252,255
};

float lux_gamma8_sample_interp(float val01) {
    float x = lux_clamp01(val01) * 255.0f;
    int idx = (int)x;
    if (idx >= 255) return 1.0f;
    float frac = x - (float)idx;
    float y0 = (float)LUX_MACBOOK_GAMMA8[idx] / 255.0f;
    float y1 = (float)LUX_MACBOOK_GAMMA8[idx + 1] / 255.0f;
    return lux_lerpf(y0, y1, frac);
}

bool lux_gamma8_verify_monotonic() {
    for (int i = 1; i < 256; i++) {
        if (LUX_MACBOOK_GAMMA8[i] < LUX_MACBOOK_GAMMA8[i - 1]) {
            return false;
        }
    }
    return LUX_MACBOOK_GAMMA8[0] == 0u && LUX_MACBOOK_GAMMA8[255] == 255u;
}

// ============================================================================
// DETERMINISTIC XORSHIFT32 PRNG & CRC32
// ============================================================================

void lux_prng_seed(LuxPrng& rng, uint32_t seed) {
    rng.state = (seed == 0u) ? 0x9E3779B9u : seed;
}

uint32_t lux_prng_next_u32(LuxPrng& rng) {
    uint32_t x = rng.state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng.state = x;
    return x;
}

float lux_prng_unit(LuxPrng& rng) {
    return (float)(lux_prng_next_u32(rng) >> 8) * (1.0f / 16777216.0f);
}

float lux_prng_tpdf(LuxPrng& rng) {
    float u1 = lux_prng_unit(rng);
    float u2 = lux_prng_unit(rng);
    return (u1 + u2) - 1.0f; // Triangular PDF in [-1.0, +1.0)
}

uint32_t lux_crc32(const void* data, size_t len) {
    const uint8_t* bytes = (const uint8_t*)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            uint32_t mask = -(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}
