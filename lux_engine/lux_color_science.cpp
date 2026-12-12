// ============================================================================
//  LUX_ENGINE v3.0 — lux_color_science.cpp
//  Full colorimetric math pipeline: IEC sRGB, CIE XYZ, Bradford CAT,
//  CIELAB, Sharma (2005) CIEDE2000, Ottosson Oklab/Oklch with chroma-preserving
//  gamut clipping, Planckian locus CCT & Duv, and 16-bit LED drive synthesis.
// ============================================================================

#include "lux_color_science.h"
#include <math.h>

// ============================================================================
// MATRICES (Rec.709 D65, Bradford, Oklab)
// ============================================================================

static const LuxMat3 MAT_SRGB_TO_XYZ = {{
    { 0.4124564f, 0.3575761f, 0.1804375f },
    { 0.2126729f, 0.7151522f, 0.0721750f },
    { 0.0193339f, 0.1191920f, 0.9503041f }
}};

static const LuxMat3 MAT_XYZ_TO_SRGB = {{
    {  3.2404542f, -1.5371385f, -0.4985314f },
    { -0.9692660f,  1.8760108f,  0.0415560f },
    {  0.0556434f, -0.2040259f,  1.0572252f }
}};

static const LuxMat3 MAT_BRADFORD = {{
    {  0.8951000f,  0.2664000f, -0.1614000f },
    { -0.7502000f,  1.7135000f,  0.0367000f },
    {  0.0389000f, -0.0685000f,  1.0296000f }
}};

static const LuxMat3 MAT_BRADFORD_INV = {{
    {  0.9869929f, -0.1470543f,  0.1599627f },
    {  0.4323053f,  0.5183603f,  0.0492912f },
    { -0.0085287f,  0.0400428f,  0.9684867f }
}};

static const LuxMat3 MAT_OKLAB_M1 = {{
    { 0.4122214708f, 0.5363325363f, 0.0514459929f },
    { 0.2119034982f, 0.6806995451f, 0.1073969566f },
    { 0.0883024619f, 0.2817188376f, 0.6299787005f }
}};

static const LuxMat3 MAT_OKLAB_M2 = {{
    { 0.2104542553f,  0.7936177850f, -0.0040720468f },
    { 1.9779984951f, -2.4285922050f,  0.4505937099f },
    { 0.0259040371f,  0.7827717662f, -0.8086757660f }
}};

static const LuxMat3 MAT_OKLAB_M2_INV = {{
    { 1.0f,  0.3963377774f,  0.2158037573f },
    { 1.0f, -0.1055613458f, -0.0638541728f },
    { 1.0f, -0.0894841775f, -1.2914855480f }
}};

static const LuxMat3 MAT_OKLAB_M1_INV = {{
    {  4.0767416621f, -3.3077115913f,  0.2309699292f },
    { -1.2684380046f,  2.6097574011f, -0.3413193965f },
    { -0.0041960863f, -0.7034186147f,  1.7076147010f }
}};

// Approximate narrowband WS2812/SK6812 primary balance correction matrix
// Compensates slight green/blue luminous excess relative to sRGB phosphor targets
static const LuxMat3 MAT_LED_SPECTRAL_CAL = {{
    { 1.000f, -0.015f, -0.005f },
    { 0.010f,  0.960f, -0.010f },
    { 0.000f,  0.015f,  0.940f }
}};

// ============================================================================
// sRGB TRANSFER & WHITEPOINTS
// ============================================================================

float lux_srgb_to_linear(float c) {
    c = lux_clamp01(c);
    if (c <= 0.04045f) return c / 12.92f;
    return powf((c + 0.055f) / 1.055f, 2.4f);
}

float lux_linear_to_srgb(float c) {
    c = lux_clamp01(c);
    if (c <= 0.0031308f) return 12.92f * c;
    return 1.055f * powf(c, 1.0f / 2.4f) - 0.055f;
}

LuxRgbFloat lux_srgb8_to_linear_rgb(uint8_t r, uint8_t g, uint8_t b) {
    LuxRgbFloat out;
    out.r = lux_srgb_to_linear((float)r / 255.0f);
    out.g = lux_srgb_to_linear((float)g / 255.0f);
    out.b = lux_srgb_to_linear((float)b / 255.0f);
    return out;
}

LuxRgbFloat lux_srgb_to_linear_rgb(const LuxRgbFloat& srgb) {
    return {
        lux_srgb_to_linear(srgb.r),
        lux_srgb_to_linear(srgb.g),
        lux_srgb_to_linear(srgb.b)
    };
}

LuxRgbFloat lux_linear_to_srgb_rgb(const LuxRgbFloat& lin) {
    return {
        lux_linear_to_srgb(lin.r),
        lux_linear_to_srgb(lin.g),
        lux_linear_to_srgb(lin.b)
    };
}

LuxXyz lux_illuminant_whitepoint(LuxIlluminant illum) {
    switch (illum) {
        case LUX_ILLUM_D65: return { 0.95047f, 1.00000f, 1.08883f };
        case LUX_ILLUM_D55: return { 0.95682f, 1.00000f, 0.92149f };
        case LUX_ILLUM_D50: return { 0.96422f, 1.00000f, 0.82521f };
        case LUX_ILLUM_A:   return { 1.09850f, 1.00000f, 0.35585f };
        default:            return { 0.95047f, 1.00000f, 1.08883f };
    }
}

LuxMat3 lux_bradford_adapt_matrix(const LuxXyz& src_wp, const LuxXyz& dst_wp) {
    LuxVec3 src_lms = lux_mat3_mul_vec3(MAT_BRADFORD, { src_wp.X, src_wp.Y, src_wp.Z });
    LuxVec3 dst_lms = lux_mat3_mul_vec3(MAT_BRADFORD, { dst_wp.X, dst_wp.Y, dst_wp.Z });

    LuxMat3 diag = {{
        { (lux_absf(src_lms.x) > 1e-7f) ? (dst_lms.x / src_lms.x) : 1.0f, 0.0f, 0.0f },
        { 0.0f, (lux_absf(src_lms.y) > 1e-7f) ? (dst_lms.y / src_lms.y) : 1.0f, 0.0f },
        { 0.0f, 0.0f, (lux_absf(src_lms.z) > 1e-7f) ? (dst_lms.z / src_lms.z) : 1.0f }
    }};

    return lux_mat3_mul(MAT_BRADFORD_INV, lux_mat3_mul(diag, MAT_BRADFORD));
}

LuxXyz lux_xyz_adapt(const LuxXyz& xyz, LuxIlluminant src, LuxIlluminant dst) {
    if (src == dst) return xyz;
    LuxMat3 m = lux_bradford_adapt_matrix(lux_illuminant_whitepoint(src),
                                          lux_illuminant_whitepoint(dst));
    LuxVec3 res = lux_mat3_mul_vec3(m, { xyz.X, xyz.Y, xyz.Z });
    return { res.x, res.y, res.z };
}

// ============================================================================
// CIE XYZ / xyY / u'v' / CIELAB / CIEDE2000
// ============================================================================

LuxXyz lux_linear_rgb_to_xyz(const LuxRgbFloat& lin) {
    LuxVec3 v = lux_mat3_mul_vec3(MAT_SRGB_TO_XYZ, { lin.r, lin.g, lin.b });
    return { v.x, v.y, v.z };
}

LuxRgbFloat lux_xyz_to_linear_rgb(const LuxXyz& xyz) {
    LuxVec3 v = lux_mat3_mul_vec3(MAT_XYZ_TO_SRGB, { xyz.X, xyz.Y, xyz.Z });
    return { v.x, v.y, v.z };
}

bool lux_rgb_in_gamut(const LuxRgbFloat& lin) {
    const float eps = -1e-4f;
    const float hi  = 1.0f + 1e-4f;
    return lin.r >= eps && lin.r <= hi &&
           lin.g >= eps && lin.g <= hi &&
           lin.b >= eps && lin.b <= hi;
}

LuxXyY lux_xyz_to_xyy(const LuxXyz& xyz) {
    float sum = xyz.X + xyz.Y + xyz.Z;
    if (sum <= 1e-7f) {
        return { 0.31271f, 0.32902f, 0.0f }; // D65 default chromaticity at black
    }
    return { xyz.X / sum, xyz.Y / sum, xyz.Y };
}

LuxXyz lux_xyy_to_xyz(const LuxXyY& xyy) {
    if (xyy.y <= 1e-7f || xyy.Y <= 0.0f) {
        return { 0.0f, 0.0f, 0.0f };
    }
    float factor = xyy.Y / xyy.y;
    return {
        xyy.x * factor,
        xyy.Y,
        (1.0f - xyy.x - xyy.y) * factor
    };
}

LuxUvPrime lux_xy_to_uv_prime(float x, float y) {
    float denom = -2.0f * x + 12.0f * y + 3.0f;
    if (lux_absf(denom) < 1e-7f) return { 0.0f, 0.0f };
    return { (4.0f * x) / denom, (9.0f * y) / denom };
}

static float lab_f(float t) {
    const float delta = 6.0f / 29.0f;
    const float delta3 = delta * delta * delta;
    if (t > delta3) return cbrtf(t);
    return t / (3.0f * delta * delta) + (4.0f / 29.0f);
}

static float lab_f_inv(float t) {
    const float delta = 6.0f / 29.0f;
    if (t > delta) return t * t * t;
    return 3.0f * delta * delta * (t - 4.0f / 29.0f);
}

LuxLab lux_xyz_to_lab(const LuxXyz& xyz, const LuxXyz& whitepoint) {
    float fx = lab_f(xyz.X / whitepoint.X);
    float fy = lab_f(xyz.Y / whitepoint.Y);
    float fz = lab_f(xyz.Z / whitepoint.Z);
    return {
        116.0f * fy - 16.0f,
        500.0f * (fx - fy),
        200.0f * (fy - fz)
    };
}

LuxXyz lux_lab_to_xyz(const LuxLab& lab, const LuxXyz& whitepoint) {
    float fy = (lab.L + 16.0f) / 116.0f;
    float fx = fy + lab.a / 500.0f;
    float fz = fy - lab.b / 200.0f;
    return {
        whitepoint.X * lab_f_inv(fx),
        whitepoint.Y * lab_f_inv(fy),
        whitepoint.Z * lab_f_inv(fz)
    };
}

// Exact Sharma, Wu, Dalal (2005) CIEDE2000 perceptual delta-E formula
float lux_ciede2000(const LuxLab& lab1, const LuxLab& lab2) {
    float C1 = sqrtf(lab1.a * lab1.a + lab1.b * lab1.b);
    float C2 = sqrtf(lab2.a * lab2.a + lab2.b * lab2.b);
    float Cbar = 0.5f * (C1 + C2);

    float Cbar7 = powf(Cbar, 7.0f);
    const float pow25_7 = 6103515625.0f; // 25^7
    float G = 0.5f * (1.0f - sqrtf(Cbar7 / (Cbar7 + pow25_7)));

    float a1p = (1.0f + G) * lab1.a;
    float a2p = (1.0f + G) * lab2.a;
    float C1p = sqrtf(a1p * a1p + lab1.b * lab1.b);
    float C2p = sqrtf(a2p * a2p + lab2.b * lab2.b);

    float h1p = (C1p < 1e-7f) ? 0.0f : lux_wrap_angle_deg(atan2f(lab1.b, a1p) * LUX_RAD_TO_DEG);
    float h2p = (C2p < 1e-7f) ? 0.0f : lux_wrap_angle_deg(atan2f(lab2.b, a2p) * LUX_RAD_TO_DEG);

    float dLp = lab2.L - lab1.L;
    float dCp = C2p - C1p;

    float dhp = 0.0f;
    if (C1p * C2p >= 1e-7f) {
        float diff = h2p - h1p;
        if (lux_absf(diff) <= 180.0f) dhp = diff;
        else if (diff > 180.0f)       dhp = diff - 360.0f;
        else                          dhp = diff + 360.0f;
    }
    float dHp = 2.0f * sqrtf(C1p * C2p) * sinf(0.5f * dhp * LUX_DEG_TO_RAD);

    float Lbarp = 0.5f * (lab1.L + lab2.L);
    float Cbarp = 0.5f * (C1p + C2p);

    float Hbarp = 0.0f;
    if (C1p * C2p < 1e-7f) {
        Hbarp = h1p + h2p;
    } else if (lux_absf(h1p - h2p) <= 180.0f) {
        Hbarp = 0.5f * (h1p + h2p);
    } else if ((h1p + h2p) < 360.0f) {
        Hbarp = 0.5f * (h1p + h2p + 360.0f);
    } else {
        Hbarp = 0.5f * (h1p + h2p - 360.0f);
    }

    float T = 1.0f -
              0.17f * cosf((Hbarp - 30.0f) * LUX_DEG_TO_RAD) +
              0.24f * cosf((2.0f * Hbarp) * LUX_DEG_TO_RAD) +
              0.32f * cosf((3.0f * Hbarp + 6.0f) * LUX_DEG_TO_RAD) -
              0.20f * cosf((4.0f * Hbarp - 63.0f) * LUX_DEG_TO_RAD);

    float dTheta = 30.0f * expf(-powf((Hbarp - 275.0f) / 25.0f, 2.0f));
    float Cbarp7 = powf(Cbarp, 7.0f);
    float RC = 2.0f * sqrtf(Cbarp7 / (Cbarp7 + pow25_7));

    float Ldiff = Lbarp - 50.0f;
    float SL = 1.0f + (0.015f * Ldiff * Ldiff) / sqrtf(20.0f + Ldiff * Ldiff);
    float SC = 1.0f + 0.045f * Cbarp;
    float SH = 1.0f + 0.015f * Cbarp * T;
    float RT = -sinf(2.0f * dTheta * LUX_DEG_TO_RAD) * RC;

    float termL = dLp / SL;
    float termC = dCp / SC;
    float termH = dHp / SH;

    return sqrtf(termL * termL + termC * termC + termH * termH + RT * termC * termH);
}

// ============================================================================
// OKLAB / OKLCH & GAMUT CLIPPING
// ============================================================================

LuxOklab lux_linear_rgb_to_oklab(const LuxRgbFloat& lin) {
    LuxVec3 lms = lux_mat3_mul_vec3(MAT_OKLAB_M1, { lin.r, lin.g, lin.b });
    LuxVec3 lms_c = {
        lux_safe_cbrtf(lms.x),
        lux_safe_cbrtf(lms.y),
        lux_safe_cbrtf(lms.z)
    };
    LuxVec3 lab = lux_mat3_mul_vec3(MAT_OKLAB_M2, lms_c);
    return { lab.x, lab.y, lab.z };
}

LuxRgbFloat lux_oklab_to_linear_rgb_raw(const LuxOklab& lab) {
    LuxVec3 lms_c = lux_mat3_mul_vec3(MAT_OKLAB_M2_INV, { lab.L, lab.a, lab.b });
    LuxVec3 lms = {
        lms_c.x * lms_c.x * lms_c.x,
        lms_c.y * lms_c.y * lms_c.y,
        lms_c.z * lms_c.z * lms_c.z
    };
    LuxVec3 rgb = lux_mat3_mul_vec3(MAT_OKLAB_M1_INV, lms);
    return { rgb.x, rgb.y, rgb.z };
}

// Chroma-preserving binary search toward neutral gray at same perceptual lightness
LuxRgbFloat lux_oklab_to_linear_rgb_clipped(const LuxOklab& lab) {
    if (lab.L <= 0.0f) return { 0.0f, 0.0f, 0.0f };
    if (lab.L >= 1.0f) return { 1.0f, 1.0f, 1.0f };

    LuxRgbFloat raw = lux_oklab_to_linear_rgb_raw(lab);
    if (lux_rgb_in_gamut(raw)) {
        return {
            lux_clamp01(raw.r),
            lux_clamp01(raw.g),
            lux_clamp01(raw.b)
        };
    }

    float lo = 0.0f;
    float hi = 1.0f;
    LuxRgbFloat best = { lab.L, lab.L, lab.L };
    for (int i = 0; i < 16; i++) {
        float mid = 0.5f * (lo + hi);
        LuxOklab probe = { lab.L, lab.a * mid, lab.b * mid };
        LuxRgbFloat rgb = lux_oklab_to_linear_rgb_raw(probe);
        if (lux_rgb_in_gamut(rgb)) {
            best = rgb;
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return {
        lux_clamp01(best.r),
        lux_clamp01(best.g),
        lux_clamp01(best.b)
    };
}

LuxOklch lux_oklab_to_oklch(const LuxOklab& lab) {
    float C = sqrtf(lab.a * lab.a + lab.b * lab.b);
    float h = (C < 1e-6f) ? 0.0f : atan2f(lab.b, lab.a);
    return { lab.L, C, h };
}

LuxOklab lux_oklch_to_oklab(const LuxOklch& lch) {
    return { lch.L, lch.C * cosf(lch.h), lch.C * sinf(lch.h) };
}

LuxOklab lux_oklab_lerp(const LuxOklab& a, const LuxOklab& b, float t) {
    t = lux_clamp01(t);
    return {
        lux_lerpf(a.L, b.L, t),
        lux_lerpf(a.a, b.a, t),
        lux_lerpf(a.b, b.b, t)
    };
}

LuxOklch lux_oklch_lerp(const LuxOklch& a, const LuxOklch& b, float t) {
    t = lux_clamp01(t);
    float dh = lux_wrap_angle_rad(b.h - a.h);
    return {
        lux_lerpf(a.L, b.L, t),
        lux_lerpf(a.C, b.C, t),
        lux_wrap_angle_rad(a.h + dh * t)
    };
}

// ============================================================================
// HSV & HSL CONVERSIONS
// ============================================================================

LuxHsv lux_rgb_to_hsv(const LuxRgbFloat& srgb) {
    float r = lux_clamp01(srgb.r);
    float g = lux_clamp01(srgb.g);
    float b = lux_clamp01(srgb.b);
    float mx = lux_max3f(r, g, b);
    float mn = lux_min3f(r, g, b);
    float d = mx - mn;

    float h = 0.0f;
    if (d > 1e-6f) {
        if (mx == r)      h = 60.0f * fmodf((g - b) / d, 6.0f);
        else if (mx == g) h = 60.0f * (((b - r) / d) + 2.0f);
        else              h = 60.0f * (((r - g) / d) + 4.0f);
        h = lux_wrap_angle_deg(h);
    }
    float s = (mx > 1e-6f) ? (d / mx) : 0.0f;
    return { h, s, mx };
}

LuxRgbFloat lux_hsv_to_rgb(const LuxHsv& hsv) {
    float h = lux_wrap_angle_deg(hsv.h);
    float s = lux_clamp01(hsv.s);
    float v = lux_clamp01(hsv.v);

    float c = v * s;
    float x = c * (1.0f - lux_absf(fmodf(h / 60.0f, 2.0f) - 1.0f));
    float m = v - c;

    float r = 0.0f, g = 0.0f, b = 0.0f;
    if (h < 60.0f)       { r = c; g = x; b = 0.0f; }
    else if (h < 120.0f) { r = x; g = c; b = 0.0f; }
    else if (h < 180.0f) { r = 0.0f; g = c; b = x; }
    else if (h < 240.0f) { r = 0.0f; g = x; b = c; }
    else if (h < 300.0f) { r = x; g = 0.0f; b = c; }
    else                 { r = c; g = 0.0f; b = x; }

    return { r + m, g + m, b + m };
}

LuxHsl lux_rgb_to_hsl(const LuxRgbFloat& srgb) {
    float r = lux_clamp01(srgb.r);
    float g = lux_clamp01(srgb.g);
    float b = lux_clamp01(srgb.b);
    float mx = lux_max3f(r, g, b);
    float mn = lux_min3f(r, g, b);
    float d = mx - mn;
    float l = 0.5f * (mx + mn);

    float h = 0.0f;
    float s = 0.0f;
    if (d > 1e-6f) {
        s = d / (1.0f - lux_absf(2.0f * l - 1.0f));
        if (mx == r)      h = 60.0f * fmodf((g - b) / d, 6.0f);
        else if (mx == g) h = 60.0f * (((b - r) / d) + 2.0f);
        else              h = 60.0f * (((r - g) / d) + 4.0f);
        h = lux_wrap_angle_deg(h);
    }
    return { h, lux_clamp01(s), lux_clamp01(l) };
}

LuxRgbFloat lux_hsl_to_rgb(const LuxHsl& hsl) {
    float h = lux_wrap_angle_deg(hsl.h);
    float s = lux_clamp01(hsl.s);
    float l = lux_clamp01(hsl.l);

    float c = (1.0f - lux_absf(2.0f * l - 1.0f)) * s;
    float x = c * (1.0f - lux_absf(fmodf(h / 60.0f, 2.0f) - 1.0f));
    float m = l - 0.5f * c;

    float r = 0.0f, g = 0.0f, b = 0.0f;
    if (h < 60.0f)       { r = c; g = x; b = 0.0f; }
    else if (h < 120.0f) { r = x; g = c; b = 0.0f; }
    else if (h < 180.0f) { r = 0.0f; g = c; b = x; }
    else if (h < 240.0f) { r = 0.0f; g = x; b = c; }
    else if (h < 300.0f) { r = x; g = 0.0f; b = c; }
    else                 { r = c; g = 0.0f; b = x; }

    return { r + m, g + m, b + m };
}

// ============================================================================
// PLANCKIAN BLACKBODY CCT, DUV & LED SPECTRAL COMPENSATION
// ============================================================================

LuxRgbFloat lux_cct_to_srgb_unit(float kelvin) {
    kelvin = lux_clampf(kelvin, LUX_MIN_CCT_K, LUX_MAX_CCT_K);
    float t = kelvin / 100.0f;
    float r, g, b;

    if (t <= 66.0f) {
        r = 255.0f;
        g = 99.4708025861f * logf(t) - 161.1195681661f;
    } else {
        r = 329.698727446f * powf(t - 60.0f, -0.1332047592f);
        g = 288.1221695283f * powf(t - 60.0f, -0.0755148492f);
    }

    if (t >= 66.0f) {
        b = 255.0f;
    } else if (t <= 19.0f) {
        b = 0.0f;
    } else {
        b = 138.5177312231f * logf(t - 10.0f) - 305.0447927307f;
    }

    r = lux_clampf(r, 0.0f, 255.0f) / 255.0f;
    g = lux_clampf(g, 0.0f, 255.0f) / 255.0f;
    b = lux_clampf(b, 0.0f, 255.0f) / 255.0f;

    float mx = lux_max3f(r, g, b);
    if (mx > 1e-6f) {
        r /= mx;
        g /= mx;
        b /= mx;
    }
    return { r, g, b };
}

// Kim et al. (2002) Planckian locus spline in CIE 1931 xy
LuxXyY lux_cct_to_planckian_xy(float kelvin) {
    float T = lux_clampf(kelvin, 1667.0f, 25000.0f);
    float invT = 1000.0f / T;
    float invT2 = invT * invT;
    float invT3 = invT2 * invT;

    float xc;
    if (T <= 4000.0f) {
        xc = -0.2661239f * invT3 - 0.2343589f * invT2 + 0.8776956f * invT + 0.179910f;
    } else {
        xc = -3.0258469f * invT3 + 2.1070379f * invT2 + 0.2226347f * invT + 0.240390f;
    }

    float xc2 = xc * xc;
    float xc3 = xc2 * xc;
    float yc;
    if (T <= 2222.0f) {
        yc = -1.1063814f * xc3 - 1.34811020f * xc2 + 2.18555832f * xc - 0.20219683f;
    } else if (T <= 4000.0f) {
        yc = -0.9549476f * xc3 - 1.37418593f * xc2 + 2.09137015f * xc - 0.16748867f;
    } else {
        yc =  3.0817580f * xc3 - 5.87338670f * xc2 + 3.75112997f * xc - 0.37001483f;
    }
    return { xc, yc, 1.0f };
}

// McCamy's CCT + Ohno (2013) approximate Duv via CIE 1960 (u, v) distance
LuxCctInfo lux_xy_to_cct_duv(float x, float y) {
    float denom = y - 0.1858f;
    if (lux_absf(denom) < 1e-6f) {
        return { 6500.0f, 0.0f, false };
    }
    float n = (x - 0.3320f) / denom;
    float cct = -449.0f * n * n * n + 3525.0f * n * n - 6823.3f * n + 5520.33f;
    bool valid = (cct >= 1667.0f && cct <= 25000.0f);
    cct = lux_clampf(cct, 1667.0f, 25000.0f);

    LuxXyY locus = lux_cct_to_planckian_xy(cct);
    LuxUvPrime uv_sample = lux_xy_to_uv_prime(x, y);
    LuxUvPrime uv_locus  = lux_xy_to_uv_prime(locus.x, locus.y);

    // CIE 1960 v = (2/3) * v'
    float du = uv_sample.u_prime - uv_locus.u_prime;
    float dv = (2.0f / 3.0f) * (uv_sample.v_prime - uv_locus.v_prime);
    float duv = sqrtf(du * du + dv * dv);
    if (dv < 0.0f) duv = -duv;

    return { cct, duv, valid };
}

LuxRgbFloat lux_apply_led_spectral_cal(const LuxRgbFloat& lin, const LuxCalibration& cal) {
    LuxVec3 v = { lin.r * cal.gain_r, lin.g * cal.gain_g, lin.b * cal.gain_b };
    if (cal.apply_spectral_matrix) {
        v = lux_mat3_mul_vec3(MAT_LED_SPECTRAL_CAL, v);
    }
    return { lux_clamp01(v.x), lux_clamp01(v.y), lux_clamp01(v.z) };
}

// ============================================================================
// UNIFIED COLOR + BRIGHTNESS -> 16-BIT PWM PIPELINE
// ============================================================================

void lux_color_render_16bit(const LuxSystemConfig& cfg, float level,
                            float thermal_derate, uint16_t out16[3]) {
    float clamped = lux_clamp01(level);
    float derated = clamped * lux_clamp01(thermal_derate);

    if (derated <= 1e-5f) {
        out16[0] = 0u;
        out16[1] = 0u;
        out16[2] = 0u;
        return;
    }

    // Apply black floor / white ceiling calibration
    float adj_level = lux_lerpf(cfg.cal.black_floor, cfg.cal.white_ceiling, derated);
    adj_level = lux_clamp01(adj_level);

    LuxRgbFloat base_srgb = {
        (float)cfg.base_color.r / 255.0f,
        (float)cfg.base_color.g / 255.0f,
        (float)cfg.base_color.b / 255.0f
    };

    LuxRgbFloat drive = { 0.0f, 0.0f, 0.0f };

    switch (cfg.blend_mode) {
        case LUX_BLEND_SRGB_SCALE: {
            float g_val = lux_gamma8_sample_interp(adj_level);
            drive.r = base_srgb.r * g_val;
            drive.g = base_srgb.g * g_val;
            drive.b = base_srgb.b * g_val;
            break;
        }

        case LUX_BLEND_LINEAR_RGB: {
            float duty = powf(adj_level, cfg.gamma);
            drive.r = base_srgb.r * duty;
            drive.g = base_srgb.g * duty;
            drive.b = base_srgb.b * duty;
            break;
        }

        case LUX_BLEND_OKLAB: {
            LuxRgbFloat base_lin = lux_srgb_to_linear_rgb(base_srgb);
            LuxOklab lab = lux_linear_rgb_to_oklab(base_lin);
            lab.L *= adj_level;
            lab.a *= adj_level;
            lab.b *= adj_level;
            LuxRgbFloat out_lin = lux_oklab_to_linear_rgb_clipped(lab);
            float exp_scale = cfg.gamma / 2.2f;
            drive.r = powf(lux_linear_to_srgb(out_lin.r), exp_scale);
            drive.g = powf(lux_linear_to_srgb(out_lin.g), exp_scale);
            drive.b = powf(lux_linear_to_srgb(out_lin.b), exp_scale);
            break;
        }

        case LUX_BLEND_OKLCH: {
            LuxRgbFloat base_lin = lux_srgb_to_linear_rgb(base_srgb);
            LuxOklch lch = lux_oklab_to_oklch(lux_linear_rgb_to_oklab(base_lin));
            lch.L *= adj_level;
            lch.C *= powf(adj_level, 0.85f);
            LuxRgbFloat out_lin = lux_oklab_to_linear_rgb_clipped(lux_oklch_to_oklab(lch));
            float exp_scale = cfg.gamma / 2.2f;
            drive.r = powf(lux_linear_to_srgb(out_lin.r), exp_scale);
            drive.g = powf(lux_linear_to_srgb(out_lin.g), exp_scale);
            drive.b = powf(lux_linear_to_srgb(out_lin.b), exp_scale);
            break;
        }

        case LUX_BLEND_HALOGEN: {
            float cct = lux_lerpf(cfg.cct_warm_k, cfg.cct_full_k, lux_safe_sqrtf(adj_level));
            LuxRgbFloat bb = lux_cct_to_srgb_unit(cct);
            float duty = powf(adj_level, cfg.gamma);
            drive.r = bb.r * duty;
            drive.g = bb.g * duty;
            drive.b = bb.b * duty;
            break;
        }

        case LUX_BLEND_CANDLE: {
            float cct = lux_lerpf(1700.0f, 2400.0f, adj_level);
            LuxRgbFloat bb = lux_cct_to_srgb_unit(cct);
            float duty = powf(adj_level, cfg.gamma);
            drive.r = bb.r * duty;
            drive.g = bb.g * duty;
            drive.b = bb.b * duty;
            break;
        }

        default: {
            float duty = powf(adj_level, cfg.gamma);
            drive.r = base_srgb.r * duty;
            drive.g = base_srgb.g * duty;
            drive.b = base_srgb.b * duty;
            break;
        }
    }

    drive = lux_apply_led_spectral_cal(drive, cfg.cal);

    out16[0] = (uint16_t)(lux_clamp01(drive.r) * 65280.0f + 0.5f);
    out16[1] = (uint16_t)(lux_clamp01(drive.g) * 65280.0f + 0.5f);
    out16[2] = (uint16_t)(lux_clamp01(drive.b) * 65280.0f + 0.5f);
}

const char* lux_blend_mode_name(LuxColorBlendMode mode) {
    switch (mode) {
        case LUX_BLEND_SRGB_SCALE: return "srgb_scale";
        case LUX_BLEND_LINEAR_RGB: return "linear_rgb";
        case LUX_BLEND_OKLAB:      return "oklab";
        case LUX_BLEND_OKLCH:      return "oklch";
        case LUX_BLEND_HALOGEN:    return "halogen";
        case LUX_BLEND_CANDLE:     return "candle";
        default:                   return "unknown";
    }
}
