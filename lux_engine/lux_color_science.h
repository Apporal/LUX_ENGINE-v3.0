// ============================================================================
//  LUX_ENGINE v3.0 — lux_color_science.h
//  CIE XYZ, xyY, u'v', CIELAB, CIEDE2000, Oklab/Oklch, Gamut Clipping,
//  Bradford Chromatic Adaptation, Planckian CCT, Duv, HSV/HSL, and LED
//  spectral primary compensation.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

// ============================================================================
// COLOR SPACE TYPES
// ============================================================================

struct LuxRgbFloat {
    float r;
    float g;
    float b;
};

struct LuxXyz {
    float X;
    float Y;
    float Z;
};

struct LuxXyY {
    float x;
    float y;
    float Y;
};

struct LuxUvPrime {
    float u_prime;
    float v_prime;
};

struct LuxLab {
    float L;
    float a;
    float b;
};

struct LuxOklab {
    float L;
    float a;
    float b;
};

struct LuxOklch {
    float L;
    float C;
    float h;    // radians [-pi, pi]
};

struct LuxHsv {
    float h;    // degrees [0, 360)
    float s;    // [0, 1]
    float v;    // [0, 1]
};

struct LuxHsl {
    float h;    // degrees [0, 360)
    float s;    // [0, 1]
    float l;    // [0, 1]
};

struct LuxCctInfo {
    float kelvin;
    float duv;
    bool in_valid_range;
};

// ============================================================================
// TRANSFER FUNCTIONS & WHITEPOINTS
// ============================================================================
float lux_srgb_to_linear(float c);
float lux_linear_to_srgb(float c);
LuxRgbFloat lux_srgb8_to_linear_rgb(uint8_t r, uint8_t g, uint8_t b);
LuxRgbFloat lux_srgb_to_linear_rgb(const LuxRgbFloat& srgb);
LuxRgbFloat lux_linear_to_srgb_rgb(const LuxRgbFloat& lin);

LuxXyz lux_illuminant_whitepoint(LuxIlluminant illum);
LuxMat3 lux_bradford_adapt_matrix(const LuxXyz& src_wp, const LuxXyz& dst_wp);
LuxXyz  lux_xyz_adapt(const LuxXyz& xyz, LuxIlluminant src, LuxIlluminant dst);

// ============================================================================
// CIE XYZ / xyY / u'v' / CIELAB / CIEDE2000
// ============================================================================
LuxXyz lux_linear_rgb_to_xyz(const LuxRgbFloat& lin);
LuxRgbFloat lux_xyz_to_linear_rgb(const LuxXyz& xyz);
bool lux_rgb_in_gamut(const LuxRgbFloat& lin);

LuxXyY lux_xyz_to_xyy(const LuxXyz& xyz);
LuxXyz lux_xyy_to_xyz(const LuxXyY& xyy);
LuxUvPrime lux_xy_to_uv_prime(float x, float y);

LuxLab lux_xyz_to_lab(const LuxXyz& xyz, const LuxXyz& whitepoint);
LuxXyz lux_lab_to_xyz(const LuxLab& lab, const LuxXyz& whitepoint);
float  lux_ciede2000(const LuxLab& lab1, const LuxLab& lab2);

// ============================================================================
// OKLAB / OKLCH & PERCEPTUAL GAMUT CLIPPING
// ============================================================================
LuxOklab lux_linear_rgb_to_oklab(const LuxRgbFloat& lin);
LuxRgbFloat lux_oklab_to_linear_rgb_raw(const LuxOklab& lab);
LuxRgbFloat lux_oklab_to_linear_rgb_clipped(const LuxOklab& lab);
LuxOklch lux_oklab_to_oklch(const LuxOklab& lab);
LuxOklab lux_oklch_to_oklab(const LuxOklch& lch);
LuxOklab lux_oklab_lerp(const LuxOklab& a, const LuxOklab& b, float t);
LuxOklch lux_oklch_lerp(const LuxOklch& a, const LuxOklch& b, float t);

// ============================================================================
// HSV / HSL CONVERSIONS
// ============================================================================
LuxHsv lux_rgb_to_hsv(const LuxRgbFloat& srgb);
LuxRgbFloat lux_hsv_to_rgb(const LuxHsv& hsv);
LuxHsl lux_rgb_to_hsl(const LuxRgbFloat& srgb);
LuxRgbFloat lux_hsl_to_rgb(const LuxHsl& hsl);

// ============================================================================
// BLACKBODY CCT, DUV & LED SPECTRAL COMPENSATION
// ============================================================================
LuxRgbFloat lux_cct_to_srgb_unit(float kelvin);
LuxXyY      lux_cct_to_planckian_xy(float kelvin);
LuxCctInfo  lux_xy_to_cct_duv(float x, float y);
LuxRgbFloat lux_apply_led_spectral_cal(const LuxRgbFloat& lin, const LuxCalibration& cal);

// Unified color + brightness render pipeline -> 16-bit PWM [0..65280]
void lux_color_render_16bit(const LuxSystemConfig& cfg, float level,
                            float thermal_derate, uint16_t out16[3]);
const char* lux_blend_mode_name(LuxColorBlendMode mode);
