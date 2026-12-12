// ============================================================================
//  LUX_ENGINE v3.0 — lux_calibration_lut.cpp
//  17-point optical droop compensation LUT, CIE xy chromaticity solver, and
//  24-patch ColorChecker CIELAB perceptual accuracy audit.
// ============================================================================

#include "lux_calibration_lut.h"
#include <math.h>

static const LuxColorCheckerPatch LUX_COLORCHECKER_PATCHES[LUX_COLORCHECKER_N] = {
    { "Dark Skin",      { 37.986f,  13.555f,  14.059f }, { 115u,  82u,  68u } },
    { "Light Skin",     { 65.711f,  18.130f,  17.810f }, { 194u, 150u, 130u } },
    { "Blue Sky",       { 49.927f,  -4.880f, -21.925f }, {  98u, 122u, 157u } },
    { "Foliage",        { 43.139f, -13.095f,  21.905f }, {  87u, 108u,  67u } },
    { "Blue Flower",    { 55.112f,   8.844f, -25.399f }, { 133u, 128u, 177u } },
    { "Bluish Green",   { 70.719f, -33.397f,  -0.199f }, { 103u, 189u, 170u } },
    { "Orange",         { 62.661f,  36.067f,  57.096f }, { 214u, 126u,  44u } },
    { "Purplish Blue",  { 40.020f,  10.410f, -45.964f }, {  80u,  91u, 166u } },
    { "Moderate Red",   { 51.124f,  48.239f,  16.248f }, { 193u,  90u,  99u } },
    { "Purple",         { 30.325f,  22.976f, -21.587f }, {  94u,  60u, 108u } },
    { "Yellow Green",   { 72.532f, -23.709f,  57.255f }, { 157u, 188u,  64u } },
    { "Orange Yellow",  { 71.941f,  19.363f,  67.857f }, { 224u, 163u,  46u } },
    { "Blue",           { 28.778f,  14.179f, -50.297f }, {  56u,  61u, 150u } },
    { "Green",          { 55.261f, -38.342f,  31.370f }, {  70u, 148u,  73u } },
    { "Red",            { 42.101f,  53.378f,  28.190f }, { 175u,  54u,  60u } },
    { "Yellow",         { 81.733f,   4.039f,  79.819f }, { 231u, 199u,  31u } },
    { "Magenta",        { 51.935f,  49.986f, -14.574f }, { 187u,  86u, 149u } },
    { "Cyan",           { 51.038f, -28.631f, -28.638f }, {   8u, 133u, 161u } },
    { "White 9.5",      { 96.539f,  -0.425f,   1.186f }, { 243u, 243u, 242u } },
    { "Neutral 8",      { 81.257f,  -0.638f,  -0.335f }, { 200u, 200u, 200u } },
    { "Neutral 6.5",    { 66.766f,  -0.734f,  -0.504f }, { 160u, 160u, 160u } },
    { "Neutral 5",      { 50.867f,  -0.153f,  -0.270f }, { 122u, 122u, 121u } },
    { "Neutral 3.5",    { 35.656f,  -0.421f,  -1.231f }, {  85u,  85u,  85u } },
    { "Black 2",        { 20.461f,  -0.079f,  -0.973f }, {  52u,  52u,  52u } }
};

void lux_lut_init_identity(LuxOpticalLutProfile& lut) {
    for (uint32_t i = 0u; i < LUX_CAL_LUT_POINTS; i++) {
        float v = (float)i / (float)(LUX_CAL_LUT_POINTS - 1u);
        lut.r.points[i] = v;
        lut.g.points[i] = v;
        lut.b.points[i] = v;
    }
    lut.enabled = false;
}

// Mild compensation for thermal/efficiency droop of InGaN/AlGaInP dies at high current
void lux_lut_init_diode_droop_comp(LuxOpticalLutProfile& lut) {
    for (uint32_t i = 0u; i < LUX_CAL_LUT_POINTS; i++) {
        float x = (float)i / (float)(LUX_CAL_LUT_POINTS - 1u);
        // Red AlGaInP warms/droops slightly faster near full duty
        lut.r.points[i] = lux_clamp01(x * (1.0f + 0.03f * x * x));
        // Green InGaN droop is mild
        lut.g.points[i] = lux_clamp01(x * (1.0f + 0.015f * x * x));
        // Blue InGaN high efficiency
        lut.b.points[i] = x;
    }
    lut.enabled = true;
}

float lux_lut_eval_17(const LuxChannelLut17& ch, float x01) {
    float x = lux_clamp01(x01) * (float)(LUX_CAL_LUT_POINTS - 1u);
    uint32_t idx = (uint32_t)x;
    if (idx >= (LUX_CAL_LUT_POINTS - 1u)) {
        return ch.points[LUX_CAL_LUT_POINTS - 1u];
    }
    float frac = x - (float)idx;
    return lux_lerpf(ch.points[idx], ch.points[idx + 1u], frac);
}

LuxRgbFloat lux_lut_apply(const LuxOpticalLutProfile& lut, const LuxRgbFloat& in) {
    if (!lut.enabled) return in;
    return {
        lux_lut_eval_17(lut.r, in.r),
        lux_lut_eval_17(lut.g, in.g),
        lux_lut_eval_17(lut.b, in.b)
    };
}

LuxRgbFloat lux_solve_rgb_for_xy(float target_x, float target_y, float luminance_scale) {
    target_x = lux_clampf(target_x, 0.05f, 0.75f);
    target_y = lux_clampf(target_y, 0.05f, 0.85f);
    luminance_scale = lux_clamp01(luminance_scale);

    LuxXyY xyy = { target_x, target_y, 1.0f };
    LuxXyz xyz = lux_xyy_to_xyz(xyy);
    LuxRgbFloat lin = lux_xyz_to_linear_rgb(xyz);

    // Clamp negative out-of-gamut excursions and normalize to peak = 1.0
    lin.r = lux_max2f(0.0f, lin.r);
    lin.g = lux_max2f(0.0f, lin.g);
    lin.b = lux_max2f(0.0f, lin.b);

    float mx = lux_max3f(lin.r, lin.g, lin.b);
    if (mx > 1e-6f) {
        lin.r = (lin.r / mx) * luminance_scale;
        lin.g = (lin.g / mx) * luminance_scale;
        lin.b = (lin.b / mx) * luminance_scale;
    }
    return lux_linear_to_srgb_rgb(lin);
}

const LuxColorCheckerPatch* lux_get_colorchecker_table() {
    return LUX_COLORCHECKER_PATCHES;
}

float lux_audit_colorchecker_accuracy(float& out_max_de) {
    LuxXyz d50 = lux_illuminant_whitepoint(LUX_ILLUM_D50);
    float sum_de = 0.0f;
    float max_de = 0.0f;

    for (uint32_t i = 0u; i < LUX_COLORCHECKER_N; i++) {
        const LuxColorCheckerPatch& p = LUX_COLORCHECKER_PATCHES[i];
        LuxRgbFloat lin = lux_srgb8_to_linear_rgb(p.approx_srgb.r,
                                                  p.approx_srgb.g,
                                                  p.approx_srgb.b);
        LuxXyz xyz_d65 = lux_linear_rgb_to_xyz(lin);
        LuxXyz xyz_d50 = lux_xyz_adapt(xyz_d65, LUX_ILLUM_D65, LUX_ILLUM_D50);
        LuxLab got_lab = lux_xyz_to_lab(xyz_d50, d50);
        float de = lux_ciede2000(p.ref_d50_lab, got_lab);
        sum_de += de;
        if (de > max_de) max_de = de;
    }

    out_max_de = max_de;
    return sum_de / (float)LUX_COLORCHECKER_N;
}
