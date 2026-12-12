// ============================================================================
//  LUX_ENGINE v3.0 — lux_calibration_lut.h
//  17-point piecewise-linear optical LUT calibration, MacBeth ColorChecker
//  24-patch reference dataset, and CIE xyY-to-RGB gamut-fitted solver.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"
#include "lux_color_science.h"

#define LUX_CAL_LUT_POINTS  17u
#define LUX_COLORCHECKER_N  24u

struct LuxChannelLut17 {
    float points[LUX_CAL_LUT_POINTS];
};

struct LuxOpticalLutProfile {
    LuxChannelLut17 r;
    LuxChannelLut17 g;
    LuxChannelLut17 b;
    bool enabled;
};

struct LuxColorCheckerPatch {
    const char* name;
    LuxLab ref_d50_lab;
    LuxColorRgb8 approx_srgb;
};

void  lux_lut_init_identity(LuxOpticalLutProfile& lut);
void  lux_lut_init_diode_droop_comp(LuxOpticalLutProfile& lut);
float lux_lut_eval_17(const LuxChannelLut17& ch, float x01);
LuxRgbFloat lux_lut_apply(const LuxOpticalLutProfile& lut, const LuxRgbFloat& in);

LuxRgbFloat lux_solve_rgb_for_xy(float target_x, float target_y, float luminance_scale);
const LuxColorCheckerPatch* lux_get_colorchecker_table();
float lux_audit_colorchecker_accuracy(float& out_max_de);
