// ============================================================================
//  LUX_ENGINE v3.0 — lux_gamma_tables.h
//  65-point 16-bit piecewise-linear perceptual transfer LUTs:
//    - CIE 1931 L* (perceptually uniform luminance curve)
//    - Gamma 2.2, Gamma 2.4, Gamma 2.8
//  Avoids runtime powf() overhead when fast LUT mode is selected.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

#define LUX_GAMMA_LUT65_SIZE 65u

enum LuxTransferCurve : int {
    LUX_XFER_POWER_LAW = 0,
    LUX_XFER_CIE_LSTAR = 1,
    LUX_XFER_GAMMA_22  = 2,
    LUX_XFER_GAMMA_26  = 3,
    LUX_XFER_GAMMA_28  = 4
};

extern const uint16_t LUX_LUT65_CIE_LSTAR[LUX_GAMMA_LUT65_SIZE];
extern const uint16_t LUX_LUT65_GAMMA_22[LUX_GAMMA_LUT65_SIZE];
extern const uint16_t LUX_LUT65_GAMMA_26[LUX_GAMMA_LUT65_SIZE];
extern const uint16_t LUX_LUT65_GAMMA_28[LUX_GAMMA_LUT65_SIZE];

float lux_xfer_eval_lut65(const uint16_t table[LUX_GAMMA_LUT65_SIZE], float x01);
float lux_xfer_eval(LuxTransferCurve curve, float x01, float fallback_gamma);
bool  lux_xfer_verify_all_monotonic();
const char* lux_xfer_name(LuxTransferCurve curve);
