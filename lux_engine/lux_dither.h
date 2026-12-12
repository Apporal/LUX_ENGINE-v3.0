// ============================================================================
//  LUX_ENGINE v3.0 — lux_dither.h
//  16-bit -> 8-bit temporal dithering engine (1st & 2nd order Sigma-Delta,
//  4-phase & 16-phase Bayer ordered dither, and TPDF stochastic dither).
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

struct LuxSigmaDeltaState {
    int32_t err1;
    int32_t err2;
    uint16_t last_val16;
    uint8_t last_out8;
};

struct LuxDitherEngine {
    LuxSigmaDeltaState ch[3];
    LuxPrng rng;
    LuxDitherMode mode;
    uint32_t frame_counter;
    bool idle_zero_clamp;
    float snr_accum_err2[3];
    uint32_t snr_samples;
};

void lux_dither_init(LuxDitherEngine& eng, LuxDitherMode mode, bool idle_zero_clamp);
void lux_dither_reset(LuxDitherEngine& eng);
void lux_dither_set_mode(LuxDitherEngine& eng, LuxDitherMode mode);

uint8_t lux_dither_quantize_channel(LuxDitherEngine& eng, int ch_idx, uint16_t val16);
void    lux_dither_quantize_rgb(LuxDitherEngine& eng, const uint16_t in16[3], uint8_t out8[3]);

float       lux_dither_rms_error(const LuxDitherEngine& eng, int ch_idx);
const char* lux_dither_mode_name(LuxDitherMode mode);
