// ============================================================================
//  LUX_ENGINE v3.0 — lux_presets.h
//  Voss-McCartney 8-octave pink noise generator, organic candle/ember
//  modulator, and curated lighting preset library.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"
#include "lux_color_science.h"

#define LUX_PINK_OCTAVES 8u

enum LuxPresetId : int {
    LUX_PRESET_MACBOOK_WARM = 0,
    LUX_PRESET_AURORA       = 1,
    LUX_PRESET_SUNRISE      = 2,
    LUX_PRESET_STANDBY      = 3,
    LUX_PRESET_CANDLE_SIM   = 4,
    LUX_PRESET_DEEP_EMBER   = 5,
    LUX_PRESET_COUNT        = 6
};

struct LuxPinkNoise {
    float octaves[LUX_PINK_OCTAVES];
    uint32_t counter;
    float running_sum;
    LuxPrng rng;
};

struct LuxCandleModulator {
    LuxPinkNoise pink;
    float gust_envelope;
    float last_brightness;
    float last_cct_k;
};

void  lux_pink_init(LuxPinkNoise& pn, uint32_t seed);
float lux_pink_next(LuxPinkNoise& pn);

void  lux_candle_init(LuxCandleModulator& cm, uint32_t seed);
void  lux_candle_step(LuxCandleModulator& cm, float dt_sec, float& out_level, LuxColorRgb8& out_rgb);

uint8_t lux_preset_build_keyframes(LuxPresetId id, LuxKeyframe* out_frames, uint8_t max_frames);
const char* lux_preset_name(LuxPresetId id);
