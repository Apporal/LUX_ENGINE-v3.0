// ============================================================================
//  LUX_ENGINE v3.0 — lux_engine.h
//  Non-blocking microsecond state machine, multi-keyframe playlist sequencer,
//  circadian mode, neural easing mode, optical LUT, and 250 Hz pipeline.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"
#include "lux_color_science.h"
#include "lux_dither.h"
#include "lux_filters.h"
#include "lux_hal_esp32.h"
#include "lux_neural_easer.h"
#include "lux_circadian.h"
#include "lux_calibration_lut.h"
#include "lux_presets.h"
#include "lux_ambient_pid.h"
#include "lux_recorder.h"

struct LuxPlaylist {
    LuxKeyframe frames[LUX_MAX_KEYFRAMES];
    uint8_t count;
    uint8_t index;
    bool in_hold;
    uint32_t seg_start_us;
    float seg_start_level;
    LuxColorRgb8 seg_start_color;
};

struct LuxSweepRunner {
    bool active;
    uint32_t start_us;
    uint32_t duration_us;
    float level;
};

struct LuxEngine {
    LuxSystemConfig cfg;
    LuxDimState state;
    uint32_t state_start_us;
    uint32_t state_duration_us;
    uint32_t last_tick_us;

    float start_level;
    float end_level;
    float raw_target_level;
    float filtered_level;

    float manual_level;
    bool paused;

    uint16_t last_pwm16[3];
    uint32_t cycle_count;

    float circadian_hour;
    float circadian_hours_per_sec;

    LuxFilterBank filters;
    LuxDitherEngine dither;
    LuxHalDriver hal;
    LuxPlaylist playlist;
    LuxSweepRunner sweep;
    LuxNeuralEaser nn;
    LuxCircadianSchedule circadian;
    LuxOpticalLutProfile optical_lut;
    LuxCandleModulator candle;
    LuxAlsPidState als_pid;
    LuxWaveRecorder recorder;
};

void lux_engine_init(LuxEngine& eng, bool load_nvs);
void lux_engine_tick(LuxEngine& eng);

void lux_engine_enter_state(LuxEngine& eng, LuxDimState s, uint32_t duration_ms,
                            float from_level, float to_level);
void lux_engine_pause_at(LuxEngine& eng, float level);
void lux_engine_resume_breathing(LuxEngine& eng);
void lux_engine_start_sweep(LuxEngine& eng, uint32_t duration_ms);
void lux_engine_start_circadian(LuxEngine& eng, float start_hour, float hours_per_sec);
void lux_engine_start_candle(LuxEngine& eng);
void lux_engine_load_preset(LuxEngine& eng, LuxPresetId id);

void lux_engine_playlist_load_macbook_preset(LuxEngine& eng);
void lux_engine_playlist_load_aurora_preset(LuxEngine& eng);
bool lux_engine_playlist_add_keyframe(LuxEngine& eng, const LuxKeyframe& kf);
void lux_engine_playlist_start(LuxEngine& eng);

const char* lux_engine_state_name(LuxDimState s);
