// ============================================================================
//  LUX_ENGINE v3.0 — lux_recorder.h
//  256-sample optical waveform ring buffer, IEEE 1789 flicker index &
//  percent-flicker analyzer, Goertzel frequency probe, and ASCII scope.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

#define LUX_REC_CAPACITY 256u

struct LuxWaveSample {
    float    level;
    uint16_t pwm16_r;
    uint8_t  out8_r;
};

struct LuxFlickerMetrics {
    float min_val;
    float max_val;
    float mean_val;
    float percent_flicker;
    float flicker_index;
    float ripple_120hz_amp;
    float ripple_60hz_amp;
};

struct LuxWaveRecorder {
    LuxWaveSample samples[LUX_REC_CAPACITY];
    uint16_t head;
    uint16_t count;
    float sample_rate_hz;
};

void lux_rec_init(LuxWaveRecorder& rec, float sample_rate_hz);
void lux_rec_push(LuxWaveRecorder& rec, float level, uint16_t pwm16_r, uint8_t out8_r);
float lux_rec_goertzel_amp(const LuxWaveRecorder& rec, float target_hz);
LuxFlickerMetrics lux_rec_analyze_flicker(const LuxWaveRecorder& rec);
void lux_rec_print_ascii_scope(const LuxWaveRecorder& rec);
