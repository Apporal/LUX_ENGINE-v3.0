// ============================================================================
//  LUX_ENGINE v3.0 — lux_recorder.cpp
//  Circular waveform recorder, IEEE 1789 flicker index & percent-flicker
//  computation, Goertzel DFT tone detector, and Serial ASCII scope.
// ============================================================================

#include "lux_recorder.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

void lux_rec_init(LuxWaveRecorder& rec, float sample_rate_hz) {
    memset(rec.samples, 0, sizeof(rec.samples));
    rec.head = 0u;
    rec.count = 0u;
    rec.sample_rate_hz = (sample_rate_hz > 1.0f) ? sample_rate_hz : (float)LUX_ENGINE_HZ;
}

void lux_rec_push(LuxWaveRecorder& rec, float level, uint16_t pwm16_r, uint8_t out8_r) {
    rec.samples[rec.head].level = lux_clamp01(level);
    rec.samples[rec.head].pwm16_r = pwm16_r;
    rec.samples[rec.head].out8_r = out8_r;

    rec.head = (uint16_t)((rec.head + 1u) % LUX_REC_CAPACITY);
    if (rec.count < LUX_REC_CAPACITY) {
        rec.count++;
    }
}

static uint16_t rec_oldest_index(const LuxWaveRecorder& rec) {
    if (rec.count < LUX_REC_CAPACITY) return 0u;
    return rec.head;
}

float lux_rec_goertzel_amp(const LuxWaveRecorder& rec, float target_hz) {
    if (rec.count < 8u) return 0.0f;

    uint16_t N = rec.count;
    float omega = LUX_TWO_PI * target_hz / rec.sample_rate_hz;
    float coeff = 2.0f * cosf(omega);
    float q1 = 0.0f;
    float q2 = 0.0f;

    uint16_t idx = rec_oldest_index(rec);
    for (uint16_t i = 0u; i < N; i++) {
        float x = (float)rec.samples[idx].out8_r / 255.0f;
        float q0 = coeff * q1 - q2 + x;
        q2 = q1;
        q1 = q0;
        idx = (uint16_t)((idx + 1u) % LUX_REC_CAPACITY);
    }

    float real_part = q1 - q2 * cosf(omega);
    float imag_part = q2 * sinf(omega);
    float mag = sqrtf(real_part * real_part + imag_part * imag_part);
    return (2.0f * mag) / (float)N;
}

LuxFlickerMetrics lux_rec_analyze_flicker(const LuxWaveRecorder& rec) {
    LuxFlickerMetrics m;
    memset(&m, 0, sizeof(m));
    if (rec.count == 0u) return m;

    float mn = 1e9f;
    float mx = -1e9f;
    float sum = 0.0f;

    uint16_t idx = rec_oldest_index(rec);
    for (uint16_t i = 0u; i < rec.count; i++) {
        float v = (float)rec.samples[idx].out8_r / 255.0f;
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        sum += v;
        idx = (uint16_t)((idx + 1u) % LUX_REC_CAPACITY);
    }

    float mean = sum / (float)rec.count;
    float denom = mx + mn;
    float pct = (denom > 1e-6f) ? (100.0f * (mx - mn) / denom) : 0.0f;

    // IEEE 1789 Flicker Index = area above mean / total area
    float above_sum = 0.0f;
    idx = rec_oldest_index(rec);
    for (uint16_t i = 0u; i < rec.count; i++) {
        float v = (float)rec.samples[idx].out8_r / 255.0f;
        if (v > mean) above_sum += (v - mean);
        idx = (uint16_t)((idx + 1u) % LUX_REC_CAPACITY);
    }
    float fi = (sum > 1e-6f) ? (above_sum / sum) : 0.0f;

    m.min_val = mn;
    m.max_val = mx;
    m.mean_val = mean;
    m.percent_flicker = pct;
    m.flicker_index = fi;
    m.ripple_60hz_amp = lux_rec_goertzel_amp(rec, 60.0f);
    m.ripple_120hz_amp = lux_rec_goertzel_amp(rec, 120.0f);
    return m;
}

void lux_rec_print_ascii_scope(const LuxWaveRecorder& rec) {
    if (rec.count < 16u) {
        Serial.println(F("Recorder buffer warming up..."));
        return;
    }

    const int rows = 8;
    const int cols = 64;
    char grid[rows][cols + 1];
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) grid[r][c] = ' ';
        grid[r][cols] = '\0';
    }

    uint16_t start = rec_oldest_index(rec);
    for (int c = 0; c < cols; c++) {
        uint16_t offset = (uint16_t)((c * rec.count) / cols);
        uint16_t idx = (uint16_t)((start + offset) % LUX_REC_CAPACITY);
        float v = rec.samples[idx].level;
        int row = (rows - 1) - (int)(lux_clamp01(v) * (float)(rows - 1) + 0.5f);
        if (row < 0) row = 0;
        if (row >= rows) row = rows - 1;
        grid[row][c] = '*';
    }

    Serial.println(F("\n=== Optical Waveform Scope (last 256 frames) ==="));
    for (int r = 0; r < rows; r++) {
        Serial.print(F(" |"));
        Serial.println(grid[r]);
    }
    Serial.println(F(" +----------------------------------------------------------------"));

    LuxFlickerMetrics fm = lux_rec_analyze_flicker(rec);
    Serial.print(F("  Mean=")); Serial.print(fm.mean_val * 100.0f, 2);
    Serial.print(F("%  FlickerIdx=")); Serial.print(fm.flicker_index, 4);
    Serial.print(F("  60Hz=")); Serial.print(fm.ripple_60hz_amp, 4);
    Serial.print(F("  120Hz=")); Serial.println(fm.ripple_120hz_amp, 4);
    Serial.println(F("=================================================\n"));
}
