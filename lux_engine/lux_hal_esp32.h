// ============================================================================
//  LUX_ENGINE v3.0 — lux_hal_esp32.h
//  ESP32-S3 Hardware Abstraction Layer: RMT neopixelWrite driver with
//  deduplication, Welford timing profiler, thermal/current RC model,
//  and CRC32-protected NVS configuration storage.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

struct LuxTimingStats {
    uint32_t frames_rendered;
    uint32_t hw_writes;
    uint32_t skipped_writes;
    uint32_t min_work_us;
    uint32_t max_work_us;
    double   mean_work_us;
    double   m2_work_us;
    uint32_t jitter_buckets[LUX_JITTER_BUCKETS];
    uint32_t last_frame_us;
};

struct LuxThermalState {
    float ma_r;
    float ma_g;
    float ma_b;
    float total_ma;
    float power_mw;
    float junction_temp_c;
    float derate_factor;
    bool  derating_active;
};

struct LuxHalDriver {
    uint8_t pin;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    bool initialized;
    LuxTimingStats timing;
    LuxThermalState thermal;
};

void lux_hal_init(LuxHalDriver& drv, uint8_t pin);
void lux_hal_commit_rgb(LuxHalDriver& drv, uint8_t r, uint8_t g, uint8_t b, bool dedup);
void lux_hal_record_frame_timing(LuxHalDriver& drv, uint32_t work_us, uint32_t frame_dt_us);
void lux_hal_reset_stats(LuxHalDriver& drv);
float lux_hal_work_stddev_us(const LuxHalDriver& drv);

void lux_thermal_init(LuxThermalState& th);
void lux_thermal_update(LuxThermalState& th, uint8_t r, uint8_t g, uint8_t b,
                        float dt_sec, bool guard_enabled);

bool lux_nvs_save_config(const LuxSystemConfig& cfg);
bool lux_nvs_load_config(LuxSystemConfig& out_cfg);
bool lux_nvs_erase_config();
