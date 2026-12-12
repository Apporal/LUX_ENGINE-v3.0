// ============================================================================
//  LUX_ENGINE v3.0 — lux_hal_esp32.cpp
//  ESP32-S3 HAL implementation: RMT commit, Welford online variance profiler,
//  thermal RC network, and CRC32-verified NVS storage.
// ============================================================================

#include "lux_hal_esp32.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <Preferences.h>
#define LUX_HAS_PREFERENCES 1
#else
#define LUX_HAS_PREFERENCES 0
#endif

// ============================================================================
// LED HARDWARE DRIVER
// ============================================================================

void lux_hal_reset_stats(LuxHalDriver& drv) {
    drv.timing.frames_rendered = 0u;
    drv.timing.hw_writes       = 0u;
    drv.timing.skipped_writes  = 0u;
    drv.timing.min_work_us     = 0xFFFFFFFFu;
    drv.timing.max_work_us     = 0u;
    drv.timing.mean_work_us    = 0.0;
    drv.timing.m2_work_us      = 0.0;
    drv.timing.last_frame_us   = 0u;
    for (uint32_t i = 0u; i < LUX_JITTER_BUCKETS; i++) {
        drv.timing.jitter_buckets[i] = 0u;
    }
}

void lux_hal_init(LuxHalDriver& drv, uint8_t pin) {
    drv.pin = pin;
    drv.r = 255u;
    drv.g = 255u;
    drv.b = 255u;
    drv.initialized = true;
    lux_hal_reset_stats(drv);
    lux_thermal_init(drv.thermal);

    pinMode(pin, OUTPUT);
    neopixelWrite(pin, 0u, 0u, 0u);
    drv.r = 0u;
    drv.g = 0u;
    drv.b = 0u;
    drv.timing.hw_writes = 1u;
}

void lux_hal_commit_rgb(LuxHalDriver& drv, uint8_t r, uint8_t g, uint8_t b, bool dedup) {
    if (!drv.initialized) return;

    drv.timing.frames_rendered++;
    if (dedup && r == drv.r && g == drv.g && b == drv.b) {
        drv.timing.skipped_writes++;
        return;
    }

    drv.r = r;
    drv.g = g;
    drv.b = b;
    neopixelWrite(drv.pin, r, g, b);
    drv.timing.hw_writes++;
}

void lux_hal_record_frame_timing(LuxHalDriver& drv, uint32_t work_us, uint32_t frame_dt_us) {
    if (work_us < drv.timing.min_work_us) drv.timing.min_work_us = work_us;
    if (work_us > drv.timing.max_work_us) drv.timing.max_work_us = work_us;

    // Welford's online algorithm for mean and variance
    double count = (double)(drv.timing.frames_rendered > 0u ? drv.timing.frames_rendered : 1u);
    double delta = (double)work_us - drv.timing.mean_work_us;
    drv.timing.mean_work_us += delta / count;
    double delta2 = (double)work_us - drv.timing.mean_work_us;
    drv.timing.m2_work_us += delta * delta2;

    // Frame jitter histogram relative to nominal LUX_FRAME_PERIOD_US
    int32_t jitter_us = (int32_t)frame_dt_us - (int32_t)LUX_FRAME_PERIOD_US;
    if (jitter_us < 0) jitter_us = -jitter_us;
    uint32_t bucket = (uint32_t)jitter_us / 50u; // 50us bins: [0..450+ us]
    if (bucket >= LUX_JITTER_BUCKETS) bucket = LUX_JITTER_BUCKETS - 1u;
    drv.timing.jitter_buckets[bucket]++;
    drv.timing.last_frame_us = frame_dt_us;
}

float lux_hal_work_stddev_us(const LuxHalDriver& drv) {
    if (drv.timing.frames_rendered < 2u) return 0.0f;
    double var = drv.timing.m2_work_us / (double)(drv.timing.frames_rendered - 1u);
    if (var <= 0.0) return 0.0f;
    return (float)sqrt(var);
}

// ============================================================================
// THERMAL & ELECTRICAL BUDGET MODEL
// ============================================================================

void lux_thermal_init(LuxThermalState& th) {
    th.ma_r = 0.0f;
    th.ma_g = 0.0f;
    th.ma_b = 0.0f;
    th.total_ma = 0.0f;
    th.power_mw = 0.0f;
    th.junction_temp_c = LUX_THERMAL_AMBIENT_C;
    th.derate_factor = 1.0f;
    th.derating_active = false;
}

void lux_thermal_update(LuxThermalState& th, uint8_t r, uint8_t g, uint8_t b,
                        float dt_sec, bool guard_enabled) {
    th.ma_r = ((float)r / 255.0f) * LUX_LED_CH_MAX_MA;
    th.ma_g = ((float)g / 255.0f) * LUX_LED_CH_MAX_MA;
    th.ma_b = ((float)b / 255.0f) * LUX_LED_CH_MAX_MA;
    th.total_ma = th.ma_r + th.ma_g + th.ma_b;

    // Total package power (LED dies + internal constant-current IC drop)
    th.power_mw = th.total_ma * LUX_LED_SUPPLY_V;
    float die_power_w = (th.ma_r * LUX_LED_VF_RED +
                         th.ma_g * LUX_LED_VF_GREEN +
                         th.ma_b * LUX_LED_VF_BLUE) * 0.001f;

    // First-order RC thermal integration
    float steady_temp = LUX_THERMAL_AMBIENT_C + die_power_w * LUX_THERMAL_R_JA;
    float alpha = 1.0f - expf(-lux_clampf(dt_sec, 0.0001f, 1.0f) / LUX_THERMAL_TAU_S);
    th.junction_temp_c += (steady_temp - th.junction_temp_c) * alpha;

    if (!guard_enabled || th.junction_temp_c <= LUX_THERMAL_DERATE_C) {
        th.derate_factor = 1.0f;
        th.derating_active = false;
    } else if (th.junction_temp_c >= LUX_THERMAL_CUTOFF_C) {
        th.derate_factor = 0.35f;
        th.derating_active = true;
    } else {
        float t = (th.junction_temp_c - LUX_THERMAL_DERATE_C) /
                  (LUX_THERMAL_CUTOFF_C - LUX_THERMAL_DERATE_C);
        th.derate_factor = lux_lerpf(1.0f, 0.35f, t);
        th.derating_active = true;
    }
}

// ============================================================================
// CRC32-PROTECTED NVS PERSISTENCE
// ============================================================================

#if LUX_HAS_PREFERENCES
static uint32_t compute_config_crc(const LuxSystemConfig& cfg) {
    LuxSystemConfig copy = cfg;
    copy.crc32 = 0u;
    return lux_crc32(&copy, sizeof(LuxSystemConfig));
}
#endif

bool lux_nvs_save_config(const LuxSystemConfig& cfg) {
#if LUX_HAS_PREFERENCES
    Preferences prefs;
    if (!prefs.begin(LUX_NVS_NAMESPACE, false)) {
        return false;
    }
    LuxSystemConfig to_store = cfg;
    to_store.magic = LUX_CONFIG_MAGIC;
    to_store.schema = (uint16_t)LUX_CONFIG_SCHEMA;
    to_store.crc32 = compute_config_crc(to_store);

    size_t written = prefs.putBytes(LUX_NVS_KEY_CFG, &to_store, sizeof(LuxSystemConfig));
    prefs.end();
    return written == sizeof(LuxSystemConfig);
#else
    (void)cfg;
    return false;
#endif
}

bool lux_nvs_load_config(LuxSystemConfig& out_cfg) {
#if LUX_HAS_PREFERENCES
    Preferences prefs;
    if (!prefs.begin(LUX_NVS_NAMESPACE, true)) {
        return false;
    }
    size_t len = prefs.getBytesLength(LUX_NVS_KEY_CFG);
    if (len != sizeof(LuxSystemConfig)) {
        prefs.end();
        return false;
    }
    LuxSystemConfig loaded;
    size_t got = prefs.getBytes(LUX_NVS_KEY_CFG, &loaded, sizeof(LuxSystemConfig));
    prefs.end();
    if (got != sizeof(LuxSystemConfig)) {
        return false;
    }
    if (loaded.magic != LUX_CONFIG_MAGIC || loaded.schema != (uint16_t)LUX_CONFIG_SCHEMA) {
        return false;
    }
    if (loaded.crc32 != compute_config_crc(loaded)) {
        return false;
    }
    out_cfg = loaded;
    return true;
#else
    (void)out_cfg;
    return false;
#endif
}

bool lux_nvs_erase_config() {
#if LUX_HAS_PREFERENCES
    Preferences prefs;
    if (!prefs.begin(LUX_NVS_NAMESPACE, false)) {
        return false;
    }
    bool ok = prefs.remove(LUX_NVS_KEY_CFG);
    prefs.end();
    return ok;
#else
    return false;
#endif
}
