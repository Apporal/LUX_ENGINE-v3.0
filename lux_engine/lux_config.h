// ============================================================================
//  LUX_ENGINE v3.0 — lux_config.h
//  Central configuration, compile-time checks, enums, and system structs.
//  Target: ESP32-S3 (Arduino-ESP32 core 2.x / 3.x), single RGB NeoPixel LED.
// ============================================================================

#pragma once

#include <stdint.h>
#include <stddef.h>

// ============================================================================
// FIRMWARE METADATA
// ============================================================================
#define LUX_FW_NAME             "LUX_ENGINE"
#define LUX_FW_VERSION_MAJOR    3
#define LUX_FW_VERSION_MINOR    0
#define LUX_FW_VERSION_PATCH    0
#define LUX_FW_VERSION_STR      "3.0.0"
#define LUX_CONFIG_MAGIC        0x4C555833u   // "LUX3"
#define LUX_CONFIG_SCHEMA       3u

// ============================================================================
// HARDWARE CONFIGURATION
// ============================================================================
#define LUX_RGB_LED_PIN         48            // 38 on some older ESP32-S3 boards
#define LUX_SERIAL_BAUD         115200u
#define LUX_SERIAL_BOOT_WAIT_MS 200u

// RMT / frame timing
#define LUX_ENGINE_HZ           250u
#define LUX_FRAME_PERIOD_US     (1000000u / LUX_ENGINE_HZ)
#define LUX_RMT_RESET_US        300u
#define LUX_RMT_FRAME_BITS_US   30u           // 24 bits * 1.25 us

// ============================================================================
// DEFAULT BREATHING CYCLE PARAMETERS (matches original sketch exactly)
// ============================================================================
#define LUX_FADE_IN_MS          1500u
#define LUX_HOLD_BRIGHT_MS      1000u
#define LUX_FADE_DIM_MS         1500u
#define LUX_HOLD_DIM_MS         1000u
#define LUX_FADE_OUT_MS         1500u
#define LUX_HOLD_SLEEP_MS       1500u

#define LUX_LEVEL_OFF           0.00f
#define LUX_LEVEL_DIM           0.10f
#define LUX_LEVEL_FULL          1.00f

// Target warm white (255, 220, 180)
#define LUX_TARGET_R            255u
#define LUX_TARGET_G            220u
#define LUX_TARGET_B            180u

// ============================================================================
// OPTICAL, ELECTRICAL, AND THERMAL PARAMETERS
// ============================================================================
#define LUX_DEFAULT_GAMMA       2.40f
#define LUX_MIN_GAMMA           1.00f
#define LUX_MAX_GAMMA           3.60f

#define LUX_DEFAULT_CCT_WARM_K  2000.0f
#define LUX_DEFAULT_CCT_FULL_K  3400.0f
#define LUX_MIN_CCT_K           1200.0f
#define LUX_MAX_CCT_K           20000.0f

// Approximate per-channel LED forward voltage & current @ 255
#define LUX_LED_VF_RED          2.05f
#define LUX_LED_VF_GREEN        3.10f
#define LUX_LED_VF_BLUE         3.20f
#define LUX_LED_SUPPLY_V        5.00f
#define LUX_LED_CH_MAX_MA       18.0f

// Thermal RC network constants
#define LUX_THERMAL_AMBIENT_C   25.0f
#define LUX_THERMAL_DERATE_C    65.0f
#define LUX_THERMAL_CUTOFF_C    85.0f
#define LUX_THERMAL_R_JA        180.0f        // C/W junction-to-ambient
#define LUX_THERMAL_TAU_S       12.0f         // Thermal time constant (s)

// ============================================================================
// SIGNAL CONDITIONING DEFAULTS
// ============================================================================
#define LUX_KALMAN1D_Q          0.0025f
#define LUX_KALMAN1D_R          0.0120f
#define LUX_KALMAN2D_Q_POS      0.0005f
#define LUX_KALMAN2D_Q_VEL      0.0080f
#define LUX_KALMAN2D_R          0.0100f

#define LUX_SPRING_OMEGA        28.0f
#define LUX_SPRING_ZETA         1.00f

#define LUX_BIQUAD_CUTOFF_HZ    12.0f
#define LUX_ENV_ATTACK_MS       18.0f
#define LUX_ENV_RELEASE_MS      45.0f

#define LUX_MAX_VEL_PER_S       6.0f
#define LUX_MAX_ACC_PER_S2      25.0f
#define LUX_MAX_JERK_PER_S3     180.0f

// ============================================================================
// PLAYLIST & CLI LIMITS
// ============================================================================
#define LUX_MAX_KEYFRAMES       16u
#define LUX_CLI_BUF_LEN         128u
#define LUX_CLI_MAX_ARGS        8u
#define LUX_JITTER_BUCKETS      10u
#define LUX_NVS_NAMESPACE       "lux_eng"
#define LUX_NVS_KEY_CFG         "cfg_v3"

// ============================================================================
// COMPILE-TIME SAFETY CHECKS
// ============================================================================
static_assert(LUX_ENGINE_HZ >= 100u && LUX_ENGINE_HZ <= 1000u,
              "LUX_ENGINE_HZ must be between 100 and 1000 Hz");
static_assert(LUX_TARGET_R <= 255u && LUX_TARGET_G <= 255u && LUX_TARGET_B <= 255u,
              "Target RGB values must fit in uint8_t");
static_assert(LUX_THERMAL_DERATE_C < LUX_THERMAL_CUTOFF_C,
              "Thermal derate threshold must be below cutoff");
static_assert(LUX_MAX_KEYFRAMES >= 4u && LUX_MAX_KEYFRAMES <= 64u,
              "LUX_MAX_KEYFRAMES out of bounds");

// ============================================================================
// ENUMERATIONS (explicit : int for Arduino IDE forward-decl safety)
// ============================================================================

enum LuxEasingMode : int {
    LUX_EASE_LINEAR      = 0,
    LUX_EASE_SMOOTHSTEP  = 1,
    LUX_EASE_QUINTIC     = 2,
    LUX_EASE_SEPTIC      = 3,
    LUX_EASE_COSINE      = 4,
    LUX_EASE_QUAD_IO     = 5,
    LUX_EASE_CUBIC_IO    = 6,
    LUX_EASE_QUART_IO    = 7,
    LUX_EASE_EXP_IO      = 8,
    LUX_EASE_CIRC_IO     = 9,
    LUX_EASE_BEZIER_CSS  = 10,
    LUX_EASE_BEZIER_MAC  = 11,
    LUX_EASE_NEURAL      = 12,
    LUX_EASE_COUNT       = 13
};

enum LuxColorBlendMode : int {
    LUX_BLEND_SRGB_SCALE   = 0,
    LUX_BLEND_LINEAR_RGB   = 1,
    LUX_BLEND_OKLAB        = 2,
    LUX_BLEND_OKLCH        = 3,
    LUX_BLEND_HALOGEN      = 4,
    LUX_BLEND_CANDLE       = 5,
    LUX_BLEND_COUNT        = 6
};

enum LuxDitherMode : int {
    LUX_DITHER_NONE         = 0,
    LUX_DITHER_BAYER_4      = 1,
    LUX_DITHER_BAYER_16     = 2,
    LUX_DITHER_TPDF         = 3,
    LUX_DITHER_SIGMA_DELTA1 = 4,
    LUX_DITHER_SIGMA_DELTA2 = 5,
    LUX_DITHER_COUNT        = 6
};

enum LuxFilterMode : int {
    LUX_FILTER_NONE         = 0,
    LUX_FILTER_KALMAN_1D    = 1,
    LUX_FILTER_KALMAN_2D    = 2,
    LUX_FILTER_SPRING       = 3,
    LUX_FILTER_BIQUAD       = 4,
    LUX_FILTER_ENVELOPE     = 5,
    LUX_FILTER_KINEMATIC    = 6,
    LUX_FILTER_HYBRID       = 7,
    LUX_FILTER_COUNT        = 8
};

enum LuxDimState : int {
    LUX_ST_FADE_IN      = 0,
    LUX_ST_HOLD_BRIGHT  = 1,
    LUX_ST_FADE_DIM     = 2,
    LUX_ST_HOLD_DIM     = 3,
    LUX_ST_FADE_OUT     = 4,
    LUX_ST_HOLD_SLEEP   = 5,
    LUX_ST_PLAYLIST     = 6,
    LUX_ST_MANUAL       = 7,
    LUX_ST_SWEEP        = 8,
    LUX_ST_CIRCADIAN    = 9,
    LUX_ST_CANDLE       = 10
};

enum LuxIlluminant : int {
    LUX_ILLUM_D65 = 0,
    LUX_ILLUM_D55 = 1,
    LUX_ILLUM_D50 = 2,
    LUX_ILLUM_A   = 3,
    LUX_ILLUM_COUNT = 4
};

// ============================================================================
// CORE CONFIGURATION STRUCTURES
// ============================================================================

struct LuxColorRgb8 {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

struct LuxKeyframe {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    float brightness;
    uint32_t fade_ms;
    uint32_t hold_ms;
    LuxEasingMode easing;
};

struct LuxCalibration {
    float gain_r;
    float gain_g;
    float gain_b;
    float black_floor;
    float white_ceiling;
    bool apply_spectral_matrix;
};

struct LuxCycleTimings {
    uint32_t fade_in_ms;
    uint32_t hold_bright_ms;
    uint32_t fade_dim_ms;
    uint32_t hold_dim_ms;
    uint32_t fade_out_ms;
    uint32_t hold_sleep_ms;
    float dim_level;
    float full_level;
    float off_level;
};

struct LuxSystemConfig {
    uint32_t magic;
    uint16_t schema;
    uint16_t reserved;

    LuxColorRgb8 base_color;
    LuxCycleTimings timings;
    LuxCalibration cal;

    float gamma;
    float cct_warm_k;
    float cct_full_k;

    LuxEasingMode easing_mode;
    LuxColorBlendMode blend_mode;
    LuxDitherMode dither_mode;
    LuxFilterMode filter_mode;

    bool thermal_guard_enabled;
    bool idle_zero_clamp;
    bool frame_dedup_enabled;
    bool boot_self_test;

    uint32_t crc32;
};

// ============================================================================
// INLINE DEFAULT FACTORY
// ============================================================================

static inline void lux_config_load_defaults(LuxSystemConfig& cfg) {
    cfg.magic    = LUX_CONFIG_MAGIC;
    cfg.schema   = (uint16_t)LUX_CONFIG_SCHEMA;
    cfg.reserved = 0u;

    cfg.base_color.r = (uint8_t)LUX_TARGET_R;
    cfg.base_color.g = (uint8_t)LUX_TARGET_G;
    cfg.base_color.b = (uint8_t)LUX_TARGET_B;

    cfg.timings.fade_in_ms     = LUX_FADE_IN_MS;
    cfg.timings.hold_bright_ms = LUX_HOLD_BRIGHT_MS;
    cfg.timings.fade_dim_ms    = LUX_FADE_DIM_MS;
    cfg.timings.hold_dim_ms    = LUX_HOLD_DIM_MS;
    cfg.timings.fade_out_ms    = LUX_FADE_OUT_MS;
    cfg.timings.hold_sleep_ms  = LUX_HOLD_SLEEP_MS;
    cfg.timings.dim_level      = LUX_LEVEL_DIM;
    cfg.timings.full_level     = LUX_LEVEL_FULL;
    cfg.timings.off_level      = LUX_LEVEL_OFF;

    cfg.cal.gain_r = 1.0f;
    cfg.cal.gain_g = 1.0f;
    cfg.cal.gain_b = 1.0f;
    cfg.cal.black_floor = 0.0f;
    cfg.cal.white_ceiling = 1.0f;
    cfg.cal.apply_spectral_matrix = false;

    cfg.gamma      = LUX_DEFAULT_GAMMA;
    cfg.cct_warm_k = LUX_DEFAULT_CCT_WARM_K;
    cfg.cct_full_k = LUX_DEFAULT_CCT_FULL_K;

    cfg.easing_mode = LUX_EASE_SMOOTHSTEP;
    cfg.blend_mode  = LUX_BLEND_LINEAR_RGB;
    cfg.dither_mode = LUX_DITHER_SIGMA_DELTA1;
    cfg.filter_mode = LUX_FILTER_SPRING;

    cfg.thermal_guard_enabled = true;
    cfg.idle_zero_clamp       = true;
    cfg.frame_dedup_enabled   = true;
    cfg.boot_self_test        = true;

    cfg.crc32 = 0u;
}
