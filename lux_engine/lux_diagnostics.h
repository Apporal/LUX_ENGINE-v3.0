// ============================================================================
//  LUX_ENGINE v3.0 — lux_diagnostics.h
//  Boot-time mathematical & hardware self-test suite, ASCII telemetry
//  visualizer, jitter histogram, and non-blocking Serial CLI parser.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_engine.h"

struct LuxSelfTestReport {
    uint16_t passed;
    uint16_t failed;
    float max_oklab_err;
    float max_xyz_err;
    float max_ciede2000_err;
    float sigma_delta1_avg;
    float sigma_delta2_avg;
    bool crc32_ok;
    bool gamma_lut_ok;
    bool easing_ok;
    bool filters_ok;
};

struct LuxCliState {
    char buf[LUX_CLI_BUF_LEN];
    uint8_t len;
    bool stream_enabled;
    uint32_t stream_interval_ms;
    uint32_t last_stream_ms;
};

LuxSelfTestReport lux_run_self_tests(bool verbose);

void lux_cli_init(LuxCliState& cli);
void lux_cli_tick(LuxCliState& cli, LuxEngine& eng);
void lux_cli_print_help();
void lux_cli_print_status(const LuxEngine& eng);
void lux_cli_print_color_analysis(const LuxEngine& eng);
void lux_cli_print_jitter_histogram(const LuxEngine& eng);
