// ============================================================================
//  LUX_ENGINE v3.0 — lux_diagnostics.cpp
//  Comprehensive verification suite (linear algebra, CIE/Oklab/CIEDE2000,
//  Q16.16 fixed-point, easing, filters, dithering, CRC32) and Serial CLI.
// ============================================================================

#include "lux_diagnostics.h"
#include "lux_gamma_tables.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ============================================================================
// SELF-TEST SUITE
// ============================================================================

static void report_check(bool ok, const char* name, LuxSelfTestReport& rpt, bool verbose) {
    if (ok) rpt.passed++;
    else    rpt.failed++;

    if (verbose) {
        Serial.print(ok ? F("  [PASS] ") : F("  [FAIL] "));
        Serial.println(name);
    }
}

static bool test_matrix_inversion(bool verbose, LuxSelfTestReport& rpt) {
    LuxMat3 A = {{
        { 0.4124564f, 0.3575761f, 0.1804375f },
        { 0.2126729f, 0.7151522f, 0.0721750f },
        { 0.0193339f, 0.1191920f, 0.9503041f }
    }};
    LuxMat3 inv;
    bool inv_ok = lux_mat3_inverse(A, inv);
    LuxMat3 prod = lux_mat3_mul(A, inv);
    LuxMat3 diff = lux_mat3_sub(prod, lux_mat3_identity());
    float err = lux_mat3_frobenius_norm(diff);
    bool ok = inv_ok && (err < 1e-5f);
    report_check(ok, "Mat3 inverse ||A*A^-1 - I||_F < 1e-5", rpt, verbose);
    return ok;
}

static bool test_fixed_point_q16(bool verbose, LuxSelfTestReport& rpt) {
    lux_q16_t a = lux_float_to_q16(3.25f);
    lux_q16_t b = lux_float_to_q16(2.50f);
    float prod = lux_q16_to_float(lux_q16_mul(a, b));
    float quot = lux_q16_to_float(lux_q16_div(a, b));
    uint32_t sq_val = lux_isqrt32(65536u);
    bool ok = (lux_absf(prod - 8.125f) < 1e-4f) &&
              (lux_absf(quot - 1.300f) < 1e-4f) &&
              (sq_val == 256u);
    report_check(ok, "Q16.16 mul/div & integer sqrt", rpt, verbose);
    return ok;
}

static bool test_color_roundtrips(bool verbose, LuxSelfTestReport& rpt) {
    static const LuxColorRgb8 samples[6] = {
        { 255u, 220u, 180u },
        { 255u, 255u, 255u },
        { 255u,  40u,  20u },
        {  30u, 240u,  90u },
        {  25u, 110u, 255u },
        {  12u,  12u,  12u }
    };

    float max_xyz_e = 0.0f;
    float max_ok_e  = 0.0f;
    LuxXyz d65 = lux_illuminant_whitepoint(LUX_ILLUM_D65);

    for (int i = 0; i < 6; i++) {
        LuxRgbFloat lin = lux_srgb8_to_linear_rgb(samples[i].r, samples[i].g, samples[i].b);

        // XYZ -> Lab -> XYZ -> RGB
        LuxXyz xyz = lux_linear_rgb_to_xyz(lin);
        LuxLab lab = lux_xyz_to_lab(xyz, d65);
        LuxXyz xyz_back = lux_lab_to_xyz(lab, d65);
        LuxRgbFloat lin_back_xyz = lux_xyz_to_linear_rgb(xyz_back);
        float e_xyz = lux_absf(lin.r - lin_back_xyz.r) +
                      lux_absf(lin.g - lin_back_xyz.g) +
                      lux_absf(lin.b - lin_back_xyz.b);
        if (e_xyz > max_xyz_e) max_xyz_e = e_xyz;

        // Oklab -> Oklch -> Oklab -> RGB
        LuxOklab ok = lux_linear_rgb_to_oklab(lin);
        LuxOklch lch = lux_oklab_to_oklch(ok);
        LuxOklab ok2 = lux_oklch_to_oklab(lch);
        LuxRgbFloat lin_back_ok = lux_oklab_to_linear_rgb_clipped(ok2);
        float e_ok = lux_absf(lin.r - lin_back_ok.r) +
                     lux_absf(lin.g - lin_back_ok.g) +
                     lux_absf(lin.b - lin_back_ok.b);
        if (e_ok > max_ok_e) max_ok_e = e_ok;
    }

    rpt.max_xyz_err = max_xyz_e;
    rpt.max_oklab_err = max_ok_e;
    bool ok = (max_xyz_e < 2e-4f) && (max_ok_e < 2e-4f);
    report_check(ok, "sRGB <-> XYZ/Lab/Oklab/Oklch roundtrips", rpt, verbose);
    return ok;
}

static bool test_ciede2000_sharma_pairs(bool verbose, LuxSelfTestReport& rpt) {
    // Reference test pairs from Sharma, Wu, Dalal (2005)
    struct RefPair {
        LuxLab a;
        LuxLab b;
        float expected;
    };
    static const RefPair pairs[4] = {
        { { 50.0000f,  2.6772f, -79.7751f }, { 50.0000f,  0.0000f, -82.7485f }, 2.0425f },
        { { 50.0000f,  3.1571f, -77.2803f }, { 50.0000f,  0.0000f, -82.7485f }, 2.8615f },
        { { 50.0000f,  2.8361f, -74.0200f }, { 50.0000f,  0.0000f, -82.7485f }, 3.4412f },
        { { 50.0000f, -1.3802f, -84.2814f }, { 50.0000f,  0.0000f, -82.7485f }, 1.0000f }
    };

    float max_e = 0.0f;
    for (int i = 0; i < 4; i++) {
        float got = lux_ciede2000(pairs[i].a, pairs[i].b);
        float e = lux_absf(got - pairs[i].expected);
        if (e > max_e) max_e = e;
    }
    rpt.max_ciede2000_err = max_e;
    bool ok = (max_e < 0.002f);
    report_check(ok, "CIEDE2000 Sharma (2005) reference vectors", rpt, verbose);
    return ok;
}

static bool test_bradford_and_cct(bool verbose, LuxSelfTestReport& rpt) {
    LuxXyz d65 = lux_illuminant_whitepoint(LUX_ILLUM_D65);
    LuxXyz d50 = lux_illuminant_whitepoint(LUX_ILLUM_D50);
    LuxXyz adapted = lux_xyz_adapt(d65, LUX_ILLUM_D65, LUX_ILLUM_D50);
    float err = lux_absf(adapted.X - d50.X) +
                lux_absf(adapted.Y - d50.Y) +
                lux_absf(adapted.Z - d50.Z);

    LuxXyY p3000 = lux_cct_to_planckian_xy(3000.0f);
    LuxCctInfo info = lux_xy_to_cct_duv(p3000.x, p3000.y);
    bool ok = (err < 5e-4f) && info.in_valid_range && (lux_absf(info.kelvin - 3000.0f) < 60.0f);
    report_check(ok, "Bradford CAT D65->D50 & Planckian CCT/Duv", rpt, verbose);
    return ok;
}

static bool test_easing_suite(bool verbose, LuxSelfTestReport& rpt) {
    bool ok = true;
    for (int m = 0; m < (int)LUX_EASE_NEURAL; m++) {
        LuxEasingMode mode = (LuxEasingMode)m;
        float y0 = lux_ease_eval(mode, 0.0f);
        float y1 = lux_ease_eval(mode, 1.0f);
        if (lux_absf(y0) > 1e-4f || lux_absf(y1 - 1.0f) > 1e-4f) {
            ok = false;
        }
        float prev = -1e-4f;
        for (int s = 0; s <= 40; s++) {
            float t = (float)s / 40.0f;
            float y = lux_ease_eval(mode, t);
            if (!lux_isfinitef(y) || (y + 1e-5f) < prev) {
                ok = false;
            }
            prev = y;
        }
    }
    rpt.easing_ok = ok;
    report_check(ok, "All 12 analytic easing curves boundary + monotonicity", rpt, verbose);
    return ok;
}

static bool test_filters_step_response(bool verbose, LuxSelfTestReport& rpt) {
    // Critically damped spring must settle near 1.0 without overshoot (> 1.001)
    LuxSpringDamper sp;
    lux_spring_init(sp, 0.0f, 28.0f, 1.0f);
    float max_val = 0.0f;
    for (int i = 0; i < 250; i++) {
        float y = lux_spring_step(sp, 1.0f, 0.004f);
        if (y > max_val) max_val = y;
    }

    // Butterworth LPF unity DC gain
    LuxBiquadLpf bq;
    lux_biquad_init(bq, 12.0f, 250.0f, 0.0f);
    float bq_out = 0.0f;
    for (int i = 0; i < 250; i++) {
        bq_out = lux_biquad_step(bq, 1.0f);
    }

    bool ok = (max_val <= 1.001f) && (lux_absf(sp.pos - 1.0f) < 1e-3f) &&
              (lux_absf(bq_out - 1.0f) < 1e-3f);
    rpt.filters_ok = ok;
    report_check(ok, "Critically damped spring (0 overshoot) & biquad DC gain", rpt, verbose);
    return ok;
}

static bool test_dither_convergence(bool verbose, LuxSelfTestReport& rpt) {
    LuxDitherEngine d1, d2;
    lux_dither_init(d1, LUX_DITHER_SIGMA_DELTA1, true);
    lux_dither_init(d2, LUX_DITHER_SIGMA_DELTA2, true);

    // 1.375 * 256 = 352
    const uint16_t target16 = 352u;
    uint32_t sum1 = 0u;
    uint32_t sum2 = 0u;
    const uint32_t N = 512u;
    for (uint32_t i = 0u; i < N; i++) {
        sum1 += lux_dither_quantize_channel(d1, 0, target16);
        sum2 += lux_dither_quantize_channel(d2, 0, target16);
    }
    rpt.sigma_delta1_avg = (float)sum1 / (float)N;
    rpt.sigma_delta2_avg = (float)sum2 / (float)N;

    // Verify zero-black clamp returns 0 strictly
    uint8_t zero1 = lux_dither_quantize_channel(d1, 0, 0u);
    uint8_t zero2 = lux_dither_quantize_channel(d2, 0, 0u);

    bool ok = (lux_absf(rpt.sigma_delta1_avg - 1.375f) < 0.01f) &&
              (lux_absf(rpt.sigma_delta2_avg - 1.375f) < 0.02f) &&
              (zero1 == 0u) && (zero2 == 0u);
    report_check(ok, "Sigma-Delta 1st & 2nd order mean convergence + black clamp", rpt, verbose);
    return ok;
}

static bool test_crc32_and_lut(bool verbose, LuxSelfTestReport& rpt) {
    static const char* msg = "123456789";
    uint32_t crc = lux_crc32(msg, 9u);
    rpt.crc32_ok = (crc == 0xCBF43926u);
    rpt.gamma_lut_ok = lux_gamma8_verify_monotonic();

    LuxOpticalLutProfile lut;
    lux_lut_init_diode_droop_comp(lut);
    float mid = lux_lut_eval_17(lut.r, 0.5f);
    bool lut_ok = (mid > 0.49f && mid < 0.53f) && lux_xfer_verify_all_monotonic();

    bool ok = rpt.crc32_ok && rpt.gamma_lut_ok && lut_ok;
    report_check(ok, "CRC32 (0xCBF43926), gamma8 monotonicity & 17-pt optical LUT", rpt, verbose);
    return ok;
}

static bool test_circadian_and_colorchecker(bool verbose, LuxSelfTestReport& rpt) {
    LuxCircadianSchedule sched;
    lux_circadian_default_schedule(sched);
    LuxCircadianSample noon = lux_circadian_evaluate(sched, 13.0f);
    LuxCircadianSample night = lux_circadian_evaluate(sched, 2.0f);

    float max_de = 0.0f;
    float mean_de = lux_audit_colorchecker_accuracy(max_de);

    bool ok = (noon.cct_kelvin > 5000.0f) &&
              (noon.melanopic_ratio > night.melanopic_ratio) &&
              (mean_de < 3.0f);
    report_check(ok, "Circadian solar curve & ColorChecker 24-patch CIEDE2000 audit", rpt, verbose);
    return ok;
}

LuxSelfTestReport lux_run_self_tests(bool verbose) {
    LuxSelfTestReport rpt;
    memset(&rpt, 0, sizeof(rpt));

    if (verbose) {
        Serial.println(F("\n=== LUX_ENGINE v3.0 Self-Test Suite ==="));
    }

    test_matrix_inversion(verbose, rpt);
    test_fixed_point_q16(verbose, rpt);
    test_color_roundtrips(verbose, rpt);
    test_ciede2000_sharma_pairs(verbose, rpt);
    test_bradford_and_cct(verbose, rpt);
    test_easing_suite(verbose, rpt);
    test_filters_step_response(verbose, rpt);
    test_dither_convergence(verbose, rpt);
    test_crc32_and_lut(verbose, rpt);
    test_circadian_and_colorchecker(verbose, rpt);

    if (verbose) {
        Serial.print(F("Summary: "));
        Serial.print(rpt.passed);
        Serial.print(F(" passed, "));
        Serial.print(rpt.failed);
        Serial.println(F(" failed."));
        Serial.println(F("=======================================\n"));
    }
    return rpt;
}

// ============================================================================
// TELEMETRY & DIAGNOSTIC PRINTERS
// ============================================================================

void lux_cli_print_help() {
    Serial.println(F("\n---------------- LUX_ENGINE v3.0 CLI ----------------"));
    Serial.println(F("  help                   Show this command list"));
    Serial.println(F("  status                 Show state, brightness, PWM16, thermal"));
    Serial.println(F("  color                  Show CIE XYZ / xyY / CCT / Oklab analysis"));
    Serial.println(F("  hist                   Show 250Hz frame jitter histogram"));
    Serial.println(F("  stream <0|1> [ms]      Toggle live telemetry bar stream"));
    Serial.println(F("  pause / resume         Pause or resume breathing cycle"));
    Serial.println(F("  level <0.0..1.0>       Set manual brightness level"));
    Serial.println(F("  rgb <r> <g> <b>        Set base RGB color (0..255)"));
    Serial.println(F("  cct <kelvin>           Set base color from blackbody CCT"));
    Serial.println(F("  gamma <1.0..3.6>       Set perceptual gamma exponent"));
    Serial.println(F("  ease <0..12>           Select easing curve (12=neural MLP)"));
    Serial.println(F("  blend <0..5>           0=srgb 1=linRGB 2=oklab 3=oklch 4=halo 5=candle"));
    Serial.println(F("  dither <0..5>          0=off 1=b4 2=b16 3=tpdf 4=sd1 5=sd2"));
    Serial.println(F("  filter <0..7>          0=off 1=k1 2=k2 3=spring 4=biq 5=env 6=kin 7=hyb"));
    Serial.println(F("  preset <name>          mac|aurora|sunrise|standby|candle|ember"));
    Serial.println(F("  circadian [hr] [spd]   Start circadian solar curve"));
    Serial.println(F("  als <off|lux>          Set ambient lux auto-brightness PID"));
    Serial.println(F("  scope                  Print 256-frame ASCII scope & flicker index"));
    Serial.println(F("  lut <0|1>              Toggle 17-pt diode droop compensation LUT"));
    Serial.println(F("  xy <x> <y>             Solve CIE xy chromaticity to RGB"));
    Serial.println(F("  nn                     Train neural MLP easer and report MAE"));
    Serial.println(F("  audit                  Run 24-patch ColorChecker CIEDE2000 audit"));
    Serial.println(F("  sweep [ms]             Run linear 0->1->0 optical sweep"));
    Serial.println(F("  save / load / reset    Persist config to ESP32 NVS Flash"));
    Serial.println(F("  test                   Re-run mathematical self-test suite"));
    Serial.println(F("-----------------------------------------------------\n"));
}

void lux_cli_print_status(const LuxEngine& eng) {
    float avg_us = (eng.hal.timing.frames_rendered > 0u)
        ? (float)eng.hal.timing.mean_work_us
        : 0.0f;
    float std_us = lux_hal_work_stddev_us(eng.hal);

    Serial.println(F("\n=== LUX_ENGINE Status ==="));
    Serial.print(F("  State:      ")); Serial.print(lux_engine_state_name(eng.state));
    Serial.print(F(" (cycles=")); Serial.print(eng.cycle_count); Serial.println(')');
    Serial.print(F("  Level:      raw=")); Serial.print(eng.raw_target_level * 100.0f, 2);
    Serial.print(F("%  filtered=")); Serial.print(eng.filtered_level * 100.0f, 2);
    Serial.println('%');
    Serial.print(F("  Base RGB:   ("));
    Serial.print(eng.cfg.base_color.r); Serial.print(',');
    Serial.print(eng.cfg.base_color.g); Serial.print(',');
    Serial.print(eng.cfg.base_color.b); Serial.println(')');
    Serial.print(F("  PWM16:      ["));
    Serial.print(eng.last_pwm16[0]); Serial.print(F(", "));
    Serial.print(eng.last_pwm16[1]); Serial.print(F(", "));
    Serial.print(eng.last_pwm16[2]); Serial.println(']');
    Serial.print(F("  Out RGB8:   ["));
    Serial.print(eng.hal.r); Serial.print(F(", "));
    Serial.print(eng.hal.g); Serial.print(F(", "));
    Serial.print(eng.hal.b); Serial.println(']');
    Serial.print(F("  Pipeline:   ease=")); Serial.print(lux_ease_name(eng.cfg.easing_mode));
    Serial.print(F(" blend=")); Serial.print(lux_blend_mode_name(eng.cfg.blend_mode));
    Serial.print(F(" dither=")); Serial.print(lux_dither_mode_name(eng.dither.mode));
    Serial.print(F(" filter=")); Serial.println(lux_filter_mode_name(eng.filters.mode));
    Serial.print(F("  Gamma:      ")); Serial.println(eng.cfg.gamma, 2);
    Serial.print(F("  Thermal:    ")); Serial.print(eng.hal.thermal.total_ma, 2);
    Serial.print(F(" mA, ")); Serial.print(eng.hal.thermal.power_mw, 1);
    Serial.print(F(" mW, Tj=")); Serial.print(eng.hal.thermal.junction_temp_c, 2);
    Serial.print(F(" C, derate=")); Serial.println(eng.hal.thermal.derate_factor, 3);
    Serial.print(F("  Timing us:  min=")); Serial.print(eng.hal.timing.min_work_us);
    Serial.print(F(" avg=")); Serial.print(avg_us, 1);
    Serial.print(F(" std=")); Serial.print(std_us, 1);
    Serial.print(F(" max=")); Serial.println(eng.hal.timing.max_work_us);
    Serial.print(F("  RMT Writes: ")); Serial.print(eng.hal.timing.hw_writes);
    Serial.print(F(" / ")); Serial.print(eng.hal.timing.frames_rendered);
    Serial.print(F(" (skipped=")); Serial.print(eng.hal.timing.skipped_writes);
    Serial.println(')');
    Serial.println(F("=========================\n"));
}

void lux_cli_print_color_analysis(const LuxEngine& eng) {
    LuxRgbFloat lin = lux_srgb8_to_linear_rgb(eng.cfg.base_color.r,
                                              eng.cfg.base_color.g,
                                              eng.cfg.base_color.b);
    LuxXyz xyz = lux_linear_rgb_to_xyz(lin);
    LuxXyY xyy = lux_xyz_to_xyy(xyz);
    LuxCctInfo cct = lux_xy_to_cct_duv(xyy.x, xyy.y);
    LuxOklab ok = lux_linear_rgb_to_oklab(lin);
    LuxOklch lch = lux_oklab_to_oklch(ok);
    LuxLab lab = lux_xyz_to_lab(xyz, lux_illuminant_whitepoint(LUX_ILLUM_D65));

    Serial.println(F("\n=== Colorimetric Analysis (Base Color) ==="));
    Serial.print(F("  Linear RGB: ("));
    Serial.print(lin.r, 4); Serial.print(F(", "));
    Serial.print(lin.g, 4); Serial.print(F(", "));
    Serial.print(lin.b, 4); Serial.println(')');
    Serial.print(F("  CIE XYZ:    ("));
    Serial.print(xyz.X, 4); Serial.print(F(", "));
    Serial.print(xyz.Y, 4); Serial.print(F(", "));
    Serial.print(xyz.Z, 4); Serial.println(')');
    Serial.print(F("  CIE xyY:    x=")); Serial.print(xyy.x, 4);
    Serial.print(F(" y=")); Serial.print(xyy.y, 4);
    Serial.print(F(" Y=")); Serial.println(xyy.Y, 4);
    Serial.print(F("  CCT / Duv:  ")); Serial.print(cct.kelvin, 1);
    Serial.print(F(" K, Duv=")); Serial.println(cct.duv, 5);
    Serial.print(F("  CIELAB:     L*=")); Serial.print(lab.L, 2);
    Serial.print(F(" a*=")); Serial.print(lab.a, 2);
    Serial.print(F(" b*=")); Serial.println(lab.b, 2);
    Serial.print(F("  Oklch:      L=")); Serial.print(lch.L, 4);
    Serial.print(F(" C=")); Serial.print(lch.C, 4);
    Serial.print(F(" h=")); Serial.print(lch.h * LUX_RAD_TO_DEG, 1);
    Serial.println(F(" deg"));
    Serial.println(F("==========================================\n"));
}

void lux_cli_print_jitter_histogram(const LuxEngine& eng) {
    Serial.println(F("\n=== Frame Jitter Histogram (50 us bins) ==="));
    for (uint32_t i = 0u; i < LUX_JITTER_BUCKETS; i++) {
        Serial.print(F("  "));
        Serial.print(i * 50u);
        Serial.print(F("-"));
        Serial.print((i + 1u) * 50u);
        Serial.print(F(" us: "));
        Serial.println(eng.hal.timing.jitter_buckets[i]);
    }
    Serial.println(F("===========================================\n"));
}

// ============================================================================
// NON-BLOCKING SERIAL CLI PARSER
// ============================================================================

void lux_cli_init(LuxCliState& cli) {
    memset(cli.buf, 0, sizeof(cli.buf));
    cli.len = 0u;
    cli.stream_enabled = false;
    cli.stream_interval_ms = 120u;
    cli.last_stream_ms = 0u;
}

static void cli_exec_line(LuxCliState& cli, LuxEngine& eng, char* line) {
    char* argv[LUX_CLI_MAX_ARGS];
    uint8_t argc = 0u;

    char* tok = strtok(line, " \t\r\n");
    while (tok != nullptr && argc < LUX_CLI_MAX_ARGS) {
        argv[argc++] = tok;
        tok = strtok(nullptr, " \t\r\n");
    }
    if (argc == 0u) return;

    const char* cmd = argv[0];

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        lux_cli_print_help();
    } else if (strcmp(cmd, "status") == 0) {
        lux_cli_print_status(eng);
    } else if (strcmp(cmd, "color") == 0) {
        lux_cli_print_color_analysis(eng);
    } else if (strcmp(cmd, "hist") == 0) {
        lux_cli_print_jitter_histogram(eng);
    } else if (strcmp(cmd, "test") == 0) {
        lux_run_self_tests(true);
    } else if (strcmp(cmd, "pause") == 0) {
        lux_engine_pause_at(eng, eng.filtered_level);
        Serial.println(F("Paused."));
    } else if (strcmp(cmd, "resume") == 0) {
        lux_engine_resume_breathing(eng);
        Serial.println(F("Resumed breathing cycle."));
    } else if (strcmp(cmd, "stream") == 0 && argc >= 2u) {
        cli.stream_enabled = (atoi(argv[1]) != 0);
        if (argc >= 3u) {
            int iv = atoi(argv[2]);
            cli.stream_interval_ms = (uint32_t)(iv < 40 ? 40 : iv);
        }
        Serial.print(F("Telemetry stream: "));
        Serial.println(cli.stream_enabled ? F("ON") : F("OFF"));
    } else if (strcmp(cmd, "level") == 0 && argc >= 2u) {
        float lvl = (float)atof(argv[1]);
        lux_engine_pause_at(eng, lvl);
        Serial.print(F("Manual level: ")); Serial.println(eng.manual_level, 4);
    } else if (strcmp(cmd, "rgb") == 0 && argc >= 4u) {
        eng.cfg.base_color.r = (uint8_t)lux_clampf((float)atoi(argv[1]), 0.0f, 255.0f);
        eng.cfg.base_color.g = (uint8_t)lux_clampf((float)atoi(argv[2]), 0.0f, 255.0f);
        eng.cfg.base_color.b = (uint8_t)lux_clampf((float)atoi(argv[3]), 0.0f, 255.0f);
        Serial.println(F("Base RGB updated."));
    } else if (strcmp(cmd, "cct") == 0 && argc >= 2u) {
        float k = (float)atof(argv[1]);
        LuxRgbFloat unit = lux_cct_to_srgb_unit(k);
        eng.cfg.base_color.r = (uint8_t)(unit.r * 255.0f + 0.5f);
        eng.cfg.base_color.g = (uint8_t)(unit.g * 255.0f + 0.5f);
        eng.cfg.base_color.b = (uint8_t)(unit.b * 255.0f + 0.5f);
        Serial.print(F("CCT set -> RGB("));
        Serial.print(eng.cfg.base_color.r); Serial.print(',');
        Serial.print(eng.cfg.base_color.g); Serial.print(',');
        Serial.print(eng.cfg.base_color.b); Serial.println(')');
    } else if (strcmp(cmd, "gamma") == 0 && argc >= 2u) {
        eng.cfg.gamma = lux_clampf((float)atof(argv[1]), LUX_MIN_GAMMA, LUX_MAX_GAMMA);
        Serial.print(F("Gamma: ")); Serial.println(eng.cfg.gamma, 2);
    } else if (strcmp(cmd, "ease") == 0 && argc >= 2u) {
        int m = atoi(argv[1]);
        if (m >= 0 && m < (int)LUX_EASE_COUNT) {
            eng.cfg.easing_mode = (LuxEasingMode)m;
            Serial.print(F("Easing: ")); Serial.println(lux_ease_name(eng.cfg.easing_mode));
        }
    } else if (strcmp(cmd, "blend") == 0 && argc >= 2u) {
        int m = atoi(argv[1]);
        if (m >= 0 && m < (int)LUX_BLEND_COUNT) {
            eng.cfg.blend_mode = (LuxColorBlendMode)m;
            Serial.print(F("Blend: ")); Serial.println(lux_blend_mode_name(eng.cfg.blend_mode));
        }
    } else if (strcmp(cmd, "dither") == 0 && argc >= 2u) {
        int m = atoi(argv[1]);
        if (m >= 0 && m < (int)LUX_DITHER_COUNT) {
            eng.cfg.dither_mode = (LuxDitherMode)m;
            lux_dither_set_mode(eng.dither, eng.cfg.dither_mode);
            Serial.print(F("Dither: ")); Serial.println(lux_dither_mode_name(eng.dither.mode));
        }
    } else if (strcmp(cmd, "filter") == 0 && argc >= 2u) {
        int m = atoi(argv[1]);
        if (m >= 0 && m < (int)LUX_FILTER_COUNT) {
            eng.cfg.filter_mode = (LuxFilterMode)m;
            lux_filter_bank_set_mode(eng.filters, eng.cfg.filter_mode);
            Serial.print(F("Filter: ")); Serial.println(lux_filter_mode_name(eng.filters.mode));
        }
    } else if (strcmp(cmd, "preset") == 0 && argc >= 2u) {
        if (strcmp(argv[1], "mac") == 0) {
            lux_engine_resume_breathing(eng);
            Serial.println(F("Loaded classic MacBook warm-white breathing."));
        } else if (strcmp(argv[1], "aurora") == 0) {
            lux_engine_load_preset(eng, LUX_PRESET_AURORA);
            Serial.println(F("Loaded Aurora preset."));
        } else if (strcmp(argv[1], "sunrise") == 0) {
            lux_engine_load_preset(eng, LUX_PRESET_SUNRISE);
            Serial.println(F("Loaded Sunrise preset."));
        } else if (strcmp(argv[1], "standby") == 0) {
            lux_engine_load_preset(eng, LUX_PRESET_STANDBY);
            Serial.println(F("Loaded Standby pulse preset."));
        } else if (strcmp(argv[1], "candle") == 0) {
            lux_engine_load_preset(eng, LUX_PRESET_CANDLE_SIM);
            Serial.println(F("Started organic Pink-Noise Candle simulator."));
        } else if (strcmp(argv[1], "ember") == 0) {
            lux_engine_load_preset(eng, LUX_PRESET_DEEP_EMBER);
            Serial.println(F("Loaded Deep Ember preset."));
        }
    } else if (strcmp(cmd, "scope") == 0) {
        lux_rec_print_ascii_scope(eng.recorder);
    } else if (strcmp(cmd, "als") == 0 && argc >= 2u) {
        if (strcmp(argv[1], "off") == 0) {
            eng.als_pid.cfg.enabled = false;
            Serial.println(F("ALS auto-brightness PID disabled."));
        } else {
            eng.als_pid.cfg.enabled = true;
            lux_als_pid_set_lux(eng.als_pid, (float)atof(argv[1]));
            Serial.print(F("ALS PID active @ ")); Serial.print(eng.als_pid.measured_lux, 1);
            Serial.print(F(" lux -> target scale=")); Serial.println(eng.als_pid.target_scale, 3);
        }
    } else if (strcmp(cmd, "sweep") == 0) {
        uint32_t ms = (argc >= 2u) ? (uint32_t)atoi(argv[1]) : 6000u;
        lux_engine_start_sweep(eng, ms);
        Serial.println(F("Running linear optical sweep."));
    } else if (strcmp(cmd, "circadian") == 0) {
        float hr  = (argc >= 2u) ? (float)atof(argv[1]) : 8.0f;
        float spd = (argc >= 3u) ? (float)atof(argv[2]) : 0.25f;
        lux_engine_start_circadian(eng, hr, spd);
        Serial.println(F("Started circadian solar curve."));
    } else if (strcmp(cmd, "lut") == 0 && argc >= 2u) {
        if (atoi(argv[1]) != 0) lux_lut_init_diode_droop_comp(eng.optical_lut);
        else                    lux_lut_init_identity(eng.optical_lut);
        Serial.print(F("Optical 17-pt LUT: "));
        Serial.println(eng.optical_lut.enabled ? F("ON") : F("OFF"));
    } else if (strcmp(cmd, "xy") == 0 && argc >= 3u) {
        float x = (float)atof(argv[1]);
        float y = (float)atof(argv[2]);
        LuxRgbFloat solved = lux_solve_rgb_for_xy(x, y, 1.0f);
        eng.cfg.base_color.r = (uint8_t)(solved.r * 255.0f + 0.5f);
        eng.cfg.base_color.g = (uint8_t)(solved.g * 255.0f + 0.5f);
        eng.cfg.base_color.b = (uint8_t)(solved.b * 255.0f + 0.5f);
        Serial.print(F("Solved xy -> RGB("));
        Serial.print(eng.cfg.base_color.r); Serial.print(',');
        Serial.print(eng.cfg.base_color.g); Serial.print(',');
        Serial.print(eng.cfg.base_color.b); Serial.println(')');
    } else if (strcmp(cmd, "nn") == 0) {
        lux_nn_init(eng.nn);
        lux_nn_train_smoothstep(eng.nn, LUX_NN_TRAIN_STEPS);
        eng.cfg.easing_mode = LUX_EASE_NEURAL;
        Serial.print(F("Neural MLP trained in ")); Serial.print(eng.nn.train_time_ms);
        Serial.print(F(" ms, MAE=")); Serial.print(eng.nn.mean_abs_error, 5);
        Serial.print(F(", MaxErr=")); Serial.println(eng.nn.max_abs_error, 5);
    } else if (strcmp(cmd, "audit") == 0) {
        float max_de = 0.0f;
        float mean_de = lux_audit_colorchecker_accuracy(max_de);
        Serial.print(F("ColorChecker 24-patch CIEDE2000: mean="));
        Serial.print(mean_de, 3);
        Serial.print(F(" max="));
        Serial.println(max_de, 3);
    } else if (strcmp(cmd, "save") == 0) {
        bool ok = lux_nvs_save_config(eng.cfg);
        Serial.println(ok ? F("Saved config to NVS.") : F("NVS save failed/unavailable."));
    } else if (strcmp(cmd, "load") == 0) {
        bool ok = lux_nvs_load_config(eng.cfg);
        if (ok) {
            lux_dither_set_mode(eng.dither, eng.cfg.dither_mode);
            lux_filter_bank_set_mode(eng.filters, eng.cfg.filter_mode);
        }
        Serial.println(ok ? F("Loaded config from NVS.") : F("No valid NVS config."));
    } else if (strcmp(cmd, "reset") == 0) {
        lux_nvs_erase_config();
        lux_config_load_defaults(eng.cfg);
        lux_dither_set_mode(eng.dither, eng.cfg.dither_mode);
        lux_filter_bank_set_mode(eng.filters, eng.cfg.filter_mode);
        lux_engine_resume_breathing(eng);
        Serial.println(F("Factory defaults restored."));
    } else {
        Serial.println(F("Unknown command. Type 'help'."));
    }
}

static void cli_print_stream_bar(const LuxEngine& eng) {
    char bar[25];
    int filled = (int)(eng.filtered_level * 24.0f + 0.5f);
    if (filled < 0) filled = 0;
    if (filled > 24) filled = 24;
    for (int i = 0; i < 24; i++) {
        bar[i] = (i < filled) ? '#' : '.';
    }
    bar[24] = '\0';

    Serial.print(F("[")); Serial.print(bar); Serial.print(F("] "));
    Serial.print(lux_engine_state_name(eng.state));
    Serial.print(F(" lvl=")); Serial.print(eng.filtered_level, 4);
    Serial.print(F(" rgb=("));
    Serial.print(eng.hal.r); Serial.print(',');
    Serial.print(eng.hal.g); Serial.print(',');
    Serial.print(eng.hal.b); Serial.print(F(") "));
    Serial.print(eng.hal.thermal.total_ma, 1); Serial.println(F("mA"));
}

void lux_cli_tick(LuxCliState& cli, LuxEngine& eng) {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (cli.len > 0u) {
                cli.buf[cli.len] = '\0';
                cli_exec_line(cli, eng, cli.buf);
                cli.len = 0u;
            }
        } else if (cli.len < (LUX_CLI_BUF_LEN - 1u)) {
            cli.buf[cli.len++] = c;
        }
    }

    if (cli.stream_enabled) {
        uint32_t now_ms = millis();
        if ((uint32_t)(now_ms - cli.last_stream_ms) >= cli.stream_interval_ms) {
            cli.last_stream_ms = now_ms;
            cli_print_stream_bar(eng);
        }
    }
}
