// ============================================================================
//  LUX_ENGINE v3.0 — lux_engine.cpp
//  Main real-time control loop, state machine, playlist sequencer,
//  circadian engine, neural easing hook, and 250 Hz optical output pipeline.
// ============================================================================

#include "lux_engine.h"
#include <Arduino.h>
#include <math.h>

const char* lux_engine_state_name(LuxDimState s) {
    switch (s) {
        case LUX_ST_FADE_IN:     return "FADE_IN";
        case LUX_ST_HOLD_BRIGHT: return "HOLD_BRIGHT";
        case LUX_ST_FADE_DIM:    return "FADE_DIM";
        case LUX_ST_HOLD_DIM:    return "HOLD_DIM";
        case LUX_ST_FADE_OUT:    return "FADE_OUT";
        case LUX_ST_HOLD_SLEEP:  return "HOLD_SLEEP";
        case LUX_ST_PLAYLIST:    return "PLAYLIST";
        case LUX_ST_MANUAL:      return "MANUAL";
        case LUX_ST_SWEEP:       return "SWEEP";
        case LUX_ST_CIRCADIAN:   return "CIRCADIAN";
        case LUX_ST_CANDLE:      return "CANDLE";
        default:                 return "UNKNOWN";
    }
}

void lux_engine_enter_state(LuxEngine& eng, LuxDimState s, uint32_t duration_ms,
                            float from_level, float to_level) {
    eng.state = s;
    eng.state_start_us = micros();
    eng.state_duration_us = duration_ms * 1000u;
    eng.start_level = lux_clamp01(from_level);
    eng.end_level = lux_clamp01(to_level);
}

static void playlist_clear(LuxPlaylist& pl) {
    pl.count = 0u;
    pl.index = 0u;
    pl.in_hold = false;
    pl.seg_start_us = 0u;
    pl.seg_start_level = 0.0f;
    pl.seg_start_color = { (uint8_t)LUX_TARGET_R, (uint8_t)LUX_TARGET_G, (uint8_t)LUX_TARGET_B };
}

bool lux_engine_playlist_add_keyframe(LuxEngine& eng, const LuxKeyframe& kf) {
    if (eng.playlist.count >= LUX_MAX_KEYFRAMES) return false;
    eng.playlist.frames[eng.playlist.count++] = kf;
    return true;
}

void lux_engine_playlist_load_macbook_preset(LuxEngine& eng) {
    playlist_clear(eng.playlist);
    eng.playlist.count = lux_preset_build_keyframes(LUX_PRESET_MACBOOK_WARM,
                                                    eng.playlist.frames,
                                                    LUX_MAX_KEYFRAMES);
}

void lux_engine_playlist_load_aurora_preset(LuxEngine& eng) {
    playlist_clear(eng.playlist);
    eng.playlist.count = lux_preset_build_keyframes(LUX_PRESET_AURORA,
                                                    eng.playlist.frames,
                                                    LUX_MAX_KEYFRAMES);
}

void lux_engine_load_preset(LuxEngine& eng, LuxPresetId id) {
    if (id == LUX_PRESET_CANDLE_SIM) {
        lux_engine_start_candle(eng);
        return;
    }
    playlist_clear(eng.playlist);
    eng.playlist.count = lux_preset_build_keyframes(id, eng.playlist.frames, LUX_MAX_KEYFRAMES);
    lux_engine_playlist_start(eng);
}

void lux_engine_playlist_start(LuxEngine& eng) {
    if (eng.playlist.count == 0u) {
        lux_engine_playlist_load_macbook_preset(eng);
    }
    eng.paused = false;
    eng.playlist.index = 0u;
    eng.playlist.in_hold = false;
    eng.playlist.seg_start_us = micros();
    eng.playlist.seg_start_level = eng.filtered_level;
    eng.playlist.seg_start_color = eng.cfg.base_color;
    eng.state = LUX_ST_PLAYLIST;
}

static float eval_engine_easing(LuxEngine& eng, LuxEasingMode mode, float t) {
    if (mode == LUX_EASE_NEURAL) {
        if (!eng.nn.trained) {
            lux_nn_train_smoothstep(eng.nn, LUX_NN_TRAIN_STEPS);
        }
        float y = lux_nn_forward(eng.nn, t);
        if (!lux_isfinitef(y)) return lux_ease_eval(LUX_EASE_SMOOTHSTEP, t);
        return lux_clamp01(y);
    }
    return lux_ease_eval(mode, t);
}

void lux_engine_init(LuxEngine& eng, bool load_nvs) {
    lux_config_load_defaults(eng.cfg);
    if (load_nvs) {
        lux_nvs_load_config(eng.cfg);
    }

    eng.raw_target_level = 0.0f;
    eng.filtered_level = 0.0f;
    eng.manual_level = 0.0f;
    eng.paused = false;
    eng.cycle_count = 0u;
    eng.last_pwm16[0] = 0u;
    eng.last_pwm16[1] = 0u;
    eng.last_pwm16[2] = 0u;

    eng.circadian_hour = 12.0f;
    eng.circadian_hours_per_sec = 0.25f;

    lux_filter_bank_init(eng.filters, eng.cfg.filter_mode, 0.0f);
    lux_dither_init(eng.dither, eng.cfg.dither_mode, eng.cfg.idle_zero_clamp);
    lux_hal_init(eng.hal, LUX_RGB_LED_PIN);
    lux_nn_init(eng.nn);
    lux_circadian_default_schedule(eng.circadian);
    lux_lut_init_identity(eng.optical_lut);
    lux_candle_init(eng.candle, 0xCAFEBABEu);
    lux_als_pid_init(eng.als_pid);
    lux_rec_init(eng.recorder, (float)LUX_ENGINE_HZ);
    lux_engine_playlist_load_macbook_preset(eng);

    eng.sweep.active = false;
    eng.sweep.start_us = 0u;
    eng.sweep.duration_us = 0u;
    eng.sweep.level = 0.0f;

    eng.last_tick_us = micros();
    lux_engine_enter_state(eng, LUX_ST_FADE_IN, eng.cfg.timings.fade_in_ms,
                           eng.cfg.timings.off_level, eng.cfg.timings.full_level);
}

void lux_engine_pause_at(LuxEngine& eng, float level) {
    eng.paused = true;
    eng.manual_level = lux_clamp01(level);
    eng.state = LUX_ST_MANUAL;
}

void lux_engine_resume_breathing(LuxEngine& eng) {
    eng.paused = false;
    eng.sweep.active = false;
    eng.cfg.base_color = { (uint8_t)LUX_TARGET_R, (uint8_t)LUX_TARGET_G, (uint8_t)LUX_TARGET_B };
    lux_engine_enter_state(eng, LUX_ST_FADE_IN, eng.cfg.timings.fade_in_ms,
                           eng.filtered_level, eng.cfg.timings.full_level);
}

void lux_engine_start_sweep(LuxEngine& eng, uint32_t duration_ms) {
    eng.paused = false;
    eng.sweep.active = true;
    eng.sweep.start_us = micros();
    eng.sweep.duration_us = (duration_ms < 500u ? 500u : duration_ms) * 1000u;
    eng.sweep.level = 0.0f;
    eng.state = LUX_ST_SWEEP;
}

void lux_engine_start_circadian(LuxEngine& eng, float start_hour, float hours_per_sec) {
    eng.paused = false;
    eng.sweep.active = false;
    eng.circadian_hour = fmodf(start_hour, 24.0f);
    if (eng.circadian_hour < 0.0f) eng.circadian_hour += 24.0f;
    eng.circadian_hours_per_sec = lux_clampf(hours_per_sec, 0.0f, 4.0f);
    eng.state = LUX_ST_CIRCADIAN;
}

void lux_engine_start_candle(LuxEngine& eng) {
    eng.paused = false;
    eng.sweep.active = false;
    lux_candle_init(eng.candle, micros() ^ 0x13579BDFu);
    eng.state = LUX_ST_CANDLE;
}

static void step_playlist(LuxEngine& eng, uint32_t now_us) {
    LuxPlaylist& pl = eng.playlist;
    if (pl.count == 0u) {
        lux_engine_resume_breathing(eng);
        return;
    }

    const LuxKeyframe& kf = pl.frames[pl.index];
    uint32_t elapsed_us = now_us - pl.seg_start_us;

    if (!pl.in_hold) {
        uint32_t fade_us = kf.fade_ms * 1000u;
        float t = (fade_us > 0u) ? (float)elapsed_us / (float)fade_us : 1.0f;
        if (t > 1.0f) t = 1.0f;
        float eased = eval_engine_easing(eng, kf.easing, t);

        eng.raw_target_level = lux_lerpf(pl.seg_start_level, kf.brightness, eased);

        LuxRgbFloat c0 = lux_srgb8_to_linear_rgb(pl.seg_start_color.r,
                                                 pl.seg_start_color.g,
                                                 pl.seg_start_color.b);
        LuxRgbFloat c1 = lux_srgb8_to_linear_rgb(kf.r, kf.g, kf.b);
        LuxOklab l0 = lux_linear_rgb_to_oklab(c0);
        LuxOklab l1 = lux_linear_rgb_to_oklab(c1);
        LuxRgbFloat blend_lin = lux_oklab_to_linear_rgb_clipped(lux_oklab_lerp(l0, l1, eased));
        LuxRgbFloat blend_srgb = lux_linear_to_srgb_rgb(blend_lin);

        eng.cfg.base_color.r = (uint8_t)(lux_clamp01(blend_srgb.r) * 255.0f + 0.5f);
        eng.cfg.base_color.g = (uint8_t)(lux_clamp01(blend_srgb.g) * 255.0f + 0.5f);
        eng.cfg.base_color.b = (uint8_t)(lux_clamp01(blend_srgb.b) * 255.0f + 0.5f);

        if (elapsed_us >= fade_us) {
            pl.in_hold = true;
            pl.seg_start_us = now_us;
            eng.raw_target_level = kf.brightness;
            eng.cfg.base_color = { kf.r, kf.g, kf.b };
        }
    } else {
        uint32_t hold_us = kf.hold_ms * 1000u;
        eng.raw_target_level = kf.brightness;
        if (elapsed_us >= hold_us) {
            pl.seg_start_level = kf.brightness;
            pl.seg_start_color = { kf.r, kf.g, kf.b };
            pl.index = (uint8_t)((pl.index + 1u) % pl.count);
            if (pl.index == 0u) eng.cycle_count++;
            pl.in_hold = false;
            pl.seg_start_us = now_us;
        }
    }
}

static void step_state_machine(LuxEngine& eng, uint32_t now_us, float dt_sec) {
    if (eng.paused || eng.state == LUX_ST_MANUAL) {
        eng.raw_target_level = eng.manual_level;
        return;
    }

    if (eng.state == LUX_ST_PLAYLIST) {
        step_playlist(eng, now_us);
        return;
    }

    if (eng.state == LUX_ST_CANDLE) {
        float lvl = 0.0f;
        LuxColorRgb8 c = { 255u, 180u, 100u };
        lux_candle_step(eng.candle, dt_sec, lvl, c);
        eng.cfg.base_color = c;
        eng.raw_target_level = lvl;
        return;
    }

    if (eng.state == LUX_ST_CIRCADIAN) {
        eng.circadian_hour += eng.circadian_hours_per_sec * dt_sec;
        if (eng.circadian_hour >= 24.0f) {
            eng.circadian_hour = fmodf(eng.circadian_hour, 24.0f);
            eng.cycle_count++;
        }
        LuxCircadianSample cs = lux_circadian_evaluate(eng.circadian, eng.circadian_hour);
        eng.cfg.base_color = cs.rgb8;
        eng.raw_target_level = cs.brightness;
        return;
    }

    if (eng.state == LUX_ST_SWEEP) {
        uint32_t elapsed = now_us - eng.sweep.start_us;
        if (elapsed >= eng.sweep.duration_us) {
            eng.sweep.active = false;
            lux_engine_resume_breathing(eng);
            return;
        }
        float t = (float)elapsed / (float)eng.sweep.duration_us;
        eng.raw_target_level = (t < 0.5f) ? (t * 2.0f) : ((1.0f - t) * 2.0f);
        return;
    }

    uint32_t elapsed_us = now_us - eng.state_start_us;
    bool finished = (elapsed_us >= eng.state_duration_us);
    const LuxCycleTimings& tm = eng.cfg.timings;

    switch (eng.state) {
        case LUX_ST_FADE_IN:
        case LUX_ST_FADE_DIM:
        case LUX_ST_FADE_OUT: {
            float t = (eng.state_duration_us > 0u)
                ? (float)elapsed_us / (float)eng.state_duration_us
                : 1.0f;
            if (t > 1.0f) t = 1.0f;

            float eased = eval_engine_easing(eng, eng.cfg.easing_mode, t);
            eng.raw_target_level = lux_lerpf(eng.start_level, eng.end_level, eased);

            if (finished) {
                if (eng.state == LUX_ST_FADE_IN) {
                    lux_engine_enter_state(eng, LUX_ST_HOLD_BRIGHT, tm.hold_bright_ms,
                                           tm.full_level, tm.full_level);
                } else if (eng.state == LUX_ST_FADE_DIM) {
                    lux_engine_enter_state(eng, LUX_ST_HOLD_DIM, tm.hold_dim_ms,
                                           tm.dim_level, tm.dim_level);
                } else {
                    lux_engine_enter_state(eng, LUX_ST_HOLD_SLEEP, tm.hold_sleep_ms,
                                           tm.off_level, tm.off_level);
                }
            }
            break;
        }

        case LUX_ST_HOLD_BRIGHT:
            eng.raw_target_level = tm.full_level;
            if (finished) {
                lux_engine_enter_state(eng, LUX_ST_FADE_DIM, tm.fade_dim_ms,
                                       tm.full_level, tm.dim_level);
            }
            break;

        case LUX_ST_HOLD_DIM:
            eng.raw_target_level = tm.dim_level;
            if (finished) {
                lux_engine_enter_state(eng, LUX_ST_FADE_OUT, tm.fade_out_ms,
                                       tm.dim_level, tm.off_level);
            }
            break;

        case LUX_ST_HOLD_SLEEP:
            eng.raw_target_level = tm.off_level;
            if (finished) {
                eng.cycle_count++;
                lux_engine_enter_state(eng, LUX_ST_FADE_IN, tm.fade_in_ms,
                                       tm.off_level, tm.full_level);
            }
            break;

        default:
            lux_engine_enter_state(eng, LUX_ST_FADE_IN, tm.fade_in_ms,
                                   tm.off_level, tm.full_level);
            break;
    }
}

void lux_engine_tick(LuxEngine& eng) {
    uint32_t now_us = micros();
    uint32_t frame_dt_us = now_us - eng.last_tick_us;
    if (frame_dt_us < LUX_FRAME_PERIOD_US) {
        return;
    }

    uint32_t work_start_us = micros();
    eng.last_tick_us = now_us;
    float dt_sec = (float)frame_dt_us * 1e-6f;

    step_state_machine(eng, now_us, dt_sec);
    float als_scale = lux_als_pid_step(eng.als_pid, dt_sec);
    float conditioned = lux_filter_bank_process(eng.filters, eng.raw_target_level * als_scale, dt_sec);
    eng.filtered_level = conditioned;

    lux_color_render_16bit(eng.cfg, eng.filtered_level,
                           eng.hal.thermal.derate_factor, eng.last_pwm16);

    if (eng.optical_lut.enabled) {
        LuxRgbFloat norm = {
            (float)eng.last_pwm16[0] / 65280.0f,
            (float)eng.last_pwm16[1] / 65280.0f,
            (float)eng.last_pwm16[2] / 65280.0f
        };
        LuxRgbFloat comp = lux_lut_apply(eng.optical_lut, norm);
        eng.last_pwm16[0] = (uint16_t)(lux_clamp01(comp.r) * 65280.0f + 0.5f);
        eng.last_pwm16[1] = (uint16_t)(lux_clamp01(comp.g) * 65280.0f + 0.5f);
        eng.last_pwm16[2] = (uint16_t)(lux_clamp01(comp.b) * 65280.0f + 0.5f);
    }

    uint8_t out8[3];
    lux_dither_quantize_rgb(eng.dither, eng.last_pwm16, out8);

    lux_rec_push(eng.recorder, eng.filtered_level, eng.last_pwm16[0], out8[0]);
    lux_hal_commit_rgb(eng.hal, out8[0], out8[1], out8[2], eng.cfg.frame_dedup_enabled);
    lux_thermal_update(eng.hal.thermal, out8[0], out8[1], out8[2],
                       dt_sec, eng.cfg.thermal_guard_enabled);

    uint32_t work_us = micros() - work_start_us;
    lux_hal_record_frame_timing(eng.hal, work_us, frame_dt_us);
}
