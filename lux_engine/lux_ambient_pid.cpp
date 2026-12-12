// ============================================================================
//  LUX_ENGINE v3.0 — lux_ambient_pid.cpp
//  Ambient lux -> Stevens perceptual brightness scaling + anti-windup PID.
// ============================================================================

#include "lux_ambient_pid.h"
#include <math.h>

void lux_als_pid_init(LuxAlsPidState& st) {
    st.cfg.kp = 3.2f;
    st.cfg.ki = 1.4f;
    st.cfg.kd = 0.08f;
    st.cfg.min_lux = 1.0f;
    st.cfg.max_lux = 2000.0f;
    st.cfg.min_scale = 0.18f;
    st.cfg.max_scale = 1.00f;
    st.cfg.deadband = 0.005f;
    st.cfg.enabled = false;

    st.measured_lux = 250.0f;
    st.target_scale = 1.0f;
    st.current_scale = 1.0f;
    st.integral = 0.0f;
    st.prev_measurement = 1.0f;
    st.initialized = true;
}

// Stevens' Power Law: perceived brightness ~ L^0.33
float lux_als_compute_stevens_scale(const LuxAlsPidConfig& cfg, float lux) {
    float clamped_lux = lux_clampf(lux, cfg.min_lux, cfg.max_lux);
    float norm = (powf(clamped_lux, 0.33f) - powf(cfg.min_lux, 0.33f)) /
                 (powf(cfg.max_lux, 0.33f) - powf(cfg.min_lux, 0.33f));
    return lux_lerpf(cfg.min_scale, cfg.max_scale, lux_clamp01(norm));
}

void lux_als_pid_set_lux(LuxAlsPidState& st, float lux) {
    st.measured_lux = lux_clampf(lux, 0.0f, 100000.0f);
    st.target_scale = lux_als_compute_stevens_scale(st.cfg, st.measured_lux);
}

float lux_als_pid_step(LuxAlsPidState& st, float dt_sec) {
    if (!st.cfg.enabled) {
        st.current_scale = 1.0f;
        return 1.0f;
    }

    dt_sec = lux_clampf(dt_sec, 0.0005f, 0.1f);
    float setpoint = st.target_scale;
    float err = setpoint - st.current_scale;

    if (lux_absf(err) < st.cfg.deadband) {
        return st.current_scale;
    }

    // Proportional
    float p_term = st.cfg.kp * err;

    // Integral with conditional anti-windup clamping
    float next_integral = lux_clampf(st.integral + err * dt_sec, -0.5f, 0.5f);
    float i_term = st.cfg.ki * next_integral;

    // Derivative on measurement (avoids setpoint step kick)
    float d_meas = (st.current_scale - st.prev_measurement) / dt_sec;
    float d_term = -st.cfg.kd * d_meas;
    st.prev_measurement = st.current_scale;

    float control_rate = p_term + i_term + d_term;
    float next_scale = st.current_scale + control_rate * dt_sec;

    if (next_scale >= st.cfg.min_scale && next_scale <= st.cfg.max_scale) {
        st.integral = next_integral;
    }
    st.current_scale = lux_clampf(next_scale, st.cfg.min_scale, st.cfg.max_scale);
    return st.current_scale;
}
