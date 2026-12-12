// ============================================================================
//  LUX_ENGINE v3.0 — lux_ambient_pid.h
//  Closed-loop Ambient Light Sensor (ALS) auto-brightness PID controller
//  using Stevens' perceptual power law and derivative-on-measurement anti-windup.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

struct LuxAlsPidConfig {
    float kp;
    float ki;
    float kd;
    float min_lux;
    float max_lux;
    float min_scale;
    float max_scale;
    float deadband;
    bool enabled;
};

struct LuxAlsPidState {
    LuxAlsPidConfig cfg;
    float measured_lux;
    float target_scale;
    float current_scale;
    float integral;
    float prev_measurement;
    bool initialized;
};

void  lux_als_pid_init(LuxAlsPidState& st);
void  lux_als_pid_set_lux(LuxAlsPidState& st, float lux);
float lux_als_compute_stevens_scale(const LuxAlsPidConfig& cfg, float lux);
float lux_als_pid_step(LuxAlsPidState& st, float dt_sec);
