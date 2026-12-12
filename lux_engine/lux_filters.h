// ============================================================================
//  LUX_ENGINE v3.0 — lux_filters.h
//  Signal conditioning suite: 1D Kalman, 2D Constant-Velocity Kalman,
//  Analytical Critically Damped Spring-Damper, 2nd-order Butterworth Biquad,
//  Asymmetric Envelope Follower, and 3-stage Jerk-Limited Kinematic Profiler.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

struct LuxKalman1D {
    float x;
    float p;
    float q;
    float r;
    float last_innovation;
};

struct LuxKalman2D {
    float pos;
    float vel;
    float p00, p01, p10, p11;
    float q_pos;
    float q_vel;
    float r_meas;
};

struct LuxSpringDamper {
    float pos;
    float vel;
    float omega;
    float zeta;
};

struct LuxBiquadLpf {
    float b0, b1, b2;
    float a1, a2;
    float z1, z2;
    float fc_hz;
    float fs_hz;
};

struct LuxEnvelopeFollower {
    float val;
    float attack_ms;
    float release_ms;
};

struct LuxKinematicLimiter {
    float pos;
    float vel;
    float acc;
    float max_vel;
    float max_acc;
    float max_jerk;
};

struct LuxFilterBank {
    LuxFilterMode mode;
    LuxKalman1D k1;
    LuxKalman2D k2;
    LuxSpringDamper spring;
    LuxBiquadLpf biquad;
    LuxEnvelopeFollower env;
    LuxKinematicLimiter kin;
    float last_output;
};

// Individual filter APIs
void  lux_kalman1d_init(LuxKalman1D& k, float init_x, float q, float r);
float lux_kalman1d_step(LuxKalman1D& k, float z);

void  lux_kalman2d_init(LuxKalman2D& k, float init_pos, float q_pos, float q_vel, float r);
float lux_kalman2d_step(LuxKalman2D& k, float z, float dt_sec);

void  lux_spring_init(LuxSpringDamper& s, float init_pos, float omega, float zeta);
float lux_spring_step(LuxSpringDamper& s, float target, float dt_sec);

void  lux_biquad_init(LuxBiquadLpf& bq, float fc_hz, float fs_hz, float init_val);
void  lux_biquad_design_butterworth(LuxBiquadLpf& bq, float fc_hz, float fs_hz);
float lux_biquad_step(LuxBiquadLpf& bq, float in);

void  lux_env_init(LuxEnvelopeFollower& env, float init_val, float attack_ms, float release_ms);
float lux_env_step(LuxEnvelopeFollower& env, float target, float dt_sec);

void  lux_kin_init(LuxKinematicLimiter& kin, float init_pos,
                   float max_vel, float max_acc, float max_jerk);
float lux_kin_step(LuxKinematicLimiter& kin, float target, float dt_sec);

// Unified filter bank API
void        lux_filter_bank_init(LuxFilterBank& fb, LuxFilterMode mode, float init_val);
void        lux_filter_bank_reset(LuxFilterBank& fb, float val);
void        lux_filter_bank_set_mode(LuxFilterBank& fb, LuxFilterMode mode);
float       lux_filter_bank_process(LuxFilterBank& fb, float target, float dt_sec);
const char* lux_filter_mode_name(LuxFilterMode mode);
