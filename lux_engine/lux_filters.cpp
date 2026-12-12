// ============================================================================
//  LUX_ENGINE v3.0 — lux_filters.cpp
//  Implementations for Kalman trackers, critically damped spring-damper,
//  Butterworth biquad LPF, envelope follower, and jerk-limited kinematics.
// ============================================================================

#include "lux_filters.h"
#include <math.h>

// ============================================================================
// 1-D KALMAN FILTER
// ============================================================================

void lux_kalman1d_init(LuxKalman1D& k, float init_x, float q, float r) {
    k.x = init_x;
    k.p = 1.0f;
    k.q = q;
    k.r = r;
    k.last_innovation = 0.0f;
}

float lux_kalman1d_step(LuxKalman1D& k, float z) {
    k.p += k.q;
    float gain = k.p / (k.p + k.r);
    k.last_innovation = z - k.x;
    k.x += gain * k.last_innovation;
    k.p = (1.0f - gain) * k.p;
    return k.x;
}

// ============================================================================
// 2-D CONSTANT-VELOCITY KALMAN TRACKER
// ============================================================================

void lux_kalman2d_init(LuxKalman2D& k, float init_pos, float q_pos, float q_vel, float r) {
    k.pos = init_pos;
    k.vel = 0.0f;
    k.p00 = 1.0f;
    k.p01 = 0.0f;
    k.p10 = 0.0f;
    k.p11 = 1.0f;
    k.q_pos = q_pos;
    k.q_vel = q_vel;
    k.r_meas = r;
}

float lux_kalman2d_step(LuxKalman2D& k, float z, float dt_sec) {
    dt_sec = lux_clampf(dt_sec, 0.0001f, 0.1f);

    // State prediction: x_k|k-1 = F * x
    k.pos += k.vel * dt_sec;

    // Covariance prediction: P = F * P * F^T + Q
    float p00 = k.p00 + dt_sec * (k.p10 + k.p01 + dt_sec * k.p11) + k.q_pos;
    float p01 = k.p01 + dt_sec * k.p11;
    float p10 = k.p10 + dt_sec * k.p11;
    float p11 = k.p11 + k.q_vel;

    // Measurement update (H = [1, 0])
    float s = p00 + k.r_meas;
    float inv_s = (lux_absf(s) > 1e-8f) ? (1.0f / s) : 0.0f;
    float k0 = p00 * inv_s;
    float k1 = p10 * inv_s;

    float y = z - k.pos;
    k.pos += k0 * y;
    k.vel += k1 * y;

    k.p00 = (1.0f - k0) * p00;
    k.p01 = (1.0f - k0) * p01;
    k.p10 = p10 - k1 * p00;
    k.p11 = p11 - k1 * p01;

    return lux_clamp01(k.pos);
}

// ============================================================================
// 2ND-ORDER SPRING-DAMPER (Critically Damped + General Zeta)
// ============================================================================

void lux_spring_init(LuxSpringDamper& s, float init_pos, float omega, float zeta) {
    s.pos = init_pos;
    s.vel = 0.0f;
    s.omega = lux_clampf(omega, 1.0f, 200.0f);
    s.zeta  = lux_clampf(zeta, 0.2f, 3.0f);
}

float lux_spring_step(LuxSpringDamper& s, float target, float dt_sec) {
    dt_sec = lux_clampf(dt_sec, 0.0001f, 0.05f);
    float w = s.omega;
    float z = s.zeta;

    if (lux_absf(z - 1.0f) < 1e-3f) {
        // Exact analytical critically damped solution (zero overshoot)
        float exp_w = expf(-w * dt_sec);
        float c1 = s.pos - target;
        float c2 = s.vel + w * c1;
        float next_pos = target + (c1 + c2 * dt_sec) * exp_w;
        float next_vel = (c2 - w * (c1 + c2 * dt_sec)) * exp_w;
        s.pos = lux_clamp01(next_pos);
        s.vel = next_vel;
    } else if (z < 1.0f) {
        // Underdamped exact solution
        float wd = w * sqrtf(1.0f - z * z);
        float exp_zw = expf(-z * w * dt_sec);
        float c1 = s.pos - target;
        float c2 = (s.vel + z * w * c1) / wd;
        float cos_t = cosf(wd * dt_sec);
        float sin_t = sinf(wd * dt_sec);
        float next_pos = target + exp_zw * (c1 * cos_t + c2 * sin_t);
        float next_vel = exp_zw * ((-z * w * c1 + wd * c2) * cos_t +
                                   (-z * w * c2 - wd * c1) * sin_t);
        s.pos = lux_clamp01(next_pos);
        s.vel = next_vel;
    } else {
        // Semi-implicit Euler sub-stepped for overdamped stability
        int substeps = 4;
        float h = dt_sec / (float)substeps;
        for (int i = 0; i < substeps; i++) {
            float acc = -w * w * (s.pos - target) - 2.0f * z * w * s.vel;
            s.vel += acc * h;
            s.pos += s.vel * h;
        }
        s.pos = lux_clamp01(s.pos);
    }

    return s.pos;
}

// ============================================================================
// 2ND-ORDER BUTTERWORTH LOW-PASS BIQUAD FILTER
// ============================================================================

void lux_biquad_design_butterworth(LuxBiquadLpf& bq, float fc_hz, float fs_hz) {
    fc_hz = lux_clampf(fc_hz, 0.5f, 0.45f * fs_hz);
    bq.fc_hz = fc_hz;
    bq.fs_hz = fs_hz;

    float k = tanf(LUX_PI * fc_hz / fs_hz);
    float k2 = k * k;
    float sqrt2_k = 1.41421356237f * k;
    float norm = 1.0f / (1.0f + sqrt2_k + k2);

    bq.b0 = k2 * norm;
    bq.b1 = 2.0f * bq.b0;
    bq.b2 = bq.b0;
    bq.a1 = 2.0f * (k2 - 1.0f) * norm;
    bq.a2 = (1.0f - sqrt2_k + k2) * norm;
}

void lux_biquad_init(LuxBiquadLpf& bq, float fc_hz, float fs_hz, float init_val) {
    lux_biquad_design_butterworth(bq, fc_hz, fs_hz);
    // Steady-state Transposed Direct Form II pre-charge
    bq.z1 = init_val * (1.0f - bq.b0);
    bq.z2 = init_val * (bq.b2 - bq.a2);
}

float lux_biquad_step(LuxBiquadLpf& bq, float in) {
    float out = bq.b0 * in + bq.z1;
    bq.z1 = bq.b1 * in - bq.a1 * out + bq.z2;
    bq.z2 = bq.b2 * in - bq.a2 * out;
    return lux_clamp01(out);
}

// ============================================================================
// ASYMMETRIC ATTACK / RELEASE ENVELOPE FOLLOWER
// ============================================================================

void lux_env_init(LuxEnvelopeFollower& env, float init_val, float attack_ms, float release_ms) {
    env.val = init_val;
    env.attack_ms = lux_max2f(attack_ms, 0.5f);
    env.release_ms = lux_max2f(release_ms, 0.5f);
}

float lux_env_step(LuxEnvelopeFollower& env, float target, float dt_sec) {
    float tau_s = (target > env.val) ? (env.attack_ms * 0.001f) : (env.release_ms * 0.001f);
    float alpha = 1.0f - expf(-dt_sec / tau_s);
    env.val += (target - env.val) * alpha;
    env.val = lux_clamp01(env.val);
    return env.val;
}

// ============================================================================
// JERK-LIMITED KINEMATIC PROFILER
// ============================================================================

void lux_kin_init(LuxKinematicLimiter& kin, float init_pos,
                  float max_vel, float max_acc, float max_jerk) {
    kin.pos = init_pos;
    kin.vel = 0.0f;
    kin.acc = 0.0f;
    kin.max_vel = max_vel;
    kin.max_acc = max_acc;
    kin.max_jerk = max_jerk;
}

float lux_kin_step(LuxKinematicLimiter& kin, float target, float dt_sec) {
    dt_sec = lux_clampf(dt_sec, 0.0001f, 0.05f);

    // PD desired acceleration with velocity clamping
    float err = target - kin.pos;
    float desired_vel = lux_clampf(err * 12.0f, -kin.max_vel, kin.max_vel);
    float desired_acc = lux_clampf((desired_vel - kin.vel) / dt_sec, -kin.max_acc, kin.max_acc);

    float max_da = kin.max_jerk * dt_sec;
    float da = lux_clampf(desired_acc - kin.acc, -max_da, max_da);
    kin.acc = lux_clampf(kin.acc + da, -kin.max_acc, kin.max_acc);

    kin.vel = lux_clampf(kin.vel + kin.acc * dt_sec, -kin.max_vel, kin.max_vel);
    kin.pos += kin.vel * dt_sec;

    if (kin.pos <= 0.0f) {
        kin.pos = 0.0f;
        if (kin.vel < 0.0f) kin.vel = 0.0f;
        if (kin.acc < 0.0f) kin.acc = 0.0f;
    } else if (kin.pos >= 1.0f) {
        kin.pos = 1.0f;
        if (kin.vel > 0.0f) kin.vel = 0.0f;
        if (kin.acc > 0.0f) kin.acc = 0.0f;
    }
    return kin.pos;
}

// ============================================================================
// UNIFIED FILTER BANK
// ============================================================================

void lux_filter_bank_init(LuxFilterBank& fb, LuxFilterMode mode, float init_val) {
    fb.mode = mode;
    fb.last_output = init_val;
    lux_kalman1d_init(fb.k1, init_val, LUX_KALMAN1D_Q, LUX_KALMAN1D_R);
    lux_kalman2d_init(fb.k2, init_val, LUX_KALMAN2D_Q_POS, LUX_KALMAN2D_Q_VEL, LUX_KALMAN2D_R);
    lux_spring_init(fb.spring, init_val, LUX_SPRING_OMEGA, LUX_SPRING_ZETA);
    lux_biquad_init(fb.biquad, LUX_BIQUAD_CUTOFF_HZ, (float)LUX_ENGINE_HZ, init_val);
    lux_env_init(fb.env, init_val, LUX_ENV_ATTACK_MS, LUX_ENV_RELEASE_MS);
    lux_kin_init(fb.kin, init_val, LUX_MAX_VEL_PER_S, LUX_MAX_ACC_PER_S2, LUX_MAX_JERK_PER_S3);
}

void lux_filter_bank_reset(LuxFilterBank& fb, float val) {
    lux_filter_bank_init(fb, fb.mode, val);
}

void lux_filter_bank_set_mode(LuxFilterBank& fb, LuxFilterMode mode) {
    if (fb.mode != mode) {
        float carry = fb.last_output;
        fb.mode = mode;
        lux_filter_bank_reset(fb, carry);
    }
}

float lux_filter_bank_process(LuxFilterBank& fb, float target, float dt_sec) {
    target = lux_clamp01(target);

    // Clean snap to exact 0 when target is 0 and residual is sub-perceptual
    if (target == 0.0f && fb.last_output < 0.0004f) {
        fb.last_output = 0.0f;
        fb.spring.pos = 0.0f;
        fb.spring.vel = 0.0f;
        fb.k1.x = 0.0f;
        fb.k2.pos = 0.0f;
        fb.k2.vel = 0.0f;
        fb.env.val = 0.0f;
        fb.kin.pos = 0.0f;
        fb.kin.vel = 0.0f;
        fb.kin.acc = 0.0f;
        return 0.0f;
    }

    float out = target;
    switch (fb.mode) {
        case LUX_FILTER_NONE:
            out = target;
            break;
        case LUX_FILTER_KALMAN_1D:
            out = lux_kalman1d_step(fb.k1, target);
            break;
        case LUX_FILTER_KALMAN_2D:
            out = lux_kalman2d_step(fb.k2, target, dt_sec);
            break;
        case LUX_FILTER_SPRING:
            out = lux_spring_step(fb.spring, target, dt_sec);
            break;
        case LUX_FILTER_BIQUAD:
            out = lux_biquad_step(fb.biquad, target);
            break;
        case LUX_FILTER_ENVELOPE:
            out = lux_env_step(fb.env, target, dt_sec);
            break;
        case LUX_FILTER_KINEMATIC:
            out = lux_kin_step(fb.kin, target, dt_sec);
            break;
        case LUX_FILTER_HYBRID: {
            float k = lux_kalman2d_step(fb.k2, target, dt_sec);
            out = lux_spring_step(fb.spring, k, dt_sec);
            break;
        }
        default:
            out = target;
            break;
    }

    fb.last_output = lux_clamp01(out);
    return fb.last_output;
}

const char* lux_filter_mode_name(LuxFilterMode mode) {
    switch (mode) {
        case LUX_FILTER_NONE:      return "none";
        case LUX_FILTER_KALMAN_1D: return "kalman_1d";
        case LUX_FILTER_KALMAN_2D: return "kalman_2d";
        case LUX_FILTER_SPRING:    return "spring";
        case LUX_FILTER_BIQUAD:    return "biquad";
        case LUX_FILTER_ENVELOPE:  return "envelope";
        case LUX_FILTER_KINEMATIC: return "kinematic";
        case LUX_FILTER_HYBRID:    return "hybrid";
        default:                   return "unknown";
    }
}
