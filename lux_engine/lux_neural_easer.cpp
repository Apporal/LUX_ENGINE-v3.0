// ============================================================================
//  LUX_ENGINE v3.0 — lux_neural_easer.cpp
//  Zero-allocation, deterministic MLP easing regressor (1 -> 24 -> 24 -> 1)
//  with corrected backpropagation buffers and Adam optimizer.
// ============================================================================

#include "lux_neural_easer.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

static inline float nn_sigmoid(float x) {
    if (x >= 0.0f) {
        float e = expf(-x);
        return 1.0f / (1.0f + e);
    }
    float e = expf(x);
    return e / (1.0f + e);
}

static void nn_xavier_fill(LuxPrng& rng, float* dst, int fan_in, int fan_out) {
    float limit = sqrtf(6.0f / (float)(fan_in + fan_out));
    int n = fan_in * fan_out;
    for (int i = 0; i < n; i++) {
        dst[i] = (lux_prng_unit(rng) * 2.0f - 1.0f) * limit;
    }
}

static void nn_adam_update(float* W, float* b, float* dW, float* db,
                           float* mW, float* vW, float* mb, float* vb,
                           int nW, int nb, int& adam_t, float lr) {
    adam_t++;
    float bc1 = 1.0f - powf(LUX_NN_BETA1, (float)adam_t);
    float bc2 = 1.0f - powf(LUX_NN_BETA2, (float)adam_t);

    for (int i = 0; i < nW; i++) {
        float g = dW[i];
        mW[i] = LUX_NN_BETA1 * mW[i] + (1.0f - LUX_NN_BETA1) * g;
        vW[i] = LUX_NN_BETA2 * vW[i] + (1.0f - LUX_NN_BETA2) * g * g;
        float mh = mW[i] / bc1;
        float vh = vW[i] / bc2;
        W[i] -= lr * mh / (sqrtf(vh) + LUX_NN_EPS);
        dW[i] = 0.0f;
    }

    for (int i = 0; i < nb; i++) {
        float g = db[i];
        mb[i] = LUX_NN_BETA1 * mb[i] + (1.0f - LUX_NN_BETA1) * g;
        vb[i] = LUX_NN_BETA2 * vb[i] + (1.0f - LUX_NN_BETA2) * g * g;
        float mh = mb[i] / bc1;
        float vh = vb[i] / bc2;
        b[i] -= lr * mh / (sqrtf(vh) + LUX_NN_EPS);
        db[i] = 0.0f;
    }
}

void lux_nn_init(LuxNeuralEaser& nn) {
    memset(&nn, 0, sizeof(LuxNeuralEaser));
    lux_prng_seed(nn.rng, 0x12345678u);

    nn_xavier_fill(nn.rng, nn.h1.W,  LUX_NN_IN_DIM, LUX_NN_H1_DIM);
    nn_xavier_fill(nn.rng, nn.h2.W,  LUX_NN_H1_DIM, LUX_NN_H2_DIM);
    nn_xavier_fill(nn.rng, nn.out.W, LUX_NN_H2_DIM, LUX_NN_OUT_DIM);

    nn.trained = false;
    nn.mean_abs_error = 1.0f;
    nn.max_abs_error = 1.0f;
    nn.train_time_ms = 0u;
}

float lux_nn_forward(LuxNeuralEaser& nn, float t) {
    t = lux_clamp01(t);

    // Layer 1: [1] -> [24], tanh
    for (int j = 0; j < LUX_NN_H1_DIM; j++) {
        float z = nn.h1.b[j] + t * nn.h1.W[j];
        nn.h1.z[j] = z;
        nn.h1.a[j] = tanhf(z);
    }

    // Layer 2: [24] -> [24], tanh
    for (int j = 0; j < LUX_NN_H2_DIM; j++) {
        float z = nn.h2.b[j];
        for (int i = 0; i < LUX_NN_H1_DIM; i++) {
            z += nn.h1.a[i] * nn.h2.W[i * LUX_NN_H2_DIM + j];
        }
        nn.h2.z[j] = z;
        nn.h2.a[j] = tanhf(z);
    }

    // Output layer: [24] -> [1], sigmoid
    float z_out = nn.out.b[0];
    for (int i = 0; i < LUX_NN_H2_DIM; i++) {
        z_out += nn.h2.a[i] * nn.out.W[i];
    }
    nn.out.z[0] = z_out;
    nn.out.a[0] = nn_sigmoid(z_out);
    return nn.out.a[0];
}

static void nn_train_step(LuxNeuralEaser& nn, float t, float target) {
    float y = lux_nn_forward(nn, t);
    float dL_dy = 2.0f * (y - target);

    // Output layer backward: da3 -> dz3 -> da2
    float dz3 = dL_dy * y * (1.0f - y);
    float da2[LUX_NN_H2_DIM];
    for (int i = 0; i < LUX_NN_H2_DIM; i++) {
        nn.out.dW[i] += nn.h2.a[i] * dz3;
        da2[i] = dz3 * nn.out.W[i];
    }
    nn.out.db[0] += dz3;

    // Layer 2 backward: da2 -> dz2 -> da1 (separate buffer da1)
    float dz2[LUX_NN_H2_DIM];
    for (int j = 0; j < LUX_NN_H2_DIM; j++) {
        float a = nn.h2.a[j];
        dz2[j] = da2[j] * (1.0f - a * a);
        nn.h2.db[j] += dz2[j];
    }
    float da1[LUX_NN_H1_DIM];
    for (int i = 0; i < LUX_NN_H1_DIM; i++) {
        float s = 0.0f;
        float x = nn.h1.a[i];
        for (int j = 0; j < LUX_NN_H2_DIM; j++) {
            int idx = i * LUX_NN_H2_DIM + j;
            nn.h2.dW[idx] += x * dz2[j];
            s += dz2[j] * nn.h2.W[idx];
        }
        da1[i] = s;
    }

    // Layer 1 backward: da1 -> dz1
    for (int j = 0; j < LUX_NN_H1_DIM; j++) {
        float a = nn.h1.a[j];
        float dz1 = da1[j] * (1.0f - a * a);
        nn.h1.dW[j] += t * dz1;
        nn.h1.db[j] += dz1;
    }

    // Adam optimizer step
    nn_adam_update(nn.out.W, nn.out.b, nn.out.dW, nn.out.db,
                   nn.out.mW, nn.out.vW, nn.out.mb, nn.out.vb,
                   LUX_NN_H2_DIM * LUX_NN_OUT_DIM, LUX_NN_OUT_DIM,
                   nn.out.adam_t, LUX_NN_LR);
    nn_adam_update(nn.h2.W, nn.h2.b, nn.h2.dW, nn.h2.db,
                   nn.h2.mW, nn.h2.vW, nn.h2.mb, nn.h2.vb,
                   LUX_NN_H1_DIM * LUX_NN_H2_DIM, LUX_NN_H2_DIM,
                   nn.h2.adam_t, LUX_NN_LR);
    nn_adam_update(nn.h1.W, nn.h1.b, nn.h1.dW, nn.h1.db,
                   nn.h1.mW, nn.h1.vW, nn.h1.mb, nn.h1.vb,
                   LUX_NN_IN_DIM * LUX_NN_H1_DIM, LUX_NN_H1_DIM,
                   nn.h1.adam_t, LUX_NN_LR);
}

void lux_nn_evaluate_error(LuxNeuralEaser& nn) {
    const int N = 21;
    float sum_err = 0.0f;
    float max_err = 0.0f;
    for (int i = 0; i < N; i++) {
        float t = (float)i / (float)(N - 1);
        float pred = lux_nn_forward(nn, t);
        float ref = lux_ease_eval(LUX_EASE_SMOOTHSTEP, t);
        float e = lux_absf(pred - ref);
        sum_err += e;
        if (e > max_err) max_err = e;
    }
    nn.mean_abs_error = sum_err / (float)N;
    nn.max_abs_error = max_err;
}

void lux_nn_train_smoothstep(LuxNeuralEaser& nn, uint32_t steps) {
    uint32_t start_ms = millis();
    for (uint32_t s = 0u; s < steps; s++) {
        float t = lux_prng_unit(nn.rng);
        float target = lux_ease_eval(LUX_EASE_SMOOTHSTEP, t);
        nn_train_step(nn, t, target);
    }
    nn.train_time_ms = millis() - start_ms;
    nn.trained = true;
    lux_nn_evaluate_error(nn);
}
