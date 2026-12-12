// ============================================================================
//  LUX_ENGINE v3.0 — lux_neural_easer.h
//  Static-allocated, bug-free self-training MLP (1 -> 24 -> 24 -> 1, Adam)
//  easing curve approximator with boot-time convergence diagnostics.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"

#define LUX_NN_IN_DIM       1
#define LUX_NN_H1_DIM       24
#define LUX_NN_H2_DIM       24
#define LUX_NN_OUT_DIM      1
#define LUX_NN_TRAIN_STEPS  4000
#define LUX_NN_LR           0.02f
#define LUX_NN_BETA1        0.9f
#define LUX_NN_BETA2        0.999f
#define LUX_NN_EPS          1e-8f

struct LuxNnDense1x24 {
    float W[LUX_NN_IN_DIM * LUX_NN_H1_DIM];
    float b[LUX_NN_H1_DIM];
    float dW[LUX_NN_IN_DIM * LUX_NN_H1_DIM];
    float db[LUX_NN_H1_DIM];
    float mW[LUX_NN_IN_DIM * LUX_NN_H1_DIM];
    float vW[LUX_NN_IN_DIM * LUX_NN_H1_DIM];
    float mb[LUX_NN_H1_DIM];
    float vb[LUX_NN_H1_DIM];
    float z[LUX_NN_H1_DIM];
    float a[LUX_NN_H1_DIM];
    int   adam_t;
};

struct LuxNnDense24x24 {
    float W[LUX_NN_H1_DIM * LUX_NN_H2_DIM];
    float b[LUX_NN_H2_DIM];
    float dW[LUX_NN_H1_DIM * LUX_NN_H2_DIM];
    float db[LUX_NN_H2_DIM];
    float mW[LUX_NN_H1_DIM * LUX_NN_H2_DIM];
    float vW[LUX_NN_H1_DIM * LUX_NN_H2_DIM];
    float mb[LUX_NN_H2_DIM];
    float vb[LUX_NN_H2_DIM];
    float z[LUX_NN_H2_DIM];
    float a[LUX_NN_H2_DIM];
    int   adam_t;
};

struct LuxNnDense24x1 {
    float W[LUX_NN_H2_DIM * LUX_NN_OUT_DIM];
    float b[LUX_NN_OUT_DIM];
    float dW[LUX_NN_H2_DIM * LUX_NN_OUT_DIM];
    float db[LUX_NN_OUT_DIM];
    float mW[LUX_NN_H2_DIM * LUX_NN_OUT_DIM];
    float vW[LUX_NN_H2_DIM * LUX_NN_OUT_DIM];
    float mb[LUX_NN_OUT_DIM];
    float vb[LUX_NN_OUT_DIM];
    float z[LUX_NN_OUT_DIM];
    float a[LUX_NN_OUT_DIM];
    int   adam_t;
};

struct LuxNeuralEaser {
    LuxNnDense1x24  h1;
    LuxNnDense24x24 h2;
    LuxNnDense24x1  out;
    LuxPrng rng;
    bool trained;
    float mean_abs_error;
    float max_abs_error;
    uint32_t train_time_ms;
};

void  lux_nn_init(LuxNeuralEaser& nn);
float lux_nn_forward(LuxNeuralEaser& nn, float t);
void  lux_nn_train_smoothstep(LuxNeuralEaser& nn, uint32_t steps);
void  lux_nn_evaluate_error(LuxNeuralEaser& nn);
