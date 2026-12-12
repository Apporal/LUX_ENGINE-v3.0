// ============================================================================
//  LUX_ENGINE v3.0 — lux_dither.cpp
//  Temporal dithering implementations expanding 8-bit NeoPixel hardware to
//  ~13-14 bits of perceptual dynamic range at 250 Hz.
// ============================================================================

#include "lux_dither.h"
#include <math.h>

static const uint16_t LUX_BAYER_4[4] = {
    32u, 160u, 96u, 224u
};

static const uint16_t LUX_BAYER_16[16] = {
      8u, 136u,  40u, 168u,
    200u,  72u, 232u, 104u,
     56u, 184u,  24u, 152u,
    248u, 120u, 216u,  88u
};

void lux_dither_init(LuxDitherEngine& eng, LuxDitherMode mode, bool idle_zero_clamp) {
    eng.mode = mode;
    eng.idle_zero_clamp = idle_zero_clamp;
    eng.frame_counter = 0u;
    lux_prng_seed(eng.rng, 0xA5A55A5Au);
    lux_dither_reset(eng);
}

void lux_dither_reset(LuxDitherEngine& eng) {
    for (int i = 0; i < 3; i++) {
        eng.ch[i].err1 = 0;
        eng.ch[i].err2 = 0;
        eng.ch[i].last_val16 = 0u;
        eng.ch[i].last_out8 = 0u;
        eng.snr_accum_err2[i] = 0.0f;
    }
    eng.snr_samples = 0u;
}

void lux_dither_set_mode(LuxDitherEngine& eng, LuxDitherMode mode) {
    if (eng.mode != mode) {
        eng.mode = mode;
        lux_dither_reset(eng);
    }
}

static uint8_t clamp_u8_i32(int32_t v) {
    if (v <= 0)   return 0u;
    if (v >= 255) return 255u;
    return (uint8_t)v;
}

uint8_t lux_dither_quantize_channel(LuxDitherEngine& eng, int ch_idx, uint16_t val16) {
    if (ch_idx < 0 || ch_idx > 2) return 0u;
    if (val16 > 65280u) val16 = 65280u;

    LuxSigmaDeltaState& st = eng.ch[ch_idx];
    st.last_val16 = val16;

    // Zero-black suppression prevents residual error-feedback ticks while off
    if (eng.idle_zero_clamp && val16 == 0u) {
        st.err1 = 0;
        st.err2 = 0;
        st.last_out8 = 0u;
        return 0u;
    }

    uint8_t out8 = 0u;

    switch (eng.mode) {
        case LUX_DITHER_NONE: {
            uint32_t q = ((uint32_t)val16 + 128u) >> 8;
            out8 = (uint8_t)(q > 255u ? 255u : q);
            break;
        }

        case LUX_DITHER_BAYER_4: {
            uint32_t thresh = LUX_BAYER_4[eng.frame_counter & 3u];
            uint32_t q = ((uint32_t)val16 + thresh) >> 8;
            out8 = (uint8_t)(q > 255u ? 255u : q);
            break;
        }

        case LUX_DITHER_BAYER_16: {
            uint32_t idx = (eng.frame_counter + (uint32_t)(ch_idx * 5)) & 15u;
            uint32_t thresh = LUX_BAYER_16[idx];
            uint32_t q = ((uint32_t)val16 + thresh) >> 8;
            out8 = (uint8_t)(q > 255u ? 255u : q);
            break;
        }

        case LUX_DITHER_TPDF: {
            float noise = lux_prng_tpdf(eng.rng) * 256.0f;
            int32_t dithered = (int32_t)val16 + (int32_t)noise + 128;
            out8 = clamp_u8_i32(dithered >> 8);
            break;
        }

        case LUX_DITHER_SIGMA_DELTA1: {
            int32_t u = (int32_t)val16 + st.err1;
            out8 = clamp_u8_i32((u + 128) >> 8);
            int32_t y16 = (int32_t)out8 << 8;
            st.err1 = u - y16;
            if (st.err1 > 512)  st.err1 = 512;
            if (st.err1 < -512) st.err1 = -512;
            break;
        }

        case LUX_DITHER_SIGMA_DELTA2: {
            // 2nd-order error-feedback: H_e(z) = (1 - z^-1)^2
            // Integrator clamped for unconditional stability near rails 0 and 255
            int32_t pred = (2 * st.err1) - st.err2;
            int32_t u = (int32_t)val16 + pred;
            out8 = clamp_u8_i32((u + 128) >> 8);
            int32_t y16 = (int32_t)out8 << 8;
            int32_t q_err = u - y16;
            if (q_err > 512)  q_err = 512;
            if (q_err < -512) q_err = -512;
            st.err2 = st.err1;
            st.err1 = q_err;
            break;
        }

        default:
            out8 = (uint8_t)(val16 >> 8);
            break;
    }

    st.last_out8 = out8;
    float err_lsb = ((float)out8 - ((float)val16 / 256.0f));
    eng.snr_accum_err2[ch_idx] += err_lsb * err_lsb;
    return out8;
}

void lux_dither_quantize_rgb(LuxDitherEngine& eng, const uint16_t in16[3], uint8_t out8[3]) {
    for (int i = 0; i < 3; i++) {
        out8[i] = lux_dither_quantize_channel(eng, i, in16[i]);
    }
    eng.frame_counter++;
    eng.snr_samples++;
}

float lux_dither_rms_error(const LuxDitherEngine& eng, int ch_idx) {
    if (ch_idx < 0 || ch_idx > 2 || eng.snr_samples == 0u) return 0.0f;
    return sqrtf(eng.snr_accum_err2[ch_idx] / (float)eng.snr_samples);
}

const char* lux_dither_mode_name(LuxDitherMode mode) {
    switch (mode) {
        case LUX_DITHER_NONE:         return "none";
        case LUX_DITHER_BAYER_4:      return "bayer4";
        case LUX_DITHER_BAYER_16:     return "bayer16";
        case LUX_DITHER_TPDF:         return "tpdf";
        case LUX_DITHER_SIGMA_DELTA1: return "sigma_delta_1";
        case LUX_DITHER_SIGMA_DELTA2: return "sigma_delta_2";
        default:                      return "unknown";
    }
}
