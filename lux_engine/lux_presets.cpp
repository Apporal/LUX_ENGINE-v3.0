// ============================================================================
//  LUX_ENGINE v3.0 — lux_presets.cpp
//  Voss-McCartney 1/f pink noise synthesizer, organic candlelight simulator,
//  and multi-keyframe lighting presets.
// ============================================================================

#include "lux_presets.h"
#include <math.h>

void lux_pink_init(LuxPinkNoise& pn, uint32_t seed) {
    lux_prng_seed(pn.rng, seed);
    pn.counter = 0u;
    pn.running_sum = 0.0f;
    for (uint32_t i = 0u; i < LUX_PINK_OCTAVES; i++) {
        pn.octaves[i] = lux_prng_unit(pn.rng) * 2.0f - 1.0f;
        pn.running_sum += pn.octaves[i];
    }
}

float lux_pink_next(LuxPinkNoise& pn) {
    pn.counter++;
    uint32_t diff = pn.counter ^ (pn.counter - 1u);
    for (uint32_t i = 0u; i < LUX_PINK_OCTAVES; i++) {
        if (diff & (1u << i)) {
            pn.running_sum -= pn.octaves[i];
            float next_val = lux_prng_unit(pn.rng) * 2.0f - 1.0f;
            pn.octaves[i] = next_val;
            pn.running_sum += next_val;
        }
    }
    float white = lux_prng_unit(pn.rng) * 2.0f - 1.0f;
    float norm = (pn.running_sum + white) / (float)(LUX_PINK_OCTAVES + 1u);
    return lux_clampf(norm, -1.0f, 1.0f);
}

void lux_candle_init(LuxCandleModulator& cm, uint32_t seed) {
    lux_pink_init(cm.pink, seed);
    cm.gust_envelope = 0.0f;
    cm.last_brightness = 0.65f;
    cm.last_cct_k = 1950.0f;
}

void lux_candle_step(LuxCandleModulator& cm, float dt_sec, float& out_level, LuxColorRgb8& out_rgb) {
    float n1 = lux_pink_next(cm.pink);
    float n2 = lux_pink_next(cm.pink);

    // Occasional gentle air draft dip
    if (lux_absf(n2) > 0.62f) {
        cm.gust_envelope = lux_clampf(cm.gust_envelope + 0.12f, 0.0f, 0.35f);
    } else {
        float decay = expf(-lux_clampf(dt_sec, 0.0001f, 0.1f) / 0.35f);
        cm.gust_envelope *= decay;
    }

    float target_b = 0.72f + 0.16f * n1 - cm.gust_envelope;
    target_b = lux_clampf(target_b, 0.22f, 0.96f);

    float alpha = 1.0f - expf(-lux_clampf(dt_sec, 0.0001f, 0.1f) / 0.06f);
    cm.last_brightness += (target_b - cm.last_brightness) * alpha;

    float target_cct = lux_lerpf(1720.0f, 2180.0f, cm.last_brightness);
    cm.last_cct_k += (target_cct - cm.last_cct_k) * alpha;

    LuxRgbFloat unit = lux_cct_to_srgb_unit(cm.last_cct_k);
    out_level = cm.last_brightness;
    out_rgb.r = (uint8_t)(unit.r * 255.0f + 0.5f);
    out_rgb.g = (uint8_t)(unit.g * 255.0f + 0.5f);
    out_rgb.b = (uint8_t)(unit.b * 255.0f + 0.5f);
}

uint8_t lux_preset_build_keyframes(LuxPresetId id, LuxKeyframe* out_frames, uint8_t max_frames) {
    if (!out_frames || max_frames < 3u) return 0u;
    uint8_t n = 0u;

    switch (id) {
        case LUX_PRESET_MACBOOK_WARM:
            out_frames[n++] = { 255u, 220u, 180u, 1.00f, 1500u, 1000u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 220u, 180u, 0.10f, 1500u, 1000u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 220u, 180u, 0.00f, 1500u, 1500u, LUX_EASE_SMOOTHSTEP };
            break;

        case LUX_PRESET_AURORA:
            if (max_frames < 5u) return 0u;
            out_frames[n++] = { 255u, 220u, 180u, 0.85f, 1800u, 600u, LUX_EASE_QUINTIC };
            out_frames[n++] = {  80u, 220u, 255u, 0.65f, 2200u, 600u, LUX_EASE_COSINE };
            out_frames[n++] = { 110u, 255u, 160u, 0.70f, 2200u, 600u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u, 160u, 110u, 0.25f, 2000u, 800u, LUX_EASE_QUINTIC };
            out_frames[n++] = { 255u, 220u, 180u, 0.00f, 1500u, 1000u, LUX_EASE_SMOOTHSTEP };
            break;

        case LUX_PRESET_SUNRISE:
            if (max_frames < 5u) return 0u;
            out_frames[n++] = { 255u,  75u,  20u, 0.15f, 2000u, 500u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u, 145u,  65u, 0.45f, 2500u, 600u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 210u, 155u, 0.80f, 2500u, 800u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 245u, 232u, 1.00f, 2000u, 1500u, LUX_EASE_QUINTIC };
            out_frames[n++] = { 255u, 220u, 180u, 0.00f, 2500u, 1500u, LUX_EASE_SMOOTHSTEP };
            break;

        case LUX_PRESET_STANDBY:
            out_frames[n++] = { 255u, 220u, 180u, 0.35f, 1400u, 300u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u, 220u, 180u, 0.02f, 1600u, 900u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u, 220u, 180u, 0.00f, 1000u, 1200u, LUX_EASE_SMOOTHSTEP };
            break;

        case LUX_PRESET_DEEP_EMBER:
            if (max_frames < 4u) return 0u;
            out_frames[n++] = { 255u,  95u,  25u, 0.55f, 1800u, 800u, LUX_EASE_QUINTIC };
            out_frames[n++] = { 255u, 130u,  45u, 0.30f, 1600u, 600u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u,  70u,  12u, 0.12f, 1600u, 700u, LUX_EASE_COSINE };
            out_frames[n++] = { 255u,  95u,  25u, 0.00f, 1500u, 1200u, LUX_EASE_SMOOTHSTEP };
            break;

        default:
            out_frames[n++] = { 255u, 220u, 180u, 1.00f, 1500u, 1000u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 220u, 180u, 0.10f, 1500u, 1000u, LUX_EASE_SMOOTHSTEP };
            out_frames[n++] = { 255u, 220u, 180u, 0.00f, 1500u, 1500u, LUX_EASE_SMOOTHSTEP };
            break;
    }

    return n;
}

const char* lux_preset_name(LuxPresetId id) {
    switch (id) {
        case LUX_PRESET_MACBOOK_WARM: return "macbook_warm";
        case LUX_PRESET_AURORA:       return "aurora";
        case LUX_PRESET_SUNRISE:      return "sunrise";
        case LUX_PRESET_STANDBY:      return "standby";
        case LUX_PRESET_CANDLE_SIM:   return "candle_sim";
        case LUX_PRESET_DEEP_EMBER:   return "deep_ember";
        default:                      return "unknown";
    }
}
