// ============================================================================
//  LUX_ENGINE v3.0 — lux_circadian.cpp
//  Circadian CCT/illuminance synthesis and melanopic Daylight Efficacy Ratio
//  (m-DER) approximation based on CIE S 026 alpha-opic weighting.
// ============================================================================

#include "lux_circadian.h"
#include <math.h>

void lux_circadian_default_schedule(LuxCircadianSchedule& sched) {
    sched.wake_hour = 6.5f;
    sched.solar_noon_hour = 13.0f;
    sched.sunset_hour = 19.5f;
    sched.sleep_hour = 22.5f;
    sched.min_cct_k = 1900.0f;
    sched.max_cct_k = 5600.0f;
    sched.min_brightness = 0.08f;
    sched.max_brightness = 1.00f;
}

static float wrap_hour24(float h) {
    float res = fmodf(h, 24.0f);
    if (res < 0.0f) res += 24.0f;
    return res;
}

// Estimates melanopic-to-photopic ratio relative to D65 (~0.906 CIE S 026)
// Cyan/blue (~480nm ipRGC peak) drives melanopic flux strongly, while green
// dominates photopic V(lambda) luminance.
float lux_estimate_melanopic_der(const LuxRgbFloat& lin_rgb) {
    float photopic = 0.2126f * lin_rgb.r + 0.7152f * lin_rgb.g + 0.0722f * lin_rgb.b;
    if (photopic < 1e-6f) return 0.0f;

    // Melanopic sensitivity approximation weights (peak ~490nm -> green-blue mix)
    float melanopic = 0.030f * lin_rgb.r + 0.420f * lin_rgb.g + 0.780f * lin_rgb.b;
    float d65_ratio = (0.030f + 0.420f + 0.780f); // 1.230
    return lux_clampf((melanopic / photopic) / d65_ratio, 0.05f, 2.50f);
}

LuxCircadianSample lux_circadian_evaluate(const LuxCircadianSchedule& sched, float hour_of_day) {
    float h = wrap_hour24(hour_of_day);
    float phase = 0.0f;

    if (h >= sched.wake_hour && h <= sched.solar_noon_hour) {
        float t = lux_inv_lerpf(sched.wake_hour, sched.solar_noon_hour, h);
        phase = lux_ease_eval(LUX_EASE_COSINE, t);
    } else if (h > sched.solar_noon_hour && h <= sched.sunset_hour) {
        float t = lux_inv_lerpf(sched.solar_noon_hour, sched.sunset_hour, h);
        phase = 1.0f - lux_ease_eval(LUX_EASE_COSINE, t);
    } else if (h > sched.sunset_hour && h <= sched.sleep_hour) {
        // Gentle evening wind-down below horizon threshold
        float t = lux_inv_lerpf(sched.sunset_hour, sched.sleep_hour, h);
        phase = 0.15f * (1.0f - lux_ease_eval(LUX_EASE_SMOOTHSTEP, t));
    } else {
        phase = 0.0f;
    }

    float cct = lux_lerpf(sched.min_cct_k, sched.max_cct_k, phase);
    float bri = lux_lerpf(sched.min_brightness, sched.max_brightness,
                          lux_ease_eval(LUX_EASE_SMOOTHSTEP, phase));

    LuxRgbFloat unit_srgb = lux_cct_to_srgb_unit(cct);
    LuxRgbFloat lin = lux_srgb_to_linear_rgb(unit_srgb);

    LuxCircadianSample out;
    out.hour_of_day = h;
    out.cct_kelvin = cct;
    out.brightness = bri;
    out.melanopic_ratio = lux_estimate_melanopic_der(lin);
    out.rgb8.r = (uint8_t)(unit_srgb.r * 255.0f + 0.5f);
    out.rgb8.g = (uint8_t)(unit_srgb.g * 255.0f + 0.5f);
    out.rgb8.b = (uint8_t)(unit_srgb.b * 255.0f + 0.5f);
    return out;
}
