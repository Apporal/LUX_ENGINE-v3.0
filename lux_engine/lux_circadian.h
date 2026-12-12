// ============================================================================
//  LUX_ENGINE v3.0 — lux_circadian.h
//  Biodynamic circadian lighting curve generator & CIE S 026 melanopic EDI
//  estimator based on solar time-of-day.
// ============================================================================

#pragma once

#include "lux_config.h"
#include "lux_math.h"
#include "lux_color_science.h"

struct LuxCircadianSchedule {
    float wake_hour;        // e.g. 6.5 (06:30)
    float solar_noon_hour;  // e.g. 13.0 (13:00)
    float sunset_hour;      // e.g. 19.5 (19:30)
    float sleep_hour;       // e.g. 22.5 (22:30)
    float min_cct_k;        // e.g. 1900K
    float max_cct_k;        // e.g. 5600K
    float min_brightness;   // e.g. 0.08
    float max_brightness;   // e.g. 1.00
};

struct LuxCircadianSample {
    float hour_of_day;
    float cct_kelvin;
    float brightness;
    float melanopic_ratio;
    LuxColorRgb8 rgb8;
};

void lux_circadian_default_schedule(LuxCircadianSchedule& sched);
LuxCircadianSample lux_circadian_evaluate(const LuxCircadianSchedule& sched, float hour_of_day);
float lux_estimate_melanopic_der(const LuxRgbFloat& lin_rgb);
