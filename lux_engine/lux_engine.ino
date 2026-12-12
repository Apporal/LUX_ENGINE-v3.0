// ============================================================================
//  LUX_ENGINE v3.0 — lux_engine.ino
//  Arduino IDE entry point for ESP32-S3 RGB LED Controller.
//
//  Place all files in a folder named "lux_engine" and open lux_engine.ino
//  in Arduino IDE (Board: "ESP32S3 Dev Module").
// ============================================================================

#include <Arduino.h>
#include "lux_config.h"
#include "lux_math.h"
#include "lux_color_science.h"
#include "lux_dither.h"
#include "lux_filters.h"
#include "lux_hal_esp32.h"
#include "lux_neural_easer.h"
#include "lux_circadian.h"
#include "lux_calibration_lut.h"
#include "lux_presets.h"
#include "lux_ambient_pid.h"
#include "lux_recorder.h"
#include "lux_gamma_tables.h"
#include "lux_engine.h"
#include "lux_diagnostics.h"

static LuxEngine   g_engine;
static LuxCliState g_cli;

void setup() {
    Serial.begin(LUX_SERIAL_BAUD);
    delay(LUX_SERIAL_BOOT_WAIT_MS);

    Serial.println();
    Serial.println(F("=================================================="));
    Serial.print(F("  "));
    Serial.print(F(LUX_FW_NAME));
    Serial.print(F(" v"));
    Serial.print(F(LUX_FW_VERSION_STR));
    Serial.println(F(" — ESP32-S3 Optical LED Controller"));
    Serial.println(F("=================================================="));

    lux_engine_init(g_engine, true);
    lux_cli_init(g_cli);

    if (g_engine.cfg.boot_self_test) {
        lux_run_self_tests(true);
    }

    lux_cli_print_help();
    Serial.println(F("Breathing cycle active at 250 Hz (type 'help' in Serial Monitor)."));
}

void loop() {
    lux_engine_tick(g_engine);
    lux_cli_tick(g_cli, g_engine);
}
