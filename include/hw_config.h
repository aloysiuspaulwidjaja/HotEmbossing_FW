#pragma once

#include <Arduino.h>
#include <math.h>

// =============================================================================
// 1. Hardware Pinout (ESP32-DevKitC V4, WROOM-32D, 38-pin)
// =============================================================================
constexpr uint8_t PIN_STEP_DIR    = 27;
constexpr uint8_t PIN_STEP_PUL    = 26;

constexpr uint8_t PIN_HEATER_TOP  = 32;  // LR7843 Opto-MOSFET, Active HIGH
constexpr uint8_t PIN_HEATER_BOT  = 25;  // LR7843 Opto-MOSFET, Active HIGH
constexpr uint8_t PIN_COOLING_FAN = 33;  // D4184 MOSFET, Active HIGH

constexpr uint8_t PIN_LIMIT_TOP   = 21;  // INPUT_PULLUP

constexpr uint8_t PIN_NTC_TOP     = 34;  // 10k 1% pull-up to 3.3V, Beta = 3950
constexpr uint8_t PIN_NTC_BOT     = 35;  // 10k 1% pull-up to 3.3V, Beta = 3950

constexpr uint8_t PIN_HX711_DOUT  = 16;
constexpr uint8_t PIN_HX711_SCK   = 4;

// =============================================================================
// 2. LEDC Heater PWM (ESP32 Core 2.x API, 200 Hz, 10-bit)
// =============================================================================
constexpr uint8_t  LEDC_CH_TOP         = 0;
constexpr uint8_t  LEDC_CH_BOT         = 1;
constexpr uint32_t HEATER_PWM_FREQ_HZ  = 200;
constexpr uint8_t  HEATER_PWM_RES_BITS = 10;
constexpr uint32_t HEATER_PWM_MAX      = (1UL << HEATER_PWM_RES_BITS) - 1UL;  // 1023

inline uint32_t dutyPctToLedc(float pct) {
  if (pct <= 0.0f) return 0;
  if (pct >= 100.0f) return HEATER_PWM_MAX;
  return static_cast<uint32_t>(lroundf((pct / 100.0f) * static_cast<float>(HEATER_PWM_MAX)));
}

// =============================================================================
// 3. Stepper Kinematics & Safe Lab Speeds
// =============================================================================
constexpr float    STEPS_PER_MM              = 2072.7f;
constexpr uint16_t STEPPER_DIR_DELAY_US      = 20;      // >= 20 us DIR-to-PUL setup delay
constexpr uint32_t STEPPER_ACCEL_STEPS_S2    = 20000;

constexpr float    JOG_SPEED_FAST_MM_S       = 2.0f;    // U* and D5
constexpr float    JOG_SPEED_MED_DOWN_MM_S   = 0.5f;    // D1
constexpr float    JOG_SPEED_SLOW_DOWN_MM_S  = 0.1f;    // D0.02 and D0.1

constexpr float    HOME_SPEED_FAST_MM_S      = 1.0f;
constexpr float    HOME_SPEED_SLOW_MM_S      = 0.25f;
constexpr float    HOME_BACKOFF_MM           = 2.0f;
constexpr float    HOME_MAX_TRAVEL_MM        = 85.0f;
constexpr float    HOME_SLOW_MAX_TRAVEL_MM   = 5.0f;
constexpr float    MAX_TRAVEL_MM             = 70.0f;   // Soft downward limit

inline uint32_t mmPerSecToHz(float mmPerSec) {
  const float hz = mmPerSec * STEPS_PER_MM;
  return (hz < 1.0f) ? 1UL : static_cast<uint32_t>(lroundf(hz));
}

inline int32_t mmToSteps(float mm) {
  return static_cast<int32_t>(lroundf(mm * STEPS_PER_MM));
}

// =============================================================================
// 4. Thermistor & Thermal Safety Constants
// =============================================================================
constexpr float    V_RAIL_MV                 = 3120.0f;   // Measured live under USB + 24V
constexpr float    R_PULLUP_OHM              = 10000.0f;  // 10k 1% pull-up to 3.3V
constexpr float    R0_OHM                    = 100000.0f; // 100k NTC @ 25 C
constexpr float    T0_K                      = 298.15f;   // 25.0 C in Kelvin
constexpr float    BETA_TOP                  = 3950.0f;   // Tunable per platen
constexpr float    BETA_BOT                  = 3950.0f;   // Tunable per platen

constexpr uint8_t  NTC_AVG_SAMPLES           = 32;
constexpr float    NTC_EMA_ALPHA             = 0.15f;

constexpr float    THERM_FAULT_LOW_MV        = 100.0f;
constexpr float    THERM_FAULT_HIGH_MV       = 3050.0f;   // Safely below 3120 mV rail
constexpr float    TEMP_OVERTEMP_C           = 170.0f;
constexpr uint32_t THERM_SAMPLE_INTERVAL_MS  = 100UL;
constexpr uint32_t MANUAL_HEATER_TIMEOUT_MS  = 300000UL;  // 5 minutes

// =============================================================================
// 5. Lab Calibration Defaults (Update in SPEC.md & here after lab session)
// =============================================================================
constexpr bool     DEFAULT_DIR_HIGH_IS_DOWN  = true;
constexpr uint8_t  LIMIT_TRIGGER_STATE       = LOW;       // INPUT_PULLUP NO switch
constexpr float    HX711_CAL_FACTOR_N        = 0.0f;      // counts/N (0 = uncalibrated)
constexpr long     DEFAULT_CONTACT_STOP_RAW  = 50000L;    // Conservative raw delta threshold

// =============================================================================
// 6. Tuned Thermal PID Gains (Ziegler-Nichols No-Overshoot @ 130 C)
// =============================================================================
constexpr float    TOP_PID_KP                = 8.2823f;   // Ku=41.4114, Tu=42.73s
constexpr float    TOP_PID_KI                = 0.38763f;
constexpr float    TOP_PID_KD                = 116.7966f;

constexpr float    BOT_PID_KP                = 9.2840f;   // Ku=46.4201, Tu=46.50s
constexpr float    BOT_PID_KI                = 0.39931f;
constexpr float    BOT_PID_KD                = 142.4633f;