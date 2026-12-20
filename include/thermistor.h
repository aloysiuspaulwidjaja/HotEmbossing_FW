#pragma once

#include <Arduino.h>
#include <math.h>
#include "hw_config.h"

class ThermistorChannel {
 public:
  ThermistorChannel(uint8_t pin, float betaCoef)
      : pin_(pin),
        beta_(betaCoef),
        lastMv_(0.0f),
        emaC_(0.0f),
        fault_(false),
        initialized_(false) {}

  void begin() {
    analogReadResolution(12);
    analogSetPinAttenuation(pin_, ADC_11db);
  }

  bool update() {
    uint32_t sumMv = 0;
    for (uint8_t i = 0; i < NTC_AVG_SAMPLES; ++i) {
      sumMv += analogReadMilliVolts(pin_);
    }
    lastMv_ = static_cast<float>(sumMv) / static_cast<float>(NTC_AVG_SAMPLES);

    if (lastMv_ < THERM_FAULT_LOW_MV || lastMv_ > THERM_FAULT_HIGH_MV ||
        lastMv_ >= (V_RAIL_MV - 1.0f)) {
      fault_ = true;
      return false;
    }

    fault_ = false;
    const float rNtc = R_PULLUP_OHM * (lastMv_ / (V_RAIL_MV - lastMv_));
    if (rNtc <= 0.0f) {
      fault_ = true;
      return false;
    }

    const float invT = (1.0f / T0_K) + (logf(rNtc / R0_OHM) / beta_);
    const float rawC = (1.0f / invT) - 273.15f;

    if (!initialized_) {
      emaC_ = rawC;
      initialized_ = true;
    } else {
      emaC_ = (NTC_EMA_ALPHA * rawC) + ((1.0f - NTC_EMA_ALPHA) * emaC_);
    }
    return true;
  }

  float mv() const { return lastMv_; }
  float tempC() const { return emaC_; }
  bool isFault() const { return fault_; }
  bool isInitialized() const { return initialized_; }

 private:
  uint8_t pin_;
  float beta_;
  float lastMv_;
  float emaC_;
  bool fault_;
  bool initialized_;
};
