#pragma once

#include <Arduino.h>
#include <math.h>

#include "config_prod.h"

namespace prod {

class ThermalPid {
 public:
  ThermalPid(float kp, float ki, float kd)
      : kp_(kp),
        ki_(ki),
        kd_(kd),
        integral_(0.0f),
        prevTempC_(0.0f),
        dFilt_(0.0f),
        initialized_(false) {}

  void reset(float currentTempC) {
    integral_ = 0.0f;
    prevTempC_ = currentTempC;
    dFilt_ = 0.0f;
    initialized_ = true;
  }

  void clearInit() {
    integral_ = 0.0f;
    dFilt_ = 0.0f;
    initialized_ = false;
  }

  float compute(float setpointC, float tempC, float dtSec) {
    if (dtSec < 0.2f) dtSec = 0.2f;
    if (dtSec > 2.5f) dtSec = 2.5f;

    if (!initialized_) {
      reset(tempC);
    }

    const float err = setpointC - tempC;

    // Derivative-on-measurement, low-pass filtered on EMA temperature
    const float dRaw = (tempC - prevTempC_) / dtSec;
    dFilt_ = (PID_DERIV_LPF_ALPHA * dRaw) + ((1.0f - PID_DERIV_LPF_ALPHA) * dFilt_);
    prevTempC_ = tempC;

    const float pTerm = kp_ * err;
    const float dTerm = -kd_ * dFilt_;
    const float uPre = pTerm + integral_ + dTerm;

    // Conditional integral anti-windup:
    // Integrate ONLY when |error| <= 15.0 C AND output is unsaturated
    const bool unsaturated = (uPre > 0.0f && uPre < 100.0f) ||
                             (uPre >= 100.0f && err < 0.0f) ||
                             (uPre <= 0.0f && err > 0.0f);
    if (fabsf(err) <= PID_INTEGRAL_BAND_C && unsaturated) {
      integral_ += ki_ * err * dtSec;
      if (integral_ < 0.0f) integral_ = 0.0f;
      if (integral_ > 100.0f) integral_ = 100.0f;
    }

    float u = pTerm + integral_ + dTerm;
    if (u < 0.0f) u = 0.0f;
    if (u > 100.0f) u = 100.0f;
    return u;
  }

 private:
  float kp_;
  float ki_;
  float kd_;
  float integral_;
  float prevTempC_;
  float dFilt_;
  bool  initialized_;
};

class ThermalRunawayGuard {
 public:
  ThermalRunawayGuard()
      : monitoring_(false), startMs_(0), startTempC_(0.0f) {}

  void reset() {
    monitoring_ = false;
    startMs_ = 0;
    startTempC_ = 0.0f;
  }

  // Returns true if thermal runaway fault condition is tripped:
  // (setpoint - temp) > 5.0 C AND PWM >= 60% continuously for 45 s AND net rise < 2.0 C
  bool update(bool heatingEnabled, float spC, float tempC, float pwmPct, uint32_t nowMs) {
    if (!heatingEnabled || (spC - tempC) <= RUNAWAY_ERR_C || pwmPct < RUNAWAY_MIN_PWM_PCT) {
      monitoring_ = false;
      return false;
    }

    if (!monitoring_) {
      monitoring_ = true;
      startMs_ = nowMs;
      startTempC_ = tempC;
      return false;
    }

    if ((tempC - startTempC_) >= RUNAWAY_MIN_RISE_C) {
      startMs_ = nowMs;
      startTempC_ = tempC;
      return false;
    }

    if ((nowMs - startMs_) >= RUNAWAY_WINDOW_MS) {
      return true;
    }
    return false;
  }

 private:
  bool     monitoring_;
  uint32_t startMs_;
  float    startTempC_;
};

}  // namespace prod
