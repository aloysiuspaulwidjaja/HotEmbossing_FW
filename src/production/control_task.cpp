#include "control_task.h"

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <HX711.h>
#include <ctype.h>
#include <esp_task_wdt.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config_prod.h"
#include "filters.h"
#include "history_log.h"
#include "hw_config.h"
#include "thermal_pid.h"
#include "thermistor.h"

namespace prod {

HistoryRingBuffer g_history;

namespace {

enum HomeSubState : uint8_t {
  HOME_FAST_SEEK = 0,
  HOME_BACKOFF_INITIAL,
  HOME_SLOW_SEEK,
  HOME_FINAL_BACKOFF
};

enum PeelSubState : uint8_t {
  PEEL_SLOW_RELEASE = 0,
  PEEL_FAST_HOME
};

enum JogState : uint8_t {
  JOG_NONE = 0,
  JOG_UP,
  JOG_DOWN
};

enum FaultRetractMode : uint8_t {
  RETRACT_NONE = 0,
  RETRACT_5MM,
  RETRACT_HOME
};

// FreeRTOS critical section mux for HX711
portMUX_TYPE s_hxMux = portMUX_INITIALIZER_UNLOCKED;

// Hardware objects exclusively owned by Core 1
FastAccelStepperEngine s_engine;
FastAccelStepper*      s_stepper = nullptr;
HX711                  s_scale;
ThermistorChannel      s_ntcTop(PIN_NTC_TOP, BETA_TOP);
ThermistorChannel      s_ntcBot(PIN_NTC_BOT, BETA_BOT);

// Thermal PID & Runaway Guards
ThermalPid          s_pidTop(TOP_PID_KP, TOP_PID_KI, TOP_PID_KD);
ThermalPid          s_pidBot(BOT_PID_KP, BOT_PID_KI, BOT_PID_KD);
ThermalRunawayGuard s_runawayTop;
ThermalRunawayGuard s_runawayBot;

// Force Filters & 10 s Sliding-Window Linear Regression
Median3Filter          s_forceMed3;
EmaFilter              s_forceEma(FORCE_EMA_ALPHA);
SlidingRegression<128> s_regPos(REGRESSION_WINDOW_S);
SlidingRegression<128> s_regForce(REGRESSION_WINDOW_S);

// Core FSM & Process State
FsmState  s_state = STATE_IDLE;
FaultCode s_faultCode = FAULT_NONE;
char      s_statusMsg[96] = "Ready (IDLE)";
Recipe    s_recipe = makeDefaultRecipe();

bool     s_cycleActive = false;
bool     s_manualPreheat = false;
bool     s_fanOn = false;
bool     s_isHomed = false;
float    s_pwmTopPct = 0.0f;
float    s_pwmBotPct = 0.0f;

uint32_t s_stateEnterMs = 0;
uint32_t s_cycleStartMs = 0;
uint32_t s_cycleId = 0;
uint32_t s_recipeRev = 1;
uint32_t s_manualPreheatStartMs = 0;
bool     s_logFrozen = false;
uint32_t s_lastHistoryMs = 0;

// Homing substates
HomeSubState s_homeSub = HOME_FAST_SEEK;
bool         s_homeMoveIssued = false;
bool         s_homeStopTrig = false;

// Preheat stability timer
bool     s_preheatStableActive = false;
uint32_t s_preheatStableStartMs = 0;

// Non-blocking Tare state (used by AUTO_TARE and Manual Tare)
bool     s_manualTareBusy = false;
bool     s_autoTareActive = false;
int64_t  s_tareSum = 0;
uint8_t  s_tareCount = 0;
uint32_t s_tareStartMs = 0;
uint32_t s_tareLastSampleMs = 0;

// HX711 state & boot zero reference (for pre-tare overload check)
long     s_hxOffset = 0;
long     s_bootHxZero = 0;
int64_t  s_bootHxZeroSum = 0;
uint8_t  s_bootHxZeroCount = 0;
bool     s_bootHxZeroValid = false;
long     s_lastHxRaw = 0;
bool     s_hxEverReady = false;
bool     s_hxReadyLive = false;
uint32_t s_lastHxReadyMs = 0;
float    s_forceMedianN = 0.0f;
float    s_forceEmaN = 0.0f;
uint8_t  s_overloadConsec = 0;
uint8_t  s_holdOutOfBandConsec = 0;
int8_t   s_holdOutOfBandDir = 0;
uint16_t s_hxSampleCounter = 0;
uint16_t s_hxRateHz = 0;
uint32_t s_hxRateWindowMs = 0;
bool     s_doneCooldownActive = false;

// Overload / collision auto-retract state
FaultRetractMode s_faultRetractMode = RETRACT_NONE;
bool             s_overloadRetractPending = false;
bool             s_overloadRetractMoving = false;

// Touchdown collision guard timer
uint32_t s_touchdownMs = 0;

// Emboss stiffness-adaptive P-velocity control & stress relax tracking
float    s_kEff = EMBOSS_KEFF_INIT;
float    s_kpForce = 1.0f / (EMBOSS_KEFF_INIT * EMBOSS_TAU_DES_S);
bool     s_stiffF1Captured = false;
bool     s_stiffLocked = false;
float    s_stiffF1 = 0.0f;
float    s_stiffX1 = 0.0f;
bool     s_embossHoldActive = false;
uint32_t s_embossHoldStartMs = 0;
bool     s_adaptStableActive = false;
uint32_t s_adaptStableStartMs = 0;

// Peel substates
PeelSubState s_peelSub = PEEL_SLOW_RELEASE;
float        s_peelStartPosMm = 0.0f;
bool         s_peelMoveIssued = false;

// Manual jog tracking (IDLE only)
JogState s_jogState = JOG_NONE;

// Tapered motion direction tracking (avoids FastAccelStepper reversal ignore)
int8_t   s_driveDir = 0;
uint32_t s_driveHz = 0;

// Timers
uint32_t s_lastThermMs = 0;
uint32_t s_lastPidMs = 0;
uint32_t s_lastRegPosMs = 0;
uint32_t s_lastTelemMs = 0;
uint32_t s_lastSerialCsvMs = 0;
bool     s_telemDirty = true;

// Serial CLI buffer (Core 1 only)
constexpr size_t CLI_BUF_LEN = 64;
char   s_cliBuf[CLI_BUF_LEN];
size_t s_cliLen = 0;

// =============================================================================
// Low-Level Hardware Helpers (Core 1 only)
// =============================================================================
inline bool isTopLimitTriggered() {
  return digitalRead(PIN_LIMIT_TOP) == LIMIT_TRIGGER_STATE;
}

inline bool isTopHeaterEnabled() {
  return s_recipe.heaterMode != HEATER_BOT_ONLY;
}

inline bool isBotHeaterEnabled() {
  return s_recipe.heaterMode != HEATER_TOP_ONLY;
}

inline bool anyEnabledPlatenAboveCooldown() {
  return (isTopHeaterEnabled() && s_ntcTop.tempC() > DONE_FAN_COOLDOWN_C) ||
         (isBotHeaterEnabled() && s_ntcBot.tempC() > DONE_FAN_COOLDOWN_C);
}

inline bool isHxCalibrated() {
  return (HX711_CAL_FACTOR_N != 0.0f);
}

inline float currentPosMm() {
  if (s_stepper == nullptr) return 0.0f;
  return static_cast<float>(s_stepper->getCurrentPosition()) / STEPS_PER_MM;
}

inline void setStatusMsg(const char* msg) {
  strncpy(s_statusMsg, msg, sizeof(s_statusMsg) - 1);
  s_statusMsg[sizeof(s_statusMsg) - 1] = '\0';
  s_telemDirty = true;
}

void setFan(bool on) {
  s_fanOn = on;
  digitalWrite(PIN_COOLING_FAN, on ? HIGH : LOW);
  s_telemDirty = true;
}

void setHeatersRaw(float topPct, float botPct) {
  s_pwmTopPct = clampF(topPct, 0.0f, 100.0f);
  s_pwmBotPct = clampF(botPct, 0.0f, 100.0f);
  ledcWrite(LEDC_CH_TOP, dutyPctToLedc(s_pwmTopPct));
  ledcWrite(LEDC_CH_BOT, dutyPctToLedc(s_pwmBotPct));
}

void killHeaters() {
  setHeatersRaw(0.0f, 0.0f);
  s_runawayTop.reset();
  s_runawayBot.reset();
  s_pidTop.clearInit();
  s_pidBot.clearInit();
}

void stopMotionImmediate() {
  if (s_stepper != nullptr) {
    s_stepper->forceStop();
  }
  s_jogState = JOG_NONE;
  s_driveDir = 0;
  s_driveHz = 0;
}

void stopMotionSmooth() {
  if (s_stepper != nullptr && s_stepper->isRunning()) {
    s_stepper->stopMove();
  }
  s_driveDir = 0;
  s_driveHz = 0;
}

void resetDriveTracking() {
  s_driveDir = 0;
  s_driveHz = 0;
}

void printCsvHeader() {
  Serial.println(F("time_s,state,top_C,bot_C,pwm_top,pwm_bot,force_N,pos_mm,dxdt,dFdt"));
}

bool isHeatingState(FsmState s) {
  if (s == STATE_PREHEAT || s == STATE_AUTO_TARE || s == STATE_APPROACH ||
      s == STATE_SOAK || s == STATE_EMBOSS || s == STATE_STRESS_RELAX) {
    return true;
  }
  if (s == STATE_IDLE && s_manualPreheat) {
    return true;
  }
  return false;
}

bool isHxWatchdogActive(FsmState s) {
  return (s == STATE_APPROACH || s == STATE_SOAK ||
          s == STATE_EMBOSS || s == STATE_STRESS_RELAX ||
          (s == STATE_COOLING && s_recipe.coolingMode == COOL_HOLD_PACKING));
}

// Direction-reversal-safe velocity drive for force control loops
void driveTaperedForce(int8_t desiredDir, float speedMmS) {
  if (s_stepper == nullptr) return;

  if (desiredDir == 0 || speedMmS <= 0.0f) {
    stopMotionSmooth();
    return;
  }

  // Enforce hard travel & top-limit guards
  const float posMm = currentPosMm();
  if (desiredDir > 0 && posMm >= MAX_TRAVEL_MM) {
    stopMotionImmediate();
    return;
  }
  if (desiredDir < 0 && isTopLimitTriggered()) {
    stopMotionImmediate();
    return;
  }

  const uint32_t targetHz = mmPerSecToHz(speedMmS);
  const bool running = s_stepper->isRunning();

  if (running) {
    if (s_driveDir != 0 && s_driveDir != desiredDir) {
      // Wait for current direction to decelerate to stop before reversing
      s_stepper->stopMove();
      return;
    }
    if (s_driveDir == desiredDir) {
      if (targetHz != s_driveHz) {
        s_stepper->setSpeedInHz(targetHz);
        s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
        s_stepper->applySpeedAcceleration();
        s_driveHz = targetHz;
      }
      return;
    }
    // Running without tracked direction -> stop first
    s_stepper->stopMove();
    return;
  }

  const int32_t targetSteps = (desiredDir > 0) ? mmToSteps(MAX_TRAVEL_MM) : 0L;
  const int32_t curSteps = s_stepper->getCurrentPosition();
  if ((desiredDir > 0 && targetSteps <= curSteps) ||
      (desiredDir < 0 && targetSteps >= curSteps)) {
    resetDriveTracking();
    return;
  }

  s_stepper->setSpeedInHz(targetHz);
  s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
  if (s_stepper->moveTo(targetSteps) == MOVE_OK) {
    s_driveDir = desiredDir;
    s_driveHz = targetHz;
  }
}

void enterState(FsmState next, uint32_t now, const char* msg) {
  s_state = next;
  s_stateEnterMs = now;
  s_telemDirty = true;
  if (msg != nullptr) {
    setStatusMsg(msg);
  }

  switch (next) {
    case STATE_IDLE:
      s_cycleActive = false;
      s_autoTareActive = false;
      s_jogState = JOG_NONE;
      s_pidTop.clearInit();
      s_pidBot.clearInit();
      s_runawayTop.reset();
      s_runawayBot.reset();
      resetDriveTracking();
      break;

    case STATE_HOMING:
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      s_homeMoveIssued = false;
      s_homeStopTrig = false;
      s_homeSub = isTopLimitTriggered() ? HOME_BACKOFF_INITIAL : HOME_FAST_SEEK;
      break;

    case STATE_PREHEAT:
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      s_preheatStableActive = false;
      s_preheatStableStartMs = 0;
      setFan(false);
      s_pidTop.reset(s_ntcTop.tempC());
      s_pidBot.reset(s_ntcBot.tempC());
      s_runawayTop.reset();
      s_runawayBot.reset();
      break;

    case STATE_AUTO_TARE:
      s_autoTareActive = true;
      s_manualTareBusy = false;
      s_tareSum = 0;
      s_tareCount = 0;
      s_tareStartMs = now;
      s_tareLastSampleMs = now;
      stopMotionSmooth();
      break;

    case STATE_APPROACH:
      s_autoTareActive = false;
      resetDriveTracking();
      if (s_stepper != nullptr && currentPosMm() < MAX_TRAVEL_MM) {
        s_stepper->setSpeedInHz(mmPerSecToHz(APPROACH_SPEED_MM_S));
        s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
        s_stepper->moveTo(mmToSteps(MAX_TRAVEL_MM));
        s_driveDir = 1;
        s_driveHz = mmPerSecToHz(APPROACH_SPEED_MM_S);
      }
      break;

    case STATE_SOAK:
      resetDriveTracking();
      stopMotionSmooth();
      break;

    case STATE_EMBOSS:
      // Clear 10 s regression ring buffers strictly on entry
      s_regPos.clear();
      s_regForce.clear();
      // Reset stiffness-adaptive P-velocity controller to conservative initial guess
      s_kEff = EMBOSS_KEFF_INIT;
      s_kpForce = 1.0f / (EMBOSS_KEFF_INIT * EMBOSS_TAU_DES_S);
      s_stiffF1Captured = false;
      s_stiffLocked = false;
      s_stiffF1 = 0.0f;
      s_stiffX1 = 0.0f;
      g_history.updateStiffnessMeta(s_kEff, s_kpForce);
      s_embossHoldActive = false;
      s_embossHoldStartMs = 0;
      s_holdOutOfBandConsec = 0;
      s_holdOutOfBandDir = 0;
      s_adaptStableActive = false;
      s_adaptStableStartMs = 0;
      resetDriveTracking();
      break;

    case STATE_STRESS_RELAX:
      // Clear 10 s regression ring buffers strictly on entry
      s_regPos.clear();
      s_regForce.clear();
      s_adaptStableActive = false;
      s_adaptStableStartMs = 0;
      stopMotionSmooth();
      break;

    case STATE_COOLING:
      killHeaters();
      setFan(true);
      stopMotionSmooth();
      break;

    case STATE_DEMOLD_PEEL:
      killHeaters();
      setFan(true);
      s_peelSub = PEEL_SLOW_RELEASE;
      s_peelStartPosMm = currentPosMm();
      s_peelMoveIssued = false;
      stopMotionSmooth();
      break;

    case STATE_DONE: {
      killHeaters();
      const bool needCool = anyEnabledPlatenAboveCooldown();
      s_doneCooldownActive = needCool;
      setFan(needCool);
      stopMotionSmooth();
      s_cycleActive = false;
      break;
    }

    case STATE_FAULT:
      s_cycleActive = false;
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      s_autoTareActive = false;
      s_manualTareBusy = false;
      killHeaters();
      break;

    default:
      break;
  }
}

void enterFault(FaultCode code, const char* msg, uint32_t now, bool turnFanOn,
                FaultRetractMode retractMode = RETRACT_NONE) {
  // Always kill heaters immediately
  killHeaters();
  stopMotionImmediate();
  s_manualPreheat = false;
  s_manualPreheatStartMs = 0;
  s_autoTareActive = false;
  s_manualTareBusy = false;
  s_cycleActive = false;

  if (turnFanOn) {
    setFan(true);
  }

  s_faultCode = code;
  s_faultRetractMode = retractMode;
  s_overloadRetractPending = (retractMode != RETRACT_NONE);
  s_overloadRetractMoving = false;

  if (s_state != STATE_FAULT) {
    Serial.printf("[FAULT] %s: %s\n", faultCodeToStr(code), msg);
  }
  enterState(STATE_FAULT, now, msg);
}

void triggerManualEstop(uint32_t now) {
  // ISO 13850 Manual E-STOP: kill heaters, fan OFF, freeze stepper in place (zero auto motion)
  killHeaters();
  setFan(false);
  stopMotionImmediate();
  s_faultRetractMode = RETRACT_NONE;
  s_overloadRetractPending = false;
  s_overloadRetractMoving = false;
  s_manualPreheat = false;
  s_manualPreheatStartMs = 0;
  s_autoTareActive = false;
  s_manualTareBusy = false;
  s_cycleActive = false;
  s_faultCode = FAULT_MANUAL_ESTOP;
  Serial.println(F("[ESTOP] Manual E-STOP: heaters OFF, fan OFF, stepper frozen."));
  enterState(STATE_FAULT, now, "Manual E-STOP activated (stepper frozen)");
}

// =============================================================================
// HX711 Non-Blocking Guarded Polling
// =============================================================================
void pollHx711(uint32_t now) {
  if (now - s_hxRateWindowMs >= 1000UL) {
    s_hxRateHz = s_hxSampleCounter;
    s_hxSampleCounter = 0;
    s_hxRateWindowMs = now;
  }

  const bool readyOutside = s_scale.is_ready();
  if (!readyOutside) {
    if (now - s_lastHxReadyMs > HX711_WATCHDOG_MS) {
      s_hxReadyLive = false;
    }
    return;
  }

  // Guard 24-bit + gain shift-out against ESP32 Wi-Fi interrupt preemption
  // so SCK never stays HIGH > 60 us (which would put HX711 into power-down)
  bool gotSample = false;
  long rawSample = 0;

  portENTER_CRITICAL(&s_hxMux);
  if (s_scale.is_ready()) {
    rawSample = s_scale.read();
    gotSample = true;
  }
  portEXIT_CRITICAL(&s_hxMux);

  if (!gotSample) {
    return;
  }

  s_hxEverReady = true;
  s_hxReadyLive = true;
  s_lastHxReadyMs = now;
  s_lastHxRaw = rawSample;
  ++s_hxSampleCounter;

  // Capture unloaded boot zero baseline from first 5 ready HX711 samples
  if (!s_bootHxZeroValid && !s_autoTareActive && !s_manualTareBusy) {
    s_bootHxZeroSum += static_cast<int64_t>(rawSample);
    ++s_bootHxZeroCount;
    if (s_bootHxZeroCount >= BOOT_ZERO_SAMPLES) {
      s_bootHxZero = static_cast<long>(s_bootHxZeroSum / static_cast<int64_t>(BOOT_ZERO_SAMPLES));
      s_bootHxZeroValid = true;
      s_hxOffset = s_bootHxZero;
      s_forceMed3.reset();
      s_forceEma.reset();
      s_forceMedianN = 0.0f;
      s_forceEmaN = 0.0f;
      Serial.printf("[HX711] Boot zero captured (%u samples): %ld\n",
                    static_cast<unsigned>(BOOT_ZERO_SAMPLES), s_bootHxZero);
    }
  }

  // Handle asynchronous 10-sample tare accumulation (AUTO_TARE or Manual Tare)
  if (s_autoTareActive || s_manualTareBusy) {
    s_tareLastSampleMs = now;
    s_tareSum += static_cast<int64_t>(rawSample);
    ++s_tareCount;
    if (s_tareCount >= AUTO_TARE_SAMPLES) {
      const long avgRaw = static_cast<long>(s_tareSum / static_cast<int64_t>(AUTO_TARE_SAMPLES));

      // Pre-tare overload guard during AUTO_TARE (reject > 100 N deviation from boot zero)
      if (s_autoTareActive && isHxCalibrated() && s_bootHxZeroValid) {
        const float preTareN = fabsf(static_cast<float>(avgRaw - s_bootHxZero) / HX711_CAL_FACTOR_N);
        if (preTareN > PRE_TARE_MAX_FORCE_N) {
          s_autoTareActive = false;
          enterFault(FAULT_PRE_TARE_LOAD, "Platen loaded during tare", now, false);
          return;
        }
      }

      s_hxOffset = avgRaw;
      s_forceMed3.reset();
      s_forceEma.reset();
      s_forceMedianN = 0.0f;
      s_forceEmaN = 0.0f;
      s_overloadConsec = 0;
      s_regPos.clear();
      s_regForce.clear();

      if (s_autoTareActive) {
        s_autoTareActive = false;
        Serial.printf("[TARE] AUTO_TARE complete. Offset=%ld\n", s_hxOffset);
        enterState(STATE_APPROACH, now, "Approaching mold at 1.0 mm/s (target 10 N)");
      } else {
        s_manualTareBusy = false;
        Serial.printf("[TARE] Manual tare complete. Offset=%ld\n", s_hxOffset);
        setStatusMsg("Manual tare complete");
      }
    }
    return;
  }

  const long hxDelta = rawSample - s_hxOffset;
  const float forceRawN = isHxCalibrated()
                              ? (static_cast<float>(hxDelta) / HX711_CAL_FACTOR_N)
                              : 0.0f;

  // Fast path: 3-sample median ONLY for 50 N contact & signed overload
  s_forceMedianN = s_forceMed3.push(forceRawN);

  // Display & dF/dt path: EMA (alpha = 0.2) on top of median
  s_forceEmaN = s_forceEma.update(s_forceMedianN);

  // Debounce hold corrections during EMBOSS hold (require 5 consecutive out-of-band samples)
  if (s_state == STATE_EMBOSS && s_embossHoldActive) {
    const float err = s_recipe.targetForceN - s_forceMedianN;
    if (err > EMBOSS_DEADBAND_N || err < EMBOSS_RELIEF_ERR_N) {
      const int8_t dir = (err > 0.0f) ? 1 : -1;
      if (dir == s_holdOutOfBandDir) {
        if (s_holdOutOfBandConsec < 255) {
          ++s_holdOutOfBandConsec;
        }
      } else {
        s_holdOutOfBandDir = dir;
        s_holdOutOfBandConsec = 1;
      }
    } else {
      s_holdOutOfBandConsec = 0;
      s_holdOutOfBandDir = 0;
    }
  } else {
    s_holdOutOfBandConsec = 0;
    s_holdOutOfBandDir = 0;
  }

  // Signed Overload Guard: FORCE_OVERLOAD_CONSEC consecutive median samples > 1960 N
  // (Negative stiction tension during DEMOLD_PEEL never triggers overload)
  if (isHxCalibrated() && s_state != STATE_FAULT) {
    if (s_forceMedianN > FORCE_OVERLOAD_N) {
      if (s_overloadConsec < 255) {
        ++s_overloadConsec;
      }
      if (s_overloadConsec >= FORCE_OVERLOAD_CONSEC) {
        enterFault(FAULT_FORCE_OVERLOAD,
                   "Force overload (>1960 N x5) — heaters OFF, auto-retracting 5 mm UP",
                   now, false, RETRACT_5MM);
      }
    } else {
      s_overloadConsec = 0;
    }
  }
}

// =============================================================================
// Command Handling (Core 0 Queue + USB Serial)
// =============================================================================
void handleCommand(const ControlCommand& cmd, uint32_t now) {
  switch (cmd.type) {
    case CMD_ESTOP:
      triggerManualEstop(now);
      break;

    case CMD_CLEAR_FAULT: {
      if (s_state != STATE_FAULT) {
        setStatusMsg("Not in FAULT state");
        return;
      }
      if (s_overloadRetractPending) {
        setStatusMsg("Waiting for overload retract to finish");
        return;
      }
      const bool topOk = s_ntcTop.update();
      const bool botOk = s_ntcBot.update();
      if (!topOk || !botOk) {
        setStatusMsg("Cannot clear fault: thermistor sensor error");
        return;
      }
      const float tTop = s_ntcTop.tempC();
      const float tBot = s_ntcBot.tempC();
      if (isnan(tTop) || isinf(tTop) || isnan(tBot) || isinf(tBot)) {
        setStatusMsg("Cannot clear fault: thermistor math fault");
        return;
      }
      if (tTop >= CLEAR_FAULT_MAX_TEMP_C || tBot >= CLEAR_FAULT_MAX_TEMP_C) {
        setStatusMsg("Cannot clear fault: platen temp >= 160 C");
        return;
      }
      if (isHxCalibrated() && s_forceMedianN > FORCE_OVERLOAD_N) {
        setStatusMsg("Cannot clear fault: force still > 1960 N");
        return;
      }
      s_faultCode = FAULT_NONE;
      s_overloadConsec = 0;
      s_pidTop.clearInit();
      s_pidBot.clearInit();
      s_runawayTop.reset();
      s_runawayBot.reset();
      enterState(STATE_IDLE, now, "Fault cleared — IDLE");
      break;
    }

    case CMD_SET_RECIPE: {
      if (s_state != STATE_IDLE && s_state != STATE_DONE) {
        setStatusMsg("Recipe can only be edited in IDLE or DONE");
        return;
      }
      Recipe next = cmd.recipe;
      sanitizeRecipe(next);
      s_recipe = next;
      // Always reset PID integral/derivative state on recipe save or heaterMode change
      s_pidTop.clearInit();
      s_pidBot.clearInit();
      s_runawayTop.reset();
      s_runawayBot.reset();
      if (s_state == STATE_IDLE && s_manualPreheat) {
        const float nextTop = isTopHeaterEnabled() ? s_pwmTopPct : 0.0f;
        const float nextBot = isBotHeaterEnabled() ? s_pwmBotPct : 0.0f;
        setHeatersRaw(nextTop, nextBot);
      }
      g_history.updateRecipeMeta(s_recipe);
      ++s_recipeRev;
      setStatusMsg("Recipe saved & echoed");
      break;
    }

    case CMD_START_CYCLE: {
      if (s_state != STATE_IDLE && s_state != STATE_DONE) {
        setStatusMsg("Cannot start: machine not in IDLE/DONE");
        return;
      }
      if (!isHxCalibrated()) {
        setStatusMsg("BLOCKED: HX711_CAL_FACTOR_N is 0.0 (uncalibrated)");
        Serial.println(F("[BLOCK] Cycle start rejected: HX711_CAL_FACTOR_N == 0.0f"));
        return;
      }
      if (s_stepper == nullptr) {
        enterFault(FAULT_STEPPER_INIT, "Stepper driver not initialized", now, false);
        return;
      }
      if (s_ntcTop.isFault() || s_ntcBot.isFault()) {
        enterFault(FAULT_THERM_SENSOR, "Thermistor fault prevents cycle start", now, false);
        return;
      }
      Recipe next = cmd.recipe;
      sanitizeRecipe(next);
      s_recipe = next;
      ++s_recipeRev;
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      s_manualTareBusy = false;
      s_pidTop.clearInit();
      s_pidBot.clearInit();
      s_runawayTop.reset();
      s_runawayBot.reset();
      s_cycleActive = true;
      s_cycleStartMs = now;
      ++s_cycleId;
      s_overloadConsec = 0;
      // Reset single-source-of-truth RAM log clock (t = 0.0) and increment logGen
      g_history.clear(now, s_recipe);
      s_logFrozen = false;
      s_lastHistoryMs = 0;
      printCsvHeader();
      enterState(STATE_HOMING, now, "Cycle started — homing to top limit");
      break;
    }

    case CMD_CLEAR_LOG:
      if (s_state != STATE_IDLE && s_state != STATE_DONE && s_state != STATE_FAULT) {
        setStatusMsg("Clear Log only allowed in IDLE, DONE, or FAULT");
        return;
      }
      g_history.clear(now, s_recipe);
      s_logFrozen = false;
      s_lastHistoryMs = 0;
      setStatusMsg("ESP32 RAM log cleared (t = 0.0 s)");
      break;

    case CMD_ACK_DONE:
      if (s_state == STATE_DONE) {
        enterState(STATE_IDLE, now, "Returned to IDLE");
      }
      break;

    case CMD_HOME:
      if (s_state != STATE_IDLE || (s_stepper != nullptr && s_stepper->isRunning())) {
        setStatusMsg("HOME only allowed in IDLE when stopped");
        return;
      }
      if (s_stepper == nullptr) {
        enterFault(FAULT_STEPPER_INIT, "Stepper driver not initialized", now, false);
        return;
      }
      s_cycleActive = false;
      enterState(STATE_HOMING, now, "Manual homing started");
      break;

    case CMD_PREHEAT_ONLY:
      if (s_state != STATE_IDLE) {
        setStatusMsg("Preheat Only available in IDLE");
        return;
      }
      if (s_ntcTop.isFault() || s_ntcBot.isFault()) {
        setStatusMsg("Cannot preheat: thermistor fault");
        return;
      }
      s_manualPreheat = true;
      s_manualPreheatStartMs = now;
      setFan(false);
      s_pidTop.reset(s_ntcTop.tempC());
      s_pidBot.reset(s_ntcBot.tempC());
      s_runawayTop.reset();
      s_runawayBot.reset();
      setStatusMsg("Manual preheat active (PID to recipe temp)");
      break;

    case CMD_STOP_HEATERS:
      if (s_state != STATE_IDLE) {
        setStatusMsg("Stop Heaters only allowed in IDLE (use E-STOP during cycle)");
        return;
      }
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      killHeaters();
      setStatusMsg("Heaters stopped (0%)");
      break;

    case CMD_SET_FAN:
      if (s_state != STATE_IDLE && s_state != STATE_DONE) {
        setStatusMsg("Manual fan toggle only allowed in IDLE or DONE");
        return;
      }
      s_doneCooldownActive = false;
      setFan(cmd.argBool);
      setStatusMsg(cmd.argBool ? "Cooling fan ON" : "Cooling fan OFF");
      break;

    case CMD_MANUAL_TARE:
      if (s_state != STATE_IDLE && s_state != STATE_PREHEAT) {
        setStatusMsg("Manual Tare only allowed in IDLE or PREHEAT");
        return;
      }
      if (s_stepper != nullptr && s_stepper->isRunning()) {
        setStatusMsg("Manual Tare blocked while stepper moving");
        return;
      }
      if (s_autoTareActive || s_manualTareBusy) {
        return;
      }
      s_manualTareBusy = true;
      s_tareSum = 0;
      s_tareCount = 0;
      s_tareStartMs = now;
      s_tareLastSampleMs = now;
      setStatusMsg("Manual tare: collecting 10 HX711 samples...");
      break;

    case CMD_JOG: {
      if (s_state != STATE_IDLE) {
        setStatusMsg("Manual jog only allowed in IDLE");
        return;
      }
      if (s_stepper == nullptr || s_stepper->isRunning()) {
        setStatusMsg("Stepper busy or unavailable");
        return;
      }
      const float distMm = cmd.argFloat;
      if (!isfinite(distMm) || fabsf(distMm) < 0.01f || fabsf(distMm) > 20.0f) {
        setStatusMsg("Invalid jog distance");
        return;
      }
      const bool moveDown = (distMm > 0.0f);
      const float absMm = fabsf(distMm);
      const float curMm = currentPosMm();

      if (!moveDown && isTopLimitTriggered()) {
        setStatusMsg("Blocked: top limit switch active");
        return;
      }
      if (moveDown) {
        if (curMm + absMm > MAX_TRAVEL_MM) {
          setStatusMsg("Blocked: jog would exceed MAX_TRAVEL_MM (70 mm)");
          return;
        }
        if (isHxCalibrated() && s_forceMedianN >= FORCE_IDLE_JOG_STOP_N) {
          setStatusMsg("Blocked: force >= 100 N contact guard");
          return;
        }
      }

      const float spdMmS = (!moveDown || absMm >= 4.0f) ? JOG_SPEED_FAST_MM_S : JOG_SPEED_MED_DOWN_MM_S;
      const int32_t deltaSteps = mmToSteps(absMm) * (moveDown ? 1L : -1L);
      s_stepper->setSpeedInHz(mmPerSecToHz(spdMmS));
      s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
      if (s_stepper->move(deltaSteps) == MOVE_OK) {
        s_jogState = moveDown ? JOG_DOWN : JOG_UP;
        char msg[64];
        snprintf(msg, sizeof(msg), "Jogging %s %.2f mm", moveDown ? "DOWN" : "UP", absMm);
        setStatusMsg(msg);
      } else {
        setStatusMsg("Jog move() rejected by stepper driver");
      }
      break;
    }

    case CMD_NONE:
    default:
      break;
  }
}

void drainCommandQueue(uint32_t now) {
  if (g_cmdQueue == nullptr) return;
  ControlCommand cmd{};
  while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
    handleCommand(cmd, now);
  }
}

void pollSerialCli(uint32_t now) {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (s_cliLen > 0) {
        s_cliBuf[s_cliLen] = '\0';
        s_cliLen = 0;

        char upper[CLI_BUF_LEN];
        size_t i = 0;
        while (s_cliBuf[i] != '\0' && i < CLI_BUF_LEN - 1) {
          upper[i] = static_cast<char>(toupper(static_cast<unsigned char>(s_cliBuf[i])));
          ++i;
        }
        upper[i] = '\0';

        // Trim leading/trailing whitespace
        char* p = upper;
        while (*p != '\0' && isspace(static_cast<unsigned char>(*p))) ++p;
        size_t n = strlen(p);
        while (n > 0 && isspace(static_cast<unsigned char>(p[n - 1]))) p[--n] = '\0';

        if (strcmp(p, "X") == 0 || strcmp(p, "!") == 0 || strcmp(p, "STOP") == 0) {
          triggerManualEstop(now);
        } else if (strcmp(p, "RESET") == 0) {
          ControlCommand cmd{};
          cmd.type = CMD_CLEAR_FAULT;
          handleCommand(cmd, now);
        } else if (strcmp(p, "STATUS") == 0 || strcmp(p, "?") == 0) {
          Serial.printf("[STATUS] state=%s fault=%s top=%.2fC bot=%.2fC pwm=%.1f/%.1f%% F=%.1fN pos=%.3fmm dxdt=%.5f dFdt=%.3f homed=%d lim=%d hx_hz=%u\n",
                        fsmStateToStr(s_state), faultCodeToStr(s_faultCode),
                        s_ntcTop.tempC(), s_ntcBot.tempC(), s_pwmTopPct, s_pwmBotPct,
                        s_forceEmaN, currentPosMm(), s_regPos.slope(), s_regForce.slope(),
                        s_isHomed ? 1 : 0, isTopLimitTriggered() ? 1 : 0,
                        static_cast<unsigned>(s_hxRateHz));
        }
      }
    } else if (s_cliLen < CLI_BUF_LEN - 1) {
      s_cliBuf[s_cliLen++] = c;
    } else {
      s_cliLen = 0;
    }
  }
}

// =============================================================================
// Safety-First Interlocks (Always run BEFORE PID & stepper actuation)
// =============================================================================
void runSafetyInterlocks(uint32_t now) {
  // 1. Thermistor open/short, NaN/Inf math guard, and hard over-temp on BOTH platens
  if (now - s_lastThermMs >= THERM_SAMPLE_INTERVAL_MS) {
    s_lastThermMs = now;
    const bool topOk = s_ntcTop.update();
    const bool botOk = s_ntcBot.update();

    if (!topOk || !botOk) {
      if (s_state != STATE_FAULT || s_faultCode != FAULT_THERM_SENSOR) {
        enterFault(FAULT_THERM_SENSOR,
                   "Thermistor open/short (<100 mV or >3050 mV)",
                   now, false);
      }
      return;
    }

    const float tTop = s_ntcTop.tempC();
    const float tBot = s_ntcBot.tempC();
    if (isnan(tTop) || isinf(tTop) || isnan(tBot) || isinf(tBot)) {
      if (s_state != STATE_FAULT || s_faultCode != FAULT_THERM_MATH) {
        enterFault(FAULT_THERM_MATH, "Thermistor math fault", now, false);
      }
      return;
    }

    if (tTop >= TEMP_OVERTEMP_C || tBot >= TEMP_OVERTEMP_C) {
      if (s_state != STATE_FAULT || s_faultCode != FAULT_OVERTEMP) {
        enterFault(FAULT_OVERTEMP,
                   "Hard over-temperature cutoff (>= 170.0 C)",
                   now, true);
      }
      return;
    }
  }

  // 2. Non-blocking tare stall timeout (> 1500 ms -> FAULT)
  if ((s_autoTareActive || s_manualTareBusy) &&
      (now - s_tareLastSampleMs > AUTO_TARE_TIMEOUT_MS)) {
    s_autoTareActive = false;
    s_manualTareBusy = false;
    enterFault(FAULT_HX711_TIMEOUT, "HX711 sensor timeout", now, false);
    return;
  }

  // 3. HX711 stale-read watchdog (> 1500 ms) during active pressing/control states
  if (isHxWatchdogActive(s_state)) {
    const bool stale = (!s_hxEverReady && (now - s_stateEnterMs > HX711_WATCHDOG_MS)) ||
                       (s_hxEverReady && (now - s_lastHxReadyMs > HX711_WATCHDOG_MS));
    if (stale) {
      enterFault(FAULT_HX711_TIMEOUT, "HX711 sensor timeout", now, false);
      return;
    }
  }

  // 4. Unconditional top-limit switch guard for upward moves (even when UNHOMED)
  if (s_stepper != nullptr && isTopLimitTriggered()) {
    if (s_jogState == JOG_UP || s_state == STATE_DEMOLD_PEEL ||
        s_driveDir < 0 || s_overloadRetractMoving) {
      stopMotionImmediate();
      if (s_jogState == JOG_UP) {
        s_jogState = JOG_NONE;
        setStatusMsg("Top limit hit — UP jog halted");
      }
    }
  }
}

// =============================================================================
// 1.0 s Thermal PID & Runaway Guard (runs ONLY after safety checks pass)
// =============================================================================
void updateThermalPid(uint32_t now) {
  if (now - s_lastPidMs < PID_UPDATE_MS) return;

  const float dtSec = (s_lastPidMs == 0) ? 1.0f : static_cast<float>(now - s_lastPidMs) / 1000.0f;
  s_lastPidMs = now;

  // Never actuate heaters while faulted or with invalid/non-finite thermistors
  const float tTop = s_ntcTop.tempC();
  const float tBot = s_ntcBot.tempC();
  if (s_state == STATE_FAULT || s_ntcTop.isFault() || s_ntcBot.isFault() ||
      !isfinite(tTop) || !isfinite(tBot) ||
      tTop >= TEMP_OVERTEMP_C || tBot >= TEMP_OVERTEMP_C) {
    setHeatersRaw(0.0f, 0.0f);
    s_runawayTop.reset();
    s_runawayBot.reset();
    return;
  }

  if (isHeatingState(s_state)) {
    // 30-minute safety auto-shutoff for Manual Preheat in IDLE
    if (s_state == STATE_IDLE && s_manualPreheat &&
        (now - s_manualPreheatStartMs >= MANUAL_PREHEAT_TIMEOUT_MS)) {
      s_manualPreheat = false;
      s_manualPreheatStartMs = 0;
      killHeaters();
      setStatusMsg("Manual preheat timeout (30 min) — heaters OFF");
      return;
    }

    const float sp = s_recipe.embossTempC;
    const bool topEn = isTopHeaterEnabled();
    const bool botEn = isBotHeaterEnabled();

    float uTop = 0.0f;
    float uBot = 0.0f;

    if (topEn) {
      uTop = s_pidTop.compute(sp, tTop, dtSec);
    } else {
      s_pidTop.clearInit();
      s_runawayTop.reset();
    }

    if (botEn) {
      uBot = s_pidBot.compute(sp, tBot, dtSec);
    } else {
      s_pidBot.clearInit();
      s_runawayBot.reset();
    }

    setHeatersRaw(uTop, uBot);

    if (topEn && s_runawayTop.update(true, sp, tTop, uTop, now)) {
      enterFault(FAULT_THERMAL_RUNAWAY, "TOP platen thermal runaway guard tripped", now, false);
      return;
    }
    if (botEn && s_runawayBot.update(true, sp, tBot, uBot, now)) {
      enterFault(FAULT_THERMAL_RUNAWAY, "BOT platen thermal runaway guard tripped", now, false);
      return;
    }
  } else {
    setHeatersRaw(0.0f, 0.0f);
    s_runawayTop.reset();
    s_runawayBot.reset();
  }
}

// =============================================================================
// Force Control Helpers
// =============================================================================
void applyEmbossForceControl(float targetN) {
  const float err = targetN - s_forceMedianN;

  // Deadband: stepper silent within +/- 2.0 N
  if (fabsf(err) <= EMBOSS_DEADBAND_N) {
    driveTaperedForce(0, 0.0f);
    return;
  }

  // Unidirectional downward chase unless force exceeds target by > 10.0 N (err < -10.0 N)
  if (err < 0.0f && err >= EMBOSS_RELIEF_ERR_N) {
    driveTaperedForce(0, 0.0f);
    return;
  }

  // While holding in EMBOSS, ignore transient EMI glitches (< 5 consecutive out-of-band samples)
  if (s_state == STATE_EMBOSS && s_embossHoldActive &&
      s_holdOutOfBandConsec < FORCE_HOLD_DEBOUNCE_CONSEC) {
    driveTaperedForce(0, 0.0f);
    return;
  }

  if (err > EMBOSS_DEADBAND_N) {
    const float vCmd = clampF(s_kpForce * err, 0.0f, EMBOSS_VMAX_DOWN_MM_S);
    driveTaperedForce(1, vCmd);
  } else {
    // err < EMBOSS_RELIEF_ERR_N (-10.0 N): relieve upward
    const float vCmd = clampF(s_kpForce * fabsf(err), 0.0f, EMBOSS_VMAX_UP_MM_S);
    driveTaperedForce(-1, vCmd);
  }
}

// =============================================================================
// Finite State Machine Update (Core 1)
// =============================================================================
void updateFsm(uint32_t now) {
  switch (s_state) {
    case STATE_IDLE:
      if (s_stepper != nullptr && s_jogState != JOG_NONE) {
        if (s_jogState == JOG_UP && isTopLimitTriggered()) {
          stopMotionImmediate();
          setStatusMsg("Top limit hit — UP jog halted");
        } else if (s_jogState == JOG_DOWN) {
          if (currentPosMm() >= MAX_TRAVEL_MM) {
            stopMotionImmediate();
            setStatusMsg("MAX_TRAVEL_MM (70 mm) reached — DOWN jog halted");
          } else if (isHxCalibrated() && s_forceMedianN >= FORCE_IDLE_JOG_STOP_N) {
            stopMotionImmediate();
            setStatusMsg("100 N contact stop — DOWN jog halted");
          } else if (!s_stepper->isRunning()) {
            s_jogState = JOG_NONE;
            setStatusMsg("Jog complete");
          }
        } else if (!s_stepper->isRunning()) {
          s_jogState = JOG_NONE;
          setStatusMsg("Jog complete");
        }
      }
      break;

    case STATE_HOMING: {
      if (s_stepper == nullptr) {
        enterFault(FAULT_STEPPER_INIT, "Stepper lost during homing", now, false);
        break;
      }
      switch (s_homeSub) {
        case HOME_FAST_SEEK:
          if (!s_homeMoveIssued) {
            s_stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_FAST_MM_S));
            s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
            if (s_stepper->move(-mmToSteps(HOME_MAX_TRAVEL_MM)) == MOVE_OK) {
              s_homeMoveIssued = true;
            } else {
              enterFault(FAULT_HOMING_FAILED, "Homing fast seek move() failed", now, false);
            }
          } else {
            if (!s_homeStopTrig && isTopLimitTriggered()) {
              s_stepper->forceStop();
              s_homeStopTrig = true;
            }
            if (!s_stepper->isRunning()) {
              s_homeMoveIssued = false;
              if (s_homeStopTrig) {
                s_homeStopTrig = false;
                s_homeSub = HOME_BACKOFF_INITIAL;
              } else {
                enterFault(FAULT_HOMING_FAILED, "Top limit not found within HOME_MAX_TRAVEL_MM", now, false);
              }
            }
          }
          break;

        case HOME_BACKOFF_INITIAL:
          if (!s_homeMoveIssued) {
            if (!s_stepper->isRunning()) {
              s_stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_FAST_MM_S));
              s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
              if (s_stepper->move(mmToSteps(HOME_BACKOFF_MM)) == MOVE_OK) {
                s_homeMoveIssued = true;
              } else {
                enterFault(FAULT_HOMING_FAILED, "Homing backoff move() failed", now, false);
              }
            }
          } else if (!s_stepper->isRunning()) {
            s_homeMoveIssued = false;
            s_homeStopTrig = false;
            s_homeSub = HOME_SLOW_SEEK;
          }
          break;

        case HOME_SLOW_SEEK:
          if (!s_homeMoveIssued) {
            if (!s_stepper->isRunning()) {
              s_stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_SLOW_MM_S));
              s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
              if (s_stepper->move(-mmToSteps(HOME_SLOW_MAX_TRAVEL_MM)) == MOVE_OK) {
                s_homeMoveIssued = true;
              } else {
                enterFault(FAULT_HOMING_FAILED, "Homing slow seek move() failed", now, false);
              }
            }
          } else {
            if (!s_homeStopTrig && isTopLimitTriggered()) {
              s_stepper->forceStop();
              s_homeStopTrig = true;
            }
            if (!s_stepper->isRunning()) {
              s_homeMoveIssued = false;
              if (s_homeStopTrig) {
                s_homeStopTrig = false;
                s_homeSub = HOME_FINAL_BACKOFF;
              } else {
                enterFault(FAULT_HOMING_FAILED, "Slow re-touch missed top limit", now, false);
              }
            }
          }
          break;

        case HOME_FINAL_BACKOFF:
          if (!s_homeMoveIssued) {
            if (!s_stepper->isRunning()) {
              s_stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_FAST_MM_S));
              s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
              if (s_stepper->move(mmToSteps(HOME_BACKOFF_MM)) == MOVE_OK) {
                s_homeMoveIssued = true;
              } else {
                enterFault(FAULT_HOMING_FAILED, "Homing final backoff failed", now, false);
              }
            }
          } else if (!s_stepper->isRunning()) {
            s_homeMoveIssued = false;
            s_stepper->setCurrentPosition(0);
            s_isHomed = true;
            Serial.println(F("[HOME] Complete (after 2.0 mm backoff). pos = 0.000 mm."));
            if (s_cycleActive) {
              enterState(STATE_PREHEAT, now, "Preheating both platens to setpoint");
            } else {
              enterState(STATE_IDLE, now, "Homing complete — pos = 0.000 mm");
            }
          }
          break;
      }
      break;
    }

    case STATE_PREHEAT: {
      if (now - s_stateEnterMs >= PREHEAT_TIMEOUT_MS) {
        enterFault(FAULT_PREHEAT_TIMEOUT, "PREHEAT timeout (15 min)", now, false);
        break;
      }
      if (s_manualTareBusy) {
        // Hold stable while manual tare finishes
        break;
      }
      const bool topOk = !isTopHeaterEnabled() ||
                         (fabsf(s_recipe.embossTempC - s_ntcTop.tempC()) <= PREHEAT_STABLE_BAND_C);
      const bool botOk = !isBotHeaterEnabled() ||
                         (fabsf(s_recipe.embossTempC - s_ntcBot.tempC()) <= PREHEAT_STABLE_BAND_C);
      if (topOk && botOk) {
        if (!s_preheatStableActive) {
          s_preheatStableActive = true;
          s_preheatStableStartMs = now;
        } else if (now - s_preheatStableStartMs >= PREHEAT_STABLE_MS) {
          enterState(STATE_AUTO_TARE, now, "AUTO_TARE: collecting 10 ready HX711 samples");
        }
      } else {
        s_preheatStableActive = false;
      }
      break;
    }

    case STATE_AUTO_TARE:
      // Timeout handled in runSafetyInterlocks() (> 1500 ms -> FAULT_HX711_TIMEOUT)
      break;

    case STATE_APPROACH:
      // Height-independent aluminum collision guard
      if (isHxCalibrated() && s_forceMedianN > FORCE_COLLISION_N) {
        enterFault(FAULT_HARD_COLLISION,
                   "HARD_COLLISION (>65 N on approach) — retracting home",
                   now, false, RETRACT_HOME);
        break;
      }
      // Soft touchdown trigger at 10 N (3-sample median fast path)
      if (s_forceMedianN >= FORCE_CONTACT_N) {
        stopMotionImmediate();
        s_touchdownMs = now;
        enterState(STATE_SOAK, now, "Soft contact (10 N) detected — thermal soak started");
        break;
      }
      if (currentPosMm() >= MAX_TRAVEL_MM) {
        enterFault(FAULT_MAX_TRAVEL, "MAX_TRAVEL_MM reached during APPROACH without 10 N contact", now, false);
        break;
      }
      if (s_stepper != nullptr && !s_stepper->isRunning()) {
        s_stepper->setSpeedInHz(mmPerSecToHz(APPROACH_SPEED_MM_S));
        s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
        s_stepper->moveTo(mmToSteps(MAX_TRAVEL_MM));
        s_driveDir = 1;
        s_driveHz = mmPerSecToHz(APPROACH_SPEED_MM_S);
      }
      break;

    case STATE_SOAK: {
      // Height-independent aluminum collision guard within 500 ms after touchdown
      if (isHxCalibrated() && (now - s_touchdownMs <= COLLISION_WINDOW_MS) &&
          s_forceMedianN > FORCE_COLLISION_N) {
        enterFault(FAULT_HARD_COLLISION,
                   "HARD_COLLISION (>65 N settling spike) — retracting home",
                   now, false, RETRACT_HOME);
        break;
      }
      // Maintain gentle 17.5 +/- 2.5 N (15.0 - 20.0 N) with upward thermal-expansion relief
      if (s_forceMedianN > (FORCE_SOAK_TARGET_N + FORCE_SOAK_BAND_N)) {
        driveTaperedForce(-1, SOAK_FORCE_SPEED_MM_S);
      } else if (s_forceMedianN < (FORCE_SOAK_TARGET_N - FORCE_SOAK_BAND_N)) {
        driveTaperedForce(1, SOAK_FORCE_SPEED_MM_S);
      } else {
        driveTaperedForce(0, 0.0f);
      }

      if ((now - s_stateEnterMs) >= (s_recipe.soakTimeS * 1000UL)) {
        enterState(STATE_EMBOSS, now, "EMBOSS: stiffness-adaptive force ramp");
      }
      break;
    }

    case STATE_EMBOSS: {
      // Self-tuning effective stiffness estimation during initial ramp (lock once per cycle)
      if (!s_stiffLocked) {
        const float f1Trig = EMBOSS_F1_FRAC * s_recipe.targetForceN;
        const float f2Trig = EMBOSS_F2_FRAC * s_recipe.targetForceN;
        if (!s_stiffF1Captured && s_forceMedianN >= f1Trig) {
          s_stiffF1Captured = true;
          s_stiffF1 = s_forceMedianN;
          s_stiffX1 = currentPosMm();
        } else if (s_stiffF1Captured && s_forceMedianN >= f2Trig) {
          const float dx = currentPosMm() - s_stiffX1;
          if (dx >= EMBOSS_MIN_DX_MM) {
            s_kEff = clampF((s_forceMedianN - s_stiffF1) / dx, EMBOSS_KEFF_MIN, EMBOSS_KEFF_MAX);
          } else {
            s_kEff = EMBOSS_KEFF_INIT;
          }
          s_kpForce = 1.0f / (s_kEff * EMBOSS_TAU_DES_S);
          s_stiffLocked = true;
          g_history.updateStiffnessMeta(s_kEff, s_kpForce);
          Serial.printf("[STIFF] Locked k_eff=%.2f N/mm, Kp=%.6f mm/(s*N) (dx=%.4f mm, dF=%.1f N)\n",
                        s_kEff, s_kpForce, dx, s_forceMedianN - s_stiffF1);
        }
      }

      applyEmbossForceControl(s_recipe.targetForceN);

      if (!s_embossHoldActive) {
        if (s_forceMedianN >= (s_recipe.targetForceN - FORCE_EMBOSS_BAND_N)) {
          s_embossHoldActive = true;
          s_embossHoldStartMs = now;
          // Clean hold-onset reset so initial ramp velocity never contaminates |dx/dt|
          s_regPos.clear();
          s_holdOutOfBandConsec = 0;
          s_holdOutOfBandDir = 0;
          s_adaptStableActive = false;
          setStatusMsg("EMBOSS: force reached — holding");
        }
        break;
      }

      const uint32_t holdMs = now - s_embossHoldStartMs;
      if (s_recipe.processMode == MODE_FIXED) {
        if (holdMs >= (s_recipe.embossFixedS * 1000UL)) {
          enterState(STATE_STRESS_RELAX, now, "STRESS_RELAX: position locked, heaters ON");
        }
      } else {
        const uint32_t minMs = s_recipe.embossMinS * 1000UL;
        const uint32_t maxMs = s_recipe.embossMaxS * 1000UL;
        if (holdMs >= maxMs) {
          enterState(STATE_STRESS_RELAX, now, "STRESS_RELAX (emboss max time reached)");
          break;
        }
        if (holdMs >= minMs) {
          if (s_regPos.isValid() && fabsf(s_regPos.slope()) < s_recipe.dxdtThreshMmS) {
            if (!s_adaptStableActive) {
              s_adaptStableActive = true;
              s_adaptStableStartMs = now;
            } else if (now - s_adaptStableStartMs >= ADAPTIVE_STABLE_MS) {
              enterState(STATE_STRESS_RELAX, now, "STRESS_RELAX (adaptive creep equilibrium)");
            }
          } else {
            s_adaptStableActive = false;
          }
        }
      }
      break;
    }

    case STATE_STRESS_RELAX: {
      // Position strictly locked, heaters remain ON at setpoint
      const uint32_t relaxMs = now - s_stateEnterMs;
      if (s_recipe.processMode == MODE_FIXED) {
        if (relaxMs >= (s_recipe.relaxFixedS * 1000UL)) {
          enterState(STATE_COOLING, now, "COOLING: heaters OFF, cooling fan ON");
        }
      } else {
        const uint32_t minMs = s_recipe.relaxMinS * 1000UL;
        const uint32_t maxMs = s_recipe.relaxMaxS * 1000UL;
        if (relaxMs >= maxMs) {
          enterState(STATE_COOLING, now, "COOLING (relax max time reached)");
          break;
        }
        if (relaxMs >= minMs) {
          if (s_regForce.isValid() && fabsf(s_regForce.slope()) < s_recipe.dFdtThreshNS) {
            if (!s_adaptStableActive) {
              s_adaptStableActive = true;
              s_adaptStableStartMs = now;
            } else if (now - s_adaptStableStartMs >= ADAPTIVE_STABLE_MS) {
              enterState(STATE_COOLING, now, "COOLING (adaptive stress equilibrium)");
            }
          } else {
            s_adaptStableActive = false;
          }
        }
      }
      break;
    }

    case STATE_COOLING: {
      if (now - s_stateEnterMs >= COOLING_TIMEOUT_MS) {
        enterFault(FAULT_COOLING_TIMEOUT, "COOLING timeout (30 min)", now, true);
        break;
      }

      if (s_recipe.coolingMode == COOL_HOLD_PACKING) {
        applyEmbossForceControl(s_recipe.targetForceN);
      } else {
        stopMotionSmooth();
      }

      // Wait until enabled platen(s) <= Demold Temp
      const bool topCool = !isTopHeaterEnabled() || (s_ntcTop.tempC() <= s_recipe.demoldTempC);
      const bool botCool = !isBotHeaterEnabled() || (s_ntcBot.tempC() <= s_recipe.demoldTempC);
      if (topCool && botCool) {
        enterState(STATE_DEMOLD_PEEL, now, "DEMOLD_PEEL: slow 0.1 mm/s release (2.0 mm)");
      }
      break;
    }

    case STATE_DEMOLD_PEEL: {
      if (s_stepper == nullptr) {
        enterFault(FAULT_STEPPER_INIT, "Stepper lost during demold peel", now, false);
        break;
      }
      // Halt immediately on top limit switch for any upward move
      if (isTopLimitTriggered()) {
        stopMotionImmediate();
        enterState(STATE_DONE, now, "Cycle DONE (top limit reached during demold)");
        break;
      }

      if (s_peelSub == PEEL_SLOW_RELEASE) {
        if (!s_peelMoveIssued) {
          if (!s_stepper->isRunning()) {
            float targetMm = s_peelStartPosMm - PEEL_DIST_MM;
            if (targetMm < 0.0f) targetMm = 0.0f;
            if (targetMm >= currentPosMm() - 0.005f) {
              s_peelSub = PEEL_FAST_HOME;
              s_peelMoveIssued = false;
            } else {
              s_stepper->setSpeedInHz(mmPerSecToHz(PEEL_SLOW_SPEED_MM_S));
              s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
              if (s_stepper->moveTo(mmToSteps(targetMm)) == MOVE_OK) {
                s_peelMoveIssued = true;
              }
            }
          }
        } else if (!s_stepper->isRunning()) {
          s_peelMoveIssued = false;
          s_peelSub = PEEL_FAST_HOME;
          setStatusMsg("DEMOLD_PEEL: retracting to 0.0 mm at 2.0 mm/s");
        }
      } else {
        if (!s_peelMoveIssued) {
          if (!s_stepper->isRunning()) {
            if (currentPosMm() <= 0.005f) {
              enterState(STATE_DONE, now, "Cycle DONE — returned to 0.0 mm");
            } else {
              s_stepper->setSpeedInHz(mmPerSecToHz(PEEL_FAST_SPEED_MM_S));
              s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
              if (s_stepper->moveTo(0) == MOVE_OK) {
                s_peelMoveIssued = true;
              }
            }
          }
        } else if (!s_stepper->isRunning()) {
          s_peelMoveIssued = false;
          enterState(STATE_DONE, now, "Cycle DONE — returned to 0.0 mm");
        }
      }
      break;
    }

    case STATE_DONE:
      if (s_doneCooldownActive && !anyEnabledPlatenAboveCooldown()) {
        s_doneCooldownActive = false;
        setFan(false);
        setStatusMsg("Cycle DONE — platens cooled <= 45 C, fan OFF");
      }
      break;

    case STATE_FAULT:
      // Handle automatic retract after force overload (5 mm UP) or hard collision (home 0.0 mm)
      if (s_overloadRetractPending && s_stepper != nullptr) {
        if (isTopLimitTriggered()) {
          stopMotionImmediate();
          s_overloadRetractPending = false;
          s_overloadRetractMoving = false;
          s_faultRetractMode = RETRACT_NONE;
          setStatusMsg("Fault retract stopped at top limit — FAULT latched");
        } else if (!s_overloadRetractMoving) {
          if (!s_stepper->isRunning()) {
            s_stepper->setSpeedInHz(mmPerSecToHz(OVERLOAD_RETRACT_SPEED_MM_S));
            s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
            const MoveResultCode rc = (s_faultRetractMode == RETRACT_HOME)
                                          ? s_stepper->moveTo(0)
                                          : s_stepper->move(-mmToSteps(OVERLOAD_RETRACT_MM));
            if (rc == MOVE_OK) {
              s_overloadRetractMoving = true;
            } else {
              s_overloadRetractPending = false;
              s_faultRetractMode = RETRACT_NONE;
              setStatusMsg("Fault retract move() failed — FAULT latched");
            }
          }
        } else if (!s_stepper->isRunning()) {
          const bool wasHome = (s_faultRetractMode == RETRACT_HOME);
          s_overloadRetractPending = false;
          s_overloadRetractMoving = false;
          s_faultRetractMode = RETRACT_NONE;
          setStatusMsg(wasHome
                           ? "HARD_COLLISION retracted to home (0.0 mm) — FAULT latched"
                           : "Overload retract complete (5 mm UP) — FAULT latched");
        }
      }
      break;

    default:
      break;
  }
}

// =============================================================================
// Telemetry, Single-Source 1 Hz History Log & 1 Hz USB Serial CSV
// =============================================================================
TelemetryPacket buildTelemetryPacket(uint32_t now) {
  uint32_t logGen = 1;
  uint16_t logCount = 0;
  uint32_t logStartMs = 0;
  g_history.getMeta(logGen, logCount, logStartMs);

  TelemetryPacket pkt{};
  pkt.uptimeMs = now;
  pkt.cycleId = s_cycleId;
  pkt.cycleTimeS = s_cycleActive ? (static_cast<float>(now - s_cycleStartMs) / 1000.0f) : 0.0f;
  pkt.logTimeS = static_cast<float>(now - logStartMs) / 1000.0f;
  pkt.logGen = logGen;
  pkt.logCount = logCount;
  pkt.logCap = static_cast<uint16_t>(HISTORY_CAPACITY);
  pkt.recipeRev = s_recipeRev;
  pkt.stateElapsedS = (now - s_stateEnterMs) / 1000UL;
  pkt.state = s_state;
  pkt.faultCode = s_faultCode;
  strncpy(pkt.statusMsg, s_statusMsg, sizeof(pkt.statusMsg) - 1);
  pkt.topTempC = s_ntcTop.tempC();
  pkt.botTempC = s_ntcBot.tempC();
  pkt.topMv = s_ntcTop.mv();
  pkt.botMv = s_ntcBot.mv();
  pkt.pwmTopPct = s_pwmTopPct;
  pkt.pwmBotPct = s_pwmBotPct;
  pkt.forceN = s_forceEmaN;
  pkt.forceMedianN = s_forceMedianN;
  pkt.pressureMPa = s_forceEmaN / MOLD_AREA_MM2;
  pkt.posMm = currentPosMm();
  pkt.dxdtMmS = s_regPos.slope();
  pkt.dFdtNS = s_regForce.slope();
  pkt.fanOn = s_fanOn;
  pkt.limitTrig = isTopLimitTriggered();
  pkt.isHomed = s_isHomed;
  pkt.hxReady = s_hxReadyLive;
  pkt.hxCalibrated = isHxCalibrated();
  pkt.manualPreheat = s_manualPreheat;
  pkt.manualTareBusy = s_manualTareBusy;
  pkt.stepperRunning = (s_stepper != nullptr) ? s_stepper->isRunning() : false;
  pkt.embossHoldActive = s_embossHoldActive;
  pkt.recipe = s_recipe;
  return pkt;
}

void updateHistoryLog(uint32_t now) {
  // Auto-freeze ring buffer 5 s after entering DONE or FAULT
  if ((s_state == STATE_DONE || s_state == STATE_FAULT) &&
      (now - s_stateEnterMs >= LOG_FREEZE_DELAY_MS)) {
    s_logFrozen = true;
    return;
  }
  if (s_logFrozen) return;

  if (s_lastHistoryMs == 0 || (now - s_lastHistoryMs >= HISTORY_SAMPLE_MS)) {
    s_lastHistoryMs = now;
    const float logTimeS = g_history.logTimeSec(now);
    const TelemetryPacket pkt = buildTelemetryPacket(now);
    g_history.push(pkt, logTimeS);
  }
}

void publishTelemetry(uint32_t now) {
  if (g_telemQueue == nullptr) return;
  if (!s_telemDirty && (now - s_lastTelemMs < TELEM_PERIOD_MS)) return;

  s_lastTelemMs = now;
  s_telemDirty = false;

  const TelemetryPacket pkt = buildTelemetryPacket(now);
  xQueueOverwrite(g_telemQueue, &pkt);
}

void printSerialCsv(uint32_t now) {
  if (now - s_lastSerialCsvMs < SERIAL_CSV_MS) return;
  s_lastSerialCsvMs = now;

  const float timeS = g_history.logTimeSec(now);
  Serial.printf("%.1f,%s,%.2f,%.2f,%.1f,%.1f,%.2f,%.3f,%.5f,%.3f\n",
                timeS,
                fsmStateToStr(s_state),
                s_ntcTop.tempC(),
                s_ntcBot.tempC(),
                s_pwmTopPct,
                s_pwmBotPct,
                s_forceEmaN,
                currentPosMm(),
                s_regPos.slope(),
                s_regForce.slope());
}

}  // namespace

void initControlCore1() {
  // Initialize peripherals exclusively on Core 1
  s_ntcTop.begin();
  s_ntcBot.begin();
  s_ntcTop.update();
  s_ntcBot.update();

  s_engine.init(1);
  s_stepper = s_engine.stepperConnectToPin(PIN_STEP_PUL);
  if (s_stepper != nullptr) {
    s_stepper->setDirectionPin(PIN_STEP_DIR, DEFAULT_DIR_HIGH_IS_DOWN, STEPPER_DIR_DELAY_US);
    s_stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
    s_stepper->setCurrentPosition(0);
  } else {
    Serial.println(F("[ERR] FastAccelStepper failed to attach PUL pin!"));
  }

  // Non-blocking HX711 initialization (zero wait_ready/get_value calls)
  s_scale.begin(PIN_HX711_DOUT, PIN_HX711_SCK);

  const uint32_t bootNow = millis();
  s_lastHxReadyMs = bootNow;
  s_hxRateWindowMs = bootNow;
  s_stateEnterMs = bootNow;
  s_lastThermMs = bootNow;
  s_lastPidMs = bootNow;
  s_lastRegPosMs = bootNow;
  s_lastTelemMs = bootNow;
  s_lastSerialCsvMs = bootNow;
  s_lastHistoryMs = 0;
  s_logFrozen = false;

  g_history.clear(bootNow, s_recipe);

  if (!isHxCalibrated()) {
    setStatusMsg("READY (WARNING: HX711_CAL_FACTOR_N == 0.0 — cycle start blocked)");
  } else {
    setStatusMsg("Ready (IDLE)");
  }

  Serial.println(F("[BOOT] Core 1 control loop ready."));
  printCsvHeader();
}

void controlLoopTick() {
  const uint32_t now = millis();

  // 1. Non-blocking guarded HX711 poll (boot zero + pre-tare + median3 + EMA + overload)
  pollHx711(now);

  // 2. Safety-first interlocks BEFORE any command actuation, PID, or stepper move
  runSafetyInterlocks(now);

  // 3. Drain Core 0 -> Core 1 command queue & USB Serial CLI
  drainCommandQueue(now);
  pollSerialCli(now);

  // Fixed 10 Hz sliding-window regression (rate-agnostic for 10 Hz or 80 Hz HX711)
  if (now - s_lastRegPosMs >= REGRESSION_SAMPLE_MS) {
    s_lastRegPosMs = now;
    const float nowSec = static_cast<float>(now) / 1000.0f;
    s_regPos.push(nowSec, currentPosMm());
    s_regForce.push(nowSec, s_forceEmaN);
  }

  // 4. 1.0 s Thermal PID & runaway guard (gated on healthy, finite, non-faulted state)
  updateThermalPid(now);

  // 5. Viscoelastic FSM
  updateFsm(now);

  // 6. Single-Source-of-Truth 1 Hz RAM ring buffer (auto-freezes 5 s after DONE/FAULT)
  updateHistoryLog(now);

  // 7. Push TelemetryPacket to Core 0 (4 Hz + immediate on state/status/recipe changes)
  publishTelemetry(now);

  // 8. 1 Hz USB Serial CSV log
  printSerialCsv(now);
}

}  // namespace prod
