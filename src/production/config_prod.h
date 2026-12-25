#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

#include "hw_config.h"

namespace prod {

constexpr const char* FW_VERSION = "V2.1.2";

// =============================================================================
// 1. Network, Task & Watchdog Configuration
// =============================================================================
constexpr const char* AP_SSID = "HotEmboss-AP";
constexpr const char* AP_PASS = "embossmicrofluidic";
constexpr uint8_t     AP_IP_A = 192;
constexpr uint8_t     AP_IP_B = 168;
constexpr uint8_t     AP_IP_C = 4;
constexpr uint8_t     AP_IP_D = 1;

constexpr uint32_t WDT_TIMEOUT_S       = 8UL;
constexpr uint32_t CTRL_TASK_STACK     = 8192UL;
constexpr uint32_t WEB_TASK_STACK      = 8192UL;
constexpr UBaseType_t CTRL_TASK_PRIO   = 2;
constexpr UBaseType_t WEB_TASK_PRIO    = 1;
constexpr uint32_t CTRL_LOOP_PERIOD_MS = 5UL;
constexpr uint32_t TELEM_PERIOD_MS     = 250UL;   // 4 Hz (within 2-5 Hz spec)
constexpr uint32_t SERIAL_CSV_MS       = 1000UL;  // 1 Hz USB Serial CSV
constexpr uint32_t WS_CLEANUP_MS       = 1000UL;
constexpr size_t   HISTORY_CAPACITY    = 2400U;   // 40 min @ 1 Hz
constexpr uint32_t HISTORY_SAMPLE_MS   = 1000UL;
constexpr uint32_t LOG_FREEZE_DELAY_MS = 5000UL;  // Freeze 5 s after DONE / FAULT

// =============================================================================
// 2. Mechanical & Process Defaults (SPEC.md)
// =============================================================================
constexpr float MOLD_AREA_MM2             = 700.0f;  // 35 mm x 20 mm
constexpr float DEFAULT_EMBOSS_TEMP_C     = 130.0f;
constexpr float DEFAULT_DEMOLD_TEMP_C     = 80.0f;
constexpr float DEFAULT_TARGET_FORCE_N    = 1400.0f; // 2.0 MPa on 700 mm^2

constexpr float MIN_EMBOSS_TEMP_C         = 30.0f;
constexpr float MAX_EMBOSS_TEMP_C         = 160.0f;
constexpr float MIN_DEMOLD_TEMP_C         = 25.0f;
constexpr float DEMOLD_MARGIN_C           = 5.0f;
constexpr float MIN_TARGET_FORCE_N        = 50.0f;
constexpr float MAX_TARGET_FORCE_N        = 1600.0f;

constexpr uint32_t DEFAULT_SOAK_S         = 60UL;
constexpr uint32_t DEFAULT_EMBOSS_MIN_S   = 30UL;
constexpr uint32_t DEFAULT_EMBOSS_MAX_S   = 300UL;
constexpr uint32_t DEFAULT_EMBOSS_FIXED_S = 180UL;
constexpr uint32_t DEFAULT_RELAX_MIN_S    = 30UL;
constexpr uint32_t DEFAULT_RELAX_MAX_S    = 300UL;
constexpr uint32_t DEFAULT_RELAX_FIXED_S  = 120UL;

constexpr float DEFAULT_DXDT_THRESH_MM_S  = 0.002f;
constexpr float DEFAULT_DFDT_THRESH_N_S   = 0.10f;

// =============================================================================
// 3. Thermal PID & Safety Thresholds (SPEC.md)
// =============================================================================
constexpr uint32_t PID_UPDATE_MS          = 1000UL;
constexpr float    PID_INTEGRAL_BAND_C    = 15.0f;
constexpr float    PID_DERIV_LPF_ALPHA    = 0.30f;

constexpr float    PREHEAT_STABLE_BAND_C  = 1.0f;
constexpr uint32_t PREHEAT_STABLE_MS      = 5000UL;
constexpr uint32_t PREHEAT_TIMEOUT_MS     = 900000UL;   // 15 min (cycle PREHEAT)
constexpr uint32_t MANUAL_PREHEAT_TIMEOUT_MS = 1800000UL; // 30 min (IDLE Preheat Only)
constexpr uint32_t COOLING_TIMEOUT_MS     = 1800000UL;  // 30 min

constexpr float    RUNAWAY_ERR_C          = 5.0f;
constexpr float    RUNAWAY_MIN_PWM_PCT    = 60.0f;
constexpr uint32_t RUNAWAY_WINDOW_MS      = 45000UL;    // 45 s
constexpr float    RUNAWAY_MIN_RISE_C     = 2.0f;

constexpr float    CLEAR_FAULT_MAX_TEMP_C = 160.0f;
constexpr float    DONE_FAN_COOLDOWN_C    = 45.0f;

// =============================================================================
// 4. HX711, Force Control & Overload Guards (SPEC.md)
// =============================================================================
constexpr float    FORCE_EMA_ALPHA          = 0.2f;
constexpr float    FORCE_CONTACT_N          = 10.0f;
constexpr float    FORCE_SOAK_TARGET_N      = 17.5f;   // 15.0 - 20.0 N gentle soak target
constexpr float    FORCE_SOAK_BAND_N        = 2.5f;    // 17.5 +/- 2.5 N
constexpr float    FORCE_COLLISION_N        = 65.0f;   // Height-independent hard collision guard
constexpr uint32_t COLLISION_WINDOW_MS      = 500UL;   // Check within 500 ms after touchdown
constexpr float    FORCE_EMBOSS_BAND_N      = 5.0f;    // Hold-onset window: target - 5 N
constexpr float    FORCE_IDLE_JOG_STOP_N    = 100.0f;
constexpr float    FORCE_OVERLOAD_N         = 1960.0f;
constexpr uint8_t  FORCE_OVERLOAD_CONSEC    = 5;
constexpr uint8_t  FORCE_HOLD_DEBOUNCE_CONSEC = 5;
constexpr float    OVERLOAD_RETRACT_MM      = 5.0f;
constexpr float    OVERLOAD_RETRACT_SPEED_MM_S = 2.0f;

constexpr uint32_t HX711_WATCHDOG_MS        = 1500UL;
constexpr uint8_t  AUTO_TARE_SAMPLES        = 10;
constexpr uint32_t AUTO_TARE_TIMEOUT_MS     = 1500UL;
constexpr float    PRE_TARE_MAX_FORCE_N     = 100.0f;
constexpr uint8_t  BOOT_ZERO_SAMPLES        = 5;

// =============================================================================
// 5. Motion Speeds & Viscoelastic Timing (SPEC.md)
// =============================================================================
constexpr float    APPROACH_SPEED_MM_S      = 1.0f;
constexpr float    SOAK_FORCE_SPEED_MM_S    = 0.05f;
// Stiffness-adaptive P-velocity force control (EMBOSS)
constexpr float    EMBOSS_KEFF_INIT         = 1000.0f; // N/mm conservative initial stiffness
constexpr float    EMBOSS_KEFF_MIN          = 300.0f;  // N/mm clamp min
constexpr float    EMBOSS_KEFF_MAX          = 1500.0f; // N/mm clamp max
constexpr float    EMBOSS_TAU_DES_S         = 1.2f;    // s desired first-order time constant
constexpr float    EMBOSS_MIN_DX_MM         = 0.005f;  // mm min displacement for k_eff update
constexpr float    EMBOSS_F1_FRAC           = 0.30f;   // 30% targetForce
constexpr float    EMBOSS_F2_FRAC           = 0.70f;   // 70% targetForce
constexpr float    EMBOSS_DEADBAND_N        = 2.0f;    // |err| <= 2 N -> v_cmd = 0
constexpr float    EMBOSS_RELIEF_ERR_N      = -10.0f;  // err < -10 N -> relieve upward
constexpr float    EMBOSS_VMAX_DOWN_MM_S    = 0.10f;   // max downward chase speed
constexpr float    EMBOSS_VMAX_UP_MM_S      = 0.05f;   // max upward relief speed

constexpr float    PEEL_DIST_MM             = 2.0f;
constexpr float    PEEL_SLOW_SPEED_MM_S     = 0.1f;
constexpr float    PEEL_FAST_SPEED_MM_S     = 2.0f;

constexpr float    REGRESSION_WINDOW_S      = 10.0f;
constexpr uint32_t REGRESSION_SAMPLE_MS     = 100UL;   // 10 Hz position fallback
constexpr uint32_t ADAPTIVE_STABLE_MS       = 5000UL;

// =============================================================================
// 6. Enums
// =============================================================================
enum FsmState : uint8_t {
  STATE_IDLE = 0,
  STATE_HOMING,
  STATE_PREHEAT,
  STATE_AUTO_TARE,
  STATE_APPROACH,
  STATE_SOAK,
  STATE_EMBOSS,
  STATE_STRESS_RELAX,
  STATE_COOLING,
  STATE_DEMOLD_PEEL,
  STATE_DONE,
  STATE_FAULT
};

inline const char* fsmStateToStr(FsmState s) {
  switch (s) {
    case STATE_IDLE:         return "IDLE";
    case STATE_HOMING:       return "HOMING";
    case STATE_PREHEAT:      return "PREHEAT";
    case STATE_AUTO_TARE:    return "AUTO_TARE";
    case STATE_APPROACH:     return "APPROACH";
    case STATE_SOAK:         return "SOAK";
    case STATE_EMBOSS:       return "EMBOSS";
    case STATE_STRESS_RELAX: return "STRESS_RELAX";
    case STATE_COOLING:      return "COOLING";
    case STATE_DEMOLD_PEEL:  return "DEMOLD_PEEL";
    case STATE_DONE:         return "DONE";
    case STATE_FAULT:        return "FAULT";
    default:                 return "UNKNOWN";
  }
}

enum FaultCode : uint8_t {
  FAULT_NONE = 0,
  FAULT_MANUAL_ESTOP,
  FAULT_FORCE_OVERLOAD,
  FAULT_THERM_SENSOR,
  FAULT_THERM_MATH,
  FAULT_OVERTEMP,
  FAULT_THERMAL_RUNAWAY,
  FAULT_PREHEAT_TIMEOUT,
  FAULT_COOLING_TIMEOUT,
  FAULT_HX711_TIMEOUT,
  FAULT_AUTO_TARE_TIMEOUT,
  FAULT_PRE_TARE_LOAD,
  FAULT_HARD_COLLISION,
  FAULT_HOMING_FAILED,
  FAULT_MAX_TRAVEL,
  FAULT_STEPPER_INIT
};

inline const char* faultCodeToStr(FaultCode f) {
  switch (f) {
    case FAULT_NONE:              return "NONE";
    case FAULT_MANUAL_ESTOP:      return "MANUAL_ESTOP";
    case FAULT_FORCE_OVERLOAD:    return "FORCE_OVERLOAD";
    case FAULT_THERM_SENSOR:      return "THERM_SENSOR";
    case FAULT_THERM_MATH:        return "THERM_MATH";
    case FAULT_OVERTEMP:          return "OVERTEMP";
    case FAULT_THERMAL_RUNAWAY:   return "THERMAL_RUNAWAY";
    case FAULT_PREHEAT_TIMEOUT:   return "PREHEAT_TIMEOUT";
    case FAULT_COOLING_TIMEOUT:   return "COOLING_TIMEOUT";
    case FAULT_HX711_TIMEOUT:     return "HX711_TIMEOUT";
    case FAULT_AUTO_TARE_TIMEOUT: return "AUTO_TARE_TIMEOUT";
    case FAULT_PRE_TARE_LOAD:     return "PRE_TARE_LOAD";
    case FAULT_HARD_COLLISION:    return "HARD_COLLISION";
    case FAULT_HOMING_FAILED:     return "HOMING_FAILED";
    case FAULT_MAX_TRAVEL:        return "MAX_TRAVEL";
    case FAULT_STEPPER_INIT:      return "STEPPER_INIT";
    default:                      return "UNKNOWN";
  }
}

enum ProcessMode : uint8_t {
  MODE_ADAPTIVE = 0,
  MODE_FIXED    = 1
};

inline const char* processModeToStr(uint8_t m) {
  return (m == MODE_FIXED) ? "FIXED" : "ADAPTIVE";
}

enum CoolingMode : uint8_t {
  COOL_POSITION_LOCK = 0,
  COOL_HOLD_PACKING  = 1
};

inline const char* coolingModeToStr(uint8_t m) {
  return (m == COOL_HOLD_PACKING) ? "HOLD_PACKING" : "POSITION_LOCK";
}

enum HeaterMode : uint8_t {
  HEATER_BOTH     = 0,
  HEATER_TOP_ONLY = 1,
  HEATER_BOT_ONLY = 2
};

inline const char* heaterModeToStr(uint8_t m) {
  switch (m) {
    case HEATER_TOP_ONLY: return "TOP_ONLY";
    case HEATER_BOT_ONLY: return "BOT_ONLY";
    case HEATER_BOTH:
    default:              return "BOTH";
  }
}

enum CmdType : uint8_t {
  CMD_NONE = 0,
  CMD_ESTOP,
  CMD_CLEAR_FAULT,
  CMD_START_CYCLE,
  CMD_SET_RECIPE,
  CMD_ACK_DONE,
  CMD_HOME,
  CMD_PREHEAT_ONLY,
  CMD_STOP_HEATERS,
  CMD_SET_FAN,
  CMD_MANUAL_TARE,
  CMD_JOG,
  CMD_CLEAR_LOG
};

// =============================================================================
// 7. POD Data Structures & FreeRTOS Queues
// =============================================================================
struct Recipe {
  float    embossTempC;
  float    demoldTempC;
  float    targetForceN;
  uint8_t  processMode;   // ProcessMode
  uint8_t  coolingMode;   // CoolingMode
  uint8_t  heaterMode;    // HeaterMode
  uint32_t soakTimeS;
  uint32_t embossMinS;
  uint32_t embossMaxS;
  uint32_t embossFixedS;
  uint32_t relaxMinS;
  uint32_t relaxMaxS;
  uint32_t relaxFixedS;
  float    dxdtThreshMmS;
  float    dFdtThreshNS;
};

inline Recipe makeDefaultRecipe() {
  Recipe r{};
  r.embossTempC   = DEFAULT_EMBOSS_TEMP_C;
  r.demoldTempC   = DEFAULT_DEMOLD_TEMP_C;
  r.targetForceN  = DEFAULT_TARGET_FORCE_N;
  r.processMode   = MODE_ADAPTIVE;
  r.coolingMode   = COOL_POSITION_LOCK;
  r.heaterMode    = HEATER_BOTH;
  r.soakTimeS     = DEFAULT_SOAK_S;
  r.embossMinS    = DEFAULT_EMBOSS_MIN_S;
  r.embossMaxS    = DEFAULT_EMBOSS_MAX_S;
  r.embossFixedS  = DEFAULT_EMBOSS_FIXED_S;
  r.relaxMinS     = DEFAULT_RELAX_MIN_S;
  r.relaxMaxS     = DEFAULT_RELAX_MAX_S;
  r.relaxFixedS   = DEFAULT_RELAX_FIXED_S;
  r.dxdtThreshMmS = DEFAULT_DXDT_THRESH_MM_S;
  r.dFdtThreshNS  = DEFAULT_DFDT_THRESH_N_S;
  return r;
}

inline float clampF(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline uint32_t clampU32(uint32_t v, uint32_t lo, uint32_t hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline void sanitizeRecipe(Recipe& r) {
  r.embossTempC = clampF(r.embossTempC, MIN_EMBOSS_TEMP_C, MAX_EMBOSS_TEMP_C);
  r.demoldTempC = clampF(r.demoldTempC, MIN_DEMOLD_TEMP_C, r.embossTempC - DEMOLD_MARGIN_C);
  r.targetForceN = clampF(r.targetForceN, MIN_TARGET_FORCE_N, MAX_TARGET_FORCE_N);
  r.processMode = (r.processMode == MODE_FIXED) ? MODE_FIXED : MODE_ADAPTIVE;
  r.coolingMode = (r.coolingMode == COOL_HOLD_PACKING) ? COOL_HOLD_PACKING : COOL_POSITION_LOCK;
  if (r.heaterMode > HEATER_BOT_ONLY) r.heaterMode = HEATER_BOTH;
  r.soakTimeS = clampU32(r.soakTimeS, 0UL, 1800UL);
  r.embossMinS = clampU32(r.embossMinS, 5UL, 1800UL);
  r.embossMaxS = clampU32(r.embossMaxS, r.embossMinS, 3600UL);
  r.embossFixedS = clampU32(r.embossFixedS, 5UL, 3600UL);
  r.relaxMinS = clampU32(r.relaxMinS, 5UL, 1800UL);
  r.relaxMaxS = clampU32(r.relaxMaxS, r.relaxMinS, 3600UL);
  r.relaxFixedS = clampU32(r.relaxFixedS, 5UL, 3600UL);
  r.dxdtThreshMmS = clampF(r.dxdtThreshMmS, 0.0001f, 0.5f);
  r.dFdtThreshNS = clampF(r.dFdtThreshNS, 0.01f, 100.0f);
}

struct ControlCommand {
  CmdType type;
  Recipe  recipe;
  float   argFloat;
  bool    argBool;
};

struct TelemetryPacket {
  uint32_t  uptimeMs;
  uint32_t  cycleId;
  float     cycleTimeS;
  float     logTimeS;
  uint32_t  logGen;
  uint16_t  logCount;
  uint16_t  logCap;
  uint32_t  recipeRev;
  uint32_t  stateElapsedS;
  FsmState  state;
  FaultCode faultCode;
  char      statusMsg[96];
  float     topTempC;
  float     botTempC;
  float     topMv;
  float     botMv;
  float     pwmTopPct;
  float     pwmBotPct;
  float     forceN;
  float     forceMedianN;
  float     pressureMPa;
  float     posMm;
  float     dxdtMmS;
  float     dFdtNS;
  bool      fanOn;
  bool      limitTrig;
  bool      isHomed;
  bool      hxReady;
  bool      hxCalibrated;
  bool      manualPreheat;
  bool      manualTareBusy;
  bool      stepperRunning;
  bool      embossHoldActive;
  Recipe    recipe;
};

extern QueueHandle_t g_cmdQueue;
extern QueueHandle_t g_telemQueue;
extern const char*   g_resetReasonStr;

}  // namespace prod
