#include <Arduino.h>
#include <FastAccelStepper.h>
#include <HX711.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "hw_config.h"
#include "thermistor.h"

namespace {

enum CalibState {
  CALIB_IDLE = 0,
  CALIB_JOG_UP,
  CALIB_JOG_DOWN,
  CALIB_HOME_FAST,
  CALIB_HOME_BACKOFF,
  CALIB_HOME_SLOW,
  CALIB_FAULT
};

const char* stateToStr(CalibState s) {
  switch (s) {
    case CALIB_IDLE:         return "IDLE";
    case CALIB_JOG_UP:       return "JOG_UP";
    case CALIB_JOG_DOWN:     return "JOG_DOWN";
    case CALIB_HOME_FAST:    return "HOME_FAST";
    case CALIB_HOME_BACKOFF: return "HOME_BACKOFF";
    case CALIB_HOME_SLOW:    return "HOME_SLOW";
    case CALIB_FAULT:        return "FAULT";
    default:                 return "UNKNOWN";
  }
}

FastAccelStepperEngine engine;
FastAccelStepper* stepper = nullptr;
HX711 scale;

ThermistorChannel ntcTop(PIN_NTC_TOP, BETA_TOP);
ThermistorChannel ntcBot(PIN_NTC_BOT, BETA_BOT);

CalibState state = CALIB_IDLE;
bool dirHighIsDown = DEFAULT_DIR_HIGH_IS_DOWN;
bool fanOn = false;
bool streamEnabled = false;
bool hx711Present = false;
bool homeStopTriggered = false;
bool homeMoveIssued = false;

float heaterTopPct = 0.0f;
float heaterBotPct = 0.0f;
uint32_t lastHeaterCmdMs = 0;

long lastHxDelta = 0;
long contactStopRaw = DEFAULT_CONTACT_STOP_RAW;

uint32_t lastThermSampleMs = 0;
uint32_t lastStreamMs = 0;

constexpr size_t CMD_BUF_LEN = 64;
char cmdBuf[CMD_BUF_LEN];
size_t cmdLen = 0;

inline bool isTopLimitTriggered() {
  return digitalRead(PIN_LIMIT_TOP) == LIMIT_TRIGGER_STATE;
}

void setFan(bool on) {
  fanOn = on;
  digitalWrite(PIN_COOLING_FAN, on ? HIGH : LOW);
}

void setHeaterTop(float pct) {
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  heaterTopPct = pct;
  ledcWrite(LEDC_CH_TOP, dutyPctToLedc(pct));
}

void setHeaterBot(float pct) {
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  heaterBotPct = pct;
  ledcWrite(LEDC_CH_BOT, dutyPctToLedc(pct));
}

void killHeaters() {
  setHeaterTop(0.0f);
  setHeaterBot(0.0f);
}

void enterFault(const char* reason, bool turnFanOn) {
  killHeaters();
  if (stepper != nullptr) {
    stepper->forceStop();
  }
  if (turnFanOn) {
    setFan(true);
  }
  if (state != CALIB_FAULT) {
    state = CALIB_FAULT;
    Serial.printf("[FAULT] %s (Top=%.1f mV / %.2f C, Bot=%.1f mV / %.2f C)\n",
                  reason, ntcTop.mv(), ntcTop.tempC(), ntcBot.mv(), ntcBot.tempC());
  }
}

void printHelp() {
  Serial.println(F("\n=== Hot Embossing Lab Calibration CLI ==="));
  Serial.println(F("  X | ! | STOP     : Instant E-Stop (stop stepper, heaters 0%, fan OFF)"));
  Serial.println(F("  RESET            : Clear latched FAULT (requires valid NTCs < 160 C)"));
  Serial.println(F("  STATUS | ?       : Print full live status"));
  Serial.println(F("  U0.02|U0.1|U1|U5 : Jog UP (2.0 mm/s, stops on top limit)"));
  Serial.println(F("  D0.02|D0.1       : Jog DOWN micro-step (0.1 mm/s, contact-stop guarded)"));
  Serial.println(F("  D1               : Jog DOWN 1.0 mm (0.5 mm/s, contact-stop guarded)"));
  Serial.println(F("  D5               : Jog DOWN 5.0 mm (2.0 mm/s, contact-stop guarded)"));
  Serial.println(F("  HOME             : Two-stage top-limit homing (sets pos = 0)"));
  Serial.println(F("  LIMIT            : Print raw GPIO 21 level & trigger state"));
  Serial.println(F("  INVDIR           : Toggle DIR_HIGH_IS_DOWN (when IDLE)"));
  Serial.println(F("  TARE             : Tare HX711 with 10-sample average"));
  Serial.println(F("  F                : Print 10-sample averaged HX711 delta (and N if calibrated)"));
  Serial.println(F("  CSTOP [counts]   : View or set downward contact-stop raw threshold"));
  Serial.println(F("  HT <0-100>       : Set TOP heater duty % (5-min safety timeout)"));
  Serial.println(F("  HB <0-100>       : Set BOT heater duty % (5-min safety timeout)"));
  Serial.println(F("  HOFF             : Set both heaters to 0%"));
  Serial.println(F("  FAN <0|1>        : Turn cooling fans OFF (0) or ON (1)"));
  Serial.println(F("  STREAM <0|1>     : Toggle 2 Hz CSV telemetry stream"));
  Serial.println(F("  HELP             : Show this command list\n"));
}

void printStatus() {
  const int32_t posSteps = (stepper != nullptr) ? stepper->getCurrentPosition() : 0;
  const float posMm = static_cast<float>(posSteps) / STEPS_PER_MM;
  const int limRaw = digitalRead(PIN_LIMIT_TOP);
  Serial.printf(
      "[STATUS] state=%s pos=%ld steps (%.3f mm) dirHighDown=%d lim=%s(%s) "
      "hx_delta=%ld cstop=%ld Top=%.1f mV/%.2f C Bot=%.1f mV/%.2f C HT=%.0f%% HB=%.0f%% FAN=%d\n",
      stateToStr(state),
      static_cast<long>(posSteps),
      posMm,
      dirHighIsDown ? 1 : 0,
      (limRaw == HIGH) ? "HIGH" : "LOW",
      isTopLimitTriggered() ? "TRIG" : "OPEN",
      lastHxDelta,
      contactStopRaw,
      ntcTop.mv(),
      ntcTop.tempC(),
      ntcBot.mv(),
      ntcBot.tempC(),
      heaterTopPct,
      heaterBotPct,
      fanOn ? 1 : 0);
}

void emergencyStop() {
  if (stepper != nullptr) {
    stepper->forceStop();
  }
  killHeaters();
  setFan(false);
  homeStopTriggered = false;
  homeMoveIssued = false;
  if (state != CALIB_FAULT) {
    state = CALIB_IDLE;
  }
  Serial.println(F("[ESTOP] Stepper stopped, heaters 0%, fan OFF."));
}

bool startJog(bool moveDown, float distMm, float speedMmS) {
  if (state == CALIB_FAULT) {
    Serial.println(F("[ERR] In FAULT state. Send RESET after fixing fault."));
    return false;
  }
  if (state != CALIB_IDLE || (stepper != nullptr && stepper->isRunning())) {
    Serial.println(F("[ERR] Stepper busy. Wait or send X to stop."));
    return false;
  }
  if (stepper == nullptr) {
    Serial.println(F("[ERR] Stepper not initialized."));
    return false;
  }
  if (!moveDown && isTopLimitTriggered()) {
    Serial.println(F("[BLOCK] Top limit switch is active; upward jog rejected."));
    return false;
  }
  if (moveDown && labs(lastHxDelta) >= contactStopRaw) {
    Serial.printf("[BLOCK] Load delta (%ld) >= CSTOP (%ld); downward jog rejected.\n",
                  lastHxDelta, contactStopRaw);
    return false;
  }

  const int32_t deltaSteps = mmToSteps(distMm) * (moveDown ? 1 : -1);
  if (deltaSteps == 0) {
    Serial.println(F("[ERR] Step count rounded to 0."));
    return false;
  }

  stepper->setSpeedInHz(mmPerSecToHz(speedMmS));
  stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
  const MoveResultCode res = stepper->move(deltaSteps);
  if (res != MOVE_OK) {
    Serial.printf("[ERR] FastAccelStepper move() failed (code %d).\n", static_cast<int>(res));
    return false;
  }

  state = moveDown ? CALIB_JOG_DOWN : CALIB_JOG_UP;
  Serial.printf("[JOG] %s %.2f mm (%ld steps) @ %.2f mm/s\n",
                moveDown ? "DOWN" : "UP",
                distMm,
                static_cast<long>(deltaSteps),
                speedMmS);
  return true;
}

void startHoming() {
  if (state == CALIB_FAULT) {
    Serial.println(F("[ERR] In FAULT state. Send RESET first."));
    return;
  }
  if (state != CALIB_IDLE || (stepper != nullptr && stepper->isRunning())) {
    Serial.println(F("[ERR] Stepper busy."));
    return;
  }
  if (stepper == nullptr) {
    Serial.println(F("[ERR] Stepper not initialized."));
    return;
  }

  homeStopTriggered = false;
  homeMoveIssued = false;

  if (isTopLimitTriggered()) {
    // Already on limit switch: proceed straight to backoff and slow re-approach
    state = CALIB_HOME_BACKOFF;
    Serial.println(F("[HOME] Top limit already active; backing off 2.0 mm..."));
    return;
  }

  stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_FAST_MM_S));
  stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
  const MoveResultCode res = stepper->move(-mmToSteps(HOME_MAX_TRAVEL_MM));
  if (res != MOVE_OK) {
    Serial.printf("[ERR] Homing move() failed (code %d).\n", static_cast<int>(res));
    return;
  }
  state = CALIB_HOME_FAST;
  Serial.printf("[HOME] Seeking top limit up to %.1f mm @ %.2f mm/s...\n",
                HOME_MAX_TRAVEL_MM, HOME_SPEED_FAST_MM_S);
}

void handleReset() {
  if (state != CALIB_FAULT) {
    Serial.println(F("[INFO] Not in FAULT state."));
    return;
  }
  const bool topOk = ntcTop.update();
  const bool botOk = ntcBot.update();
  if (!topOk || !botOk) {
    Serial.printf("[ERR] Thermistor fault still active (Top=%.1f mV, Bot=%.1f mV).\n",
                  ntcTop.mv(), ntcBot.mv());
    return;
  }
  if (ntcTop.tempC() >= TEMP_OVERTEMP_C || ntcBot.tempC() >= TEMP_OVERTEMP_C) {
    Serial.printf("[ERR] Platen still over %.1f C (Top=%.2f C, Bot=%.2f C).\n",
                  TEMP_OVERTEMP_C, ntcTop.tempC(), ntcBot.tempC());
    return;
  }
  state = CALIB_IDLE;
  Serial.println(F("[OK] FAULT cleared; state is IDLE."));
}

void processCommand(char* line) {
  // Trim leading whitespace
  while (*line != '\0' && isspace(static_cast<unsigned char>(*line))) {
    ++line;
  }
  // Trim trailing whitespace
  size_t len = strlen(line);
  while (len > 0 && isspace(static_cast<unsigned char>(line[len - 1]))) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  // Uppercase command verb for case-insensitive matching
  char upper[CMD_BUF_LEN];
  size_t i = 0;
  for (; i < len && i < CMD_BUF_LEN - 1; ++i) {
    upper[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
  }
  upper[i] = '\0';

  // Split verb and optional argument
  char* arg = upper;
  while (*arg != '\0' && !isspace(static_cast<unsigned char>(*arg))) {
    ++arg;
  }
  if (*arg != '\0') {
    *arg = '\0';
    ++arg;
    while (*arg != '\0' && isspace(static_cast<unsigned char>(*arg))) {
      ++arg;
    }
  }

  if (strcmp(upper, "X") == 0 || strcmp(upper, "!") == 0 || strcmp(upper, "STOP") == 0) {
    emergencyStop();
  } else if (strcmp(upper, "HELP") == 0) {
    printHelp();
  } else if (strcmp(upper, "STATUS") == 0 || strcmp(upper, "?") == 0) {
    printStatus();
  } else if (strcmp(upper, "RESET") == 0) {
    handleReset();
  } else if (strcmp(upper, "U0.02") == 0) {
    startJog(false, 0.02f, JOG_SPEED_FAST_MM_S);
  } else if (strcmp(upper, "U0.1") == 0) {
    startJog(false, 0.1f, JOG_SPEED_FAST_MM_S);
  } else if (strcmp(upper, "U1") == 0) {
    startJog(false, 1.0f, JOG_SPEED_FAST_MM_S);
  } else if (strcmp(upper, "U5") == 0) {
    startJog(false, 5.0f, JOG_SPEED_FAST_MM_S);
  } else if (strcmp(upper, "D0.02") == 0) {
    startJog(true, 0.02f, JOG_SPEED_SLOW_DOWN_MM_S);
  } else if (strcmp(upper, "D0.1") == 0) {
    startJog(true, 0.1f, JOG_SPEED_SLOW_DOWN_MM_S);
  } else if (strcmp(upper, "D1") == 0) {
    startJog(true, 1.0f, JOG_SPEED_MED_DOWN_MM_S);
  } else if (strcmp(upper, "D5") == 0) {
    startJog(true, 5.0f, JOG_SPEED_FAST_MM_S);
  } else if (strcmp(upper, "HOME") == 0) {
    startHoming();
  } else if (strcmp(upper, "LIMIT") == 0) {
    const int raw = digitalRead(PIN_LIMIT_TOP);
    Serial.printf("[LIMIT] GPIO %u = %s (%s, expected trigger=%s)\n",
                  PIN_LIMIT_TOP,
                  (raw == HIGH) ? "HIGH" : "LOW",
                  isTopLimitTriggered() ? "TRIGGERED" : "OPEN",
                  (LIMIT_TRIGGER_STATE == LOW) ? "LOW" : "HIGH");
  } else if (strcmp(upper, "INVDIR") == 0) {
    if (state != CALIB_IDLE || (stepper != nullptr && stepper->isRunning())) {
      Serial.println(F("[ERR] INVDIR only allowed when IDLE and stopped."));
      return;
    }
    dirHighIsDown = !dirHighIsDown;
    if (stepper != nullptr) {
      stepper->setDirectionPin(PIN_STEP_DIR, dirHighIsDown, STEPPER_DIR_DELAY_US);
    }
    Serial.printf("[DIR] DIR_HIGH_IS_DOWN is now %s\n", dirHighIsDown ? "true" : "false");
  } else if (strcmp(upper, "TARE") == 0) {
    if (!scale.wait_ready_timeout(250)) {
      Serial.println(F("[ERR] HX711 not ready; check wiring."));
      return;
    }
    scale.tare(10);
    lastHxDelta = 0;
    hx711Present = true;
    Serial.printf("[HX711] Tared (10-sample avg). New offset = %ld\n", scale.get_offset());
  } else if (strcmp(upper, "F") == 0) {
    if (!scale.wait_ready_timeout(250)) {
      Serial.println(F("[ERR] HX711 not ready; check wiring."));
      return;
    }
    const double avgDelta = scale.get_value(10);
    lastHxDelta = lround(avgDelta);
    hx711Present = true;
    if (HX711_CAL_FACTOR_N > 0.0f) {
      const double forceN = avgDelta / static_cast<double>(HX711_CAL_FACTOR_N);
      Serial.printf("[HX711] 10-avg raw_delta = %.1f counts (%.2f N)\n", avgDelta, forceN);
    } else {
      Serial.printf("[HX711] 10-avg raw_delta = %.1f counts (HX711_CAL_FACTOR_N=0 uncalibrated)\n",
                    avgDelta);
    }
  } else if (strcmp(upper, "CSTOP") == 0) {
    if (*arg == '\0') {
      Serial.printf("[CSTOP] Current downward contact-stop threshold = %ld raw counts\n",
                    contactStopRaw);
    } else {
      const long val = atol(arg);
      if (val <= 0) {
        Serial.println(F("[ERR] CSTOP counts must be > 0."));
      } else {
        contactStopRaw = val;
        Serial.printf("[CSTOP] Set downward contact-stop threshold = %ld raw counts\n",
                      contactStopRaw);
      }
    }
  } else if (strcmp(upper, "HT") == 0 || strcmp(upper, "HB") == 0) {
    if (state == CALIB_FAULT) {
      Serial.println(F("[ERR] Cannot enable heater in FAULT state."));
      return;
    }
    if (*arg == '\0') {
      Serial.println(F("[ERR] Usage: HT <0-100> or HB <0-100>"));
      return;
    }
    const float duty = static_cast<float>(atof(arg));
    if (duty < 0.0f || duty > 100.0f) {
      Serial.println(F("[ERR] Duty cycle must be 0..100%."));
      return;
    }
    if (upper[1] == 'T') {
      setHeaterTop(duty);
      Serial.printf("[HEATER] TOP = %.1f%% (LEDC %lu/%lu)\n",
                    heaterTopPct,
                    static_cast<unsigned long>(dutyPctToLedc(heaterTopPct)),
                    static_cast<unsigned long>(HEATER_PWM_MAX));
    } else {
      setHeaterBot(duty);
      Serial.printf("[HEATER] BOT = %.1f%% (LEDC %lu/%lu)\n",
                    heaterBotPct,
                    static_cast<unsigned long>(dutyPctToLedc(heaterBotPct)),
                    static_cast<unsigned long>(HEATER_PWM_MAX));
    }
    lastHeaterCmdMs = millis();
  } else if (strcmp(upper, "HOFF") == 0) {
    killHeaters();
    Serial.println(F("[HEATER] TOP = 0%, BOT = 0%"));
  } else if (strcmp(upper, "FAN") == 0) {
    if (*arg == '\0') {
      Serial.println(F("[ERR] Usage: FAN <0|1>"));
      return;
    }
    const bool on = (atoi(arg) != 0);
    setFan(on);
    Serial.printf("[FAN] %s\n", on ? "ON" : "OFF");
  } else if (strcmp(upper, "STREAM") == 0) {
    if (*arg == '\0') {
      streamEnabled = !streamEnabled;
    } else {
      streamEnabled = (atoi(arg) != 0);
    }
    if (streamEnabled) {
      Serial.println(F("t_ms,top_mV,top_C,bot_mV,bot_C,ht_pct,hb_pct,hx_raw,lim,pos_mm"));
    } else {
      Serial.println(F("[STREAM] OFF"));
    }
  } else {
    Serial.printf("[ERR] Unknown command '%s'. Send HELP for commands.\n", upper);
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < CMD_BUF_LEN - 1) {
      cmdBuf[cmdLen++] = c;
    } else {
      // Buffer overflow protection: discard overly long line
      cmdLen = 0;
    }
  }
}

void updateMotionState() {
  if (stepper == nullptr) {
    return;
  }

  switch (state) {
    case CALIB_JOG_UP:
      if (isTopLimitTriggered()) {
        stepper->forceStop();
        state = CALIB_IDLE;
        Serial.println(F("[LIMIT] Top limit hit during UP jog; stopped."));
      } else if (!stepper->isRunning()) {
        state = CALIB_IDLE;
        Serial.printf("[JOG] Done. Pos = %ld steps (%.3f mm)\n",
                      static_cast<long>(stepper->getCurrentPosition()),
                      static_cast<float>(stepper->getCurrentPosition()) / STEPS_PER_MM);
      }
      break;

    case CALIB_JOG_DOWN:
      if (labs(lastHxDelta) >= contactStopRaw) {
        stepper->forceStop();
        state = CALIB_IDLE;
        Serial.printf("[CSTOP] Contact threshold reached (hx_delta=%ld >= %ld); stopped.\n",
                      lastHxDelta, contactStopRaw);
      } else if (!stepper->isRunning()) {
        state = CALIB_IDLE;
        Serial.printf("[JOG] Done. Pos = %ld steps (%.3f mm), hx_delta=%ld\n",
                      static_cast<long>(stepper->getCurrentPosition()),
                      static_cast<float>(stepper->getCurrentPosition()) / STEPS_PER_MM,
                      lastHxDelta);
      }
      break;

    case CALIB_HOME_FAST:
      if (!homeStopTriggered && isTopLimitTriggered()) {
        stepper->forceStop();
        homeStopTriggered = true;
      }
      if (!stepper->isRunning()) {
        if (homeStopTriggered) {
          homeStopTriggered = false;
          homeMoveIssued = false;
          state = CALIB_HOME_BACKOFF;
        } else {
          state = CALIB_IDLE;
          Serial.println(F("[HOME][ERR] Max travel reached without seeing top limit!"));
        }
      }
      break;

    case CALIB_HOME_BACKOFF:
      if (!homeMoveIssued) {
        if (!stepper->isRunning()) {
          stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_FAST_MM_S));
          stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
          if (stepper->move(mmToSteps(HOME_BACKOFF_MM)) == MOVE_OK) {
            homeMoveIssued = true;
          } else {
            state = CALIB_IDLE;
            Serial.println(F("[HOME][ERR] Backoff move failed."));
          }
        }
      } else if (!stepper->isRunning()) {
        homeMoveIssued = false;
        homeStopTriggered = false;
        state = CALIB_HOME_SLOW;
      }
      break;

    case CALIB_HOME_SLOW:
      if (!homeMoveIssued) {
        if (!stepper->isRunning()) {
          stepper->setSpeedInHz(mmPerSecToHz(HOME_SPEED_SLOW_MM_S));
          stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
          if (stepper->move(-mmToSteps(HOME_SLOW_MAX_TRAVEL_MM)) == MOVE_OK) {
            homeMoveIssued = true;
          } else {
            state = CALIB_IDLE;
            Serial.println(F("[HOME][ERR] Slow approach move failed."));
          }
        }
      } else {
        if (!homeStopTriggered && isTopLimitTriggered()) {
          stepper->forceStop();
          homeStopTriggered = true;
        }
        if (!stepper->isRunning()) {
          homeMoveIssued = false;
          if (homeStopTriggered) {
            homeStopTriggered = false;
            stepper->setCurrentPosition(0);
            state = CALIB_IDLE;
            Serial.println(F("[HOME] Complete. Position zeroed (0 steps / 0.000 mm)."));
          } else {
            state = CALIB_IDLE;
            Serial.println(F("[HOME][ERR] Slow approach missed top limit."));
          }
        }
      }
      break;

    case CALIB_IDLE:
    case CALIB_FAULT:
    default:
      break;
  }
}

}  // namespace

void setup() {
  // 1. Mandatory safe boot state before any other peripheral init
  pinMode(PIN_HEATER_TOP, OUTPUT);
  digitalWrite(PIN_HEATER_TOP, LOW);
  pinMode(PIN_HEATER_BOT, OUTPUT);
  digitalWrite(PIN_HEATER_BOT, LOW);
  pinMode(PIN_COOLING_FAN, OUTPUT);
  digitalWrite(PIN_COOLING_FAN, LOW);

  pinMode(PIN_LIMIT_TOP, INPUT_PULLUP);

  // 2. ESP32 Core 2.x LEDC PWM setup (200 Hz, 10-bit) initialized to 0
  ledcSetup(LEDC_CH_TOP, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS);
  ledcWrite(LEDC_CH_TOP, 0);
  ledcAttachPin(PIN_HEATER_TOP, LEDC_CH_TOP);

  ledcSetup(LEDC_CH_BOT, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS);
  ledcWrite(LEDC_CH_BOT, 0);
  ledcAttachPin(PIN_HEATER_BOT, LEDC_CH_BOT);

  Serial.begin(115200);
  delay(200);

  // 3. Thermistors
  ntcTop.begin();
  ntcBot.begin();
  ntcTop.update();
  ntcBot.update();

  // 4. FastAccelStepper (>= 20 us DIR-to-PUL setup delay)
  engine.init();
  stepper = engine.stepperConnectToPin(PIN_STEP_PUL);
  if (stepper != nullptr) {
    stepper->setDirectionPin(PIN_STEP_DIR, dirHighIsDown, STEPPER_DIR_DELAY_US);
    stepper->setAcceleration(STEPPER_ACCEL_STEPS_S2);
    stepper->setCurrentPosition(0);
  } else {
    Serial.println(F("[WARN] FastAccelStepper failed to attach PUL pin!"));
  }

  // 5. HX711 (non-hanging startup probe)
  scale.begin(PIN_HX711_DOUT, PIN_HX711_SCK);
  if (scale.wait_ready_timeout(200)) {
    hx711Present = true;
    lastHxDelta = scale.read() - scale.get_offset();
  }

  Serial.println(F("\n[BOOT] Hot Embossing lab_calib ready."));
  Serial.printf("[BOOT] HX711 %s | Top=%.1f mV | Bot=%.1f mV\n",
                hx711Present ? "DETECTED" : "NOT READY (will poll non-blocking)",
                ntcTop.mv(), ntcBot.mv());
  printHelp();
}

void loop() {
  const uint32_t now = millis();

  // 1. Always service Serial first so X / STOP is instant
  pollSerial();

  // 2. Non-blocking single-sample HX711 poll at 10 Hz
  if (scale.is_ready()) {
    hx711Present = true;
    lastHxDelta = scale.read() - scale.get_offset();
  }

  // 3. Motion & limit / contact-stop interlocks
  updateMotionState();

  // 4. Thermistor fault & over-temperature safety loop (100 ms)
  if (now - lastThermSampleMs >= THERM_SAMPLE_INTERVAL_MS) {
    lastThermSampleMs = now;
    const bool topOk = ntcTop.update();
    const bool botOk = ntcBot.update();
    if (!topOk || !botOk) {
      enterFault("Thermistor open/short (<100 mV or >3200 mV)", false);
    } else if (ntcTop.tempC() >= TEMP_OVERTEMP_C || ntcBot.tempC() >= TEMP_OVERTEMP_C) {
      enterFault("Over-temperature cutoff (>= 160 C)", true);
    }
  }

  // 5. Manual heater 5-minute safety auto-shutoff
  if ((heaterTopPct > 0.0f || heaterBotPct > 0.0f) &&
      (now - lastHeaterCmdMs >= MANUAL_HEATER_TIMEOUT_MS)) {
    killHeaters();
    Serial.println(F("[TIMEOUT] Manual heater 5-min safety timer expired; heaters set to 0%."));
  }

  // 6. Optional 2 Hz CSV telemetry stream
  if (streamEnabled && (now - lastStreamMs >= 500UL)) {
    lastStreamMs = now;
    const float posMm =
        (stepper != nullptr) ? (static_cast<float>(stepper->getCurrentPosition()) / STEPS_PER_MM)
                             : 0.0f;
    Serial.printf("%lu,%.1f,%.2f,%.1f,%.2f,%.1f,%.1f,%ld,%d,%.3f\n",
                  static_cast<unsigned long>(now),
                  ntcTop.mv(),
                  ntcTop.tempC(),
                  ntcBot.mv(),
                  ntcBot.tempC(),
                  heaterTopPct,
                  heaterBotPct,
                  lastHxDelta,
                  isTopLimitTriggered() ? 1 : 0,
                  posMm);
  }
}
