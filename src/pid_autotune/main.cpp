#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "hw_config.h"
#include "thermistor.h"

namespace {

enum AutotuneState {
  AT_IDLE = 0,
  AT_HEAT_INIT,
  AT_WAIT_LOW,
  AT_WAIT_HIGH,
  AT_FAULT
};

enum PlatenSelect {
  PLATEN_NONE = 0,
  PLATEN_TOP,
  PLATEN_BOT
};

const char* stateToStr(AutotuneState s) {
  switch (s) {
    case AT_IDLE:      return "IDLE";
    case AT_HEAT_INIT: return "HEAT_INIT";
    case AT_WAIT_LOW:  return "WAIT_LOW";
    case AT_WAIT_HIGH: return "WAIT_HIGH";
    case AT_FAULT:     return "FAULT";
    default:           return "UNKNOWN";
  }
}

const char* platenToStr(PlatenSelect p) {
  switch (p) {
    case PLATEN_TOP: return "TOP";
    case PLATEN_BOT: return "BOT";
    default:         return "NONE";
  }
}

constexpr float    DEFAULT_SETPOINT_C       = 130.0f;
constexpr float    MIN_SETPOINT_C           = 40.0f;
constexpr float    MAX_SETPOINT_C           = 145.0f;
constexpr float    DEFAULT_RELAY_DUTY_PCT   = 80.0f;
constexpr float    MIN_RELAY_DUTY_PCT       = 20.0f;
constexpr float    MAX_RELAY_DUTY_PCT       = 100.0f;
constexpr float    RELAY_HYSTERESIS_C       = 0.5f;
constexpr uint8_t  REQUIRED_CYCLES          = 3;

constexpr uint32_t STALL_TIMEOUT_MS         = 90000UL;    // 90 s without +2 C rise
constexpr float    STALL_MIN_RISE_C         = 2.0f;
constexpr uint32_t GLOBAL_RUN_TIMEOUT_MS    = 1500000UL;  // 25 min max

ThermistorChannel ntcTop(PIN_NTC_TOP, BETA_TOP);
ThermistorChannel ntcBot(PIN_NTC_BOT, BETA_BOT);

AutotuneState state = AT_IDLE;
PlatenSelect activePlaten = PLATEN_NONE;

float setpointC = DEFAULT_SETPOINT_C;
float relayHighDutyPct = DEFAULT_RELAY_DUTY_PCT;
float topDutyPct = 0.0f;
float botDutyPct = 0.0f;
bool fanOn = false;

// Relay cycle tracking
uint8_t cycleIdx = 0;  // 0 = warm-up/discarded, 1..3 = measured cycles
uint32_t runStartMs = 0;
uint32_t cycleStartMs = 0;
float cycleMaxC = 0.0f;
float cycleMinC = 0.0f;
float cycleTu[REQUIRED_CYCLES] = {0};
float cycleAmp[REQUIRED_CYCLES] = {0};

// Stalled-heating guard
bool stallMonitorActive = false;
uint32_t stallRefMs = 0;
float stallRefTempC = 0.0f;

uint32_t lastThermSampleMs = 0;
uint32_t lastCsvMs = 0;

constexpr size_t CMD_BUF_LEN = 64;
char cmdBuf[CMD_BUF_LEN];
size_t cmdLen = 0;

void setFan(bool on) {
  fanOn = on;
  digitalWrite(PIN_COOLING_FAN, on ? HIGH : LOW);
}

void setHeaters(float topPct, float botPct) {
  topDutyPct = topPct;
  botDutyPct = botPct;
  ledcWrite(LEDC_CH_TOP, dutyPctToLedc(topPct));
  ledcWrite(LEDC_CH_BOT, dutyPctToLedc(botPct));
}

void killHeaters() {
  setHeaters(0.0f, 0.0f);
  stallMonitorActive = false;
}

void setActiveRelay(bool on, float curTempC, uint32_t now) {
  const float duty = on ? relayHighDutyPct : 0.0f;
  if (activePlaten == PLATEN_TOP) {
    setHeaters(duty, 0.0f);
  } else if (activePlaten == PLATEN_BOT) {
    setHeaters(0.0f, duty);
  } else {
    killHeaters();
    return;
  }

  if (on) {
    stallMonitorActive = true;
    stallRefMs = now;
    stallRefTempC = curTempC;
  } else {
    stallMonitorActive = false;
  }
}

float activeTempC() {
  return (activePlaten == PLATEN_TOP) ? ntcTop.tempC() : ntcBot.tempC();
}

float activeDutyPct() {
  return (activePlaten == PLATEN_TOP) ? topDutyPct : botDutyPct;
}

void enterFault(const char* reason, bool turnFanOn) {
  killHeaters();
  if (turnFanOn) {
    setFan(true);
  }
  activePlaten = PLATEN_NONE;
  if (state != AT_FAULT) {
    state = AT_FAULT;
    Serial.printf("[FAULT] %s (Top=%.1f mV / %.2f C, Bot=%.1f mV / %.2f C)\n",
                  reason, ntcTop.mv(), ntcTop.tempC(), ntcBot.mv(), ntcBot.tempC());
  }
}

void printHelp() {
  Serial.println(F("\n=== Hot Embossing PID Autotune CLI (Ziegler-Nichols Relay) ==="));
  Serial.println(F("  TUNE TOP [duty%] : Autotune TOP platen (default 80%, range 20-100%)"));
  Serial.println(F("  TUNE BOT [duty%] : Autotune BOT platen (default 80%, range 20-100%)"));
  Serial.println(F("  SP <temp_C>      : Set target temperature (default 130.0 C, max 145.0 C)"));
  Serial.println(F("  FAN <0|1>        : Turn cooling fans OFF (0) or ON (1)"));
  Serial.println(F("  X | ! | STOP     : Immediately abort autotune and kill heaters"));
  Serial.println(F("  RESET            : Clear latched FAULT (requires valid NTCs < 160 C)"));
  Serial.println(F("  STATUS | ?       : Print live temperatures, state, and cycle progress"));
  Serial.println(F("  HELP             : Show this command list\n"));
}

void printStatus() {
  Serial.printf(
      "[STATUS] state=%s platen=%s cycle=%u/%u SP=%.1f C relayDuty=%.1f%% "
      "Top=%.1f mV/%.2f C (PWM=%.0f%%) Bot=%.1f mV/%.2f C (PWM=%.0f%%) FAN=%d\n",
      stateToStr(state),
      platenToStr(activePlaten),
      cycleIdx,
      REQUIRED_CYCLES,
      setpointC,
      relayHighDutyPct,
      ntcTop.mv(),
      ntcTop.tempC(),
      topDutyPct,
      ntcBot.mv(),
      ntcBot.tempC(),
      botDutyPct,
      fanOn ? 1 : 0);
}

void abortAutotune(const char* msg) {
  killHeaters();
  activePlaten = PLATEN_NONE;
  if (state != AT_FAULT) {
    state = AT_IDLE;
  }
  Serial.println(msg);
}

void startAutotune(PlatenSelect platen, float dutyPct) {
  if (state == AT_FAULT) {
    Serial.println(F("[ERR] In FAULT state. Send RESET after clearing hardware/temp fault."));
    return;
  }
  if (state != AT_IDLE) {
    Serial.println(F("[ERR] Autotune already running. Send X to abort first."));
    return;
  }
  if (!ntcTop.isInitialized() || !ntcBot.isInitialized()) {
    Serial.println(F("[ERR] Thermistors not initialized or in fault."));
    return;
  }
  if (dutyPct < MIN_RELAY_DUTY_PCT || dutyPct > MAX_RELAY_DUTY_PCT) {
    Serial.printf("[ERR] Duty cycle %.1f%% out of range (%.0f..%.0f%%).\n",
                  dutyPct, MIN_RELAY_DUTY_PCT, MAX_RELAY_DUTY_PCT);
    return;
  }

  setFan(false);
  activePlaten = platen;
  relayHighDutyPct = dutyPct;
  cycleIdx = 0;
  runStartMs = millis();
  lastCsvMs = runStartMs;

  const float curT = activeTempC();
  if (curT >= setpointC + RELAY_HYSTERESIS_C) {
    // Already above upper threshold: start with relay OFF to enter Cycle 0 dip
    state = AT_WAIT_LOW;
    setActiveRelay(false, curT, runStartMs);
  } else {
    state = AT_HEAT_INIT;
    setActiveRelay(true, curT, runStartMs);
  }

  Serial.printf("[TUNE] Starting %s platen autotune: SP=%.1f C, Relay=%.1f%%, Hyst=+/-%.1f C\n",
                platenToStr(activePlaten), setpointC, relayHighDutyPct, RELAY_HYSTERESIS_C);
  Serial.println(F("t_s,platen,state,cycle,temp_C,sp_C,pwm_pct,top_mV,bot_mV"));
}

void finishAutotune() {
  const PlatenSelect finishedPlaten = activePlaten;
  killHeaters();
  activePlaten = PLATEN_NONE;
  state = AT_IDLE;

  float sumA = 0.0f;
  float sumTu = 0.0f;
  for (uint8_t i = 0; i < REQUIRED_CYCLES; ++i) {
    sumA += cycleAmp[i];
    sumTu += cycleTu[i];
  }
  const float avgA = sumA / static_cast<float>(REQUIRED_CYCLES);
  const float avgTu = sumTu / static_cast<float>(REQUIRED_CYCLES);

  if (avgA < 0.05f || avgTu <= 0.1f) {
    Serial.printf("[TUNE][ERR] Invalid oscillation measured (avgA=%.4f C, avgTu=%.2f s).\n",
                  avgA, avgTu);
    return;
  }

  // Relay amplitude d = u_high / 2 (PID output unit: 0.0 - 100.0% duty cycle)
  const float d = relayHighDutyPct * 0.5f;
  const float ku = (4.0f * d) / (static_cast<float>(M_PI) * avgA);

  // Ziegler-Nichols No-Overshoot gains
  const float kp = 0.2f * ku;
  const float ki = (0.4f * ku) / avgTu;
  const float kd = 0.066f * ku * avgTu;

  Serial.println(F("\n================ AUTOTUNE COMPLETE ================"));
  Serial.printf("Platen       : %s (PID output unit: 0.0-100.0%% duty)\n",
                platenToStr(finishedPlaten));
  Serial.printf("Avg Amplitude: %.3f C | Avg Period Tu: %.2f s\n", avgA, avgTu);
  Serial.printf("Ultimate Gain: Ku = %.4f %%/C\n", ku);
  Serial.printf("No-Overshoot : Kp = %.4f, Ki = %.5f, Kd = %.4f\n", kp, ki, kd);
  Serial.println(F("--- Copy to SPEC.md / hw_config.h ---"));
  Serial.printf("- `%s_PID`: Kp=%.4f, Ki=%.5f, Kd=%.4f (Ku=%.4f, Tu=%.2fs)\n",
                platenToStr(finishedPlaten), kp, ki, kd, ku, avgTu);
  Serial.println(F("===================================================\n"));
}

void updateAutotune(uint32_t now) {
  if (state == AT_IDLE || state == AT_FAULT) {
    return;
  }

  // Global 25-minute safety timeout
  if (now - runStartMs >= GLOBAL_RUN_TIMEOUT_MS) {
    abortAutotune("[TIMEOUT] Autotune exceeded 25-minute limit; heaters killed.");
    return;
  }

  const float curT = activeTempC();

  // Stalled-heating / detached-thermistor protection while relay is ON
  if (stallMonitorActive) {
    if (curT - stallRefTempC >= STALL_MIN_RISE_C) {
      stallRefTempC = curT;
      stallRefMs = now;
    } else if (now - stallRefMs >= STALL_TIMEOUT_MS) {
      enterFault("Stalled heating: < 2.0 C rise in 90 s while relay ON", false);
      return;
    }
  }

  // Track peaks/troughs across the full oscillation cycle once Cycle 1 starts
  if (cycleIdx >= 1) {
    if (curT > cycleMaxC) cycleMaxC = curT;
    if (curT < cycleMinC) cycleMinC = curT;
  }

  switch (state) {
    case AT_HEAT_INIT:
      if (curT >= setpointC + RELAY_HYSTERESIS_C) {
        state = AT_WAIT_LOW;
        setActiveRelay(false, curT, now);
        Serial.println(F("[TUNE] Initial setpoint reached; discarding Cycle 0 warm-up..."));
      }
      break;

    case AT_WAIT_LOW:
      if (curT <= setpointC - RELAY_HYSTERESIS_C) {
        if (cycleIdx == 0) {
          // End of discarded Cycle 0 -> begin Cycle 1
          cycleIdx = 1;
          cycleStartMs = now;
          cycleMaxC = curT;
          cycleMinC = curT;
          state = AT_WAIT_HIGH;
          setActiveRelay(true, curT, now);
          Serial.println(F("[TUNE] Starting Cycle 1/3..."));
        } else {
          // Completed cycleIdx (1..3)
          const uint8_t doneIdx = cycleIdx - 1;
          cycleTu[doneIdx] = static_cast<float>(now - cycleStartMs) / 1000.0f;
          cycleAmp[doneIdx] = (cycleMaxC - cycleMinC) * 0.5f;
          Serial.printf("[CYCLE %u/%u] T_min=%.2f C, T_max=%.2f C, a=%.3f C, Tu=%.2f s\n",
                        cycleIdx,
                        REQUIRED_CYCLES,
                        cycleMinC,
                        cycleMaxC,
                        cycleAmp[doneIdx],
                        cycleTu[doneIdx]);

          if (cycleIdx >= REQUIRED_CYCLES) {
            finishAutotune();
          } else {
            ++cycleIdx;
            cycleStartMs = now;
            cycleMaxC = curT;
            cycleMinC = curT;
            state = AT_WAIT_HIGH;
            setActiveRelay(true, curT, now);
          }
        }
      }
      break;

    case AT_WAIT_HIGH:
      if (curT >= setpointC + RELAY_HYSTERESIS_C) {
        state = AT_WAIT_LOW;
        setActiveRelay(false, curT, now);
      }
      break;

    case AT_IDLE:
    case AT_FAULT:
    default:
      break;
  }

  // 1 Hz CSV telemetry during active autotune
  if (state != AT_IDLE && state != AT_FAULT && (now - lastCsvMs >= 1000UL)) {
    lastCsvMs = now;
    Serial.printf("%.1f,%s,%s,%u,%.2f,%.1f,%.1f,%.1f,%.1f\n",
                  static_cast<float>(now - runStartMs) / 1000.0f,
                  platenToStr(activePlaten),
                  stateToStr(state),
                  cycleIdx,
                  curT,
                  setpointC,
                  activeDutyPct(),
                  ntcTop.mv(),
                  ntcBot.mv());
  }
}

void handleReset() {
  if (state != AT_FAULT) {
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
  state = AT_IDLE;
  Serial.println(F("[OK] FAULT cleared; state is IDLE."));
}

void processCommand(char* line) {
  while (*line != '\0' && isspace(static_cast<unsigned char>(*line))) {
    ++line;
  }
  size_t len = strlen(line);
  while (len > 0 && isspace(static_cast<unsigned char>(line[len - 1]))) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  char upper[CMD_BUF_LEN];
  size_t i = 0;
  for (; i < len && i < CMD_BUF_LEN - 1; ++i) {
    upper[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
  }
  upper[i] = '\0';

  char* tok1 = strtok(upper, " \t");
  char* tok2 = strtok(nullptr, " \t");
  char* tok3 = strtok(nullptr, " \t");

  if (tok1 == nullptr) {
    return;
  }

  if (strcmp(tok1, "X") == 0 || strcmp(tok1, "!") == 0 || strcmp(tok1, "STOP") == 0) {
    abortAutotune("[STOP] Autotune aborted; both heaters 0%.");
  } else if (strcmp(tok1, "HELP") == 0) {
    printHelp();
  } else if (strcmp(tok1, "STATUS") == 0 || strcmp(tok1, "?") == 0) {
    printStatus();
  } else if (strcmp(tok1, "RESET") == 0) {
    handleReset();
  } else if (strcmp(tok1, "SP") == 0) {
    if (state != AT_IDLE) {
      Serial.println(F("[ERR] Cannot change SP while autotune is active."));
      return;
    }
    if (tok2 == nullptr) {
      Serial.printf("[SP] Current setpoint = %.1f C\n", setpointC);
      return;
    }
    const float sp = static_cast<float>(atof(tok2));
    if (sp < MIN_SETPOINT_C || sp > MAX_SETPOINT_C) {
      Serial.printf("[ERR] Setpoint must be %.0f..%.0f C.\n", MIN_SETPOINT_C, MAX_SETPOINT_C);
      return;
    }
    setpointC = sp;
    Serial.printf("[SP] Setpoint updated to %.1f C\n", setpointC);
  } else if (strcmp(tok1, "FAN") == 0) {
    if (tok2 == nullptr) {
      Serial.println(F("[ERR] Usage: FAN <0|1>"));
      return;
    }
    const bool on = (atoi(tok2) != 0);
    setFan(on);
    Serial.printf("[FAN] %s\n", on ? "ON" : "OFF");
  } else if (strcmp(tok1, "TUNE") == 0) {
    if (tok2 == nullptr) {
      Serial.println(F("[ERR] Usage: TUNE TOP [duty%] | TUNE BOT [duty%]"));
      return;
    }
    const float duty = (tok3 != nullptr) ? static_cast<float>(atof(tok3)) : DEFAULT_RELAY_DUTY_PCT;
    if (strcmp(tok2, "TOP") == 0) {
      startAutotune(PLATEN_TOP, duty);
    } else if (strcmp(tok2, "BOT") == 0) {
      startAutotune(PLATEN_BOT, duty);
    } else {
      Serial.println(F("[ERR] Usage: TUNE TOP [duty%] | TUNE BOT [duty%]"));
    }
  } else {
    Serial.printf("[ERR] Unknown command '%s'. Send HELP for commands.\n", tok1);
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
      cmdLen = 0;
    }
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

  Serial.println(F("\n[BOOT] Hot Embossing pid_autotune ready."));
  Serial.printf("[BOOT] Top=%.1f mV (%.2f C) | Bot=%.1f mV (%.2f C)\n",
                ntcTop.mv(), ntcTop.tempC(), ntcBot.mv(), ntcBot.tempC());
  printHelp();
}

void loop() {
  const uint32_t now = millis();

  // 1. Always service Serial first so X / STOP is instant
  pollSerial();

  // 2. 100 ms thermistor sampling, safety cutoffs, and autotune state update
  if (now - lastThermSampleMs >= THERM_SAMPLE_INTERVAL_MS) {
    lastThermSampleMs = now;
    const bool topOk = ntcTop.update();
    const bool botOk = ntcBot.update();
    if (!topOk || !botOk) {
      enterFault("Thermistor open/short (<100 mV or >3200 mV)", false);
    } else if (ntcTop.tempC() >= TEMP_OVERTEMP_C || ntcBot.tempC() >= TEMP_OVERTEMP_C) {
      enterFault("Over-temperature cutoff (>= 160 C)", true);
    } else {
      updateAutotune(now);
    }
  }
}
