# Hot Embossing Machine Firmware Specification

## 1. Hardware & Pinout (ESP32-DevKitC V4, WROOM-32D, 38-pin)
- Power Supply: Mean Well LRS-350-24 (24V, 350W / 14.6A; supports 100% heater PWM)
- Stepper DM542 (via 74HCT125): DIR = GPIO 27, PUL = GPIO 26 (No EN pin wired; always hardware-enabled)
- Heaters (LR7843 Opto-MOSFET, Active HIGH): TOP = GPIO 32, BOT = GPIO 25
- Cooling Fans (D4184 MOSFET, Active HIGH): GPIO 33
- Top Limit Switch (INPUT_PULLUP): GPIO 21
- NTC 100k Thermistors (10k 1% pull-up to 3.3V, Beta = 3950): TOP = GPIO 34, BOT = GPIO 35
- 300kg Load Cell (HX711, stock 10 Hz): DOUT = GPIO 16, SCK = GPIO 4

## 2. Mechanical & Process Parameters
- Mechanics: SFU1204 ballscrew (4 mm lead) + 5.1818:1 planetary gearbox (aluminum mount) + DM542 @ 1600 pulses/rev (1/8 microstep), SW4 = ON (full standstill current)
- Kinematics: 2072.7 steps/mm (0.48 um/step)
- Mold Area: 35 mm x 20 mm (700 mm^2)
- Default Embossing Force: 2.0 MPa = 1400 N (~142.8 kgf; editable on Web UI)
- Default Embossing Temp: 130.0 C (Max overshoot <= 3-5 C, steady-state +/- 2.0 C, platen delta <= 2.0 C; editable on Web UI)
- Default Demold Temp: 80.0 C (editable on Web UI; wait until BOTH platens <= Demold Temp)

## 3. Mandatory Electrical, Control, Timing & Safety Rules
- Boot State: Force GPIOs 32, 25, and 33 LOW immediately at the top of setup().
- Heater PWM: Use ESP32 Core 2.x LEDC API (`ledcSetup`/`ledcAttachPin`/`ledcWrite`) at 200 Hz, 10-bit resolution (0-1023), `MAX_HEATER_PWM = 100%`.
- Coordinate Convention & Stepper Driver: `pos_mm = 0.0 mm` at Top Home (after `2.0 mm` backoff from `GPIO 21`); positive `+pos_mm` moves DOWN toward the bottom platen. Use `FastAccelStepper` with `setDirectionPin(PIN_STEP_DIR, DEFAULT_DIR_HIGH_IS_DOWN, STEPPER_DIR_DELAY_US)` (>= 20 us). Never use blocking `delayMicroseconds()` or `delay()` in Core 1.
- Core Isolation: Use a FreeRTOS **Command Queue (Core 0 -> Core 1)** and **Telemetry Queue (Core 1 -> Core 0)**. ONLY Core 1 touches FastAccelStepper, LEDC heaters, HX711, or FSM state. Core 1 runs autonomously if Wi-Fi drops. Enable `esp_task_wdt` (5 s timeout).
- Thermistor Math & Thermal PID (1.0 s update period): Reuse `include/thermistor.h` (`analogReadMilliVolts` 32-sample avg + EMA `alpha = 0.15`, `V_RAIL_MV = 3120.0`). Independent Top/Bot PID using `TOP_PID_*` and `BOT_PID_*` with **derivative-on-measurement** (`-Kd * dT/dt` low-pass filtered on EMA temp) and **conditional integral anti-windup** (integrate ONLY when `|error| <= 15.0 C` and unsaturated).
- Thermal Fault Cutoffs: Open/short (`< 100 mV` or `> 3050 mV`), hard over-temp (`> 170.0 C`), `PREHEAT` timeout (`15 min`), `COOLING` timeout (`30 min`), and **Smart Thermal Runaway Guard**: trigger `FAULT` ONLY when `(setpoint - temp) > 5.0 C` AND `PWM >= 60%` continuously for `45 s` AND net rise `dT < 2.0 C`.
- HX711 Reads, Filtering & Watchdog: `production` MUST use non-blocking single-sample reads only when `scale.is_ready()` is true (guarded against ESP32 Wi-Fi interrupt preemption so `SCK` never stays HIGH > 60 us). Support negative `HX711_CAL_FACTOR_N` so compression (`hx_delta < 0`) yields positive Newtons; block cycle start if `HX711_CAL_FACTOR_N == 0.0f`. Apply **3-sample median ONLY** (fast path) for `50 N` contact detection and signed overload (`2 consecutive samples > 1960 N`); apply **EMA (`alpha = 0.2`)** on top of median for display and `dF/dt`. Trigger `FAULT` if `scale.is_ready()` stays false for `> 1.0 s` during active motion/pressing.
- Non-Blocking `AUTO_TARE`: Immediately after `PREHEAT` stabilizes (both platens within `±1.0 C` for `5 s`) and before `APPROACH`, collect 10 ready HX711 samples asynchronously (never call blocking `get_value(10)`) while PID and WDT keep running; `2.0 s` timeout -> `FAULT`. Also expose `Manual Tare` on Web UI (enabled ONLY in `IDLE`/`PREHEAT` when unloaded).
- E-STOP Split Policy (ISO 13850):
  - Manual `E-STOP` (Web UI / Serial): Immediately kill heaters and freeze stepper in place (zero automatic motion).
  - Automatic Force Overload (`2 consecutive median samples > 1960 N`): Immediately kill heaters and auto-retract UP `5.0 mm` at `2.0 mm/s` (halting immediately if `GPIO 21 == LOW`), then hold in `FAULT`.
- Motion Guards & Anti-Hunting Force Profile: Enforce `pos_mm <= MAX_TRAVEL_MM` on all downward moves, immediate halt on `GPIO 21 == LOW` on all upward moves, and `100 N` contact-stop on `IDLE` downward manual jogs. Homing backs off `2.0 mm` if already triggered, re-touches slowly, backs off `2.0 mm`, and zeros `pos = 0.0 mm` (capped at `HOME_MAX_TRAVEL_MM`). Free-air `APPROACH` at `1.0 mm/s` to `50 N` (median). During `EMBOSS` force ramp/hold (`1400 ± 20 N`), taper speed: `0.1 mm/s` when `|err| > 200 N`, `0.03 mm/s` for `50–200 N`, and `0.01 mm/s` when `|err| < 50 N`.
- Viscoelastic FSM Defaults (All Editable on Web UI before Start):
  - Mode: `Adaptive` (default) or `Fixed-Time`. Always compute `dx/dt` and `dF/dt` via **10 s sliding-window least-squares linear regression** (clearing ring buffers on state entry) and log in both modes.
  - Stages: `IDLE -> HOMING -> PREHEAT -> AUTO_TARE -> APPROACH -> SOAK` (`60 s` at `50 ± 15 N` with upward thermal-expansion relief) `-> EMBOSS` (hold timer starts once `force >= target - 20 N`; adaptive exit `|dx/dt| < 0.002 mm/s` for `5 s`, min `30 s`, max `300 s`) `-> STRESS_RELAX` (heaters remain ON at setpoint, position locked; adaptive exit `|dF/dt| < 1.5 N/s` for `5 s`, min `30 s`, max `300 s`) `-> COOLING` (heaters OFF, fan ON until BOTH platens `<= Demold Temp`; toggle `Position Lock` [default] or `Hold Packing Force`) `-> DEMOLD_PEEL` (`0.1 mm/s` for `2.0 mm` allowing negative stiction tension force without faulting, then `2.0 mm/s` to `0.0 mm`) `-> DONE` (+ `FAULT`).

## 4. Three-Environment Build Plan
1. `src/lab_calib/main.cpp`: Serial CLI for incremental stepper jogging, top limit homing, HX711 tare + raw 10-sample delta readout for transfer calibration, and manual heater/fan test with filtered NTC temp + mV output.
2. `src/pid_autotune/main.cpp`: Ziegler-Nichols Relay Method at 130 C (3 cycles) per platen with thermistor fault protection. Outputs Ku, Tu, and No-Overshoot gains: Kp = 0.2*Ku, Ki = 0.4*Ku/Tu, Kd = 0.066*Ku*Tu.
3. `src/production/` & `data/index.html`:
   - Core 1: Real-time PID, FastAccelStepper, HX711, FSM, and 1 Hz USB Serial CSV (`time_s,state,top_C,bot_C,pwm_top,pwm_bot,force_N,pos_mm,dxdt,dFdt`).
   - Core 0: Wi-Fi AP (`HotEmboss-AP` / `embossmicrofluidic`, `192.168.4.1`), `AsyncWebServer` + `AsyncWebSocket` (2–5 Hz telemetry via fixed `char[]` + `snprintf`, zero `String` concat, periodic `ws.cleanupClients()`, push current state/recipe on `WS_EVT_CONNECT`).
   - Offline Web UI (`data/index.html`): **100% self-contained (zero CDN links)** with inline CSS/JS + native HTML5 `<canvas>` live chart, editable recipe inputs, `Adaptive`/`Fixed-Time` toggle, `Position Lock`/`Hold Packing Force` toggle, `Start Cycle`, always-active `E-STOP`, `Clear Fault` button, `Download CSV` (browser-side array), and `IDLE`-only Manual/Setup panel (`Home`, `Preheat Only`, `Stop Heaters`, `Fan ON/OFF`, `Manual Tare`, safe `Jog ±1 mm / ±5 mm`).

## 5. Lab Calibration Constants (Updated from Lab Testing)
- `V_RAIL_MV`: `3120.0` mV (measured live on ESP32 3V3 pin under USB + 24V)
- `THERM_FAULT_HIGH_MV`: `3050.0` mV
- `BETA_TOP` / `BETA_BOT`: `3950.0` / `3950.0` (pending Tuesday ANENG platen-sandwich verification at 130 C with Wi-Fi AP active)
- `TOP_PID`: Kp=8.2823, Ki=0.38763, Kd=116.7966 (Ku=41.4114, Tu=42.73s)
- `BOT_PID`: Kp=9.2840, Ki=0.39931, Kd=142.4633 (Ku=46.4201, Tu=46.50s)
- `DIR_HIGH_IS_DOWN`: TBD (pending Monday stepper test in `lab_calib`)
- `LIMIT_TRIGGER_STATE`: `LOW` (INPUT_PULLUP NO switch; verified)
- `MAX_TRAVEL_MM`: `70.0` mm
- `HX711_CAL_FACTOR_N`: TBD (counts per Newton; pending Monday transfer calibration; **Note:** compression produces negative raw `hx_delta` counts, so `HX711_CAL_FACTOR_N` will be negative to yield positive force in N)