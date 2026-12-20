#include <Arduino.h>
#include <LittleFS.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "config_prod.h"
#include "control_task.h"
#include "hw_config.h"
#include "web_task.h"

namespace prod {

QueueHandle_t g_cmdQueue = nullptr;
QueueHandle_t g_telemQueue = nullptr;

}  // namespace prod

void setup() {
  // 1. Mandatory safe boot state BEFORE any other peripheral initialization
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
  delay(150);
  Serial.println(F("\n[BOOT] Hot Embossing V2.1 production firmware starting..."));

  // 3. Mount LittleFS for offline web dashboard
  if (!LittleFS.begin(false)) {
    Serial.println(F("[WARN] LittleFS mount failed — upload filesystem with 'pio run -e production -t uploadfs'."));
  } else {
    Serial.println(F("[BOOT] LittleFS mounted."));
  }

  // 4. Create FreeRTOS isolation queues (Core 0 <-> Core 1)
  prod::g_cmdQueue = xQueueCreate(16, sizeof(prod::ControlCommand));
  prod::g_telemQueue = xQueueCreate(1, sizeof(prod::TelemetryPacket));
  if (prod::g_cmdQueue == nullptr || prod::g_telemQueue == nullptr) {
    Serial.println(F("[FATAL] Failed to create FreeRTOS queues!"));
  }

  // 5. Enable ESP-IDF 4.4 / Core 2.x Task Watchdog (5 s timeout, panic=true)
  esp_task_wdt_init(prod::WDT_TIMEOUT_S, true);

  // 6. Launch Core 1 real-time control task and Core 0 Wi-Fi/WebSocket task
  prod::startControlTask();
  prod::startWebTask();
}

void loop() {
  // All real-time work runs in Core 1 controlTask and Core 0 netTask
  vTaskDelete(nullptr);
}
