#include <Arduino.h>
#include <LittleFS.h>
#include <esp_system.h>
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
const char*   g_resetReasonStr = "";

}  // namespace prod

static const char* resetReasonToWarning(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "";
  }
}

void setup() {
  // 1. VERY FIRST LINES: force heaters and cooling fan LOW / 0% PWM before any other init
  pinMode(PIN_HEATER_TOP, OUTPUT);
  digitalWrite(PIN_HEATER_TOP, LOW);
  pinMode(PIN_HEATER_BOT, OUTPUT);
  digitalWrite(PIN_HEATER_BOT, LOW);
  pinMode(PIN_COOLING_FAN, OUTPUT);
  digitalWrite(PIN_COOLING_FAN, LOW);

  ledcSetup(LEDC_CH_TOP, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS);
  ledcWrite(LEDC_CH_TOP, 0);
  ledcAttachPin(PIN_HEATER_TOP, LEDC_CH_TOP);

  ledcSetup(LEDC_CH_BOT, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS);
  ledcWrite(LEDC_CH_BOT, 0);
  ledcAttachPin(PIN_HEATER_BOT, LEDC_CH_BOT);

  pinMode(PIN_LIMIT_TOP, INPUT_PULLUP);

  Serial.begin(115200);
  delay(150);

  // 2. Capture reset reason for Web UI warning banner (TASK_WDT / BROWNOUT)
  const esp_reset_reason_t rr = esp_reset_reason();
  prod::g_resetReasonStr = resetReasonToWarning(rr);
  Serial.printf("\n[BOOT] Hot Embossing V2.1 production firmware starting (reset=%d%s%s)...\n",
                static_cast<int>(rr),
                (prod::g_resetReasonStr[0] != '\0') ? " / " : "",
                prod::g_resetReasonStr);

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

  // 5. Initialize Core 1 control peripherals & Core 0 Wi-Fi / AsyncWebServer
  prod::initControlCore1();
  prod::initWebServer();
  prod::startWebTask();

  // 6. VERY END OF setup(): Enable ESP32 Core 2.0.17 Task Watchdog (8 s) on loopTask
  esp_task_wdt_init(prod::WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);
  Serial.println(F("[BOOT] Task Watchdog enabled (8 s)."));
}

void loop() {
  esp_task_wdt_reset();
  prod::controlLoopTick();
  vTaskDelay(pdMS_TO_TICKS(prod::CTRL_LOOP_PERIOD_MS));
}
