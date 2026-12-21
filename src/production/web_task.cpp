#include "web_task.h"

#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <ctype.h>
#include <memory>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config_prod.h"
#include "history_log.h"

namespace prod {
namespace {

TaskHandle_t    s_webTaskHandle = nullptr;
AsyncWebServer  s_server(80);
AsyncWebSocket  s_ws("/ws");

portMUX_TYPE    s_telemMux = portMUX_INITIALIZER_UNLOCKED;
TelemetryPacket s_cachedTelem{};
bool            s_telemCacheReady = false;

void initDefaultCachedTelem() {
  portENTER_CRITICAL(&s_telemMux);
  if (!s_telemCacheReady) {
    memset(&s_cachedTelem, 0, sizeof(s_cachedTelem));
    s_cachedTelem.state = STATE_IDLE;
    s_cachedTelem.faultCode = FAULT_NONE;
    s_cachedTelem.logGen = 1;
    s_cachedTelem.logCap = static_cast<uint16_t>(HISTORY_CAPACITY);
    s_cachedTelem.recipeRev = 1;
    strncpy(s_cachedTelem.statusMsg, "Initializing...", sizeof(s_cachedTelem.statusMsg) - 1);
    s_cachedTelem.recipe = makeDefaultRecipe();
    s_telemCacheReady = true;
  }
  portEXIT_CRITICAL(&s_telemMux);
}

void sanitizeJsonText(const char* src, char* dst, size_t dstLen) {
  if (dstLen == 0) return;
  size_t j = 0;
  for (size_t i = 0; src[i] != '\0' && j + 1 < dstLen; ++i) {
    const unsigned char c = static_cast<unsigned char>(src[i]);
    if (c == '"' || c == '\\') {
      dst[j++] = '\'';
    } else if (c < 0x20 || c == 0x7F) {
      dst[j++] = ' ';
    } else {
      dst[j++] = static_cast<char>(c);
    }
  }
  dst[j] = '\0';
}

size_t formatTelemetryJson(const TelemetryPacket& t, char* buf, size_t bufLen) {
  char safeMsg[96];
  char safeReset[32];
  sanitizeJsonText(t.statusMsg, safeMsg, sizeof(safeMsg));
  sanitizeJsonText(g_resetReasonStr != nullptr ? g_resetReasonStr : "", safeReset, sizeof(safeReset));

  const int n = snprintf(
      buf, bufLen,
      "{\"uptime_ms\":%lu,\"cycle_s\":%.1f,\"stage_s\":%lu,"
      "\"logTime_s\":%.1f,\"logGen\":%lu,\"logCount\":%u,\"logCap\":%u,"
      "\"recipe_rev\":%lu,\"resetReason\":\"%s\","
      "\"state\":\"%s\",\"fault\":\"%s\",\"msg\":\"%s\","
      "\"top_c\":%.2f,\"bot_c\":%.2f,\"top_mv\":%.1f,\"bot_mv\":%.1f,"
      "\"pwm_top\":%.1f,\"pwm_bot\":%.1f,"
      "\"force_n\":%.2f,\"force_med\":%.2f,\"mpa\":%.3f,"
      "\"pos_mm\":%.3f,\"dxdt\":%.5f,\"dFdt\":%.3f,"
      "\"fan\":%d,\"lim\":%d,\"homed\":%d,\"hx_ok\":%d,\"hx_cal\":%d,"
      "\"man_heat\":%d,\"tare_busy\":%d,\"moving\":%d,\"hold\":%d,"
      "\"recipe\":{"
      "\"emboss_c\":%.1f,\"demold_c\":%.1f,\"force_n\":%.1f,"
      "\"mode\":%u,\"cool\":%u,\"heat_mode\":%u,"
      "\"soak_s\":%lu,\"e_min\":%lu,\"e_max\":%lu,\"e_fix\":%lu,"
      "\"r_min\":%lu,\"r_max\":%lu,\"r_fix\":%lu,"
      "\"dxdt_th\":%.4f,\"dfdt_th\":%.2f"
      "}}",
      static_cast<unsigned long>(t.uptimeMs),
      t.cycleTimeS,
      static_cast<unsigned long>(t.stateElapsedS),
      t.logTimeS,
      static_cast<unsigned long>(t.logGen),
      static_cast<unsigned>(t.logCount),
      static_cast<unsigned>(t.logCap),
      static_cast<unsigned long>(t.recipeRev),
      safeReset,
      fsmStateToStr(t.state),
      faultCodeToStr(t.faultCode),
      safeMsg,
      t.topTempC,
      t.botTempC,
      t.topMv,
      t.botMv,
      t.pwmTopPct,
      t.pwmBotPct,
      t.forceN,
      t.forceMedianN,
      t.pressureMPa,
      t.posMm,
      t.dxdtMmS,
      t.dFdtNS,
      t.fanOn ? 1 : 0,
      t.limitTrig ? 1 : 0,
      t.isHomed ? 1 : 0,
      t.hxReady ? 1 : 0,
      t.hxCalibrated ? 1 : 0,
      t.manualPreheat ? 1 : 0,
      t.manualTareBusy ? 1 : 0,
      t.stepperRunning ? 1 : 0,
      t.embossHoldActive ? 1 : 0,
      t.recipe.embossTempC,
      t.recipe.demoldTempC,
      t.recipe.targetForceN,
      static_cast<unsigned>(t.recipe.processMode),
      static_cast<unsigned>(t.recipe.coolingMode),
      static_cast<unsigned>(t.recipe.heaterMode),
      static_cast<unsigned long>(t.recipe.soakTimeS),
      static_cast<unsigned long>(t.recipe.embossMinS),
      static_cast<unsigned long>(t.recipe.embossMaxS),
      static_cast<unsigned long>(t.recipe.embossFixedS),
      static_cast<unsigned long>(t.recipe.relaxMinS),
      static_cast<unsigned long>(t.recipe.relaxMaxS),
      static_cast<unsigned long>(t.recipe.relaxFixedS),
      t.recipe.dxdtThreshMmS,
      t.recipe.dFdtThreshNS);

  if (n < 0) return 0;
  return (static_cast<size_t>(n) >= bufLen) ? (bufLen - 1) : static_cast<size_t>(n);
}

// =============================================================================
// Zero-Allocation JSON Field Parsers (Fixed C Buffers)
// =============================================================================
const char* findJsonValue(const char* json, const char* key) {
  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (p == nullptr) return nullptr;
  p += strlen(pattern);
  while (*p != '\0' && isspace(static_cast<unsigned char>(*p))) ++p;
  if (*p != ':') return nullptr;
  ++p;
  while (*p != '\0' && isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}

bool parseJsonStr(const char* json, const char* key, char* out, size_t outLen) {
  const char* v = findJsonValue(json, key);
  if (v == nullptr || *v != '"' || outLen == 0) return false;
  ++v;
  size_t i = 0;
  while (*v != '\0' && *v != '"' && i + 1 < outLen) {
    out[i++] = *v++;
  }
  out[i] = '\0';
  return true;
}

bool parseJsonFloat(const char* json, const char* key, float* out) {
  const char* v = findJsonValue(json, key);
  if (v == nullptr) return false;
  char* endPtr = nullptr;
  const float val = strtof(v, &endPtr);
  if (endPtr == v) return false;
  *out = val;
  return true;
}

bool parseJsonU32(const char* json, const char* key, uint32_t* out) {
  const char* v = findJsonValue(json, key);
  if (v == nullptr) return false;
  char* endPtr = nullptr;
  const unsigned long val = strtoul(v, &endPtr, 10);
  if (endPtr == v) return false;
  *out = static_cast<uint32_t>(val);
  return true;
}

bool parseJsonBool(const char* json, const char* key, bool* out) {
  const char* v = findJsonValue(json, key);
  if (v == nullptr) return false;
  if (strncmp(v, "true", 4) == 0 || *v == '1') {
    *out = true;
    return true;
  }
  if (strncmp(v, "false", 5) == 0 || *v == '0') {
    *out = false;
    return true;
  }
  return false;
}

void parseRecipeFields(const char* json, Recipe& r) {
  float fVal = 0.0f;
  uint32_t uVal = 0;

  if (parseJsonFloat(json, "emboss_c", &fVal)) r.embossTempC = fVal;
  if (parseJsonFloat(json, "demold_c", &fVal)) r.demoldTempC = fVal;
  if (parseJsonFloat(json, "force_n", &fVal))  r.targetForceN = fVal;
  if (parseJsonU32(json, "mode", &uVal))       r.processMode = (uVal != 0) ? MODE_FIXED : MODE_ADAPTIVE;
  if (parseJsonU32(json, "cool", &uVal))       r.coolingMode = (uVal != 0) ? COOL_HOLD_PACKING : COOL_POSITION_LOCK;
  if (parseJsonU32(json, "heat_mode", &uVal))  r.heaterMode = static_cast<uint8_t>(uVal);
  if (parseJsonU32(json, "soak_s", &uVal))     r.soakTimeS = uVal;
  if (parseJsonU32(json, "e_min", &uVal))      r.embossMinS = uVal;
  if (parseJsonU32(json, "e_max", &uVal))      r.embossMaxS = uVal;
  if (parseJsonU32(json, "e_fix", &uVal))      r.embossFixedS = uVal;
  if (parseJsonU32(json, "r_min", &uVal))      r.relaxMinS = uVal;
  if (parseJsonU32(json, "r_max", &uVal))      r.relaxMaxS = uVal;
  if (parseJsonU32(json, "r_fix", &uVal))      r.relaxFixedS = uVal;
  if (parseJsonFloat(json, "dxdt_th", &fVal))  r.dxdtThreshMmS = fVal;
  if (parseJsonFloat(json, "dfdt_th", &fVal))  r.dFdtThreshNS = fVal;
  sanitizeRecipe(r);
}

void dispatchWsCommand(const char* json) {
  if (g_cmdQueue == nullptr) return;

  char cmdStr[32];
  if (!parseJsonStr(json, "cmd", cmdStr, sizeof(cmdStr))) {
    return;
  }

  ControlCommand cmd{};
  cmd.type = CMD_NONE;

  // Start from current cached recipe so partial updates preserve fields
  portENTER_CRITICAL(&s_telemMux);
  cmd.recipe = s_cachedTelem.recipe;
  portEXIT_CRITICAL(&s_telemMux);

  bool isUrgent = false;

  if (strcmp(cmdStr, "estop") == 0) {
    cmd.type = CMD_ESTOP;
    isUrgent = true;
  } else if (strcmp(cmdStr, "clear_fault") == 0) {
    cmd.type = CMD_CLEAR_FAULT;
  } else if (strcmp(cmdStr, "clear_log") == 0) {
    cmd.type = CMD_CLEAR_LOG;
  } else if (strcmp(cmdStr, "start_cycle") == 0) {
    parseRecipeFields(json, cmd.recipe);
    cmd.type = CMD_START_CYCLE;
  } else if (strcmp(cmdStr, "save_recipe") == 0 || strcmp(cmdStr, "set_recipe") == 0) {
    parseRecipeFields(json, cmd.recipe);
    cmd.type = CMD_SET_RECIPE;
  } else if (strcmp(cmdStr, "ack_done") == 0) {
    cmd.type = CMD_ACK_DONE;
  } else if (strcmp(cmdStr, "home") == 0) {
    cmd.type = CMD_HOME;
  } else if (strcmp(cmdStr, "preheat_only") == 0 || strcmp(cmdStr, "preheat") == 0) {
    cmd.type = CMD_PREHEAT_ONLY;
  } else if (strcmp(cmdStr, "stop_heaters") == 0) {
    cmd.type = CMD_STOP_HEATERS;
  } else if (strcmp(cmdStr, "fan") == 0) {
    bool on = false;
    parseJsonBool(json, "on", &on);
    cmd.argBool = on;
    cmd.type = CMD_SET_FAN;
  } else if (strcmp(cmdStr, "tare") == 0) {
    cmd.type = CMD_MANUAL_TARE;
  } else if (strcmp(cmdStr, "jog") == 0) {
    float mm = 0.0f;
    if (parseJsonFloat(json, "mm", &mm)) {
      cmd.argFloat = mm;
      cmd.type = CMD_JOG;
    }
  }

  if (cmd.type == CMD_NONE) return;

  if (isUrgent) {
    xQueueSendToFront(g_cmdQueue, &cmd, 0);
  } else {
    xQueueSend(g_cmdQueue, &cmd, 0);
  }
}

void onWsEvent(AsyncWebSocket* /*server*/,
               AsyncWebSocketClient* client,
               AwsEventType type,
               void* arg,
               uint8_t* data,
               size_t len) {
  if (type == WS_EVT_CONNECT) {
    // Prevent slow/half-open SoftAP clients from tearing down on transient queue fill
    client->setCloseClientOnQueueFull(false);

    // Push current state & recipe immediately to newly connected client
    TelemetryPacket snap{};
    portENTER_CRITICAL(&s_telemMux);
    snap = s_cachedTelem;
    portEXIT_CRITICAL(&s_telemMux);

    char jsonBuf[1152];
    const size_t n = formatTelemetryJson(snap, jsonBuf, sizeof(jsonBuf));
    if (n > 0) {
      client->text(jsonBuf, n);
    }
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
    if (info != nullptr && info->final && info->index == 0 && info->len == len &&
        info->opcode == WS_TEXT && len > 0) {
      char payload[512];
      const size_t copyLen = (len < sizeof(payload) - 1) ? len : (sizeof(payload) - 1);
      memcpy(payload, data, copyLen);
      payload[copyLen] = '\0';
      dispatchWsCommand(payload);
    }
  }
}

struct CsvStreamState {
  StreamSnapshot snap;
  size_t         cursor;
  char           headerBuf[448];
  size_t         headerLen;
  size_t         headerOffset;
};

void netTaskEntry(void* /*pvParameters*/) {
  uint32_t lastBroadcastMs = 0;
  uint32_t lastCleanupMs = 0;
  FsmState lastBroadcastState = STATE_IDLE;
  uint32_t lastBroadcastRecipeRev = 0;
  uint32_t lastBroadcastLogGen = 0;
  char jsonBuf[1152];

  for (;;) {
    bool gotNew = false;
    TelemetryPacket latest{};

    if (g_telemQueue != nullptr &&
        xQueueReceive(g_telemQueue, &latest, pdMS_TO_TICKS(50)) == pdTRUE) {
      gotNew = true;
      portENTER_CRITICAL(&s_telemMux);
      s_cachedTelem = latest;
      s_telemCacheReady = true;
      portEXIT_CRITICAL(&s_telemMux);
    }

    const uint32_t now = millis();

    // Periodic client cleanup prevents leaked socket slots
    if (now - lastCleanupMs >= WS_CLEANUP_MS) {
      lastCleanupMs = now;
      s_ws.cleanupClients();
    }

    // Broadcast telemetry per client (checking WS_CONNECTED && canSend()) so slow sockets cannot jam AsyncTCP
    const bool stateChanged = gotNew && (latest.state != lastBroadcastState);
    const bool recipeChanged = gotNew && (latest.recipeRev != lastBroadcastRecipeRev);
    const bool logGenChanged = gotNew && (latest.logGen != lastBroadcastLogGen);

    if (s_ws.count() > 0 &&
        (stateChanged || recipeChanged || logGenChanged || (now - lastBroadcastMs >= TELEM_PERIOD_MS))) {
      lastBroadcastMs = now;

      TelemetryPacket snap{};
      portENTER_CRITICAL(&s_telemMux);
      snap = s_cachedTelem;
      portEXIT_CRITICAL(&s_telemMux);

      lastBroadcastState = snap.state;
      lastBroadcastRecipeRev = snap.recipeRev;
      lastBroadcastLogGen = snap.logGen;

      const size_t n = formatTelemetryJson(snap, jsonBuf, sizeof(jsonBuf));
      if (n > 0) {
        for (auto& c : s_ws.getClients()) {
          if (c.status() == WS_CONNECTED && !c.shouldBeDeleted() && c.canSend()) {
            c.text(jsonBuf, n);
          }
        }
      }
    }
  }
}

}  // namespace

void initWebServer() {
  initDefaultCachedTelem();

  // Wi-Fi SoftAP (192.168.4.1)
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(
      IPAddress(AP_IP_A, AP_IP_B, AP_IP_C, AP_IP_D),
      IPAddress(AP_IP_A, AP_IP_B, AP_IP_C, AP_IP_D),
      IPAddress(255, 255, 255, 0));
  const bool apOk = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.printf("[NET] Wi-Fi AP %s | SSID=%s | IP=%s | Sleep=OFF\n",
                apOk ? "STARTED" : "FAILED",
                AP_SSID,
                WiFi.softAPIP().toString().c_str());

  s_ws.onEvent(onWsEvent);
  s_server.addHandler(&s_ws);

  s_server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (LittleFS.exists("/index.html")) {
      request->send(LittleFS, "/index.html", "text/html");
    } else {
      request->send(404, "text/plain", "index.html missing from LittleFS");
    }
  });

  // Bounds-safe, snapshot-stable chunked CSV export (zero String allocation)
  s_server.on("/api/history.csv", HTTP_GET, [](AsyncWebServerRequest* request) {
    auto state = std::make_shared<CsvStreamState>();
    state->snap = g_history.takeSnapshot();
    state->cursor = 0;
    state->headerOffset = 0;
    state->headerLen = HistoryRingBuffer::formatHeaderBlock(
        state->snap.recipe, state->headerBuf, sizeof(state->headerBuf));

    AsyncWebServerResponse* response = request->beginChunkedResponse(
        "text/csv",
        [state](uint8_t* buffer, size_t maxLen, size_t /*index*/) -> size_t {
          // Abort cleanly if log generation changed mid-stream
          if (g_history.generation() != state->snap.generation) {
            return 0;
          }

          size_t written = 0;

          // 1. Stream '#' recipe metadata comments + CSV header with byte-offset cursor
          if (state->headerOffset < state->headerLen) {
            const size_t avail = state->headerLen - state->headerOffset;
            const size_t take = (avail <= maxLen) ? avail : maxLen;
            memcpy(buffer, state->headerBuf + state->headerOffset, take);
            state->headerOffset += take;
            written += take;
            if (state->headerOffset < state->headerLen || written == maxLen) {
              return written;
            }
          }

          // 2. Stream data rows in 16-sample batches copied under spinlock, formatted outside
          constexpr size_t BATCH_MAX = 16;
          HistorySample batch[BATCH_MAX];
          char rowBuf[144];

          while (written < maxLen && state->cursor < state->snap.totalRows) {
            bool genMismatch = false;
            const size_t nCopied = g_history.copyBatch(
                state->snap, state->cursor, batch, BATCH_MAX, genMismatch);
            if (genMismatch) {
              return 0;
            }
            if (nCopied == 0) {
              break;
            }

            bool bufferFull = false;
            for (size_t i = 0; i < nCopied; ++i) {
              const size_t rowLen = HistoryRingBuffer::formatCsvRow(
                  batch[i], rowBuf, sizeof(rowBuf));
              if (rowLen == 0) {
                ++state->cursor;
                continue;
              }
              // Never exceed maxLen; only advance cursor for rows that fit
              if (written + rowLen > maxLen) {
                bufferFull = true;
                break;
              }
              memcpy(buffer + written, rowBuf, rowLen);
              written += rowLen;
              ++state->cursor;
            }

            if (bufferFull) {
              break;
            }
          }

          return written;
        });

    response->addHeader("Content-Disposition", "attachment; filename=\"hot_emboss_esp32_log.csv\"");
    response->addHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    request->send(response);
  });

  s_server.onNotFound([](AsyncWebServerRequest* request) {
    request->send(404, "text/plain", "Not Found");
  });

  s_server.begin();
  Serial.println(F("[NET] AsyncWebServer + WebSocket (/ws) + /api/history.csv online."));
}

void startWebTask() {
  xTaskCreatePinnedToCore(
      netTaskEntry,
      "net_core0",
      WEB_TASK_STACK,
      nullptr,
      WEB_TASK_PRIO,
      &s_webTaskHandle,
      0);
}

}  // namespace prod
