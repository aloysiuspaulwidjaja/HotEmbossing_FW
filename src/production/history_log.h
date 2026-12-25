#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "config_prod.h"
#include "hw_config.h"

namespace prod {

// Compact packed sample (30 bytes x 2400 = 72,000 bytes static RAM, zero heap)
struct __attribute__((packed)) HistorySample {
  uint32_t timeDeciS;     // logTime_s * 10
  int32_t  forceN_x100;   // force_N * 100
  int32_t  posUm;         // pos_mm * 1000
  int16_t  topC_x100;     // top_C * 100
  int16_t  botC_x100;     // bot_C * 100
  uint16_t pwmTop_x10;    // pwm_top * 10
  uint16_t pwmBot_x10;    // pwm_bot * 10
  int32_t  dxdt_x100000;  // dxdt * 100000 (full 5-decimal precision)
  int32_t  dFdt_x1000;    // dFdt * 1000 (full 3-decimal precision)
  uint8_t  state;         // FsmState
  uint8_t  heaterMode;    // HeaterMode
};

static_assert(sizeof(HistorySample) == 30, "HistorySample must be 30 bytes");

struct StreamSnapshot {
  size_t   startIdx;
  size_t   totalRows;
  uint32_t generation;
  Recipe   recipe;
  float    kEff;
  float    kp;
};

class HistoryRingBuffer {
 public:
  HistoryRingBuffer()
      : head_(0),
        count_(0),
        generation_(1),
        logStartMs_(0),
        metaRecipe_(makeDefaultRecipe()),
        metaKEff_(EMBOSS_KEFF_INIT),
        metaKp_(1.0f / (EMBOSS_KEFF_INIT * EMBOSS_TAU_DES_S)),
        mux_(portMUX_INITIALIZER_UNLOCKED) {}

  void clear(uint32_t nowMs, const Recipe& r) {
    portENTER_CRITICAL(&mux_);
    head_ = 0;
    count_ = 0;
    ++generation_;
    logStartMs_ = nowMs;
    metaRecipe_ = r;
    metaKEff_ = EMBOSS_KEFF_INIT;
    metaKp_ = 1.0f / (EMBOSS_KEFF_INIT * EMBOSS_TAU_DES_S);
    portEXIT_CRITICAL(&mux_);
  }

  void updateRecipeMeta(const Recipe& r) {
    portENTER_CRITICAL(&mux_);
    metaRecipe_ = r;
    portEXIT_CRITICAL(&mux_);
  }

  void updateStiffnessMeta(float kEff, float kp) {
    portENTER_CRITICAL(&mux_);
    metaKEff_ = kEff;
    metaKp_ = kp;
    portEXIT_CRITICAL(&mux_);
  }

  float logTimeSec(uint32_t nowMs) {
    uint32_t startMs = 0;
    portENTER_CRITICAL(&mux_);
    startMs = logStartMs_;
    portEXIT_CRITICAL(&mux_);
    return static_cast<float>(nowMs - startMs) / 1000.0f;
  }

  void getMeta(uint32_t& genOut, uint16_t& countOut, uint32_t& startMsOut) {
    portENTER_CRITICAL(&mux_);
    genOut = generation_;
    countOut = static_cast<uint16_t>(count_);
    startMsOut = logStartMs_;
    portEXIT_CRITICAL(&mux_);
  }

  uint32_t generation() {
    uint32_t g = 0;
    portENTER_CRITICAL(&mux_);
    g = generation_;
    portEXIT_CRITICAL(&mux_);
    return g;
  }

  void push(const TelemetryPacket& t, float logTimeS) {
    HistorySample s{};
    s.timeDeciS   = clampU32FromFloat(logTimeS * 10.0f, 0xFFFFFFFFUL);
    s.forceN_x100 = clampI32FromFloat(t.forceN * 100.0f, -2147483640.0f, 2147483640.0f);
    s.posUm       = clampI32FromFloat(t.posMm * 1000.0f, -2147483640.0f, 2147483640.0f);
    s.topC_x100   = clampI16FromFloat(t.topTempC * 100.0f);
    s.botC_x100   = clampI16FromFloat(t.botTempC * 100.0f);
    s.pwmTop_x10  = clampU16FromFloat(t.pwmTopPct * 10.0f, 1000.0f);
    s.pwmBot_x10  = clampU16FromFloat(t.pwmBotPct * 10.0f, 1000.0f);
    s.dxdt_x100000 = clampI32FromFloat(t.dxdtMmS * 100000.0f, -2147483640.0f, 2147483640.0f);
    s.dFdt_x1000   = clampI32FromFloat(t.dFdtNS * 1000.0f, -2147483640.0f, 2147483640.0f);
    s.state        = static_cast<uint8_t>(t.state);
    s.heaterMode   = t.recipe.heaterMode;

    portENTER_CRITICAL(&mux_);
    buf_[head_] = s;
    head_ = (head_ + 1U) % HISTORY_CAPACITY;
    if (count_ < HISTORY_CAPACITY) {
      ++count_;
    }
    portEXIT_CRITICAL(&mux_);
  }

  StreamSnapshot takeSnapshot() {
    StreamSnapshot snap{};
    portENTER_CRITICAL(&mux_);
    snap.startIdx = (head_ + HISTORY_CAPACITY - count_) % HISTORY_CAPACITY;
    snap.totalRows = count_;
    snap.generation = generation_;
    snap.recipe = metaRecipe_;
    snap.kEff = metaKEff_;
    snap.kp = metaKp_;
    portEXIT_CRITICAL(&mux_);
    return snap;
  }

  size_t copyBatch(const StreamSnapshot& snap,
                   size_t cursor,
                   HistorySample* outBatch,
                   size_t maxBatch,
                   bool& genMismatch) {
    genMismatch = false;
    size_t copied = 0;
    portENTER_CRITICAL(&mux_);
    if (generation_ != snap.generation) {
      genMismatch = true;
    } else if (cursor < snap.totalRows) {
      size_t avail = snap.totalRows - cursor;
      copied = (avail < maxBatch) ? avail : maxBatch;
      for (size_t i = 0; i < copied; ++i) {
        const size_t idx = (snap.startIdx + cursor + i) % HISTORY_CAPACITY;
        outBatch[i] = buf_[idx];
      }
    }
    portEXIT_CRITICAL(&mux_);
    return copied;
  }

  static size_t formatHeaderBlock(const StreamSnapshot& snap, char* dst, size_t dstLen) {
    const Recipe& r = snap.recipe;
    const int n = snprintf(
        dst, dstLen,
        "# fwVersion=%s\n"
        "# embossTemp=%.1f C\n"
        "# demoldTemp=%.1f C\n"
        "# targetForce=%.1f N\n"
        "# processMode=%s\n"
        "# coolingMode=%s\n"
        "# heaterMode=%s\n"
        "# soakTime=%lu s\n"
        "# embossMin=%lu s\n"
        "# dxdtExit=%.5f mm/s\n"
        "# dFdtExit=%.3f N/s\n"
        "# kEff_N_mm=%.2f\n"
        "# Kp_mm_s_N=%.6f\n"
        "# HX711_CAL_FACTOR_N=%.4f\n"
        "time_s,state,top_C,bot_C,pwm_top,pwm_bot,force_N,pos_mm,dxdt,dFdt,heater_mode\n",
        FW_VERSION,
        r.embossTempC,
        r.demoldTempC,
        r.targetForceN,
        processModeToStr(r.processMode),
        coolingModeToStr(r.coolingMode),
        heaterModeToStr(r.heaterMode),
        static_cast<unsigned long>(r.soakTimeS),
        static_cast<unsigned long>(r.embossMinS),
        r.dxdtThreshMmS,
        r.dFdtThreshNS,
        snap.kEff,
        snap.kp,
        HX711_CAL_FACTOR_N);
    if (n < 0) return 0;
    return (static_cast<size_t>(n) >= dstLen) ? (dstLen - 1) : static_cast<size_t>(n);
  }

  static size_t formatCsvRow(const HistorySample& s, char* dst, size_t dstLen) {
    const int n = snprintf(
        dst, dstLen,
        "%.1f,%s,%.2f,%.2f,%.1f,%.1f,%.2f,%.3f,%.5f,%.3f,%s\n",
        static_cast<float>(s.timeDeciS) / 10.0f,
        fsmStateToStr(static_cast<FsmState>(s.state)),
        static_cast<float>(s.topC_x100) / 100.0f,
        static_cast<float>(s.botC_x100) / 100.0f,
        static_cast<float>(s.pwmTop_x10) / 10.0f,
        static_cast<float>(s.pwmBot_x10) / 10.0f,
        static_cast<float>(s.forceN_x100) / 100.0f,
        static_cast<float>(s.posUm) / 1000.0f,
        static_cast<float>(s.dxdt_x100000) / 100000.0f,
        static_cast<float>(s.dFdt_x1000) / 1000.0f,
        heaterModeToStr(s.heaterMode));
    if (n < 0) return 0;
    return (static_cast<size_t>(n) >= dstLen) ? (dstLen - 1) : static_cast<size_t>(n);
  }

 private:
  static int16_t clampI16FromFloat(float v) {
    if (!isfinite(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return static_cast<int16_t>(lroundf(v));
  }

  static uint16_t clampU16FromFloat(float v, float hi) {
    if (!isfinite(v) || v < 0.0f) return 0;
    if (v > hi) return static_cast<uint16_t>(hi);
    return static_cast<uint16_t>(lroundf(v));
  }

  static int32_t clampI32FromFloat(float v, float lo, float hi) {
    if (!isfinite(v)) return 0;
    if (v < lo) return static_cast<int32_t>(lo);
    if (v > hi) return static_cast<int32_t>(hi);
    return static_cast<int32_t>(lroundf(v));
  }

  static uint32_t clampU32FromFloat(float v, uint32_t hi) {
    if (!isfinite(v) || v < 0.0f) return 0;
    if (v > static_cast<float>(hi)) return hi;
    return static_cast<uint32_t>(lroundf(v));
  }

  HistorySample buf_[HISTORY_CAPACITY];
  size_t        head_;
  size_t        count_;
  uint32_t      generation_;
  uint32_t      logStartMs_;
  Recipe        metaRecipe_;
  float         metaKEff_;
  float         metaKp_;
  portMUX_TYPE  mux_;
};

extern HistoryRingBuffer g_history;

}  // namespace prod
