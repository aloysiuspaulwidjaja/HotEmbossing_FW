#pragma once

#include <stddef.h>
#include <stdint.h>

namespace prod {

class Median3Filter {
 public:
  Median3Filter() : idx_(0), count_(0), last_(0.0f) {
    buf_[0] = 0.0f;
    buf_[1] = 0.0f;
    buf_[2] = 0.0f;
  }

  void reset() {
    buf_[0] = 0.0f;
    buf_[1] = 0.0f;
    buf_[2] = 0.0f;
    idx_ = 0;
    count_ = 0;
    last_ = 0.0f;
  }

  float push(float x) {
    buf_[idx_] = x;
    idx_ = static_cast<uint8_t>((idx_ + 1U) % 3U);
    if (count_ < 3U) {
      ++count_;
    }

    if (count_ == 1U) {
      last_ = buf_[0];
    } else if (count_ == 2U) {
      last_ = 0.5f * (buf_[0] + buf_[1]);
    } else {
      const float a = buf_[0];
      const float b = buf_[1];
      const float c = buf_[2];
      if ((a <= b && b <= c) || (c <= b && b <= a)) {
        last_ = b;
      } else if ((b <= a && a <= c) || (c <= a && a <= b)) {
        last_ = a;
      } else {
        last_ = c;
      }
    }
    return last_;
  }

  float value() const { return last_; }
  uint8_t count() const { return count_; }

 private:
  float   buf_[3];
  uint8_t idx_;
  uint8_t count_;
  float   last_;
};

class EmaFilter {
 public:
  explicit EmaFilter(float alpha)
      : alpha_(alpha), val_(0.0f), initialized_(false) {}

  void reset() {
    val_ = 0.0f;
    initialized_ = false;
  }

  float update(float x) {
    if (!initialized_) {
      val_ = x;
      initialized_ = true;
    } else {
      val_ = (alpha_ * x) + ((1.0f - alpha_) * val_);
    }
    return val_;
  }

  float value() const { return val_; }
  bool isInitialized() const { return initialized_; }

 private:
  float alpha_;
  float val_;
  bool  initialized_;
};

template <size_t Capacity = 128>
class SlidingRegression {
 public:
  explicit SlidingRegression(float windowSec)
      : windowSec_(windowSec), head_(0), count_(0), slope_(0.0f) {}

  void clear() {
    head_ = 0;
    count_ = 0;
    slope_ = 0.0f;
  }

  void push(float nowSec, float y) {
    const size_t writeIdx = (head_ + count_) % Capacity;
    if (count_ < Capacity) {
      buf_[writeIdx].t = nowSec;
      buf_[writeIdx].y = y;
      ++count_;
    } else {
      // Overwrite oldest entry
      buf_[head_].t = nowSec;
      buf_[head_].y = y;
      head_ = (head_ + 1U) % Capacity;
    }

    // Drop samples older than windowSec_
    while (count_ > 0U && (nowSec - buf_[head_].t) > windowSec_) {
      head_ = (head_ + 1U) % Capacity;
      --count_;
    }

    computeSlope();
  }

  float slope() const { return slope_; }

  bool isValid() const {
    if (count_ < 10U) {
      return false;
    }
    const size_t lastIdx = (head_ + count_ - 1U) % Capacity;
    const float spanSec = buf_[lastIdx].t - buf_[head_].t;
    return spanSec >= 5.0f;
  }

  size_t count() const { return count_; }

 private:
  struct Sample {
    float t;
    float y;
  };

  void computeSlope() {
    if (count_ < 2U) {
      slope_ = 0.0f;
      return;
    }
    const float t0 = buf_[head_].t;
    double sumDt = 0.0;
    double sumY = 0.0;
    double sumDtY = 0.0;
    double sumDt2 = 0.0;

    for (size_t i = 0; i < count_; ++i) {
      const Sample& s = buf_[(head_ + i) % Capacity];
      const double dt = static_cast<double>(s.t - t0);
      const double y = static_cast<double>(s.y);
      sumDt += dt;
      sumY += y;
      sumDtY += dt * y;
      sumDt2 += dt * dt;
    }

    const double n = static_cast<double>(count_);
    const double denom = (n * sumDt2) - (sumDt * sumDt);
    if (denom > 1e-9) {
      slope_ = static_cast<float>(((n * sumDtY) - (sumDt * sumY)) / denom);
    } else {
      slope_ = 0.0f;
    }
  }

  Sample buf_[Capacity];
  float  windowSec_;
  size_t head_;
  size_t count_;
  float  slope_;
};

}  // namespace prod
