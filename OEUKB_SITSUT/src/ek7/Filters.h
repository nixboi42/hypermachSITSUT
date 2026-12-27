// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include <stdint.h>

namespace ek7 {

// One-dimensional Kalman filter for a slowly changing value.
// q is the process noise per second, so the response does not depend on the sample rate.
class Kalman {
 public:
  Kalman(float qPerSecond, float r) : q_(qPerSecond), r_(r) {}
  void reset(float x) { x_ = x; p_ = r_; }
  float update(float z, float dt) {
    p_ += q_ * dt;
    const float k = p_ / (p_ + r_);
    x_ += k * (z - x_);
    p_ *= 1.0f - k;
    return x_;
  }
  float value() const { return x_; }

 private:
  float q_, r_, x_ = 0, p_ = 1;
};

// Altitude and vertical speed from altitude samples. Because it knows the speed it does not
// lag behind a climbing rocket, and predict() tells what the next sample should be.
class AltitudeFilter {
 public:
  // noise: sensor noise in m. agility: how fast the speed may change, m/s^2.
  AltitudeFilter(float noise, float agility) : r_(noise * noise), q_(agility * agility) {}

  void reset(float z) { z_ = z; v_ = 0; p00_ = r_; p01_ = 0; p11_ = 100.0f * 100.0f; }
  float predict(float dt) const { return z_ + v_ * dt; }

  void update(float z, float dt) {
    const float d2 = dt * dt;
    const float a = p00_ + dt * (2 * p01_ + dt * p11_) + q_ * d2 * d2 / 4;
    const float b = p01_ + dt * p11_ + q_ * d2 * dt / 2;
    const float c = p11_ + q_ * d2;
    const float k0 = a / (a + r_), k1 = b / (a + r_);
    const float error = z - predict(dt);
    z_ = predict(dt) + k0 * error;
    v_ += k1 * error;
    p00_ = (1 - k0) * a;
    p01_ = (1 - k0) * b;
    p11_ = c - k1 * b;
  }

  float altitude() const { return z_; }
  float speed() const { return v_; }

 private:
  float r_, q_, z_ = 0, v_ = 0, p00_ = 1, p01_ = 0, p11_ = 1;
};

// True once a condition has held for at least 3 samples in a row and minMs.
class Confirm {
 public:
  bool update(bool condition, uint32_t nowMs, uint32_t minMs) {
    if (!condition) { count_ = 0; return false; }
    if (count_ == 0) sinceMs_ = nowMs;
    if (count_ < 3) count_++;
    return count_ >= 3 && nowMs - sinceMs_ >= minMs;
  }

 private:
  uint8_t count_ = 0;
  uint32_t sinceMs_ = 0;
};

}  // namespace ek7
