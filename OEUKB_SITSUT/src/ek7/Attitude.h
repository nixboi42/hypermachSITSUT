// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include <math.h>

#include "Sample.h"

namespace ek7 {

// Estimates the body angles for SIT from gyro and accelerometer.
// It tracks the "up" direction in body axes, so it has no trouble at any orientation.
// Angles are 0/0/0 with the nose straight up. Y and Z are corrected by gravity; X (roll)
// is gyro only and drifts slowly, because gravity says nothing about roll when upright.
class Attitude {
 public:
  // Gyro in deg/s, acceleration in m/s^2, both in body axes. Writes the angles into s.
  void update(Sample& s, float gx, float gy, float gz, float dt) {
    const float g = sqrtf(s.accelX * s.accelX + s.accelY * s.accelY + s.accelZ * s.accelZ);
    const bool gravityOnly = g > 0.9f * 9.80665f && g < 1.1f * 9.80665f;

    if (!started_) {
      if (!gravityOnly) return;
      ux_ = s.accelX / g; uy_ = s.accelY / g; uz_ = s.accelZ / g;
      started_ = true;
    }

    // Rotate "up" by the gyro: du/dt = u x w
    const float k = dt * 0.01745329f;
    const float x = ux_ + (uy_ * gz - uz_ * gy) * k;
    const float y = uy_ + (uz_ * gx - ux_ * gz) * k;
    const float z = uz_ + (ux_ * gy - uy_ * gx) * k;
    ux_ = x; uy_ = y; uz_ = z;

    if (gravityOnly) {  // pull slowly towards the measured gravity direction
      const float w = dt / (kTimeConstant + dt);
      ux_ += w * (s.accelX / g - ux_);
      uy_ += w * (s.accelY / g - uy_);
      uz_ += w * (s.accelZ / g - uz_);
    }
    const float n = sqrtf(ux_ * ux_ + uy_ * uy_ + uz_ * uz_);
    if (n > 0) { ux_ /= n; uy_ /= n; uz_ /= n; }

    roll_ += gx * dt;
    if (roll_ > 180.0f) roll_ -= 360.0f;
    if (roll_ < -180.0f) roll_ += 360.0f;

    s.angleX = roll_;
    s.angleY = 57.29578f * atan2f(uz_, ux_);
    s.angleZ = 57.29578f * atan2f(-uy_, sqrtf(ux_ * ux_ + uz_ * uz_));
  }

 private:
  static constexpr float kTimeConstant = 0.5f;  // s
  bool started_ = false;
  float ux_ = 1, uy_ = 0, uz_ = 0, roll_ = 0;
};

}  // namespace ek7
