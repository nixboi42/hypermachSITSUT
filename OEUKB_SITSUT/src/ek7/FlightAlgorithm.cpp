// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#include "FlightAlgorithm.h"

#include <math.h>

namespace ek7 {
namespace {

constexpr uint8_t kGroundSamples = 5;
constexpr float kBoostAccel = 150.0f;      // m/s^2, bounds how far the trend can bend...
constexpr float kCoastAccel = 40.0f;       // ...and the same once the motor is out
constexpr uint32_t kFaultLimitMs = 3000;  // after this long, believe the new altitude

bool inRange(float v, float lo, float hi) { return isfinite(v) && v >= lo && v <= hi; }

float wrap180(float deg) {
  deg = fmodf(deg + 180.0f, 360.0f);
  return deg < 0 ? deg + 180.0f : deg - 180.0f;
}

float median5(const float* v) {
  float a[5];
  for (int i = 0; i < 5; i++) {
    int j = i;
    for (; j > 0 && a[j - 1] > v[i]; j--) a[j] = a[j - 1];
    a[j] = v[i];
  }
  return a[2];
}

}  // namespace

uint16_t FlightState::statusBits() const {
  return launched << 0 | motorLockoutOver << 1 | minAltitudePassed << 2 | tiltExceeded << 3 |
         descending << 4 | drogue << 5 | belowMainAltitude << 6 | main << 7;
}

// Returns true when altitudeAgl() has a new, trustworthy value.
bool FlightAlgorithm::updateAltitude(float z, uint32_t nowMs) {
  if (!inRange(z, -500.0f, 20000.0f)) return false;

  // The first samples give the ground level, so altitudes above sea level work too.
  if (groundCount_ < kGroundSamples) {
    groundSamples_[groundCount_++] = z;
    if (groundCount_ < kGroundSamples) return false;
    ground_ = peak_ = median5(groundSamples_);
    altitude_.reset(ground_);
    lastAcceptedMs_ = nowMs;
    return true;
  }

  const float dt = (nowMs - lastAcceptedMs_) / 1000.0f;
  const float bend = state_.motorLockoutOver ? kCoastAccel : kBoostAccel;
  const float allowed = c_.altitudeGlitch + 0.5f * bend * dt * dt;
  if (fabsf(z - altitude_.predict(dt)) > allowed) {
    if (nowMs - lastAcceptedMs_ < kFaultLimitMs) return false;
    // Not a glitch. Start over at the new altitude and forget the old peak, so the jump
    // itself cannot look like a descent. On the pad, measure the ground again.
    if (!state_.launched) groundCount_ = 0;
    altitude_.reset(z);
    peak_ = z;
  } else {
    altitude_.update(z, dt);
  }
  lastAcceptedMs_ = nowMs;
  if (altitude_.altitude() > peak_) peak_ = altitude_.altitude();
  return groundCount_ == kGroundSamples;
}

void FlightAlgorithm::update(const Sample& s, uint32_t nowMs) {
  const bool altitudeOk = updateAltitude(s.altitude, nowMs);
  const float agl = altitudeAgl();

  if (!state_.launched) {
    // Total acceleration, so the result does not depend on which axis is "up".
    const float a = sqrtf(s.accelX * s.accelX + s.accelY * s.accelY + s.accelZ * s.accelZ);
    const bool accelOk = inRange(a, 0.0f, 1000.0f);
    const bool byAccel =
        accelOk && launchAccel_.update(a > c_.launchAccel, nowMs, c_.confirmMs);
    // Backup if the accelerometer is wrong or the boost is weak.
    const bool byAltitude =
        altitudeOk && launchAltitude_.update(agl > c_.airborneAltitude, nowMs, c_.confirmMs);
    if (!byAccel && !byAltitude) return;
    state_.launched = true;
    launchMs_ = nowMs;
  }

  if (nowMs - launchMs_ >= c_.motorLockoutMs) state_.motorLockoutOver = true;

  // X is the roll axis; tilt is rotation about Y (pitch) and Z (yaw).
  if (inRange(s.angleY, -720.0f, 720.0f) && inRange(s.angleZ, -720.0f, 720.0f)) {
    const float tilt = fmaxf(fabsf(wrap180(s.angleY)), fabsf(wrap180(s.angleZ)));
    if (tilt_.update(tilt > c_.maxTilt, nowMs, c_.confirmMs)) state_.tiltExceeded = true;
  }

  if (!altitudeOk) return;

  if (minAltitude_.update(agl > c_.minAltitude, nowMs, c_.confirmMs))
    state_.minAltitudePassed = true;

  const bool falling = state_.motorLockoutOver && peakAgl() > c_.airborneAltitude &&
                       altitude_.speed() < 0 && peakAgl() - agl > c_.apogeeDrop;
  if (descending_.update(falling, nowMs, c_.confirmMs)) {
    state_.descending = true;
    state_.drogue = true;
  }

  if (state_.descending &&
      belowMain_.update(agl < c_.mainAltitude, nowMs, c_.confirmMs)) {
    state_.belowMainAltitude = true;
    state_.main = true;
  }
}

}  // namespace ek7
