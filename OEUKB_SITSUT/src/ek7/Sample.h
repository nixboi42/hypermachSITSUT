// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once

namespace ek7 {

// One set of measurements, in the units and body axes of the TEKNOFEST 2026 Rocket Competition
// Ö-UKB requirements (section 1.2, Tablo 2).
// Body axes: +X towards the nose, +Y right, +Z completes the right-handed set.
// Both the real sensors and the synthetic SUT packets are turned into this struct,
// so the flight algorithm never knows where the data came from.
struct Sample {
  float altitude = 0;  // m
  float pressure = 0;  // mBar
  float accelX = 0, accelY = 0, accelZ = 0;  // m/s^2
  float angleX = 0, angleY = 0, angleZ = 0;  // degrees
};

}  // namespace ek7
