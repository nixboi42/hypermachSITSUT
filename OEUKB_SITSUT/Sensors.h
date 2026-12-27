// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include <Adafruit_BME280.h>
#include <MPU6050.h>

#include "src/ek7/Attitude.h"
#include "src/ek7/Filters.h"

// MPU6050 + BME280. Produces an ek7::Sample in the required units and body axes at 50 Hz.
// To use other sensors, replace this class; nothing else depends on the hardware.
class Sensors {
 public:
  void begin();                  // keep the board still: measures the gyro offset
  bool update(uint32_t nowMs);   // true when sample() is new
  const ek7::Sample& sample() const { return sample_; }

  bool imuOk() const { return imuOk_; }
  bool baroOk() const { return baroOk_; }

 private:
  void readGyro(float& x, float& y, float& z);  // deg/s, body axes, offset not removed
  void calibrateGyro();
  void readImu(float dt);
  void readBaro(float dt);

  MPU6050 mpu_;
  Adafruit_BME280 bme_;
  bool imuOk_ = false, baroOk_ = false;
  bool havePressure_ = false;
  float gyroOffset_[3] = {};
  uint32_t lastMs_ = 0;
  ek7::Attitude attitude_;
  ek7::Kalman pressure_{5.0f, 10.0f};
  ek7::Sample sample_;
};
