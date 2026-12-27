// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#include "Sensors.h"

#include <Wire.h>

#include "Config.h"

namespace {
constexpr uint32_t kPeriodMs = 20;
constexpr float kAccelScale = 9.80665f / 2048.0f;  // +-16 g range
constexpr float kGyroScale = 1.0f / 16.4f;         // +-2000 deg/s range
constexpr float kSeaLevelHpa = 1013.25f;

bool answers(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}
}  // namespace

void Sensors::begin() {
  Wire.begin();

  imuOk_ = answers(MPU6050_ADDRESS_USED);
  if (imuOk_) {
    mpu_.initialize();
    // The library default of +-2 g clips long before launch acceleration.
    mpu_.setFullScaleAccelRange(MPU6050_ACCEL_FS_16);
    mpu_.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
    delay(50);
    calibrateGyro();
  }

  baroOk_ = bme_.begin(BME280_ADDRESS_USED);
  if (baroOk_) {
    // The library default takes about 110 ms per reading, too slow for 10 Hz.
    bme_.setSampling(Adafruit_BME280::MODE_NORMAL, Adafruit_BME280::SAMPLING_X1,
                     Adafruit_BME280::SAMPLING_X8, Adafruit_BME280::SAMPLING_NONE,
                     Adafruit_BME280::FILTER_OFF, Adafruit_BME280::STANDBY_MS_0_5);
    delay(50);
  }
  lastMs_ = millis();
}

void Sensors::readGyro(float& x, float& y, float& z) {
  int16_t gx = 0, gy = 0, gz = 0;
  mpu_.getRotation(&gx, &gy, &gz);
  imuToBody(gx * kGyroScale, gy * kGyroScale, gz * kGyroScale, x, y, z);
}

void Sensors::calibrateGyro() {
  constexpr int kReadings = 100;
  constexpr float kStill = 5.0f;  // deg/s spread
  float sum[3] = {}, lo[3], hi[3];
  for (int n = 0; n < kReadings; n++) {
    float w[3];
    readGyro(w[0], w[1], w[2]);
    for (int i = 0; i < 3; i++) {
      sum[i] += w[i];
      if (n == 0 || w[i] < lo[i]) lo[i] = w[i];
      if (n == 0 || w[i] > hi[i]) hi[i] = w[i];
    }
    delay(5);
  }
  for (int i = 0; i < 3; i++)
    if (hi[i] - lo[i] > kStill) return;  // it was moving: better no offset than a wrong one
  for (int i = 0; i < 3; i++) gyroOffset_[i] = sum[i] / kReadings;
}

bool Sensors::update(uint32_t nowMs) {
  const uint32_t elapsed = nowMs - lastMs_;
  if (elapsed < kPeriodMs) return false;
  lastMs_ = nowMs;
  const float dt = min(elapsed, (uint32_t)100) / 1000.0f;  // SUT pauses the sensors
  if (imuOk_) readImu(dt);
  if (baroOk_) readBaro(dt);
  return true;
}

void Sensors::readImu(float dt) {
  int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  imuToBody(ax * kAccelScale, ay * kAccelScale, az * kAccelScale,
            sample_.accelX, sample_.accelY, sample_.accelZ);
  float x, y, z;
  imuToBody(gx * kGyroScale, gy * kGyroScale, gz * kGyroScale, x, y, z);
  attitude_.update(sample_, x - gyroOffset_[0], y - gyroOffset_[1], z - gyroOffset_[2], dt);
}

void Sensors::readBaro(float dt) {
  const float hpa = bme_.readPressure() / 100.0f;
  if (!(hpa > 100.0f && hpa < 1200.0f)) return;  // also catches NaN
  if (!havePressure_) pressure_.reset(hpa);
  havePressure_ = true;
  sample_.pressure = pressure_.update(hpa, dt);
  sample_.altitude = 44330.0f * (1.0f - powf(sample_.pressure / kSeaLevelHpa, 0.1903f));
}
