// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include <Arduino.h>

#include "src/ek7/FlightAlgorithm.h"

// Everything you normally change is in this file. Values marked PLACEHOLDER are not known yet
// and must be set before the firmware is used on real hardware (see README).

// ---------------------------------------------------------------------------------------
// Board
// ---------------------------------------------------------------------------------------

// PLACEHOLDER. GPIO numbers, not physical pin numbers. 30 and 31 are the values from the 2026-04-10
// version; a standard Pico only has GPIO 0-29, so the build stops until these are right.
#ifndef PYRO_ANA
#define PYRO_ANA 30         // main parachute
#endif
#ifndef PYRO_SURUKLENME
#define PYRO_SURUKLENME 31  // drogue parachute
#endif

#define TEST_SERIAL Serial1  // UART wired to the MAX3232 (Pico: TX = GP0, RX = GP1)

constexpr uint8_t BME280_ADDRESS_USED = 0x76;
constexpr uint8_t MPU6050_ADDRESS_USED = 0x68;

// PLACEHOLDER. How the MPU6050 sits in the rocket. Input: sensor axes. Output: rocket body axes
// (+X nose, +Y right). Default: sensor Z points at the nose, as the old launch check assumed.
// Check: with the nose straight up, SIT "İvme X" must read about +9.8 and Y, Z about 0.
inline void imuToBody(float x, float y, float z, float& bodyX, float& bodyY, float& bodyZ) {
  bodyX = z;
  bodyY = x;
  bodyZ = y;
}

// ---------------------------------------------------------------------------------------
// Recovery
// ---------------------------------------------------------------------------------------

constexpr ek7::FlightConfig FLIGHT = {
    .launchAccel = 2.5f * 9.80665f,  // m/s^2
    .airborneAltitude = 50.0f,       // m above ground
    .motorLockoutMs = 4000,          // PLACEHOLDER: motor burn time plus margin
    .minAltitude = 400.0f,           // m above ground
    .maxTilt = 30.0f,                // degrees
    .apogeeDrop = 2.0f,              // m
    .mainAltitude = 600.0f,          // m above ground
    .confirmMs = 150,
    .altitudeNoise = 2.2f,           // m
    .altitudeAgility = 50.0f,        // m/s^2
    .altitudeGlitch = 15.0f,         // m
};

// How long a pyro output stays on. 0 = until the test ends, like the old version.
constexpr uint32_t PYRO_PULSE_MS = 0;

// ---------------------------------------------------------------------------------------
// Behaviour
// ---------------------------------------------------------------------------------------

// false: the flight algorithm only runs during SUT, like the old version.
// true:  it also runs on the real sensors in normal mode and CAN FIRE THE PYROS.
constexpr bool FLY_IN_NORMAL_MODE = false;

// true: drop incoming packets with a wrong checksum. The old version never checked them, so
// this starts as false (count only). Watch "badChecksum" on USB during a SUT against the
// TEKNOFEST test software; if it stays 0, turn this on.
constexpr bool REJECT_BAD_CHECKSUM = false;

// One status line per second on the USB serial port.
constexpr bool USB_DEBUG = true;
