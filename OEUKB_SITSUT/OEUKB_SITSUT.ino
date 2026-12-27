/*
 * Hypermach Roket Takımı - Özgün UKB SİT/SUT testi
 * For the TEKNOFEST 2026 Rocket Competition Ö-UKB requirements
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright (C) 2026 Kerem Gürevin
 *
 * Settings:           Config.h
 * Sensors, pyros:     Sensors.*, Pyros.h
 * Tests and recovery: src/ek7/  (no Arduino code, can be copied into other firmware)
 */
#include "Config.h"
#include "Pyros.h"
#include "Sensors.h"
#include "src/ek7/FlightAlgorithm.h"
#include "src/ek7/TestSession.h"

using ek7::Mode;
using ek7::TestSession;

TestSession session(REJECT_BAD_CHECKSUM);
ek7::FlightAlgorithm flight(FLIGHT);
Sensors sensors;
Pyros pyros;

void fly(const ek7::Sample& sample, uint32_t now) {
  flight.update(sample, now);
  pyros.command(flight.state().drogue, flight.state().main, now);
}

void handleSession(uint32_t now) {
  for (;;) {
    switch (session.poll(now)) {
      case TestSession::Event::None:
        return;
      case TestSession::Event::ModeChanged:
        pyros.off();
        flight.reset();
        break;
      case TestSession::Event::Synthetic:
        fly(session.sample(), now);
        break;
      case TestSession::Event::DataLost:
        pyros.off();
        break;
    }
  }
}

void transmit(uint32_t now) {
  if (!session.transmitDue(now)) return;
  if (session.mode() == Mode::Sit) {
    uint8_t packet[ek7::kTelemetryLen];
    ek7::buildTelemetry(sensors.sample(), packet);
    TEST_SERIAL.write(packet, sizeof(packet));
  } else {
    uint8_t packet[ek7::kStatusLen];
    ek7::buildStatus(flight.state().statusBits(), packet);
    TEST_SERIAL.write(packet, sizeof(packet));
  }
}

void debugPrint(uint32_t now) {
  static uint32_t last = 0;
  if (!USB_DEBUG || now - last < 1000) return;
  last = now;
  if (Serial.availableForWrite() < 128) return;  // nobody is reading: never block for USB
  static const char* const kModes[] = {"NORMAL", "SIT", "SUT"};
  Serial.printf("%s%s bits=%02X agl=%.1f imu=%d baro=%d badChecksum=%lu dropped=%lu\n",
                kModes[(int)session.mode()], session.dataLost() ? "(data lost)" : "",
                flight.state().statusBits(), flight.altitudeAgl(), sensors.imuOk(),
                sensors.baroOk(), (unsigned long)session.parser().badChecksums(),
                (unsigned long)session.parser().droppedBytes());
}

void setup() {
  pyros.begin();
  if (USB_DEBUG) Serial.begin(115200);
#if defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_MBED)
  TEST_SERIAL.setFIFOSize(256);  // the default 32 bytes overflow during sensor reads
#endif
  TEST_SERIAL.begin(115200);
  sensors.begin();
}

void loop() {
  uint32_t now = millis();

  // A real flight must not be interrupted by noise that looks like a test command.
  const bool realFlight = session.mode() == Mode::Normal && flight.state().launched;
  while (TEST_SERIAL.available()) {
    const uint8_t b = TEST_SERIAL.read();
    if (realFlight) continue;
    session.receive(b, now);
    handleSession(now);
  }
  handleSession(now);

  // SUT must ignore the real sensors.
  if (session.mode() != Mode::Sut && sensors.update(now)) {
    if (FLY_IN_NORMAL_MODE && session.mode() == Mode::Normal) fly(sensors.sample(), now);
  }

  if (session.mode() == Mode::Sut && !session.dataLost())
    pyros.command(flight.state().drogue, flight.state().main, now);  // ends timed pulses

  transmit(now);
  debugPrint(now);
}
