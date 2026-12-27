// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include "Protocol.h"

namespace ek7 {

enum class Mode : uint8_t { Normal, Sit, Sut };

// SIT/SUT mode handling: Durdur/Başlat commands, the 1 s activation delay, the 10 Hz
// transmit clock and the SUT data timeout. It knows nothing about pins, sensors or the
// flight algorithm; the caller reacts to the events.
class TestSession {
 public:
  enum class Event {
    None,
    ModeChanged,  // test started or ended: clear flight state, switch pyro outputs off
    Synthetic,    // new SUT data in sample(): feed it to the flight algorithm
    DataLost,     // SUT data stopped for 1 s: switch pyro outputs off
  };

  explicit TestSession(bool rejectBadChecksum = false) : parser_(rejectBadChecksum) {}

  void receive(uint8_t byte, uint32_t nowMs) { parser_.push(byte, nowMs); }

  // Call until it returns None: after every received byte and once per loop.
  Event poll(uint32_t nowMs);

  // True once every 100 ms while a test runs. Send one packet each time.
  bool transmitDue(uint32_t nowMs);

  Mode mode() const { return mode_; }
  // After DataLost the test only waits for Durdur or a new Başlat.
  bool dataLost() const { return dataLost_; }
  const Sample& sample() const { return parser_.sample(); }
  const Parser& parser() const { return parser_; }

 private:
  Event onCommand(Command c, uint32_t nowMs);
  Event enter(Mode m, uint32_t nowMs);

  Parser parser_;
  Mode mode_ = Mode::Normal;
  Mode pending_ = Mode::Normal;  // Normal = nothing pending
  uint32_t pendingSinceMs_ = 0;
  uint32_t nextTransmitMs_ = 0;
  uint32_t lastDataMs_ = 0;
  bool gotData_ = false;
  bool dataLost_ = false;
};

}  // namespace ek7
