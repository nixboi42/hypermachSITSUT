// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#include "TestSession.h"

namespace ek7 {
namespace {
constexpr uint32_t kActivationDelayMs = 1000;  // SİT/SUT Uygulama Planı, step c
constexpr uint32_t kTransmitPeriodMs = 100;    // 10 Hz
constexpr uint32_t kDataTimeoutMs = 1000;      // section 2.2, Test Timeout
}  // namespace

TestSession::Event TestSession::enter(Mode m, uint32_t nowMs) {
  mode_ = m;
  pending_ = Mode::Normal;
  gotData_ = false;
  dataLost_ = false;
  nextTransmitMs_ = nowMs;
  return Event::ModeChanged;
}

TestSession::Event TestSession::onCommand(Command c, uint32_t nowMs) {
  if (c == Command::Stop) return enter(Mode::Normal, nowMs);

  const Mode wanted = c == Command::StartSit ? Mode::Sit : Mode::Sut;
  if (wanted == pending_ || (wanted == mode_ && !dataLost_)) return Event::None;  // repeated

  const bool testRunning = mode_ != Mode::Normal;
  const Event e = testRunning ? enter(Mode::Normal, nowMs) : Event::None;
  pending_ = wanted;
  pendingSinceMs_ = nowMs;
  return e;
}

TestSession::Event TestSession::poll(uint32_t nowMs) {
  for (;;) {
    const Parser::Frame f = parser_.next(nowMs);
    if (f == Parser::Frame::None) break;
    if (f == Parser::Frame::Command) {
      const Event e = onCommand(parser_.command(), nowMs);
      if (e != Event::None) return e;
    } else if (mode_ == Mode::Sut && !dataLost_) {
      gotData_ = true;
      lastDataMs_ = nowMs;
      return Event::Synthetic;
    }
  }

  if (pending_ != Mode::Normal && nowMs - pendingSinceMs_ >= kActivationDelayMs)
    return enter(pending_, nowMs);

  // The timeout only counts from the first packet, so a tester that starts streaming
  // late does not end the test before it begins.
  if (mode_ == Mode::Sut && gotData_ && !dataLost_ && nowMs - lastDataMs_ > kDataTimeoutMs) {
    dataLost_ = true;
    return Event::DataLost;
  }
  return Event::None;
}

bool TestSession::transmitDue(uint32_t nowMs) {
  if (mode_ == Mode::Normal || (int32_t)(nowMs - nextTransmitMs_) < 0) return false;
  nextTransmitMs_ += kTransmitPeriodMs;
  if ((int32_t)(nowMs - nextTransmitMs_) >= 0) nextTransmitMs_ = nowMs + kTransmitPeriodMs;
  return true;
}

}  // namespace ek7
