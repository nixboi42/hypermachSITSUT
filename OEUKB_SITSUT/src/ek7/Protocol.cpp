// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#include "Protocol.h"

#include <math.h>
#include <string.h>

namespace ek7 {
namespace {

constexpr uint8_t kHeaderCommand = 0xAA;    // commands in, status out
constexpr uint8_t kHeaderTelemetry = 0xAB;  // SIT data out, SUT data in
constexpr uint8_t kFooter1 = 0x0D;
constexpr uint8_t kFooter2 = 0x0A;
constexpr uint32_t kFrameTimeoutMs = 100;  // Tablo 7

// The checksums printed in Tablo 1 (0x8C, 0x8E, 0x90) equal command + 0x6C. They are not
// the byte sum section 3 describes, so both are accepted for commands.
constexpr uint8_t kTable1Offset = 0x6C;

uint8_t sum(const uint8_t* p, size_t n) {
  uint8_t s = 0;
  while (n--) s += *p++;
  return s;
}

void putFloat(uint8_t* p, float value) {
  value = roundf(value * 100.0f) / 100.0f + 0.0f;  // required: two decimals; +0 turns -0 into 0
  uint32_t u;
  memcpy(&u, &value, 4);
  p[0] = u >> 24;
  p[1] = u >> 16;
  p[2] = u >> 8;
  p[3] = u;
}

float getFloat(const uint8_t* p) {
  const uint32_t u = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
  float value;
  memcpy(&value, &u, 4);
  return value;
}

// Fills in checksum and footers; len is the whole packet length.
void seal(uint8_t* pkt, size_t len) {
  pkt[len - 3] = sum(pkt, len - 3);
  pkt[len - 2] = kFooter1;
  pkt[len - 1] = kFooter2;
}

bool isCommand(uint8_t c) {
  return c == (uint8_t)Command::StartSit || c == (uint8_t)Command::StartSut ||
         c == (uint8_t)Command::Stop;
}

}  // namespace

void buildTelemetry(const Sample& s, uint8_t out[kTelemetryLen]) {
  const float fields[8] = {s.altitude, s.pressure, s.accelX, s.accelY,
                           s.accelZ,   s.angleX,   s.angleY, s.angleZ};
  out[0] = kHeaderTelemetry;
  for (int i = 0; i < 8; i++) putFloat(&out[1 + 4 * i], fields[i]);
  seal(out, kTelemetryLen);
}

void buildStatus(uint16_t bits, uint8_t out[kStatusLen]) {
  out[0] = kHeaderCommand;
  out[1] = bits & 0xFF;  // Data 1: bits 0-7
  out[2] = bits >> 8;    // Data 2: bits 8-15, reserved
  seal(out, kStatusLen);
}

void Parser::push(uint8_t byte, uint32_t nowMs) {
  if (len_ == sizeof(buf_)) drop(1);  // only if next() was not called
  buf_[len_++] = byte;
  lastByteMs_ = nowMs;
}

void Parser::drop(size_t n) {
  len_ -= n;
  memmove(buf_, buf_ + n, len_);
}

bool Parser::checksumAccepted(bool matches) {
  if (matches) return true;
  badChecksums_++;
  return !strict_;
}

Parser::Frame Parser::next(uint32_t nowMs) {
  while (len_ > 0) {
    const bool cmd = buf_[0] == kHeaderCommand;
    const bool tel = buf_[0] == kHeaderTelemetry;
    const size_t need = cmd ? kCommandLen : kTelemetryLen;

    if ((cmd || tel) && len_ < need) {
      if (nowMs - lastByteMs_ < kFrameTimeoutMs) return Frame::None;  // still arriving
    } else if ((cmd || tel) && buf_[need - 2] == kFooter1 && buf_[need - 1] == kFooter2) {
      const uint8_t ck = buf_[need - 3];
      const bool sumOk = ck == sum(buf_, need - 3);
      if (cmd && isCommand(buf_[1]) &&
          checksumAccepted(sumOk || ck == (uint8_t)(buf_[1] + kTable1Offset))) {
        command_ = (Command)buf_[1];
        drop(need);
        return Frame::Command;
      }
      if (tel && checksumAccepted(sumOk)) {
        float* const fields[8] = {&sample_.altitude, &sample_.pressure, &sample_.accelX,
                                  &sample_.accelY,   &sample_.accelZ,   &sample_.angleX,
                                  &sample_.angleY,   &sample_.angleZ};
        for (int i = 0; i < 8; i++) *fields[i] = getFloat(&buf_[1 + 4 * i]);
        drop(need);
        return Frame::Telemetry;
      }
    }
    drop(1);  // not a frame start, damaged or timed out: re-scan from the next byte
    droppedBytes_++;
  }
  return Frame::None;
}

}  // namespace ek7
