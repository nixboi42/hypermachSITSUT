// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "Sample.h"

// RS232 packets of the TEKNOFEST 2026 Rocket Competition Ö-UKB requirements: building and
// parsing. No Arduino dependency.
//
// Wire format, proven against the test device in the 2026-04-10 version. Do not change it:
//   floats    big-endian (most significant byte first)
//   checksum  sum of all bytes before it, header included, mod 256
namespace ek7 {

constexpr size_t kCommandLen = 5;     // AA cmd ck 0D 0A
constexpr size_t kTelemetryLen = 36;  // AB 8*float ck 0D 0A
constexpr size_t kStatusLen = 6;      // AA data1 data2 ck 0D 0A

enum class Command : uint8_t { StartSit = 0x20, StartSut = 0x22, Stop = 0x24 };

void buildTelemetry(const Sample& s, uint8_t out[kTelemetryLen]);
void buildStatus(uint16_t bits, uint8_t out[kStatusLen]);

// Non-blocking frame parser. Push bytes as they arrive, then call next() until it
// returns None. After a damaged frame it re-scans the bytes it already holds, so a
// command hidden behind garbage is still found.
class Parser {
 public:
  enum class Frame { None, Command, Telemetry };

  // rejectBadChecksum=false accepts a frame whose header, command and footers are right
  // but whose checksum is not, and only counts it (see badChecksums()).
  explicit Parser(bool rejectBadChecksum = false) : strict_(rejectBadChecksum) {}

  void push(uint8_t byte, uint32_t nowMs);
  Frame next(uint32_t nowMs);

  Command command() const { return command_; }
  const Sample& sample() const { return sample_; }

  uint32_t badChecksums() const { return badChecksums_; }
  uint32_t droppedBytes() const { return droppedBytes_; }

 private:
  void drop(size_t n);
  bool checksumAccepted(bool matches);

  bool strict_;
  uint8_t buf_[kTelemetryLen];
  size_t len_ = 0;
  uint32_t lastByteMs_ = 0;
  Command command_ = Command::Stop;
  Sample sample_;
  uint32_t badChecksums_ = 0;
  uint32_t droppedBytes_ = 0;
};

}  // namespace ek7
