// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include "Filters.h"
#include "Sample.h"

namespace ek7 {

// All flight tuning. Values live in Config.h.
struct FlightConfig {
  float launchAccel;         // m/s^2, total acceleration that means "motor is burning"
  float airborneAltitude;    // m above ground: certainly flying; no recovery below this peak
  uint32_t motorLockoutMs;   // from launch, no parachute before this (Bit 1)
  float minAltitude;         // m above ground (Bit 2)
  float maxTilt;             // degrees from vertical (Bit 3)
  float apogeeDrop;          // m below the peak that means "descending" (Bit 4)
  float mainAltitude;        // m above ground for the main parachute (Bit 6)
  uint32_t confirmMs;        // every condition must hold this long
  float altitudeNoise;       // m, noise of the altitude data
  float altitudeAgility;     // m/s^2, how quickly the filter follows speed changes
  float altitudeGlitch;      // m, a sample this far off the trend is a sensor fault
};

// Everything the algorithm has decided. Decisions latch until reset().
struct FlightState {
  bool launched = false;           // Bit 0
  bool motorLockoutOver = false;   // Bit 1
  bool minAltitudePassed = false;  // Bit 2
  bool tiltExceeded = false;       // Bit 3
  bool descending = false;         // Bit 4
  bool drogue = false;             // Bit 5
  bool belowMainAltitude = false;  // Bit 6
  bool main = false;               // Bit 7

  uint16_t statusBits() const;     // Tablo 5
};

// Recovery logic. Feed it one Sample at a time from any source. It only decides;
// switching the pyro outputs is up to the caller.
class FlightAlgorithm {
 public:
  explicit FlightAlgorithm(const FlightConfig& c) : c_(c), altitude_(c.altitudeNoise, c.altitudeAgility) {}

  void reset() { *this = FlightAlgorithm(c_); }
  void update(const Sample& s, uint32_t nowMs);

  const FlightState& state() const { return state_; }
  float altitudeAgl() const { return altitude_.altitude() - ground_; }
  float peakAgl() const { return peak_ - ground_; }

 private:
  bool updateAltitude(float z, uint32_t nowMs);

  FlightConfig c_;
  FlightState state_;

  AltitudeFilter altitude_;
  float groundSamples_[5] = {};
  uint8_t groundCount_ = 0;
  float ground_ = 0;
  float peak_ = 0;
  uint32_t lastAcceptedMs_ = 0;

  uint32_t launchMs_ = 0;
  Confirm launchAccel_, launchAltitude_, minAltitude_, tilt_, descending_, belowMain_;
};

}  // namespace ek7
