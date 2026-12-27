// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
// Desktop test of src/ek7: thousands of random flights with noise and injected faults (an
// altitude jump of 5-6000 m lasting up to 1 s about every 10 s, NaN, spikes, lost packets).
// Build and run:  g++ -std=c++17 -O2 -Wall -Wextra -Istub test_core.cpp ../OEUKB_SITSUT/src/ek7/*.cpp -o t && ./t
#include <math.h>
#include <stdio.h>

#include <algorithm>
#include <random>

#include "../OEUKB_SITSUT/src/ek7/Attitude.h"
#include "../OEUKB_SITSUT/src/ek7/FlightAlgorithm.h"
#include "../OEUKB_SITSUT/src/ek7/TestSession.h"
#include "FlightValues.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

static std::mt19937 rng(1);
static float uniform(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }
static float normal(float s) { return std::normal_distribution<float>(0, s)(rng); }

static void protocol() {
  using namespace ek7;
  Sample s{1234.567f, 899.123f, 1.005f, -2.5f, 9.81f, 10, -20, 179.999f};
  uint8_t p[36];
  buildTelemetry(s, p);
  // Every split position, with garbage in front, still yields exactly this packet.
  for (int junk = 0; junk < 256; junk++) {
    Parser parser(true);
    parser.push(junk, 0);
    int found = 0;
    for (uint8_t b : p) { parser.push(b, 0); while (parser.next(0) != Parser::Frame::None) found++; }
    if (!found) while (parser.next(200) != Parser::Frame::None) found++;
    CHECK(found == 1);
    CHECK(parser.sample().altitude == 1234.57f && parser.sample().angleZ == 180.0f);
  }
  // Random noise never becomes a command, and a command right after it is always found.
  for (int n = 0; n < 2000; n++) {
    Parser parser(true);
    int commands = 0;
    for (int i = 0; i < 40; i++) { parser.push(rng(), 0); while (parser.next(0) != Parser::Frame::None) commands++; }
    CHECK(commands == 0);
    for (uint8_t b : {0xAA, 0x24, 0x90, 0x0D, 0x0A}) parser.push(b, 0), parser.next(0) == Parser::Frame::Command ? commands++ : 0;
    while (parser.next(200) != Parser::Frame::None) commands++;
    CHECK(commands == 1 && parser.command() == Command::Stop);
  }
  uint8_t st[6];
  buildStatus(0x0014, st);
  const uint8_t want[6] = {0xAA, 0x14, 0x00, 0xBE, 0x0D, 0x0A};
  CHECK(std::equal(st, st + 6, want));
}

static void clockWrap() {  // millis() overflow after 49 days must not break a test
  using namespace ek7;
  TestSession t;
  uint32_t now = 0xFFFFFFFF - 1500;
  for (uint8_t b : {0xAA, 0x20, 0x8C, 0x0D, 0x0A}) { t.receive(b, now); t.poll(now); }
  int sent = 0;
  for (int i = 0; i < 4000; i++) { now++; t.poll(now); sent += t.transmitDue(now); }
  CHECK(t.mode() == Mode::Sit && sent >= 30 && sent <= 31);
}

struct Result { bool early, fast, noDrogue, noMain, mainEarly; float delay; };

static Result randomFlight(float hz, bool faults) {
  const float thrust = uniform(50, 130), burn = uniform(1.8f, 3.8f), drag = uniform(0.0003f, 0.0015f);
  const float ground = uniform(0, 1200), noise = uniform(0, 1.0f), pad = uniform(4, 20);
  const float dt = 1 / hz;
  ek7::FlightAlgorithm algo(FLIGHT);
  float z = 0, v = 0, apogeeT = -1, drogueT = -1, mainZ = -1;
  float faultLeft = 0, faultOffset = 0;
  Result r{};
  for (float t = -pad; t < 400; t += dt) {
    float force = 9.80665f;
    if (t >= 0) {
      for (int k = 0; k < 10; k++) {
        const bool parachute = drogueT >= 0;
        force = (t < burn && !parachute ? thrust : 0) - drag * v * fabsf(v) * (parachute ? 12 : 1);
        v += (force - 9.80665f) * dt / 10;
        z += v * dt / 10;
      }
      if (v < 0 && apogeeT < 0) apogeeT = t;
    }
    ek7::Sample s;
    s.altitude = z + ground + normal(noise);
    s.accelX = force + normal(1);
    if (faults) {
      if (faultLeft > 0) { s.altitude += faultOffset; faultLeft -= dt; }
      else if (uniform(0, 1) < 0.1f * dt) { faultLeft = uniform(0, 1.0f); faultOffset = (rng() & 1 ? 1 : -1) * (rng() & 1 ? uniform(5, 200) : uniform(200, 6000)); }
      const float x = uniform(0, 1);
      if (x < 0.01f) s.altitude = NAN;
      else if (x < 0.02f) s.altitude = uniform(-20000, 60000);
      else if (x < 0.03f) s.accelX = uniform(-2000, 2000);
      else if (x < 0.04f) continue;  // lost packet
    }
    algo.update(s, (uint32_t)((t + pad) * 1000));
    if (algo.state().drogue && drogueT < 0) { drogueT = t; r.fast = v > 40; }
    if (algo.state().main && mainZ < 0) mainZ = z;
    if (t > 0 && z < 0) break;
  }
  r.noDrogue = drogueT < 0;
  r.noMain = mainZ < 0;
  r.early = !r.noDrogue && (apogeeT < 0 || drogueT < apogeeT - 1.0f);
  r.mainEarly = mainZ > 650;
  r.delay = drogueT - apogeeT;
  return r;
}

static void flights(const char* name, float hz, bool faults) {
  int early = 0, fast = 0, noDrogue = 0, noMain = 0, mainEarly = 0;
  constexpr int N = 5000;
  std::vector<float> delays;
  for (int i = 0; i < N; i++) {
    const Result r = randomFlight(hz, faults);
    early += r.early; fast += r.fast; noDrogue += r.noDrogue; noMain += r.noMain; mainEarly += r.mainEarly;
    if (!r.noDrogue) delays.push_back(r.delay);
  }
  std::sort(delays.begin(), delays.end());
  printf("%-18s %d flights: no drogue %d, no main %d, drogue while climbing > 40 m/s %d\n"
         "%-18s drogue > 1 s early %d, main above 650 m %d, drogue delay median %.2f s, 99%% %.2f s\n",
         name, N, noDrogue, noMain, fast, "", early, mainEarly, delays[N / 2], delays[N * 99 / 100]);
  CHECK(noDrogue == 0 && noMain == 0 && fast == 0);
  CHECK(faults ? early + mainEarly < N / 200 : early + mainEarly == 0);  // < 0.5 %
}

static void padOnly() {  // an hour on the pad with noise and accelerometer trouble
  ek7::FlightAlgorithm algo(FLIGHT);
  for (uint32_t ms = 0; ms < 3600000; ms += 20) {
    ek7::Sample s;
    s.altitude = 950 + normal(1);
    s.accelX = (ms / 1000) % 60 == 5 ? 200 : 9.8f;  // a full second of false acceleration
    algo.update(s, ms);
  }
  CHECK(!algo.state().drogue && !algo.state().main);
}

int main() {
  protocol();
  clockWrap();
  padOnly();
  flights("10 Hz clean", 10, false);
  flights("10 Hz with faults", 10, true);
  flights("50 Hz with faults", 50, true);
  printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures != 0;
}
