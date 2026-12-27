// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
#pragma once
#include "Config.h"

// The two recovery outputs. command() switches an output on once and, if PYRO_PULSE_MS is
// set, off again after that time. off() switches both off and re-arms them.
class Pyros {
 public:
#ifdef __GPIOCNT  // arduino-pico core: real GPIO count of the selected chip
  static_assert(PYRO_ANA < __GPIOCNT && PYRO_SURUKLENME < __GPIOCNT,
                "PYRO_ANA / PYRO_SURUKLENME: this board has no such GPIO. "
                "Set your real GPIO numbers in Config.h.");
#else
  static_assert(PYRO_ANA < NUM_DIGITAL_PINS && PYRO_SURUKLENME < NUM_DIGITAL_PINS,
                "PYRO_ANA / PYRO_SURUKLENME: this board has no such GPIO. "
                "Set your real GPIO numbers in Config.h.");
#endif
  static_assert(PYRO_ANA != PYRO_SURUKLENME, "Both parachutes are on the same pin.");

  void begin() {
    pinMode(drogue_.pin, OUTPUT);
    pinMode(main_.pin, OUTPUT);
    off();
  }

  void command(bool drogue, bool main, uint32_t nowMs) {
    drogue_.run(drogue, nowMs);
    main_.run(main, nowMs);
  }

  void off() {
    drogue_.off();
    main_.off();
  }

 private:
  struct Channel {
    const uint8_t pin;
    bool fired;
    uint32_t firedAtMs;

    void run(bool on, uint32_t nowMs) {
      if (on && !fired) {
        fired = true;
        firedAtMs = nowMs;
        digitalWrite(pin, HIGH);
      } else if (fired && PYRO_PULSE_MS > 0 && nowMs - firedAtMs >= PYRO_PULSE_MS) {
        digitalWrite(pin, LOW);
      }
    }
    void off() {
      digitalWrite(pin, LOW);
      fired = false;
    }
  };
  Channel drogue_{PYRO_SURUKLENME, false, 0};
  Channel main_{PYRO_ANA, false, 0};
};
