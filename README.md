# Hypermach Ö-UKB: SİT / SUT

Flight computer firmware for the tests in the TEKNOFEST 2026 Rocket Competition Ö-UKB requirements
(annex "Ek-7", which is why the code uses the name `ek7`). Runs on a Raspberry Pi Pico with an
MPU6050 (motion) and a BME280 (pressure), and talks to the test device over RS232 (MAX3232).

## What it does

- **SİT (Sensör İzleme Testi):** sends altitude, pressure, acceleration and angles at 10 Hz.
- **SUT (Sentetik Uçuş Testi):** ignores its own sensors, flies on the data the test device sends,
  switches the drogue and main parachute outputs, and reports the flight stage at 10 Hz.
- **Durdur:** stops the test, switches both outputs off and gets ready for the next run.

## Placeholders: set these before using real hardware

These values are not known yet. They are marked `PLACEHOLDER` in `Config.h`.

| Setting | Now | What it needs |
|---|---|---|
| `PYRO_ANA`, `PYRO_SURUKLENME` | 30, 31 | The GPIOs that drive the parachutes. A standard Pico only has 0-29, so **the firmware does not build for it until these are set** |
| `motorLockoutMs` | 4000 | Motor burn time plus margin, in ms. No parachute can fire earlier |
| `imuToBody` | Sensor Z = nose | How the MPU6050 is mounted. Check: with the nose up, SİT shows İvme X near +9.8 |

## Features

- Catches every command, even after damaged or missing bytes
- Rejects impossible altitude jumps, NaN values and single spikes
- Measures ground level at the start of each run, so altitudes above sea level work
- Switches the parachute outputs off if SUT data stops for 1 s
- Can be tested completely without hardware, also on GitHub

## How it works

```
SİT:  Sensors ──> telemetry packet ──> RS232
SUT:  RS232 ──> TestSession ──> FlightAlgorithm ──> Pyros + status packet ──> RS232
```

Parachute logic: launch (over 2.5 g, or above 50 m) → motor lockout time → falling and 2 m below the
peak: **drogue** → below 600 m: **main**. Every step must hold for 150 ms.

| File in `OEUKB_SITSUT/` | Purpose |
|---|---|
| `Config.h` | All settings: pins, sensor orientation, thresholds |
| `OEUKB_SITSUT.ino` | Connects the parts |
| `Sensors.*`, `Pyros.h` | Hardware. Replace these to change parts |
| `src/ek7/` | Packets, test modes, flight algorithm. No Arduino code |

## Build

1. Install the *Raspberry Pi Pico/RP2040/RP2350* boards (Earle Philhower) and the libraries
   *Adafruit BME280*, *Adafruit Unified Sensor* and *MPU6050* (Electronic Cats).
2. Set the placeholders in `Config.h`.
3. Open `OEUKB_SITSUT/OEUKB_SITSUT.ino` and upload.

Wiring: MAX3232 on GP0 (TX) and GP1 (RX), sensors on GP4 (SDA) and GP5 (SCL).

## Use it in other firmware

Copy `src/ek7` into your sketch's `src` folder. Pass received bytes to `TestSession`, react to its
events, and send a packet when `transmitDue()` says so. `OEUKB_SITSUT.ino` is the working example.
You can keep your own flight algorithm: give its Tablo 5 bits to `buildStatus()`.

## Tests

GitHub runs both on every push and pull request (*Actions* tab). To run them yourself:

```sh
# 15,000 random flights, with and without sensor faults
cd test
g++ -std=c++17 -O2 -Istub test_core.cpp ../OEUKB_SITSUT/src/ek7/*.cpp -o t && ./t

# The compiled firmware on an emulated Pico. Build at 50 MHz, then export the .bin.
# 15 and 14 are your PYRO_SURUKLENME and PYRO_ANA pins.
cd emulator && npm install
node run.js path/to/OEUKB_SITSUT.ino.bin 15 14
```

## Notes

- **Never run SUT with igniters connected.** The outputs really switch.
- Tested in simulation only. Test with the real board and the TEKNOFEST software before the finals.
- Outside SUT the parachutes stay off unless `FLY_IN_NORMAL_MODE` is turned on.
- Açı X (roll) drifts slowly, because it comes from the gyro alone.
- [docs/REQUIREMENTS_NOTES.md](docs/REQUIREMENTS_NOTES.md) lists where the requirements, the old code
  and the hardware disagree.
- `legacy/` holds the 2026-04-10 version unchanged.

## License

Copyright (C) 2026 Kerem Gürevin. GNU General Public License, version 2. See
[LICENSE](LICENSE). Versions published before this change were under MIT.
