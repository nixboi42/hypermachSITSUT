# Where the requirements, the old code and the hardware disagree

"Requirements" means the TEKNOFEST 2026 Rocket Competition Ö-UKB requirements.

"Old" is `legacy/20260410_Pico_OEUKB_Final`. "Bench" means the compiled firmware was run on the
emulator in `test/emulator`. Nothing here was measured on real hardware.

## Kept from the old version

| Topic | Requirements | Code |
|---|---|---|
| Float byte order | Text says big-endian; the sample C code in section 4 copies memory order, which is little-endian on a Pico | Big-endian, unchanged |
| Outgoing checksum | Tablo 6 shows `AA 14 00` with checksum `1A`; the section 3 byte sum is `BE` | Byte sum including the header, unchanged |
| Command checksum | Tablo 1 shows `8C 8E 90`; the byte sums are `CA CC CE` | Both accepted |
| Incoming SUT checksum | Section 3 | Old code never checked it. Now counted, not enforced (`REJECT_BAD_CHECKSUM`) |

## Old code against the requirements, now fixed

| Topic | Old behaviour | Now |
|---|---|---|
| Durdur | Left flags and pyros on. Bench: a second SUT starts with all 8 bits set | Clears everything |
| Commands | Read before all bytes arrived. Bench: 6 of 120 missed | Bench: 0 of 120 missed |
| Activation | Immediate | 1 s after the command |
| Own sensors in SUT | Kept overwriting the synthetic acceleration | Not read during SUT |
| Launch (bit 0) | Compared m/s² with a limit in g. Bench: "launched" on the pad from gravity alone | 2.5 g in m/s², total of all axes; altitude above 50 m as backup |
| Bit 1 | Set when acceleration dropped | Motor lockout time, as in Tablo 5. No parachute before it |
| Bit 3 | Used Açı X and Y | Y and Z, because X is the roll axis (section 1.2) |
| Altitude above sea level | Bench: with the ground at 950 m the main never fired | Ground level is measured at the start of each run |
| Faulty data | Bench: a 0.5 s altitude jump fired the drogue 7 s before apogee | Rejected |
| SİT acceleration | g | m/s² |
| SİT angles | Gyro rates in °/s | Angles in degrees |
| SİT axes | Sensor axes | Body axes, set by `imuToBody` in `Config.h` |
| SİT decimals | Not rounded | Two decimals |
| Accelerometer range | ±2 g, clips before launch | ±16 g |
| Data timeout | None | Pyros off after 1 s without SUT data |

## Open: placeholders and assumptions

Items 1-3 are marked `PLACEHOLDER` in `Config.h`. Only the team can answer them.

1. **Pyro pins.** 30 and 31 are not GPIOs on a standard Pico (0-29).
2. **Motor lockout time.** `motorLockoutMs = 4000` is a placeholder.
3. **Sensor orientation.** `imuToBody` assumes the MPU6050 Z axis points at the nose.
4. **Zero of Açı Y/Z.** Assumed 0° = nose up. The requirements do not say. If the test device uses 90° for
   vertical, bit 3 will be wrong; no parachute decision depends on it.
5. **After the 1 s data timeout** the requirements ask for a safe end of the test but also for status packets
   until Durdur. The code switches the pyros off and keeps sending.

## Mistakes inside the requirements

- Tablo 3 and 4 number the last bytes 32, 33, 34. The packet has 36 bytes.
- Figure numbers in the text are one lower than in the captions.
