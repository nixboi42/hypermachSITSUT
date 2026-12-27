// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
// Usage: node run.js path/to/OEUKB_SITSUT.ino.bin [PYRO_SURUKLENME pin] [PYRO_ANA pin]
// The firmware must be built for a Pico at 50 MHz, which keeps emulation near real time.
import { Bench, COMMANDS, telemetry } from './bench.js';
import { flight } from './flight.js';

const [bin, drogue = 15, main = 14] = process.argv.slice(2);
let failures = 0;
const check = (ok, text) => { if (!ok) failures++; console.log(`  ${ok ? 'ok  ' : 'FAIL'} ${text}`); };
const near = (a, b, tol) => Math.abs(a - b) <= tol;
const boot = async (setup) => { const b = await Bench.create(bin, { drogue: +drogue, main: +main }); setup?.(b); b.run(2000); return b; };

function startSut(b) { b.send(COMMANDS.sut); b.run(1100); }

// Plays a flight; mutate(row, i) may change the bytes sent. Returns when each bit appeared.
function play(b, f, mutate = (r) => telemetry(r.values)) {
  const t0 = b.ms, seen = {};
  f.rows.forEach((row, i) => {
    const bytes = mutate(row, i);
    if (bytes) b.send(bytes);
    b.run(100);
    const last = b.rx.packets.at(-1);
    for (let n = 0; n < 16; n++) if (last?.bits >> n & 1) seen[n] ??= (last.ms - t0) / 1000;
  });
  return { t0, seen };
}

const tests = {
  async 'SIT: activation, packet rate, units, axes, stop'() {
    const b = await boot();
    check(b.rx.packets.length === 0, 'silent in normal mode');
    const t = b.ms;
    b.send(COMMANDS.sit); b.run(3000);
    const p = b.packetsSince(t, 'telemetry');
    check(near(p[0].ms - t, 1000, 15), `first packet after ${(p[0].ms - t).toFixed(0)} ms`);
    const gaps = p.slice(1).map((x, i) => x.ms - p[i].ms);
    check(gaps.every((g) => near(g, 100, 8)), `10 Hz (gaps ${Math.min(...gaps).toFixed(1)}-${Math.max(...gaps).toFixed(1)} ms)`);
    let v = p.at(-1).values;
    check(near(v[2], 9.81, 0.05) && near(v[3], 0, 0.05) && near(v[4], 0, 0.05), `nose up: accel ${v.slice(2, 5).map((x) => x.toFixed(2))}`);

    b.baro.setPressure(1013.25 - 0.36); b.run(1500);  // about 3 m higher
    v = b.rx.packets.at(-1).values;
    check(near(v[0], 3.0, 0.3), `3 m lift reads ${v[0].toFixed(2)} m`);

    // Tilt 45 deg about the body Y axis (sensor X) in 0.5 s.
    b.imu.gyro = [90, 0, 0];
    for (let i = 1; i <= 25; i++) {
      const a = (45 * i / 25) * Math.PI / 180;
      b.imu.accel = [0, 9.80665 * Math.sin(a), 9.80665 * Math.cos(a)]; b.run(20);
    }
    b.imu.gyro = [0, 0, 0]; b.run(150);
    v = b.rx.packets.at(-1).values;
    check(near(v[6], 45, 2) && near(v[7], 0, 1), `45 deg pitch reads X ${v[5].toFixed(1)} Y ${v[6].toFixed(1)} Z ${v[7].toFixed(1)}`);

    b.imu.accel = [0, 0, 8 * 9.80665]; b.run(150);
    check(near(b.rx.packets.at(-1).values[2], 78.45, 0.5), `8 g is not clipped (${b.rx.packets.at(-1).values[2].toFixed(1)} m/s2)`);

    const stop = b.ms; b.send(COMMANDS.stop); b.run(1000);
    check(b.packetsSince(stop + 12).length === 0, 'Durdur silences it within 12 ms');
    check(b.rx.garbage === 0, 'no malformed output');
  },

  async 'SUT: normal flight, then a second one'() {
    const b = await boot();
    const f = flight();
    for (const run of [1, 2]) {
      startSut(b);
      check(b.packetsSince(b.ms - 150, 'status').at(-1)?.bits === 0, `run ${run}: starts with all bits clear`);
      const { t0, seen } = play(b, f);
      const on = (name) => (b.pyroLog.find((e) => e.name === name && e.on && e.ms > t0)?.ms - t0) / 1000;
      console.log(`       launch ${f.launch}s apogee ${f.apogee.t.toFixed(1)}s @${f.apogee.z.toFixed(0)}m | bits`,
        Object.entries(seen).map(([n, t]) => `${n}:${t.toFixed(1)}s`).join(' '));
      check(near(seen[0], f.launch, 0.6), 'launch bit');
      check(near(seen[1], f.launch + 4, 0.7), 'motor lockout bit 4 s after launch');
      check(on('drogue') > f.apogee.t && on('drogue') < f.apogee.t + 1.6, `drogue pin ${(on('drogue') - f.apogee.t).toFixed(2)} s after apogee`);
      const at600 = f.rows.find((r) => r.t > f.apogee.t && r.z < 600).t;
      check(near(on('main'), at600, 0.7), `main pin ${(on('main') - at600).toFixed(2)} s after passing 600 m`);
      const stop = b.ms; b.send(COMMANDS.stop); b.run(300);
      check(!b.pyro.drogue && !b.pyro.main, 'Durdur switches both pyros off');
      check(b.packetsSince(stop + 12).length === 0, 'Durdur stops the status packets');
    }
  },

  async 'SUT: faulty data, altitudes above sea level, noise on the line'() {
    const b = await boot();
    const f = flight({ ground: 950 });
    startSut(b);
    const { t0, seen } = play(b, f, (r, i) => {
      const v = [...r.values];
      if (i === 8) v[2] = 400;                              // acceleration spike on the pad
      if (i === 50) v[0] = NaN;
      if (i === 60) v[0] = -9999;
      if (i >= 90 && i < 95) v[0] += 3000;                  // 0.5 s altitude jump in the climb
      if (i === 110) v[2] = v[3] = -1e9;
      const pkt = telemetry(v);
      if (i === 70) return [0xab, 0x01, 0xaa, ...pkt];      // stray bytes before a packet
      if (i === 75) return pkt.slice(0, 20);                // cut-off packet
      if (i === 80) return null;                            // missing packet
      return pkt;
    });
    const drogue = (b.pyroLog.find((e) => e.name === 'drogue' && e.on)?.ms - t0) / 1000;
    check(near(seen[0], f.launch, 0.6), 'launch at the right time, not at the spike');
    check(drogue > f.apogee.t && drogue < f.apogee.t + 1.6, `drogue ${(drogue - f.apogee.t).toFixed(2)} s after apogee`);
    check(b.pyro.main, 'main fired with ground at 950 m');
    b.send(COMMANDS.stop); b.run(100);
    check(!b.pyro.drogue, 'Durdur still understood');
  },

  async 'SUT: data stops during descent'() {
    const b = await boot();
    const f = flight();
    startSut(b);
    f.rows = f.rows.filter((r) => r.t < f.apogee.t + 3);
    play(b, f);
    check(b.pyro.drogue, 'drogue fired');
    b.run(850); check(b.pyro.drogue, 'still on 0.95 s after the last packet');
    b.run(200); check(!b.pyro.drogue, 'off after 1 s without data');
    check(b.packetsSince(b.ms - 150, 'status').length > 0, 'status packets continue until Durdur');
    startSut(b);
    check(b.packetsSince(b.ms - 150, 'status').at(-1)?.bits === 0, 'a new SUT can start');
  },

  async 'Sensors missing: SUT still works'() {
    const b = await boot((x) => { x.sensorsConnected = false; });
    startSut(b);
    check(b.packetsSince(b.ms - 150, 'status').length > 0, 'status packets are sent');
  },

  async 'Commands: bad ones ignored, checksum by either rule'() {
    const b = await boot();
    b.send([0xaa, 0x21, 0x8d, 0x0d, 0x0a]); b.send([0xaa, 0x20, 0x8c, 0x0d]); b.run(1300);
    check(b.rx.packets.length === 0, 'unknown and incomplete commands start nothing');
    b.send([0xaa, 0x20, 0xca, 0x0d, 0x0a]); b.run(1300);
    check(b.rx.packets.length > 0, 'SIT start with a real byte sum (0xCA) works');
  },
};

for (const [name, test] of Object.entries(tests)) { console.log(name); await test(); }
console.log(failures ? `\n${failures} FAILED` : '\nall passed');
process.exit(failures ? 1 : 0);
