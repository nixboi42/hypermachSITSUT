// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
// A simple synthetic flight, sampled at 10 Hz like the test device sends it.
export function flight({ thrust = 90, burn = 3, drag = 0.0009, ground = 0, pad = 2, descentRate = 40, axis = 0 } = {}) {
  const rows = [];
  let z = 0, v = 0, apogee = null, dt = 0.01;
  for (let i = 0; ; i++) {
    const t = i * dt - pad;
    let force = 9.80665;  // what an accelerometer feels along the rocket axis
    if (t >= 0 && apogee === null) {
      force = (t < burn ? thrust : 0) - drag * v * Math.abs(v);
      v += (force - 9.80665) * dt;
      z += v * dt;
      if (v < 0) apogee = { t: i * dt, z };
    } else if (apogee) {
      v = Math.max(v - 9.80665 * dt, -(z > 600 ? descentRate : 8));
      z += v * dt;
    }
    if (i % 10 === 0) {
      const accel = [0, 0, 0];
      accel[axis] = force;
      const tilt = t < 0 ? 2 : apogee ? 80 : Math.min(80, 2 + 78 * Math.max(0, 1 - v / 60));
      const pressure = 1013.25 * (1 - (z + ground) / 44330) ** (1 / 0.1903);
      rows.push({ t: i * dt, z, values: [z + ground, pressure, ...accel, 0, tilt, 0] });
    }
    if (apogee && z < 560) return { rows, apogee, launch: pad };
  }
}
