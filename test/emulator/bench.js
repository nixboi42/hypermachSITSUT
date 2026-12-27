// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kerem Gürevin
// Virtual test bench: runs the compiled firmware (.bin) on an emulated RP2040 with an
// MPU6050 and a BME280 on I2C0, the TEKNOFEST test device on UART0, and the pyro pins watched.
import fs from 'node:fs';
import { GPIOPinState, RP2040 } from 'rp2040js';

const BOOTROM = new URL('./bootrom.bin', import.meta.url);
const BOOTROM_SOURCE = 'https://raw.githubusercontent.com/wokwi/rp2040js/v1.4.4/demo/bootrom.ts';

async function loadBootrom() {
  if (!fs.existsSync(BOOTROM)) {
    const reply = await fetch(BOOTROM_SOURCE);
    if (!reply.ok) throw new Error(`Could not download the RP2040 boot ROM: HTTP ${reply.status}`);
    const text = await reply.text();
    const words = text.slice(text.indexOf('[')).match(/0x[0-9a-f]+/gi).map(Number);
    fs.writeFileSync(BOOTROM, Buffer.from(new Uint32Array(words).buffer));
  }
  const b = fs.readFileSync(BOOTROM);
  return new Uint32Array(b.buffer.slice(b.byteOffset, b.byteOffset + b.length));
}

// ---- Sensor models -------------------------------------------------------------------

class Registers {
  constructor() { this.mem = new Uint8Array(256); this.ptr = 0; this.first = true; }
  start() { this.first = true; }
  write(v) {
    if (this.first) { this.ptr = v; this.first = false; } else this.mem[this.ptr++ & 255] = v;
  }
  read() { this.refresh?.(); return this.mem[this.ptr++ & 255]; }
}

// accel in m/s^2 and gyro in deg/s, sensor axes. Clips at the configured range like the chip.
export class Mpu6050 extends Registers {
  accel = [0, 0, 9.80665];
  gyro = [0, 0, 0];
  constructor() { super(); this.mem[0x75] = 0x68; this.mem[0x6b] = 0x40; }
  refresh() {
    const aScale = 16384 >> ((this.mem[0x1c] >> 3) & 3);
    const gScale = 131.072 / (1 << ((this.mem[0x1b] >> 3) & 3));
    const put = (reg, v) => {
      const n = Math.max(-32768, Math.min(32767, Math.round(v))) & 0xffff;
      this.mem[reg] = n >> 8; this.mem[reg + 1] = n & 255;
    };
    this.accel.forEach((v, i) => put(0x3b + 2 * i, (v / 9.80665) * aScale));
    this.gyro.forEach((v, i) => put(0x43 + 2 * i, v * gScale));
  }
}

// Bosch datasheet example calibration; the raw value is found by inverting its formula.
export class Bme280 extends Registers {
  static T = [27504, 26435, -1000];
  static P = [36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000];
  static ADC_T = 519888;
  constructor() {
    super();
    this.mem[0xd0] = 0x60;
    [...Bme280.T, ...Bme280.P].forEach((v, i) => {
      this.mem[0x88 + 2 * i] = v & 255; this.mem[0x89 + 2 * i] = (v >> 8) & 255;
    });
    this.#put(0xfa, Bme280.ADC_T);
    this.setPressure(1013.25);
  }
  #put(reg, adc) {
    this.mem[reg] = adc >> 12; this.mem[reg + 1] = (adc >> 4) & 255; this.mem[reg + 2] = (adc & 15) << 4;
  }
  static #pascal(adcP) {
    const [T1, T2, T3] = Bme280.T, P = Bme280.P, a = Bme280.ADC_T;
    let v1 = (a / 16384 - T1 / 1024) * T2, v2 = (a / 131072 - T1 / 8192) ** 2 * T3;
    v1 = (v1 + v2) / 2 - 64000;
    v2 = (v1 * v1 * P[5]) / 32768 + v1 * P[4] * 2;
    v2 = v2 / 4 + P[3] * 65536;
    v1 = (1 + ((P[2] * v1 * v1) / 524288 + P[1] * v1) / 524288 / 32768) * P[0];
    let p = ((1048576 - adcP - v2 / 4096) * 6250) / v1;
    return p + ((P[8] * p * p) / 2147483648 + (p * P[7]) / 32768 + P[6]) / 16;
  }
  setPressure(hPa) {
    let lo = 0, hi = 1048575;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (Bme280.#pascal(mid) > hPa * 100) lo = mid; else hi = mid;
    }
    this.#put(0xf7, lo);
  }
}

// ---- Test packets, written independently of the firmware ------------------------------

const sum = (b) => b.reduce((s, v) => (s + v) & 255, 0);

export const COMMANDS = {
  sit: [0xaa, 0x20, 0x8c, 0x0d, 0x0a],
  sut: [0xaa, 0x22, 0x8e, 0x0d, 0x0a],
  stop: [0xaa, 0x24, 0x90, 0x0d, 0x0a],
};

export function telemetry(values) {
  const b = Buffer.alloc(36);
  b[0] = 0xab;
  values.forEach((v, i) => b.writeFloatBE(v, 1 + 4 * i));
  b[33] = sum(b.subarray(0, 33)); b[34] = 0x0d; b[35] = 0x0a;
  return [...b];
}

// Splits firmware output into packets; anything that does not fit is reported as garbage.
export class Receiver {
  packets = []; garbage = 0; #buf = [];
  push(byte, ms) {
    this.#buf.push(byte);
    const b = this.#buf, need = b[0] === 0xab ? 36 : b[0] === 0xaa ? 6 : 0;
    if (!need) { b.length = 0; this.garbage++; return; }
    if (b.length < need) return;
    if (b[need - 3] === sum(b.slice(0, need - 3)) && b[need - 2] === 0x0d && b[need - 1] === 0x0a) {
      const raw = Buffer.from(b);
      this.packets.push(need === 36
        ? { ms, type: 'telemetry', raw, values: Array.from({ length: 8 }, (_, i) => raw.readFloatBE(1 + 4 * i)) }
        : { ms, type: 'status', raw, bits: raw[1] | (raw[2] << 8) });
    } else this.garbage += need;
    b.length = 0;
  }
}

// ---- Bench ---------------------------------------------------------------------------

const BYTE_NS = 1e10 / 115200;

export class Bench {
  static async create(binPath, { drogue = 15, main = 14, mhz = 50 } = {}) {
    const bench = new Bench();
    bench.nsPerCycle = 1000 / mhz;
    const mcu = (bench.mcu = new RP2040());
    bench.clock = mcu.clock;
    bench.clock.frequency = mhz * 1e6;
    mcu.logger = { debug() {}, info() {}, warn() {}, error: (c, m) => bench.log.push(`${c}: ${m}`) };
    mcu.loadBootrom(await loadBootrom());
    mcu.flash.set(fs.readFileSync(binPath));
    mcu.core.PC = 0x10000000;

    bench.#attachI2c(mcu.i2c[0]);
    bench.#attachProbe();
    mcu.uart[0].onByte = (b) => bench.rx.push(b, bench.ms);
    for (const [name, pin] of Object.entries({ drogue, main })) {
      mcu.gpio[pin].addListener((state) => {
        const on = state === GPIOPinState.High;
        if (on !== bench.pyro[name]) { bench.pyro[name] = on; bench.pyroLog.push({ ms: bench.ms, name, on }); }
      });
    }
    return bench;
  }

  imu = new Mpu6050(); baro = new Bme280();
  sensorsConnected = true;
  rx = new Receiver();
  pyro = { drogue: false, main: false }; pyroLog = []; log = [];
  #sendFreeAt = 0;

  get ms() { return this.clock.nanos / 1e6; }

  #attachI2c(i2c) {
    const devices = { 0x68: this.imu, 0x76: this.baro };
    let dev;
    const after = (bits, fn) => this.clock.createAlarm(fn).schedule(bits * 10000);  // 100 kHz
    i2c.onStart = () => after(1, () => i2c.completeStart());
    i2c.onStop = () => after(1, () => i2c.completeStop());
    i2c.onConnect = (address, mode) => {
      dev = this.sensorsConnected ? devices[address] : undefined;
      if (mode === 0) dev?.start();
      after(9, () => i2c.completeConnect(!!dev));
    };
    i2c.onWriteByte = (v) => { dev.write(v); after(9, () => i2c.completeWrite(true)); };
    i2c.onReadByte = () => { const v = dev.read(); after(9, () => i2c.completeRead(v)); };
  }

  // The arduino-pico core checks whether an address answers by toggling GP4/GP5 itself
  // instead of using the I2C block, so that one transaction is modelled on the pins.
  #attachProbe() {
    const sda = this.mcu.gpio[4], scl = this.mcu.gpio[5];
    const line = { sda: true, scl: true };
    let bits = -1, address = 0, ack = false;
    const drive = () => { sda.setInputValue(line.sda && !ack); scl.setInputValue(line.scl); };
    sda.addListener((state) => {
      const high = state !== GPIOPinState.Low;
      if (line.sda && !high && line.scl) { bits = 0; address = 0; }  // start condition
      line.sda = high; drive();
    });
    scl.addListener((state) => {
      const high = state !== GPIOPinState.Low;
      if (high && !line.scl && bits >= 0 && bits < 8) { address = (address << 1) | +line.sda; bits++; }
      else if (!high && line.scl && bits === 8) {
        if (ack) { ack = false; bits = -1; }
        else ack = this.sensorsConnected && [0x68, 0x76].includes(address >> 1);
      }
      line.scl = high; drive();
    });
    drive();
  }

  // Queues bytes on the RS232 line at 115200 baud.
  send(bytes) {
    this.#sendFreeAt = Math.max(this.#sendFreeAt, this.clock.nanos);
    for (const b of bytes) {
      this.#sendFreeAt += BYTE_NS;
      this.clock.createAlarm(() => this.mcu.uart[0].feedByte(b)).schedule(this.#sendFreeAt - this.clock.nanos);
    }
  }

  run(ms) {
    const { mcu, clock } = this, end = clock.nanos + ms * 1e6;
    while (clock.nanos < end) {
      if (mcu.core.waiting) clock.tick(Math.max(1, Math.min(clock.nanosToNextAlarm || 1000, end - clock.nanos)));
      else clock.tick(mcu.core.executeInstruction() * this.nsPerCycle);
    }
  }

  packetsSince(ms, type) { return this.rx.packets.filter((p) => p.ms >= ms && (!type || p.type === type)); }
}
