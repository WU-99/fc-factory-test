'use strict';

/* =====================================================================
 * MSP 协议（MultiWii Serial Protocol v1，Betaflight / INAV 兼容）
 * 帧格式：$M< len cmd payload... crc   （电脑 → 飞控）
 *         $M> len cmd payload... crc   （飞控 → 电脑）
 * crc = len ^ cmd ^ payload[0] ^ ... ^ payload[n-1]
 * ===================================================================== */
const MSP = {
  API_VERSION: 1,
  FC_VARIANT: 2,
  FC_VERSION: 3,
  BOARD_INFO: 4,
  DATAFLASH_SUMMARY: 70,
  SDCARD_SUMMARY: 79,
  BLACKBOX_CONFIG: 80,
  STATUS: 101,
  RAW_IMU: 102,
  RC: 105,
  ATTITUDE: 108,
  ALTITUDE: 109,
  ANALOG: 110,
  MOTOR_CONFIG: 131,
  ESC_SENSOR_DATA: 134,
  MOTOR_TELEMETRY: 139,
  ACC_CALIBRATION: 205,
  SET_MOTOR: 214,
};

// MSP v2 命令（$X< 帧，2 字节命令号）；本次只用到传感器检测结果查询
const MSP2 = {
  SENSOR_CONFIG_ACTIVE: 0x300A,
};

// 芯片型号序号表（同步自 Betaflight 2025.12.1 / MSP API 1.47 的 gyroHardware_e / baroSensor_e）
const GYRO_MODELS = [
  'NONE', 'AUTO', 'MPU6050', 'L3GD20', 'MPU6000', 'MPU6500', 'MPU9250', 'ICM20601', 'ICM20602',
  'ICM20608G', 'ICM20649', 'ICM20689', 'ICM42605', 'ICM42688P', 'BMI160', 'BMI270', 'LSM6DSO',
  'LSM6DSV16X', 'IIM42653', 'ICM45605', 'ICM45686', 'ICM40609D', 'IIM42652', 'VIRTUAL',
];
const BARO_MODELS = [
  'AUTO', 'NONE', 'BMP085', 'MS5611', 'BMP280', 'LPS', 'QMP6988', 'BMP388', 'DPS310',
  '2SMPB_02B', 'LPS22DF', 'VIRTUAL',
];

function mspEncode(cmd, payload = new Uint8Array(0)) {
  const len = payload.length;
  const frame = new Uint8Array(len + 6);
  frame[0] = 0x24;
  frame[1] = 0x4D;
  frame[2] = 0x3C;
  frame[3] = len;
  frame[4] = cmd;
  frame.set(payload, 5);
  let crc = len ^ cmd;
  for (let i = 0; i < len; i++) crc ^= payload[i];
  frame[5 + len] = crc & 0xFF;
  return frame;
}

function crc8DvbS2(crc, ch) {
  crc ^= ch;
  for (let i = 0; i < 8; i++) crc = crc & 0x80 ? ((crc << 1) & 0xFF) ^ 0xD5 : (crc << 1) & 0xFF;
  return crc;
}

// MSP v2 帧：$X< flags(0) cmd(lo,hi) len(lo,hi) payload... crc8_dvb_s2
function mspEncode2(cmd, payload = new Uint8Array(0)) {
  const len = payload.length;
  const frame = new Uint8Array(len + 9);
  frame[0] = 0x24;
  frame[1] = 0x58;
  frame[2] = 0x3C;
  frame[3] = 0;
  frame[4] = cmd & 0xFF;
  frame[5] = (cmd >> 8) & 0xFF;
  frame[6] = len & 0xFF;
  frame[7] = (len >> 8) & 0xFF;
  frame.set(payload, 8);
  let crc = 0;
  for (let i = 3; i < 8 + len; i++) crc = crc8DvbS2(crc, frame[i]);
  frame[8 + len] = crc;
  return frame;
}
function mspFrameFor(cmd, payload) {
  return cmd > 0xFF ? mspEncode2(cmd, payload) : mspEncode(cmd, payload);
}

/* =====================================================================
 * 工具函数
 * ===================================================================== */
const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const dec = new TextDecoder();
const enc = new TextEncoder();

function hex(bytes) {
  return Array.from(bytes).map((b) => b.toString(16).padStart(2, '0')).join(' ');
}
function ascii(bytes) {
  return dec.decode(bytes);
}
function u16le(b, o) {
  return (b[o] | (b[o + 1] << 8)) & 0xFFFF;
}
function i16le(b, o) {
  const v = u16le(b, o);
  return v & 0x8000 ? v - 0x10000 : v;
}
function u32le(b, o) {
  return (b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)) >>> 0;
}
function concatBytes(parts) {
  const total = parts.reduce((n, p) => n + p.length, 0);
  const out = new Uint8Array(total);
  let o = 0;
  for (const p of parts) {
    out.set(p, o);
    o += p.length;
  }
  return out;
}
function u8(v) {
  return Uint8Array.of(v & 0xFF);
}
function u16(v) {
  return Uint8Array.of(v & 0xFF, (v >> 8) & 0xFF);
}
function u32(v) {
  const x = v >>> 0;
  return Uint8Array.of(x & 0xFF, (x >>> 8) & 0xFF, (x >>> 16) & 0xFF, (x >>> 24) & 0xFF);
}
function encodeI16(list) {
  const out = new Uint8Array(list.length * 2);
  list.forEach((v, i) => {
    const x = Math.max(-32768, Math.min(32767, Math.round(v))) & 0xFFFF;
    out[i * 2] = x & 0xFF;
    out[i * 2 + 1] = (x >> 8) & 0xFF;
  });
  return out;
}
function encodeU16(list) {
  const out = new Uint8Array(list.length * 2);
  list.forEach((v, i) => {
    const x = Math.max(0, Math.min(65535, Math.round(v))) & 0xFFFF;
    out[i * 2] = x & 0xFF;
    out[i * 2 + 1] = (x >> 8) & 0xFF;
  });
  return out;
}
function escapeHtml(s) {
  return String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
function pad(n, w = 2) {
  return String(n).padStart(w, '0');
}
function nowStr(d = new Date()) {
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}
function fileStamp(d = new Date()) {
  return `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`;
}
function clampNum(v, min, max, dflt) {
  const n = parseFloat(v);
  if (!Number.isFinite(n)) return dflt;
  return Math.max(min, Math.min(max, n));
}

/* =====================================================================
 * 传输层：真实串口（Web Serial）
 * ===================================================================== */
class SerialTransport {
  constructor(baud, port = null) {
    this.baud = baud;
    this.connected = false;
    this.rx = new Uint8Array(0);
    this.pending = new Map();
    this.port = port;
    this.reader = null;
    this.writer = null;
    this.onClose = null;
  }
  async open() {
    if (!('serial' in navigator)) throw new Error(T('当前浏览器不支持 Web Serial，请使用桌面版 Chrome / Edge'));
    if (!window.isSecureContext) throw new Error(T('Web Serial 需要 https 或 localhost 环境'));
    if (!this.port) this.port = await navigator.serial.requestPort();
    await this.port.open({ baudRate: this.baud });
    this.writer = this.port.writable.getWriter();
    this.reader = this.port.readable.getReader();
    this.connected = true;
    this._pump().catch(() => {});
  }
  async _pump() {
    try {
      while (this.connected) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value && value.length) this._feed(value);
      }
    } catch (e) {
      if (this.connected) log('WARN', T('串口读取中断：') + e.message);
    } finally {
      if (this.connected) {
        this.connected = false;
        this._rejectAll(new Error(T('连接已断开')));
        if (this.onClose) this.onClose();
      }
    }
  }
  _feed(chunk) {
    const merged = new Uint8Array(this.rx.length + chunk.length);
    merged.set(this.rx);
    merged.set(chunk, this.rx.length);
    this.rx = merged;
    this._parse();
  }
  _parse() {
    while (this.rx.length >= 3) {
      let idx = -1;
      for (let i = 0; i < this.rx.length - 1; i++) {
        if (this.rx[i] === 0x24 && (this.rx[i + 1] === 0x4D || this.rx[i + 1] === 0x58)) {
          idx = i;
          break;
        }
      }
      if (idx < 0) {
        this.rx = this.rx.slice(Math.max(0, this.rx.length - 1));
        return;
      }
      if (idx > 0) this.rx = this.rx.slice(idx);
      const proto = this.rx[1];
      if (proto === 0x58) {
        // MSP v2: $X dir flags cmd(2) len(2) payload crc8_dvb_s2
        if (this.rx.length < 9) return;
        const dir = this.rx[2];
        if (dir !== 0x3E && dir !== 0x21) {
          this.rx = this.rx.slice(2);
          continue;
        }
        const cmd = this.rx[4] | (this.rx[5] << 8);
        const len = this.rx[6] | (this.rx[7] << 8);
        const total = len + 9;
        if (this.rx.length < total) return;
        const frame = this.rx.slice(0, total);
        this.rx = this.rx.slice(total);
        let crc = 0;
        for (let i = 3; i < total - 1; i++) crc = crc8DvbS2(crc, frame[i]);
        if (crc !== frame[total - 1]) continue;
        if (dir === 0x3E) {
          const payload = frame.slice(8, 8 + len);
          const p = this.pending.get(cmd);
          if (p) {
            this.pending.delete(cmd);
            clearTimeout(p.timer);
            p.resolve(payload);
          }
        }
        continue;
      }
      if (this.rx.length < 6) return;
      const dir = this.rx[2];
      if (dir !== 0x3E && dir !== 0x21) {
        this.rx = this.rx.slice(2);
        continue;
      }
      const len = this.rx[3];
      const total = len + 6;
      if (this.rx.length < total) return;
      const frame = this.rx.slice(0, total);
      this.rx = this.rx.slice(total);
      let crc = 0;
      for (let i = 3; i < total - 1; i++) crc ^= frame[i];
      if ((crc & 0xFF) !== frame[total - 1]) continue;
      if (dir === 0x3E) {
        const cmd = frame[4];
        const payload = frame.slice(5, 5 + len);
        const p = this.pending.get(cmd);
        if (p) {
          this.pending.delete(cmd);
          clearTimeout(p.timer);
          p.resolve(payload);
        }
      } else {
        // $M! 错误应答：帧头 cmd 为原请求命令，载荷若有第 1 字节则为错误码
        const cmd = frame[4];
        const p = this.pending.get(cmd);
        if (p) {
          this.pending.delete(cmd);
          clearTimeout(p.timer);
          const err = new Error(`MSP ${cmd} error reply${len >= 1 ? ' ' + frame[5] : ''}`);
          err.mspError = len >= 1 ? frame[5] : -1;
          p.reject(err);
        }
      }
    }
  }
  request(cmd, payload = new Uint8Array(0), timeout = 800) {
    if (!this.connected) return Promise.reject(new Error(T('未连接')));
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        const p = this.pending.get(cmd);
        if (p && p.timer === timer) {
          this.pending.delete(cmd);
          reject(new Error(T`MSP ${cmd} 响应超时`));
        }
      }, timeout);
      this.pending.set(cmd, { resolve, reject, timer });
      this.writer.write(mspFrameFor(cmd, payload)).catch((e) => {
        const p = this.pending.get(cmd);
        if (p && p.timer === timer) {
          this.pending.delete(cmd);
          clearTimeout(timer);
          reject(e);
        }
      });
    });
  }
  async send(cmd, payload = new Uint8Array(0)) {
    if (!this.connected) throw new Error(T('未连接'));
    await this.writer.write(mspFrameFor(cmd, payload));
  }
  _rejectAll(err) {
    for (const [, p] of this.pending) {
      clearTimeout(p.timer);
      p.reject(err);
    }
    this.pending.clear();
  }
  async close() {
    this.connected = false;
    this._rejectAll(new Error(T('连接已关闭')));
    try { if (this.reader) await this.reader.cancel(); } catch (e) {}
    try { if (this.reader) this.reader.releaseLock(); } catch (e) {}
    try { if (this.writer) await this.writer.close(); } catch (e) {}
    try { if (this.port) await this.port.close(); } catch (e) {}
    this.reader = this.writer = this.port = null;
  }
}

/* =====================================================================
 * 传输层：模拟飞控（无硬件演示 / 流程验证）
 * fault: 'ok' 正常板 | 'gyro' 陀螺仪故障 | 'voltage' 电压采样异常 | 'baro' 气压计故障
 *        | 'motor' 电机故障（M3 无转速）| 'phase' 缺相（M2）| 'phase_light' 轻缺相可起转（M2）| 'stutter' 间歇卡顿（M4）| 'stall' 失速（M3）
 *        | 'storage' 存储故障（无黑匣子 / 无 SD 卡）
 * ===================================================================== */
class SimTransport {
  constructor(opts = {}) {
    this.fault = opts.fault || 'ok';
    this.connected = false;
    this.t0 = performance.now();
    this.motors = new Array(8).fill(0);
    this.stutterT0 = null;
    this.pressurePulseAt = null;
    this.onClose = null;
  }
  _rnd() {
    let u = 0;
    let v = 0;
    while (u === 0) u = Math.random();
    while (v === 0) v = Math.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  startPressurePulse() {
    this.pressurePulseAt = performance.now();
  }
  _simAltitudeCm() {
    let alt = 120 + this._rnd() * 2.0; // 基准 1.2 m + 噪声（σ≈2 cm）
    if (this.pressurePulseAt !== null) {
      const dt = (performance.now() - this.pressurePulseAt) / 1000;
      if (dt >= 0 && dt < 2.05) {
        let p;
        if (dt < 0.9) p = dt / 0.9;
        else if (dt < 1.15) p = 1;
        else p = Math.max(0, 1 - (dt - 1.15) / 0.9);
        alt -= 260 * p; // 模拟轻压：高度下降约 2.6 m
      }
    }
    return alt;
  }
  async open() {
    await sleep(120);
    this.connected = true;
  }
  async request(cmd, payload = new Uint8Array(0)) {
    if (!this.connected) throw new Error(T('未连接'));
    await sleep(10 + Math.random() * 18);
    return this._handle(cmd, payload);
  }
  async send(cmd, payload = new Uint8Array(0)) {
    if (!this.connected) throw new Error(T('未连接'));
    this._handle(cmd, payload);
  }
  _handle(cmd, payload) {
    const t = (performance.now() - this.t0) / 1000;
    const faultGyro = this.fault === 'gyro';
    switch (cmd) {
      case MSP.API_VERSION:
        return Uint8Array.of(0, 1, 46);
      case MSP.FC_VARIANT:
        return enc.encode('BTFL');
      case MSP.FC_VERSION:
        return Uint8Array.of(4, 5, 1);
      case MSP.BOARD_INFO: {
        const target = 'STM32F405';
        const boardName = 'MATEKSYS F405-OSD';
        const mfr = 'MTKS';
        return concatBytes([
          enc.encode('MATE'),
          u16(0x0001),
          u8(2),
          u8(target.length), enc.encode(target),
          u8(boardName.length), enc.encode(boardName),
          u8(mfr.length), enc.encode(mfr),
        ]);
      }
      case MSP.RAW_IMU: {
        const bias = faultGyro ? 130 : 0; // 原始值，16.4 ≈ 1°/s
        const noise = faultGyro ? 55 : 2.2;
        const acc = [this._rnd() * 6, this._rnd() * 6, 2048 + this._rnd() * 6];
        if (faultGyro) {
          acc[0] = 300 + this._rnd() * 20;
          acc[1] = -250 + this._rnd() * 20;
        }
        const gyro = [
          bias + this._rnd() * noise + Math.sin(t * 9) * noise * 0.5,
          this._rnd() * noise,
          this._rnd() * noise,
        ];
        return encodeI16([...acc, ...gyro, 0, 0, 0]);
      }
      case MSP.ATTITUDE: {
        const roll = 22 * Math.sin(t * 1.6) + 4 * Math.sin(t * 0.7);
        const pitch = 16 * Math.cos(t * 1.1);
        return encodeI16([Math.round(roll * 10), Math.round(pitch * 10), 0]);
      }
      case MSP.ANALOG: {
        // 汇总电流随各电机油门变化（与 MSP_MOTOR_TELEMETRY 单路电流之和一致）
        let amps = 0.02 + this._rnd() * 0.01;
        const motorsOn = this.motors.some((m) => m > 1000);
        if (motorsOn) {
          amps = 0;
          for (const m of this.motors) if (m > 1000) amps += (10 + (m - 1000) * 0.4) / 100;
          amps += this._rnd() * 0.02;
        }
        // 电机不转时模拟 USB 5 V 供电（匹配飞控测试默认电压阈值）；转电机需接电池，电池电压随总电流压降（约 0.04 V/A）
        let v;
        if (this.fault === 'voltage') v = 4.35;
        else if (motorsOn) v = 11.9 - amps * 0.04 + this._rnd() * 0.02;
        else v = 5.02 + this._rnd() * 0.02;
        const b = new Uint8Array(7);
        b[0] = Math.round(v * 10); // 0.1 V / LSB
        b[1] = 0;
        b[2] = 0; // mAh
        b[3] = 0xE8;
        b[4] = 0x03; // RSSI = 1000
        const a = Math.round(amps * 100);
        b[5] = a & 0xFF;
        b[6] = (a >> 8) & 0xFF;
        return b;
      }
      case MSP.RC: {
        const ch = new Array(16).fill(1500);
        ch[0] = 1500 + Math.round(Math.sin(t * 2) * 150);
        ch[1] = 1500 + Math.round(Math.cos(t * 1.5) * 150);
        ch[2] = 1000;
        ch[3] = 1500 + Math.round(Math.sin(t) * 80);
        return encodeU16(ch);
      }
      case MSP.SET_MOTOR: {
        for (let i = 0; i < 8; i++) {
          this.motors[i] = i * 2 + 1 < payload.length ? u16le(payload, i * 2) : 0;
        }
        if (!this.motors.some((m) => m > 1000)) this.stutterT0 = null;
        else if (this.stutterT0 === null) this.stutterT0 = performance.now();
        return new Uint8Array(0);
      }
      case MSP.MOTOR_CONFIG: {
        // Betaflight 4.5+/API 1.42：minthrottle(u16，4.5 后为 0) maxthrottle(u16) mincommand(u16) motorCount(u8) motorPoles(u8) useDshotTelemetry(u8) escSensor(u8)
        return concatBytes([u16(0), u16(2000), u16(1000), u8(4), u8(14), u8(1), u8(0)]);
      }
      case MSP.MOTOR_TELEMETRY: {
        // count u8 + 每路 13 字节：rpm u32, invalidPct u16(0.01%), temp u8, voltage u16(0.01V), current u16(0.01A), consumption u16(mAh)
        const n = 8;
        const parts = [u8(n)];
        const now = performance.now();
        const spinSec = this.stutterT0 === null ? 0 : Math.max(0, (now - this.stutterT0) / 1000);
        for (let i = 0; i < n; i++) {
          const m = this.motors[i] || 0;
          let rpm = 0;
          let invalidPct = 100;
          let temp = 35;
          let voltage = 1190;
          let current = 50;
          let consumption = 10;
          if (m > 1000) {
            // 正常板四路模拟轻微个体差异（约 ±0.8%，同一块 4 合 1 电调应接近一致）
            const trim = [1, 0.992, 1.008, 1.004][i] || 1;
            rpm = Math.round((m - 1000) * 22 * trim * (0.97 + 0.03 * Math.sin(t * 30 + i)));
            // 电流随油门增大：10% 油门约 0.50 A/路，30% 约 1.30 A/路
            current = Math.round(10 + (m - 1000) * 0.4);
            if (this.fault === 'motor' && i === 2) {
              rpm = 0;
            } else if (this.fault === 'phase' && i === 1) {
              // 缺相（M2）：低油门起不来；≥ 9% 油门勉强转，转速仅约一半且大幅波动，电流偏高、电压偏低、温升快、遥测错误多
              if (m < 1090) {
                rpm = 0;
                invalidPct = 1800;
                voltage = 1180;
                current = Math.round(current * 1.85);
                consumption = 2;
              } else {
                rpm = Math.round((m - 1000) * 22 * 0.55 * (1 + 0.3 * Math.sin(t * 41 + 1)));
                invalidPct = 1450 + Math.round(120 * Math.sin(t * 13));
                temp = Math.min(60, 35 + Math.round(spinSec * 4));
                voltage = 1120 + Math.round(10 * Math.sin(t * 17));
                current = Math.round(current * 1.85 + 6 * Math.sin(t * 17));
                consumption = 22;
              }
            } else if (this.fault === 'phase_light' && i === 1) {
              // 轻缺相（M2）：可正常起转，但转速比其余路约低 3–4%、稍有波动，电流偏高约 20%、温升略快、Err 约 2.6%（未达卡顿 / 遥测错误 / 电流偏高阈值）
              rpm = Math.round((m - 1000) * 22 * 0.94 * (1 + 0.04 * Math.sin(t * 11 + 1)));
              invalidPct = 260;
              temp = 35 + Math.min(10, Math.round(spinSec * 2.5));
              voltage = 1185;
              current = Math.round(current * 1.2);
              consumption = 14;
            } else if (this.fault === 'stutter' && i === 3) {
              // 间歇卡顿（M4）：起步即每 2.2 秒掉速 0.22 秒（约降至 72% 转速），期间遥测错误飙升、电流下降
              const dropping = this.stutterT0 !== null && spinSec >= 0.25 && (spinSec - 0.25) % 2.2 < 0.22;
              if (dropping) {
                rpm = Math.round((m - 1000) * 22 * 0.72);
                invalidPct = 2400;
                temp = 39;
                current = Math.round(current * 0.45);
                consumption = 8;
              } else {
                invalidPct = 160;
                temp = 37 + Math.min(8, Math.round(spinSec));
                current = Math.round(current * 1.02);
              }
            } else if (this.fault === 'stall' && i === 2 && m >= 1060) {
              // 失速（M3）：中高油门阶段周期性突降 0.32 秒（降至 20% 转速）后恢复（5% 起转检查不受影响）
              const stalling = this.stutterT0 !== null && spinSec >= 1.35 && (spinSec - 1.35) % 1.3 < 0.32;
              if (stalling) {
                rpm = Math.round((m - 1000) * 22 * 0.2);
                invalidPct = 150;
                current = Math.round(current * 0.35);
              } else {
                invalidPct = 100;
                temp = 37 + Math.min(8, Math.round(spinSec));
              }
            }
          }
          parts.push(u32(rpm), u16(invalidPct), u8(temp), u16(voltage), u16(current), u16(consumption));
        }
        return concatBytes(parts);
      }
      case MSP.DATAFLASH_SUMMARY: {
        const bad = this.fault === 'storage';
        return concatBytes([u8(bad ? 0 : 0x03), u32(bad ? 0 : 4096), u32(bad ? 0 : 16 * 1024 * 1024), u32(bad ? 0 : 512 * 1024)]);
      }
      case MSP.SDCARD_SUMMARY: {
        const bad = this.fault === 'storage';
        // flags(1) state(1: 0=未插入 4=就绪) lastError(1) freeKB(u32) totalKB(u32)
        return concatBytes([u8(0x01), u8(bad ? 0 : 4), u8(0), u32(bad ? 0 : 30500000), u32(bad ? 0 : 31000000)]);
      }
      case MSP.BLACKBOX_CONFIG: {
        const bad = this.fault === 'storage';
        // supported(1) device(1: 1=Flash) rateNum(1) rateDenom(1) pDenom(u16) sampleRate(1) disabledMask(u32)
        return concatBytes([u8(bad ? 0 : 1), u8(bad ? 0 : 1), u8(1), u8(2), u16(1), u8(1), u32(0)]);
      }
      case MSP.STATUS: {
        const sensors = this.fault === 'baro' ? 0x0021 : 0x0023;
        const b = new Uint8Array(25);
        b[0] = 0xF8;
        b[1] = 0x00;
        b[4] = sensors & 0xFF;
        b[5] = (sensors >> 8) & 0xFF;
        return b;
      }
      case MSP.ALTITUDE: {
        const alt = Math.round(this._simAltitudeCm());
        const b = new Uint8Array(6);
        b[0] = alt & 0xFF;
        b[1] = (alt >> 8) & 0xFF;
        b[2] = (alt >> 16) & 0xFF;
        b[3] = (alt >> 24) & 0xFF;
        return b;
      }
      case MSP.ACC_CALIBRATION:
        return new Uint8Array(0);
      case MSP2.SENSOR_CONFIG_ACTIVE: {
        // [gyro, acc, baro, mag, rangefinder, opticalflow, pitot]；序号见 GYRO_MODELS / BARO_MODELS
        const baroIdx = this.fault === 'baro' ? 1 : 4; // 1 = NONE, 4 = BMP280
        return Uint8Array.of(13, 13, baroIdx, 0xFF, 0xFF, 0xFF, 0xFF); // gyro/acc = ICM42688P
      }
      default:
        return new Uint8Array(0);
    }
  }
  async close() {
    this.connected = false;
  }
}

/* =====================================================================
 * 全局状态
 * ===================================================================== */
const state = {
  mode: 'sim',
  view: 'fc',
  connected: false,
  running: false,
  abort: false,
  autoConnecting: false,
  transport: null,
  cfg: {},
  enabled: {},
  results: [],
  executed: new Set(),
  fwInfo: null,
  startedAt: null,
  report: null,
};

const STEPS_META = [
  { key: 'firmware', idx: '01', name: T('固件与板卡信息'), desc: T('读取 MSP 版本、飞控固件与板卡型号'), locked: true },
  { key: 'accCal', idx: '02', name: T('加速度计校准'), desc: T('水平静置飞控，校准并验证重力方向'), defaultOn: false },
  { key: 'imu', idx: '03', name: T('IMU 静态检查'), desc: T('采集 50 帧原始 IMU，判定零偏、噪声与重力幅值'), defaultOn: true },
  { key: 'attitude', idx: '04', name: T('姿态响应'), desc: T('6 秒内倾斜飞控板，验证姿态角输出随动'), defaultOn: true },
  { key: 'baro', idx: '05', name: T('气压计'), desc: T('确认气压计在线；静态高度稳定性 + 轻压密封袋响应（无气压计的板子请取消勾选）'), defaultOn: true },
  { key: 'blackbox', idx: '06', name: T('黑匣子（板载 Flash）'), desc: T('读取 Flash 摘要与黑匣子配置，确认板载黑匣子芯片就绪（无黑匣子的板子请保持关闭）'), defaultOn: false },
  { key: 'sdcard', idx: '07', name: T('SD 卡'), desc: T('读取 SD 卡摘要，确认 SD 卡在位且文件系统就绪（无 SD 卡槽的板子请保持关闭）'), defaultOn: false },
  { key: 'analog', idx: '08', name: T('电压 / 电流采集'), desc: T('检查电压采样是否在设定范围内'), defaultOn: true },
  { key: 'rc', idx: '09', name: T('RC 输入'), desc: T('检查接收机通道数据是否有效'), defaultOn: false },
  { key: 'motor', idx: '10', name: T('电机输出'), desc: T('全部电机同时低速输出，由飞控 RPM 遥测自动判定；异常时自动逐路定位（需先拆桨，飞控须开启双向 DShot / ESC 遥测）'), defaultOn: true },
];

const STATUS_TEXT = { idle: T('待测'), running: T('测试中'), pass: T('通过'), fail: T('失败'), skipped: T('跳过') };

/* =====================================================================
 * 日志 / 步骤 UI
 * ===================================================================== */
function log(level, msg) {
  const el = $('#consoleLog');
  if (!el) return;
  const d = new Date();
  const ts = `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}`;
  const line = document.createElement('div');
  line.className = 'log-line ' + String(level).toLowerCase();
  line.innerHTML = `<span class="ts">${ts}</span><span class="lvl">${escapeHtml(level)}</span><span class="msg">${escapeHtml(msg)}</span>`;
  el.appendChild(line);
  while (el.children.length > 400) el.removeChild(el.firstChild);
  el.scrollTop = el.scrollHeight;
}

function setStepVals(key, vals) {
  const el = document.querySelector(`#step-${key} .step-vals`);
  if (!el) return;
  const card = document.getElementById('step-' + key);
  if (card) card.__vals = vals || {};
  el.innerHTML = Object.entries(vals || {})
    .map(([k, v]) => `<div class="kv"><span>${escapeHtml(T(k))}</span><b>${escapeHtml(String(v))}</b></div>`)
    .join('');
}

function setStepStatus(key, status, vals) {
  const card = document.getElementById('step-' + key);
  if (!card) return;
  card.dataset.status = status;
  const pill = card.querySelector('.pill');
  if (pill) {
    pill.className = 'pill ' + status;
    pill.textContent = T(STATUS_TEXT[status] || status);
  }
  if (vals) setStepVals(key, vals);
  if (status === 'idle' || status === 'skipped') setStepVals(key, {});
}

/* =====================================================================
 * IMU 实时曲线（canvas）
 * ===================================================================== */
const imuChart = {
  canvas: null,
  ctx: null,
  data: [],
  w: 0,
  h: 0,
  attach(c) {
    this.canvas = c;
    this.ctx = c.getContext('2d');
    this.resize();
  },
  reset() {
    this.data = [];
    this.resize();
    this.draw();
  },
  resize() {
    if (!this.canvas) return;
    const dpr = window.devicePixelRatio || 1;
    const rect = this.canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    this.canvas.width = Math.round(rect.width * dpr);
    this.canvas.height = Math.round(rect.height * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.w = rect.width;
    this.h = rect.height;
  },
  push(sample) {
    this.data.push(sample);
    if (this.data.length > 50) this.data.shift();
    this.draw();
  },
  draw() {
    if (!this.ctx || !this.w) return;
    const { ctx, w, h } = this;
    ctx.clearRect(0, 0, w, h);
    let maxAbs = 1;
    for (const s of this.data) {
      for (const k of ['x', 'y', 'z']) maxAbs = Math.max(maxAbs, Math.abs(s[k]));
    }
    const range = Math.max(1, Math.ceil(maxAbs * 1.2));
    ctx.strokeStyle = 'rgba(120,150,180,0.12)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 4; i++) {
      const y = Math.round((h / 4) * i) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }
    ctx.strokeStyle = 'rgba(120,150,180,0.25)';
    ctx.beginPath();
    ctx.moveTo(0, h / 2 + 0.5);
    ctx.lineTo(w, h / 2 + 0.5);
    ctx.stroke();
    const colors = { x: '#5aa9ff', y: '#f5b942', z: '#2fd4c4' };
    for (const k of ['x', 'y', 'z']) {
      ctx.strokeStyle = colors[k];
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      this.data.forEach((s, i) => {
        const x = (i / 49) * w;
        const y = h / 2 - (s[k] / range) * (h / 2 - 4);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  },
};

/* =====================================================================
 * 模态框
 * ===================================================================== */
const Modal = {
  root: null,
  resolver: null,
  init() {
    this.root = $('#modalRoot');
    this.root.addEventListener('click', (e) => {
      const btn = e.target.closest('[data-idx],[data-v]');
      if (!btn || !this.resolver) return;
      const value = btn.dataset.idx !== undefined ? btn.dataset.idx : btn.dataset.v;
      this.close(value);
    });
  },
  openRaw(html, resolver) {
    if (this.resolver) {
      const old = this.resolver;
      this.resolver = null;
      old('cancel');
    }
    this.resolver = resolver;
    this.root.innerHTML = html;
    this.root.classList.add('show');
  },
  close(value) {
    if (!this.resolver) return;
    const r = this.resolver;
    this.resolver = null;
    this.root.classList.remove('show');
    this.root.innerHTML = '';
    r(value);
  },
};

function modalConfirm({ title, body, okLabel = T('确认'), cancelLabel = T('取消') }) {
  return new Promise((resolve) => {
    Modal.openRaw(
      `<div class="modal-box">
        <div class="modal-head"><h3>${escapeHtml(title)}</h3></div>
        <div class="modal-body">${body}</div>
        <div class="modal-actions">
          <button class="btn primary" data-v="ok">${escapeHtml(okLabel)}</button>
          <button class="btn ghost" data-v="cancel">${escapeHtml(cancelLabel)}</button>
        </div>
      </div>`,
      (v) => resolve(v === 'ok')
    );
  });
}

function modalPrompt({ title, label, value = '', placeholder = '', okLabel = T('确认') }) {
  return new Promise((resolve) => {
    let cur = value;
    Modal.openRaw(
      `<div class="modal-box">
        <div class="modal-head"><h3>${escapeHtml(title)}</h3></div>
        <div class="modal-body"><label class="field"><span>${escapeHtml(label)}</span><input id="modalPromptInput" type="text" value="${escapeHtml(value)}" placeholder="${escapeHtml(placeholder)}"></label></div>
        <div class="modal-actions">
          <button class="btn primary" data-v="ok">${escapeHtml(okLabel)}</button>
          <button class="btn ghost" data-v="cancel">${escapeHtml(T('取消'))}</button>
        </div>
      </div>`,
      (v) => resolve(v === 'ok' ? cur.trim() : null)
    );
    // Modal.close 会先清空 DOM 再回调，所以输入值在 input 事件里实时缓存
    const inp = $('#modalPromptInput');
    if (inp) {
      inp.addEventListener('input', () => { cur = inp.value; });
      inp.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') { e.preventDefault(); Modal.close('ok'); }
      });
      inp.focus();
      inp.select();
    }
  });
}

/* =====================================================================
 * MSP 请求（带日志、超时重试）
 * ===================================================================== */
async function mspReq(cmd, payload, opts = {}) {
  const { timeout = 800, retries = 1, quiet = false, label } = opts;
  const p = payload || new Uint8Array(0);
  if (state.abort && cmd !== MSP.SET_MOTOR) throw new Error(T('已中止'));
  let lastErr = null;
  for (let attempt = 0; attempt <= retries; attempt++) {
    try {
      if (!quiet) log('TX', `MSP ${cmd}${label ? ' · ' + label : ''}${p.length ? ' → ' + hex(p) : ''}`);
      const res = await state.transport.request(cmd, p, timeout);
      if (!quiet) {
        log('RX', `MSP ${cmd} ← ${res.length} B ${res.length ? hex(res.slice(0, 24)) + (res.length > 24 ? ' …' : '') : ''}`);
      }
      return res;
    } catch (e) {
      lastErr = e;
      if (state.abort) throw e;
      if (attempt < retries && !quiet) log('WARN', T`MSP ${cmd} 超时/失败，重试…`);
    }
  }
  throw lastErr;
}

// 无应答指令（MSP_ACC_CALIBRATION / MSP_SET_MOTOR 等）：飞控可能不回帧，发完即走
async function mspSend(cmd, payload, opts = {}) {
  const { label } = opts;
  const p = payload || new Uint8Array(0);
  log('TX', T`MSP ${cmd}${label ? ' · ' + label : ''}${p.length ? ' → ' + hex(p) : ''}（无需应答）`);
  await state.transport.send(cmd, p);
}

async function stopMotors() {
  const t = state.transport;
  if (!t || !t.connected) return;
  try {
    await t.send(MSP.SET_MOTOR, new Uint8Array(16));
  } catch (e) {}
}

/* =====================================================================
 * 测试项实现
 * ===================================================================== */
function parseBoardInfo(b) {
  const out = { boardId: '?', hwRev: 0, boardType: 0, target: '', boardName: '', manufacturer: '' };
  if (!b || b.length < 4) return out;
  out.boardId = ascii(b.slice(0, 4)).replace(/\0/g, '').trim() || '?';
  if (b.length >= 6) out.hwRev = u16le(b, 4);
  if (b.length >= 7) out.boardType = b[6];
  const printable = (s) => /^[\x20-\x7E]{1,48}$/.test(s);
  const tryFrom = (offset) => {
    let o = offset;
    const need = (n) => o + n <= b.length;
    const readStr = () => {
      if (!need(1)) return null;
      const n = b[o++];
      if (n === 0 || n > 48 || !need(n)) return null;
      const s = ascii(b.slice(o, o + n)).replace(/\0/g, '');
      o += n;
      return printable(s) ? s : null;
    };
    const target = readStr();
    if (!target) return null;
    const boardName = readStr();
    if (!boardName) return null;
    const manufacturer = readStr() || '';
    return { target, boardName, manufacturer };
  };
  // Betaflight 2025.12（MSP API 1.47）在 boardType 后多 1 字节；旧版（≤1.46）紧接 targetNameLength
  const parsed = tryFrom(8) || tryFrom(7);
  if (parsed) {
    out.target = parsed.target;
    out.boardName = parsed.boardName;
    out.manufacturer = parsed.manufacturer;
  }
  return out;
}

async function readSensorModels() {
  // MSP2_SENSOR_CONFIG_ACTIVE（0x300A，API ≥ 1.46）：[gyro, acc, baro, mag, ...]，0xFF 表示固件未包含该传感器类型
  try {
    const b = await mspReq(MSP2.SENSOR_CONFIG_ACTIVE, undefined, { quiet: true, timeout: 600, retries: 0 });
    if (!b || b.length < 1) return null;
    const pick = (table, idx, noneIdx) => {
      if (idx === 0xFF) return { idx, ok: false, name: T('无') };
      if (idx === noneIdx) return { idx, ok: false, name: T('未检测到') };
      return { idx, ok: true, name: table[idx] || `#${idx}` };
    };
    const gyro = pick(GYRO_MODELS, b[0], 0);
    const baro = b.length >= 3 ? pick(BARO_MODELS, b[2], 1) : { idx: 0xFF, ok: false, name: T('无') };
    return { gyro, baro, raw: Array.from(b) };
  } catch (e) {
    return null;
  }
}

async function runFirmware() {
  const api = await mspReq(MSP.API_VERSION, undefined, { label: T('API 版本') });
  if (api.length < 3) return { ok: false, detail: T('MSP_API_VERSION 响应长度异常'), vals: {} };
  const apiMaj = api[1];
  const apiMin = api[2];
  const variantRaw = await mspReq(MSP.FC_VARIANT, undefined, { label: T('固件标识') });
  const variant = ascii(variantRaw).replace(/[^A-Za-z0-9]/g, '').trim();
  const ver = await mspReq(MSP.FC_VERSION, undefined, { label: T('固件版本') });
  const board = parseBoardInfo(await mspReq(MSP.BOARD_INFO, undefined, { label: T('板卡信息') }));
  const sensorInfo = await readSensorModels();
  state.sensorInfo = sensorInfo;
  const unsupported = T('不支持（需 MSP API ≥ 1.46）');
  const gyroModel = sensorInfo ? sensorInfo.gyro.name : unsupported;
  const baroModel = sensorInfo ? sensorInfo.baro.name : unsupported;
  if (ver.length < 3 || !variant) {
    return {
      ok: false,
      detail: T('固件版本响应异常：可能不是 Betaflight/INAV 飞控，或 MSP 协议不匹配'),
      vals: { 'MSP API': `${apiMaj}.${apiMin}`, Variant: variant || '—', 陀螺仪型号: gyroModel, 气压计型号: baroModel },
    };
  }
  const fw = `${variant} ${ver[0]}.${ver[1]}.${ver[2]}`;
  state.fwInfo = {
    fw,
    variant,
    board: board.boardName || board.boardId,
    boardId: board.boardId,
    target: board.target || '—',
    msp: `${apiMaj}.${apiMin}`,
    gyro: gyroModel,
    baro: baroModel,
  };
  const ok = variant.length >= 4 && variant.length <= 6;
  return {
    ok,
    detail: ok
      ? T`${fw} · ${state.fwInfo.board} · MSP API ${apiMaj}.${apiMin} · 陀螺仪 ${gyroModel} · 气压计 ${baroModel}`
      : T`固件标识异常：“${variant}”，请确认飞控固件`,
    vals: {
      固件: fw,
      飞控板: state.fwInfo.board,
      Target: state.fwInfo.target,
      'MSP API': state.fwInfo.msp,
      陀螺仪型号: gyroModel,
      气压计型号: baroModel,
    },
  };
}

async function runAccCal() {
  const confirm = await modalConfirm({
    title: T('加速度计校准'),
    body: T('<p>请确认飞控板已 <b>水平放置并保持静止</b>，然后开始校准。</p>'),
    okLabel: T('开始校准'),
    cancelLabel: T('取消'),
  });
  if (!confirm) return { ok: false, detail: T('操作员取消'), vals: {} };
  await mspSend(MSP.ACC_CALIBRATION, undefined, { label: T('加速度计校准') });
  log('INFO', T('已发送校准指令，等待 1.2 s 稳定…'));
  await sleep(1200);
  let sx = 0;
  let sy = 0;
  let sz = 0;
  const n = 10;
  for (let i = 0; i < n; i++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    await sleep(40);
    const b = await mspReq(MSP.RAW_IMU, undefined, { quiet: true, timeout: 400 });
    sx += i16le(b, 0);
    sy += i16le(b, 2);
    sz += i16le(b, 4);
  }
  const gx = sx / n / 2048;
  const gy = sy / n / 2048;
  const gz = sz / n / 2048;
  const ok = Math.abs(gx) < 0.15 && Math.abs(gy) < 0.15 && gz > 0.85 && gz < 1.15;
  return {
    ok,
    detail: ok
      ? T`校准后重力向量 (${gx.toFixed(2)}, ${gy.toFixed(2)}, ${gz.toFixed(2)}) g`
      : T`校准后重力向量异常 (${gx.toFixed(2)}, ${gy.toFixed(2)}, ${gz.toFixed(2)}) g，请检查飞控是否水平`,
    vals: { X: gx.toFixed(2) + ' g', Y: gy.toFixed(2) + ' g', Z: gz.toFixed(2) + ' g' },
  };
}

async function runIMU() {
  const N = 50;
  const DT = 22;
  const gx = [];
  const gy = [];
  const gz = [];
  let ax = 0;
  let ay = 0;
  let az = 0;
  imuChart.reset();
  for (let i = 0; i < N; i++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    const b = await mspReq(MSP.RAW_IMU, undefined, { quiet: true, timeout: 400 });
    if (b.length < 12) return { ok: false, detail: T('MSP_RAW_IMU 响应长度异常'), vals: {} };
    const a0 = i16le(b, 0) / 2048;
    const a1 = i16le(b, 2) / 2048;
    const a2 = i16le(b, 4) / 2048;
    const g0 = i16le(b, 6) / 16.4;
    const g1 = i16le(b, 8) / 16.4;
    const g2 = i16le(b, 10) / 16.4;
    ax += a0;
    ay += a1;
    az += a2;
    gx.push(g0);
    gy.push(g1);
    gz.push(g2);
    imuChart.push({ x: g0, y: g1, z: g2 });
    await sleep(DT);
  }
  const stat = (arr) => {
    const mean = arr.reduce((s, v) => s + v, 0) / arr.length;
    const variance = arr.reduce((s, v) => s + (v - mean) ** 2, 0) / Math.max(1, arr.length - 1);
    return { mean, std: Math.sqrt(variance) };
  };
  const sx = stat(gx);
  const sy = stat(gy);
  const sz = stat(gz);
  const bias = Math.max(Math.abs(sx.mean), Math.abs(sy.mean), Math.abs(sz.mean));
  const noise = Math.max(sx.std, sy.std, sz.std);
  const accG = Math.hypot(ax / N, ay / N, az / N);
  const cfg = state.cfg;
  const reasons = [];
  if (bias > cfg.gyroBiasMax) reasons.push(T('零偏超标'));
  if (noise > cfg.gyroNoiseMax) reasons.push(T('噪声超标'));
  if (accG < cfg.accMin || accG > cfg.accMax) reasons.push(T('重力幅值异常'));
  const ok = reasons.length === 0;
  return {
    ok,
    detail: T`${ok ? T('零偏 / 噪声 / 重力正常') : reasons.join(T('、'))} · 零偏 ${bias.toFixed(2)} °/s（≤${cfg.gyroBiasMax}）· 噪声 σ ${noise.toFixed(2)} °/s（≤${cfg.gyroNoiseMax}）· 重力 ${accG.toFixed(3)} g`,
    vals: {
      陀螺仪型号: state.sensorInfo && state.sensorInfo.gyro ? state.sensorInfo.gyro.name : '—',
      '陀螺零偏(max)': bias.toFixed(2) + ' °/s',
      '陀螺噪声 σ': noise.toFixed(2) + ' °/s',
      重力幅值: accG.toFixed(3) + ' g',
      采样: N + T(' 帧'),
    },
  };
}

async function runAttitude() {
  const deadline = performance.now() + 6000;
  let minR = Infinity;
  let maxR = -Infinity;
  let minP = Infinity;
  let maxP = -Infinity;
  let frames = 0;
  while (performance.now() < deadline) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    const b = await mspReq(MSP.ATTITUDE, undefined, { quiet: true, timeout: 400 });
    if (b.length >= 6) {
      const r = i16le(b, 0) / 10;
      const p = i16le(b, 2) / 10;
      frames++;
      minR = Math.min(minR, r);
      maxR = Math.max(maxR, r);
      minP = Math.min(minP, p);
      maxP = Math.max(maxP, p);
      const dR = maxR - minR;
      const dP = maxP - minP;
      setStepVals('attitude', {
        '当前 Roll': r.toFixed(1) + '°',
        '当前 Pitch': p.toFixed(1) + '°',
        变化幅度: Math.max(dR, dP).toFixed(1) + '°',
        帧数: frames,
      });
      if (Math.max(dR, dP) >= 10) break;
    }
    await sleep(50);
  }
  const dR = Number.isFinite(maxR - minR) ? maxR - minR : 0;
  const dP = Number.isFinite(maxP - minP) ? maxP - minP : 0;
  const ok = frames > 0 && Math.max(dR, dP) >= 10;
  return {
    ok,
    detail: ok
      ? T`姿态随动正常：Roll 变化 ${dR.toFixed(1)}°，Pitch 变化 ${dP.toFixed(1)}°（${frames} 帧）`
      : T`姿态无明显变化（Roll ${dR.toFixed(1)}° / Pitch ${dP.toFixed(1)}°）${frames ? '' : T('，未收到姿态数据')}；请倾斜飞控板后重试`,
    vals: {
      'Roll 变化': dR.toFixed(1) + '°',
      'Pitch 变化': dP.toFixed(1) + '°',
      采样帧数: frames,
    },
  };
}

async function runBaro() {
  const status = await mspReq(MSP.STATUS, undefined, { quiet: true, timeout: 500 });
  if (!status || status.length < 6) {
    return { ok: false, detail: T('MSP_STATUS 响应长度异常，无法确认气压计状态'), vals: {} };
  }
  const sensors = u16le(status, 4);
  const sensorsHex = '0x' + sensors.toString(16).padStart(4, '0').toUpperCase();
  const baroModel = state.sensorInfo && state.sensorInfo.baro ? state.sensorInfo.baro.name : '—';
  if ((sensors & 0x02) === 0) {
    return {
      ok: false,
      detail: T`固件未识别到气压计（MSP_STATUS 传感器位 ${sensorsHex} 无 BARO 标志）：请检查气压计芯片焊接/供电或是否启用`,
      vals: { 气压计型号: baroModel, '传感器位': sensorsHex },
    };
  }
  const N = 30;
  const alts = [];
  for (let i = 0; i < N; i++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    const b = await mspReq(MSP.ALTITUDE, undefined, { quiet: true, timeout: 400 });
    if (!b || b.length < 6) return { ok: false, detail: T('MSP_ALTITUDE 响应异常或长度不足'), vals: {} };
    alts.push(b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24));
    await sleep(35);
  }
  const mean = alts.reduce((s, v) => s + v, 0) / N;
  const variance = alts.reduce((s, v) => s + (v - mean) ** 2, 0) / Math.max(1, N - 1);
  const noise = Math.sqrt(variance);
  const cfg = state.cfg;
  const plausible = mean >= -20000 && mean <= 900000; // -200 m ~ 9000 m，兼容相对/绝对基准
  const reasons = [];
  if (!plausible) reasons.push(T('高度读数不合理'));
  if (noise > cfg.baroNoiseMax) reasons.push(T('静态噪声超标'));
  if (reasons.length) {
    return {
      ok: false,
      detail: T`${reasons.join(T('、'))}：静态高度 ${mean.toFixed(1)} cm，噪声 σ ${noise.toFixed(1)} cm（上限 ${cfg.baroNoiseMax} cm）；采样时请保持静止并避免气流直吹`,
      vals: { 气压计型号: baroModel, '传感器位': sensorsHex, '静态高度': mean.toFixed(1) + ' cm', '噪声 σ': noise.toFixed(1) + ' cm' },
    };
  }
  log('INFO', T('气压计静态正常，开始 8 秒加压响应检测：请轻压密封袋/密封盒（模拟器自动）'));
  if (typeof state.transport.startPressurePulse === 'function') state.transport.startPressurePulse();
  const deadline = performance.now() + 8000;
  let minA = Infinity;
  let maxA = -Infinity;
  let frames = 0;
  while (performance.now() < deadline) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    const b = await mspReq(MSP.ALTITUDE, undefined, { quiet: true, timeout: 400 });
    if (b && b.length >= 6) {
      const alt = b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24);
      frames++;
      minA = Math.min(minA, alt);
      maxA = Math.max(maxA, alt);
      const span = maxA - minA;
      setStepVals('baro', {
        气压计型号: baroModel,
        '传感器位': sensorsHex,
        '静态高度': mean.toFixed(1) + ' cm',
        '噪声 σ': noise.toFixed(1) + ' cm',
        '当前高度': alt.toFixed(0) + ' cm',
        '变化幅度': span.toFixed(0) + ' cm',
      });
      if (span >= cfg.baroDeltaMin) break;
    }
    await sleep(45);
  }
  const span = frames > 0 ? maxA - minA : 0;
  const ok = frames > 0 && span >= cfg.baroDeltaMin;
  return {
    ok,
    detail: ok
      ? T`气压计在线 · 静态高度 ${mean.toFixed(1)} cm（σ ${noise.toFixed(1)} cm）· 加压响应变化 ${span.toFixed(0)} cm（≥ ${cfg.baroDeltaMin} cm，${frames} 帧）`
      : T`气压计在线且静态正常，但 8 秒内未检测到加压响应：高度变化 ${span.toFixed(0)} cm（要求 ≥ ${cfg.baroDeltaMin} cm）；请轻压密封袋/密封盒后重试`,
    vals: {
      气压计型号: baroModel,
      '传感器位': sensorsHex,
      '静态高度': mean.toFixed(1) + ' cm',
      '噪声 σ': noise.toFixed(1) + ' cm',
      '响应变化': span.toFixed(0) + ' cm',
      '采样帧数': frames,
    },
  };
}

const BLACKBOX_DEVICE_NAMES = { 0: T('未配置'), 1: T('板载 Flash'), 2: T('SD 卡'), 3: T('串口'), 4: T('虚拟') };
const SDCARD_STATE_NAMES = [T('未插入'), T('故障'), T('卡初始化中'), T('文件系统初始化中'), T('就绪')];

async function runBlackbox() {
  let df = null;
  let bb = null;
  try { df = await mspReq(MSP.DATAFLASH_SUMMARY, undefined, { quiet: true, timeout: 600, retries: 0 }); } catch (e) { df = null; }
  try { bb = await mspReq(MSP.BLACKBOX_CONFIG, undefined, { quiet: true, timeout: 600, retries: 0 }); } catch (e) { bb = null; }
  const bbSupported = !!(bb && bb.length >= 2 && (bb[0] & 1));
  const bbDevice = bb && bb.length >= 2 ? bb[1] : null;
  const devName = T(bbDevice === null ? T('未知') : BLACKBOX_DEVICE_NAMES[bbDevice] || T`未知(${bbDevice})`);
  if (!df || df.length < 13) {
    return {
      ok: false,
      detail: T('MSP_DATAFLASH_SUMMARY 无响应或长度异常：固件不支持黑匣子查询，或该板无板载黑匣子（无黑匣子的板子请取消勾选本项）'),
      vals: { 黑匣子设备: devName },
    };
  }
  const flags = df[0];
  const ready = (flags & 0x01) !== 0;
  const supported = (flags & 0x02) !== 0;
  const totalMB = (u32le(df, 5) / 1048576).toFixed(1);
  const usedMB = (u32le(df, 9) / 1048576).toFixed(1);
  const vals = {
    'Dataflash flags': '0x' + flags.toString(16).padStart(2, '0').toUpperCase(),
    黑匣子设备: devName,
    容量: totalMB + ' MB',
    已用: usedMB + ' MB',
  };
  if (!supported) {
    return { ok: false, detail: T`未检测到板载黑匣子 Flash（MSP_DATAFLASH_SUMMARY flags=0x${flags.toString(16).padStart(2, '0').toUpperCase()}，黑匣子设备配置：${devName}）：无黑匣子的板子请取消勾选本项`, vals };
  }
  if (!ready) {
    return { ok: false, detail: T`黑匣子 Flash 未就绪（flags=0x${flags.toString(16).padStart(2, '0').toUpperCase()}）：请检查芯片焊接/供电或重新上电后重试`, vals };
  }
  if (bbSupported && bbDevice !== 1) {
    return { ok: false, detail: T`黑匣子 Flash 就绪（${totalMB} MB），但固件黑匣子设备未配置为「板载 Flash」（当前：${devName}）：请在 Betaflight 黑匣子页设置后重测`, vals };
  }
  return {
    ok: true,
    detail: T`板载 Flash 黑匣子就绪：容量 ${totalMB} MB，已用 ${usedMB} MB，黑匣子设备：${devName}`,
    vals,
  };
}

async function runSdCard() {
  let last = null;
  for (let i = 0; i < 8; i++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    let b = null;
    try { b = await mspReq(MSP.SDCARD_SUMMARY, undefined, { quiet: true, timeout: 600, retries: 0 }); } catch (e) { b = null; }
    if (!b || b.length < 11) {
      return {
        ok: false,
        detail: T('MSP_SDCARD_SUMMARY 无响应：固件未启用 SD 卡，或该板无 SD 卡槽（无 SD 卡的板子请取消勾选本项）'),
        vals: {},
      };
    }
    const flags = b[0];
    if ((flags & 0x01) === 0) {
      return { ok: false, detail: T('固件未启用 SD 卡（SDCARD_SUMMARY flags supported 位为 0）：无 SD 卡槽的板子请取消勾选本项'), vals: { flags: '0x' + flags.toString(16).padStart(2, '0').toUpperCase() } };
    }
    last = { flags, state: b[1], lastError: b[2], freeKB: u32le(b, 3), totalKB: u32le(b, 7) };
    if (last.state !== 2 && last.state !== 3) break; // 2/3 初始化中 → 等待重试
    setStepVals('sdcard', { SD卡状态: T(SDCARD_STATE_NAMES[last.state] || `state ${last.state}`) });
    await sleep(300);
  }
  const stName = T(SDCARD_STATE_NAMES[last.state] || `state ${last.state}`);
  const vals = { SD卡状态: stName, 错误码: last.lastError };
  if (last.state === 4 && last.totalKB > 0) {
    const totalGB = (last.totalKB / 1048576).toFixed(1);
    const freeGB = (last.freeKB / 1048576).toFixed(1);
    return { ok: true, detail: T`SD 卡就绪：总容量 ${totalGB} GB，可用 ${freeGB} GB`, vals: { SD卡状态: T('就绪'), 总容量: totalGB + ' GB', 可用: freeGB + ' GB' } };
  }
  const hint = last.state === 0 ? T('；请插入 SD 卡（FAT32）后重试') : last.state === 1 ? T('；请检查卡座焊接/接触或更换 SD 卡') : last.state === 2 || last.state === 3 ? T('；SD 卡初始化超时，请更换 SD 卡或检查卡座') : '';
  return { ok: false, detail: T`SD 卡异常：${stName}（state=${last.state}，lastError=${last.lastError}）${hint}`, vals };
}

async function runAnalog() {
  const N = 6;
  let sum = 0;
  let ampsSum = 0;
  let last = null;
  for (let i = 0; i < N; i++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: {} };
    const b = await mspReq(MSP.ANALOG, undefined, { quiet: true, timeout: 500 });
    if (b.length < 7) return { ok: false, detail: T('MSP_ANALOG 响应长度异常'), vals: {} };
    const v = b[0] / 10;
    const mAh = u16le(b, 1);
    const rssi = u16le(b, 3);
    const amps = i16le(b, 5) / 100;
    sum += v;
    ampsSum += amps;
    last = { mAh, rssi };
    await sleep(30);
  }
  const v = sum / N;
  const cfg = state.cfg;
  const ok = v >= cfg.vmin && v <= cfg.vmax;
  return {
    ok,
    detail: T`电压 ${v.toFixed(2)} V（要求 ${cfg.vmin}–${cfg.vmax} V）${ok ? '' : T('，超出范围')}`,
    vals: {
      电池电压: v.toFixed(2) + ' V',
      电流: (ampsSum / N).toFixed(2) + ' A',
      已消耗: last.mAh + ' mAh',
      RSSI: last.rssi,
    },
  };
}

async function runRC() {
  const b = await mspReq(MSP.RC, undefined, { label: T('RC 通道') });
  if (b.length < 8) return { ok: false, detail: T('MSP_RC 无通道数据响应'), vals: {} };
  const ch = [];
  for (let i = 0; i + 1 < b.length; i += 2) ch.push(u16le(b, i));
  const active = ch.filter((v) => v >= 800 && v <= 2200).length;
  const hasEndPoint = ch.some((v) => v >= 800 && v <= 1150) || ch.some((v) => v >= 1850 && v <= 2200);
  const ok = active >= 4 && hasEndPoint;
  const first = ch.slice(0, 8).join(', ');
  return {
    ok,
    detail: ok
      ? T`${ch.length} 通道，其中 ${active} 路有效；前 8 路：${first}`
      : active < 4
        ? T`有效通道不足（${active}/4）；前 8 路：${first}`
        : T`通道值全部居中，疑似无接收机信号；前 8 路：${first}`,
    vals: { 通道数: ch.length, 有效通道: active, 'CH1–CH8': first },
  };
}

const MOTOR_ALL_SPIN_MS = 2000;
const MOTOR_EACH_SPIN_MS = 1200;

function parseMotorTelemetry(b) {
  // MSP_MOTOR_TELEMETRY：count u8 + 每路 13 字节（rpm u32, invalidPct u16, temp u8, voltage u16, current u16, consumption u16）
  if (!b || b.length < 1) return null;
  const n = b[0];
  if (n === 0 || b.length < 1 + n * 13) return null;
  const out = [];
  for (let i = 0; i < n; i++) {
    const o = 1 + i * 13;
    out.push({
      rpm: u32le(b, o),
      invalidPct: u16le(b, o + 4),
      temp: b[o + 6],
      voltage: u16le(b, o + 7) / 100,
      current: u16le(b, o + 9) / 100,
    });
  }
  return out;
}

let escRpmPoles = 14; // MSP_MOTOR_CONFIG.motorPoleCount（Betaflight 默认 14），仅旧固件 MSP_ESC_SENSOR_DATA 回退路径用于 eRPM → RPM 换算

function parseEscSensorData(b, poles) {
  // MSP_ESC_SENSOR_DATA（旧固件回退，API < 1.42）：count u8 + 每路 3 字节（temp u8, rpm u16）
  // 该 rpm 为电调原始 eRPM（100 eRPM / LSB），按 Betaflight erpmToRpm 换算：
  // 机械 RPM = (raw × 100) / (极数 / 2) = raw × 200 / poles（Betaflight 默认 motor_poles = 14）
  if (!b || b.length < 1) return null;
  const n = b[0];
  if (n === 0 || b.length < 1 + n * 3) return null;
  const p = poles >= 2 ? poles : 14;
  const out = [];
  for (let i = 0; i < n; i++) {
    const o = 1 + i * 3;
    out.push({ rpm: Math.round((u16le(b, o + 1) * 200) / p), invalidPct: 0, temp: b[o], voltage: 0, current: 0 });
  }
  return out;
}

async function fetchMotorPoles() {
  try {
    const b = await mspReq(MSP.MOTOR_CONFIG, undefined, { quiet: true, timeout: 400, retries: 0 });
    if (b && b.length >= 8) {
      const p = b[7]; // API ≥ 1.42：u16 minthrottle, u16 maxthrottle, u16 mincommand, u8 motorCount, u8 motorPoles
      if (p >= 2 && p <= 64) return p;
    }
  } catch (e) {}
  return 14;
}

async function detectRpmTelemetry() {
  const rawText = (b) => (b && b.length ? `${b.length} B · ${hex(b.slice(0, 24))}` : T('空应答'));
  const why = (e) => {
    if (e && e.mspError !== undefined) return e.mspError >= 0 ? T`飞控返回错误应答（错误码 ${e.mspError}）` : T('飞控返回错误应答（命令不支持）');
    return T('无响应（超时）');
  };
  try {
    const b = await mspReq(MSP.MOTOR_TELEMETRY, undefined, { quiet: true, timeout: 500, retries: 0 });
    if (parseMotorTelemetry(b)) return 'MSP_MOTOR_TELEMETRY';
    log('WARN', T('RPM 遥测探测：MSP_MOTOR_TELEMETRY（139）应答无法解析：') + rawText(b));
  } catch (e) {
    log('WARN', T('RPM 遥测探测：MSP_MOTOR_TELEMETRY（139）') + why(e));
  }
  try {
    const b = await mspReq(MSP.ESC_SENSOR_DATA, undefined, { quiet: true, timeout: 500, retries: 0 });
    if (parseEscSensorData(b)) {
      escRpmPoles = await fetchMotorPoles();
      return 'MSP_ESC_SENSOR_DATA';
    }
    log('WARN', T('RPM 遥测探测：MSP_ESC_SENSOR_DATA（134）应答无法解析：') + rawText(b));
  } catch (e) {
    log('WARN', T('RPM 遥测探测：MSP_ESC_SENSOR_DATA（134）') + why(e));
  }
  return null;
}

async function readRpmOnce(via) {
  try {
    if (via === 'MSP_ESC_SENSOR_DATA') {
      return parseEscSensorData(await mspReq(MSP.ESC_SENSOR_DATA, undefined, { quiet: true, timeout: 350, retries: 0 }), escRpmPoles);
    }
    return parseMotorTelemetry(await mspReq(MSP.MOTOR_TELEMETRY, undefined, { quiet: true, timeout: 350, retries: 0 }));
  } catch (e) {
    return null;
  }
}

/* =====================================================================
 * 电机筛查：转速稳定性 / 遥测错误 / 同组偏差 / 低油门起转（卡顿、缺相筛查）
 * 仅基于 RPM 遥测（MSP_MOTOR_TELEMETRY / ESC_SENSOR_DATA）做统计筛查，结论为「疑似」，确诊需示波器 / 换件复测
 * ===================================================================== */
const MOTOR_DIAG = {
  precheckPct: 5, // 低油门起转检查油门
  precheckMs: 700,
  preSkipMs: 100, // 跳过起转检查刚开始的瞬态
  preMinSamples: 3, // 起转检查至少采样数
  startupMin: 300, // 低油门起转下限（且不超过 RPM 下限）
  minSamples: 6,
  skipMs: 150, // 跳过切换油门后的瞬态
  rippleCvPct: 8, // 转速波动 CV 上限 (%)
  dipPct: 10, // RPM 低于窗口峰值（P90）10% 记一次跌落
  dipCount: 2, // 跌落次数上限（卡顿 / 被拖慢）
  lowFactor: 0.6, // RPM < 中位数 × 0.6 记一次重度掉速
  lowCount: 2, // 重度掉速次数上限（失速）
  invalidPct: 5, // invalidPct 上限（%）
  rpmDevPct: 2, // 同组 RPM 均值偏离其余路中位数 2%（同一块 4 合 1 电调各路转速应接近一致）
  currentDevPct: 35, // 同组电流偏离中位数 35%
  phaseCurPct: 15, // RPM 偏低时电流高于同组 15% → 疑似缺相辅助特征（可起转的轻缺相）
  phaseTempDelta: 8, // RPM 偏低时最高温度高于同组 8 °C → 疑似缺相辅助特征
  phaseVoltDev: 0.3, // RPM 偏低时电压偏离同组 0.3 V → 疑似缺相辅助特征
  phaseCvPct: 4, // RPM 偏低时转速波动 CV > 4% → 疑似缺相辅助特征（未达卡顿阈值）
  phaseInvalidPct: 2, // RPM 偏低时 invalidPct > 2% → 疑似缺相辅助特征（未达遥测错误阈值）
  currentMin: 0.05, // 有读数但低于此值视为电流计无读数（A）
  tempDelta: 15, // 温度高于同组中位数 15 °C
  tempMax: 85, // 电调温度绝对上限（°C）
  tempRiseMax: 20, // 测试窗口内温升上限（°C）
  voltDevMax: 0.5, // 同组电调电压偏差上限（V）
  voltSagMax: 1.0, // 测试窗口内电压跌落上限（V）
};
const MOTOR_DIAG_DEFAULTS = { ...MOTOR_DIAG };

// 电机测试项（判定开关）：与 MOTOR_ISSUE_CHECK 对应，取消勾选后对应问题不计入判定
const MOTOR_CHECK_DEFS = [
  { key: 'start', zh: '低油门起转检查' },
  { key: 'stutter', zh: '卡顿 / 掉速' },
  { key: 'stall', zh: '失速' },
  { key: 'phase', zh: '缺相 / 同组转速偏差' },
  { key: 'err', zh: '遥测错误 Err' },
  { key: 'current', zh: '电流 / 电流计' },
  { key: 'temp', zh: '电调温度' },
  { key: 'voltage', zh: '电调电压' },
];
const motorChecks = Object.fromEntries(MOTOR_CHECK_DEFS.map((d) => [d.key, true]));
const MOTOR_ISSUE_CHECK = {
  start_stutter: 'start',
  no_start_low: 'start',
  stutter: 'stutter',
  stall: 'stall',
  weak_rpm: 'phase',
  high_rpm: 'phase',
  phase_hint: 'phase',
  telemetry_err: 'err',
  high_current: 'current',
  low_current: 'current',
  no_current: 'current',
  high_temp: 'temp',
  over_temp: 'temp',
  temp_rise: 'temp',
  volt_dev: 'voltage',
  volt_sag: 'voltage',
};

const MOTOR_REASON_ZH = {
  sampling: '采样不足（输出时间过短）',
  no_telemetry: '未检测到 RPM 遥测（无法判定）',
  no_start: '无法起转（疑似缺相 / 电机或电调未接）',
  no_start_low: '疑似缺相（低速无法起转）',
  low_rpm: 'RPM 低于阈值',
  start_stutter: '疑似起转卡顿（低油门转速波动）',
  weak_phase: '疑似缺相（偏弱、电流偏高）',
  phase_mild: '疑似缺相（可起转、转速偏低 / 不稳）',
  weak_rpm: '疑似缺相 / 偏弱（转速低于其他路）',
  high_rpm: 'RPM 偏高（高于其他路）',
  stutter: '疑似卡顿（转速波动 / 掉速）',
  stall: '疑似失速（转速突降）',
  over_temp: '电调温度过高',
  temp_rise: '温升过快',
  high_current: '电流偏高',
  low_current: '电流偏低',
  high_temp: '温升偏高',
  volt_dev: '电压偏差过大（与其他路不一致）',
  volt_sag: '电压跌落过大',
  no_current: '电流计无读数（未上报）',
  telemetry_err: '遥测错误偏高',
};

const MOTOR_NOTE_ZH = {
  current_not_reported: '电调未上报电流',
  temp_not_reported: '电调未上报温度',
  voltage_not_reported: '电调未上报电压',
};

function motorReasonText(code) {
  return T(MOTOR_REASON_ZH[code] || code);
}

function motorNoteText(code) {
  return T(MOTOR_NOTE_ZH[code] || code);
}

function motorStartMin(rpmMin) {
  return Math.max(100, Math.min(rpmMin, MOTOR_DIAG.startupMin));
}

function medianOf(arr) {
  const s = arr.filter((v) => typeof v === 'number' && Number.isFinite(v)).sort((a, b) => a - b);
  if (!s.length) return 0;
  const m = Math.floor(s.length / 2);
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
}

function computeMotorStats(samples) {
  if (!samples || !samples.length) return null;
  const rpms = samples.map((s) => s.rpm || 0);
  const n = rpms.length;
  const mean = rpms.reduce((a, b) => a + b, 0) / n;
  const sorted = rpms.slice().sort((a, b) => a - b);
  const med = medianOf(rpms);
  const max = Math.max(...rpms);
  const variance = rpms.reduce((a, r) => a + (r - mean) * (r - mean), 0) / n;
  const cv = mean > 0 ? (Math.sqrt(variance) / mean) * 100 : 0;
  // 窗口峰值参考取 P90（线性插值），避免单个噪声尖峰拉高参考值
  const pos = (n - 1) * 0.9;
  const lo = Math.floor(pos);
  const hi = Math.ceil(pos);
  const p90 = sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo);
  const dipCount = p90 > 0 ? rpms.filter((r) => r < p90 * (1 - MOTOR_DIAG.dipPct / 100)).length : 0;
  const lowCount = med > 0 ? rpms.filter((r) => r < med * MOTOR_DIAG.lowFactor).length : 0;
  const invalidRaw = Math.max(...samples.map((s) => s.invalidPct || 0));
  const currents = samples.map((s) => s.current || 0);
  const hasCurrent = currents.some((c) => c > 0);
  const meanCurrent = hasCurrent ? currents.reduce((a, b) => a + b, 0) / n : 0;
  const temps = samples.map((s) => s.temp || 0);
  const hasTemp = temps.some((t) => t > 0);
  const posTemps = temps.filter((t) => t > 0);
  const maxTemp = hasTemp ? Math.max(...posTemps) : 0;
  const minTemp = hasTemp ? Math.min(...posTemps) : 0;
  const voltages = samples.map((s) => s.voltage || 0);
  const posVolts = voltages.filter((v) => v > 0);
  const hasVoltage = posVolts.length > 0;
  const meanVoltage = hasVoltage ? voltages.reduce((a, b) => a + b, 0) / n : 0;
  const maxVoltage = hasVoltage ? Math.max(...posVolts) : 0;
  const minVoltage = hasVoltage ? Math.min(...posVolts) : 0;
  return {
    n,
    mean,
    median: med,
    p90,
    max,
    min: Math.min(...rpms),
    cv,
    dipCount,
    lowCount,
    hasInvalid: invalidRaw > 0,
    maxInvalidPct: invalidRaw / 100,
    hasCurrent,
    meanCurrent,
    hasTemp,
    maxTemp,
    minTemp,
    hasVoltage,
    meanVoltage,
    maxVoltage,
    minVoltage,
  };
}

function motorPrimaryReason(issues) {
  const has = (c) => issues.includes(c);
  if (has('sampling')) return 'sampling';
  if (has('no_start')) return 'no_start';
  if (has('no_start_low')) return 'no_start_low';
  if (has('low_rpm')) return 'low_rpm';
  if (has('start_stutter')) return 'start_stutter';
  if (has('weak_rpm') && (has('high_current') || has('high_temp') || has('over_temp') || has('temp_rise') || has('volt_dev'))) return 'weak_phase';
  if (has('weak_rpm') && has('phase_hint')) return 'phase_mild';
  if (has('stall')) return 'stall';
  if (has('stutter')) return 'stutter';
  if (has('weak_rpm')) return 'weak_rpm';
  if (has('high_rpm')) return 'high_rpm';
  if (has('over_temp')) return 'over_temp';
  if (has('temp_rise')) return 'temp_rise';
  if (has('high_current')) return 'high_current';
  if (has('low_current')) return 'low_current';
  if (has('high_temp')) return 'high_temp';
  if (has('volt_dev')) return 'volt_dev';
  if (has('volt_sag')) return 'volt_sag';
  if (has('no_current')) return 'no_current';
  if (has('telemetry_err')) return 'telemetry_err';
  return issues[0] || '';
}

/**
 * @param {object} o
 * @param {number[]} o.active  参与输出的电机下标
 * @param {Array<Array<object>>} o.samples  每路主输出阶段采样 [{rpm, invalidPct, current, temp, voltage}]
 * @param {number[]|null} [o.preMaxRpm]  低油门起转检查每路最大 RPM（不传则跳过起转检查）
 * @param {object|null} [o.preStats]  低油门起转检查每路统计（computeMotorStats 结果）
 * @param {object|null} [o.fcAnalog]  MSP_ANALOG 汇总（summarizeAnalog 结果）：电调未上报单路电流 / 电压时的兜底与电流计判定
 * @param {number} o.rpmMin
 */
function analyzeMotorGroup({ active, samples, preMaxRpm, preStats, fcAnalog, rpmMin, checks }) {
  const startMin = motorStartMin(rpmMin);
  const stats = {};
  for (const i of active) stats[i] = computeMotorStats(samples ? samples[i] : null);
  const scoring = active.filter((i) => stats[i] && stats[i].n >= MOTOR_DIAG.minSamples && stats[i].mean > 0);
  const rpmMed = scoring.length >= 2 ? medianOf(scoring.map((i) => stats[i].mean)) : 0;
  const curList = scoring.filter((i) => stats[i].hasCurrent && stats[i].meanCurrent > 0).map((i) => stats[i].meanCurrent);
  const curMed = curList.length >= 2 ? medianOf(curList) : 0;
  const tempList = scoring.filter((i) => stats[i].hasTemp && stats[i].maxTemp > 0).map((i) => stats[i].maxTemp);
  const tempMed = tempList.length >= 2 ? medianOf(tempList) : 0;
  const voltList = scoring.filter((i) => stats[i].hasVoltage).map((i) => stats[i].meanVoltage);
  const voltMed = voltList.length >= 2 ? medianOf(voltList) : 0;
  const groupHasCurrent = scoring.some((i) => stats[i].hasCurrent && stats[i].meanCurrent > 0);
  // 每路与其余路中位数比较（2 路时就是直接互比），避免用含自身的全局中位数低估偏差
  const rpmDevOf = (i) => {
    if (!stats[i] || stats[i].n < MOTOR_DIAG.minSamples || stats[i].mean <= 0) return null;
    const others = scoring.filter((j) => j !== i).map((j) => stats[j].mean);
    if (!others.length) return null;
    const ref = medianOf(others);
    return ref > 0 ? ((stats[i].mean - ref) / ref) * 100 : null;
  };
  const perMotor = {};
  for (const i of active) {
    const s = stats[i];
    const issues = [];
    const notes = [];
    const rpmDev = rpmDevOf(i);
    const preMax = preMaxRpm ? Math.round(preMaxRpm[i] || 0) : null;
    const preOk = preMax === null ? null : preMax >= startMin;
    const ps = preStats ? preStats[i] : null;
    if (!s || s.n < MOTOR_DIAG.minSamples) {
      issues.push('sampling');
    } else {
      if (s.max < rpmMin) issues.push(preOk === false ? 'no_start' : 'low_rpm');
      else if (preOk === false) issues.push('no_start_low');
      else if (preOk === true && ps && ps.n >= MOTOR_DIAG.preMinSamples) {
        // 起转卡顿：低油门起转检查窗口内转速不稳 / 跌落 / 遥测错误
        if (ps.cv > MOTOR_DIAG.rippleCvPct || ps.dipCount >= MOTOR_DIAG.dipCount || ps.lowCount >= MOTOR_DIAG.lowCount) issues.push('start_stutter');
        if (ps.hasInvalid && ps.maxInvalidPct > MOTOR_DIAG.invalidPct) issues.push('telemetry_err');
      }
      // 失速：重度掉速（低于中位数 lowFactor）≥ lowCount 次；卡顿：波动 CV 超限或较峰值跌落 ≥ dipCount 次
      if (s.lowCount >= MOTOR_DIAG.lowCount) issues.push('stall');
      if (s.cv > MOTOR_DIAG.rippleCvPct || s.dipCount >= MOTOR_DIAG.dipCount) issues.push('stutter');
      if (s.hasInvalid && s.maxInvalidPct > MOTOR_DIAG.invalidPct && !issues.includes('telemetry_err')) issues.push('telemetry_err');
      if (rpmDev !== null) {
        if (rpmDev < -MOTOR_DIAG.rpmDevPct) {
          issues.push('weak_rpm');
          // 可起转的轻缺相：转速略低 + 任一轻度辅助特征（电流略高 / 温度略高 / 电压略偏 / 转速稍不稳 / Err 略高）
          const phaseCur = curMed > 0 && s.hasCurrent && s.meanCurrent > curMed * (1 + MOTOR_DIAG.phaseCurPct / 100);
          const phaseTemp = tempMed > 0 && s.hasTemp && s.maxTemp > tempMed + MOTOR_DIAG.phaseTempDelta;
          const phaseVolt = voltMed > 0 && s.hasVoltage && Math.abs(s.meanVoltage - voltMed) > MOTOR_DIAG.phaseVoltDev;
          const phaseRipple = s.cv > MOTOR_DIAG.phaseCvPct;
          const phaseErr = s.hasInvalid && s.maxInvalidPct > MOTOR_DIAG.phaseInvalidPct;
          if (phaseCur || phaseTemp || phaseVolt || phaseRipple || phaseErr) issues.push('phase_hint');
        } else if (rpmDev > MOTOR_DIAG.rpmDevPct) issues.push('high_rpm');
      }
      if (curMed > 0) {
        if (s.meanCurrent > curMed * (1 + MOTOR_DIAG.currentDevPct / 100)) issues.push('high_current');
        else if (s.meanCurrent < curMed * (1 - MOTOR_DIAG.currentDevPct / 100)) issues.push('low_current');
      }
      if (tempMed > 0 && s.maxTemp > tempMed + MOTOR_DIAG.tempDelta) issues.push('high_temp');
      if (s.hasTemp) {
        if (s.maxTemp >= MOTOR_DIAG.tempMax) issues.push('over_temp');
        if (s.maxTemp - s.minTemp > MOTOR_DIAG.tempRiseMax) issues.push('temp_rise');
      } else {
        notes.push('temp_not_reported');
      }
      if (s.hasVoltage) {
        if (voltMed > 0 && Math.abs(s.meanVoltage - voltMed) > MOTOR_DIAG.voltDevMax) issues.push('volt_dev');
        if (s.maxVoltage - s.minVoltage > MOTOR_DIAG.voltSagMax) issues.push('volt_sag');
      } else if (fcAnalog && fcAnalog.hasVoltage) {
        // 电调未上报单路电压 → 用飞控 MSP_ANALOG 电压检查压降
        if (fcAnalog.maxVoltage - fcAnalog.minVoltage > MOTOR_DIAG.voltSagMax) issues.push('volt_sag');
      } else {
        notes.push('voltage_not_reported');
      }
      if (s.hasCurrent) {
        if (s.meanCurrent < MOTOR_DIAG.currentMin) issues.push('no_current');
      } else if (s.mean >= rpmMin) {
        // 电流计检测（同 Betaflight 地面站）：同组有单路读数而该路无 → 该路异常；
        // 全组无单路读数时看飞控 MSP_ANALOG 汇总电流（独立电机测试传入 fcAnalog）：有则正常，也为 0 → 电流计无读数；
        // 未传 fcAnalog（飞控测试电机项）→ 只提示不判失败
        if (groupHasCurrent) issues.push('no_current');
        else if (fcAnalog) {
          if (!(fcAnalog.hasCurrent && fcAnalog.meanCurrent >= MOTOR_DIAG.currentMin)) issues.push('no_current');
        } else {
          notes.push('current_not_reported');
        }
      }
    }
    // 按“电机测试项”勾选过滤对应问题（sampling / no_start / low_rpm 为基础项始终生效；不传 checks 时不做过滤，供飞控测试流程使用）
    if (checks) {
      const kept = issues.filter((c) => {
        const k = MOTOR_ISSUE_CHECK[c];
        return !k || checks[k] !== false;
      });
      issues.splice(0, issues.length, ...kept);
    }
    perMotor[i] = {
      i,
      preMax,
      preStats: ps,
      preOk,
      stats: s,
      rpmDev,
      issues,
      notes,
      verdict: issues.length ? 'fail' : 'pass',
      reason: motorPrimaryReason(issues),
    };
  }
  return { perMotor, startMin, rpmMed, curMed, tempMed, voltMed };
}

function motorStatsBrief(d) {
  const s = d.stats || {};
  const parts = [
    T`峰值 ${Math.round(s.max || 0)} RPM`,
    T`波动 ${(s.cv || 0).toFixed(1)}%`,
    T`掉速 ${s.dipCount || 0} 次`,
  ];
  if (Number.isFinite(d.rpmDev)) parts.push(T`同组偏差 ${(d.rpmDev >= 0 ? '+' : '') + d.rpmDev.toFixed(1)}%`);
  if (s.hasInvalid) parts.push(T`错误 ${(s.maxInvalidPct || 0).toFixed(2)}%`);
  if (s.hasCurrent) parts.push(T`电流 ${(s.meanCurrent || 0).toFixed(2)} A`);
  if (s.hasVoltage) parts.push(T`电压 ${(s.meanVoltage || 0).toFixed(2)} V`);
  if (s.hasTemp) parts.push(T`温度 ${Math.round(s.maxTemp || 0)} °C`);
  return parts.join(' · ');
}

async function readAnalogOnce() {
  // MSP_ANALOG（110）：电压 0.1 V/LSB、mAh u16、RSSI u16、电流 int16 0.01 A/LSB（飞控电流计 / ESC 遥测汇总）
  try {
    const b = await mspReq(MSP.ANALOG, undefined, { quiet: true, timeout: 350, retries: 0 });
    if (!b || b.length < 7) return null;
    return { voltage: b[0] / 10, current: i16le(b, 5) / 100, mah: u16le(b, 1) };
  } catch (e) {
    return null;
  }
}

function summarizeAnalog(samples) {
  const list = (samples || []).filter(Boolean);
  if (!list.length) return null;
  const n = list.length;
  const cur = list.map((s) => s.current || 0);
  const hasCurrent = cur.some((c) => c > 0);
  const meanCurrent = hasCurrent ? cur.reduce((a, b) => a + b, 0) / n : 0;
  const volts = list.map((s) => s.voltage || 0);
  const pos = volts.filter((v) => v > 0);
  const hasVoltage = pos.length > 0;
  return {
    n,
    hasCurrent,
    meanCurrent,
    hasVoltage,
    meanVoltage: hasVoltage ? volts.reduce((a, b) => a + b, 0) / n : 0,
    maxVoltage: hasVoltage ? Math.max(...pos) : 0,
    minVoltage: hasVoltage ? Math.min(...pos) : 0,
  };
}

async function runMotor() {
  const cfg = state.cfg;
  const count = cfg.motorCount;
  const value = 1000 + Math.round(cfg.motorPct * 10);
  const rpmMin = cfg.motorRpmMin;
  if (!safetyArmed()) {
    log('WARN', T('未勾选「已拆下全部螺旋桨」，已禁止电机输出，电机测试项未执行'));
    return {
      ok: false,
      detail: T('未勾选「已拆下全部螺旋桨」，已禁止电机输出，电机测试项未执行'),
      vals: { 电机数: count, 输出值: value },
    };
  }
  const makePayload = (active) => {
    const payload = new Uint8Array(16);
    for (let i = 0; i < 8; i++) {
      const v = active.includes(i) ? value : 0;
      payload[i * 2] = v & 0xFF;
      payload[i * 2 + 1] = (v >> 8) & 0xFF;
    }
    return payload;
  };

  // 没有 RPM 遥测也照常短暂输出电机（便于确认电机 / 电调是否真的转），只是无法自动判定转速
  const via = await detectRpmTelemetry();
  if (via) log('INFO', T`电机 RPM 遥测通道：${via}；判定阈值 ≥ ${rpmMin} RPM`);
  else log('WARN', T('未检测到电机 RPM 遥测（MSP_MOTOR_TELEMETRY 139 / MSP_ESC_SENSOR_DATA 134 均无响应）：仍输出电机约 2 秒，但无法自动判定转速；请确认飞控已开启双向 DShot / ESC 遥测'));
  try {
    const an = await readAnalogOnce();
    if (state.mode !== 'sim' && an && an.voltage < 7) log('WARN', T`飞控当前电压 ${an.voltage > 0 ? an.voltage.toFixed(1) + ' V' : T('无读数')}：若仅 USB 供电（未接电池），电调没有动力电，电机不会转；请接电池或程控电源后重试`);
  } catch (e) {}

  const telemetryOnce = () => (via ? readRpmOnce(via) : Promise.resolve(null));

  const spinAndSample = async (active, label, durationMs) => {
    const payload = makePayload(active);
    const maxRpm = new Array(8).fill(0);
    const samplesPer = Array.from({ length: 8 }, () => []);
    let samples = 0;
    let safetyTripped = false;
    await mspSend(MSP.SET_MOTOR, payload, { label });
    // 测试期间每 120 ms 重发（与 Betaflight Configurator 行为一致，避免固件超时保护停转）
    const keep = setInterval(() => {
      if (!safetyArmed()) return;
      try {
        const pr = state.transport.send(MSP.SET_MOTOR, payload);
        if (pr && pr.catch) pr.catch(() => {});
      } catch (e) {}
    }, 120);
    try {
      const start = performance.now();
      while (performance.now() - start < durationMs) {
        if (state.abort) break;
        if (!safetyArmed()) { safetyTripped = true; break; }
        const list = await telemetryOnce();
        if (list) {
          const elapsed = performance.now() - start;
          samples++;
          for (let i = 0; i < list.length && i < 8; i++) {
            const d = list[i];
            maxRpm[i] = Math.max(maxRpm[i], d.rpm || 0);
            if (active.includes(i) && elapsed >= MOTOR_DIAG.skipMs && samplesPer[i].length < 200) {
              samplesPer[i].push({ rpm: d.rpm || 0, invalidPct: d.invalidPct || 0, current: d.current || 0, temp: d.temp || 0, voltage: d.voltage || 0 });
            }
          }
          if (active.length !== count) {
            setStepVals('motor', { 当前电机: label, '当前 RPM': Math.round(list[active[0]] ? list[active[0]].rpm : 0) });
          } else {
            const v = { 已采样: samples };
            for (let i = 0; i < count; i++) v[`M${i + 1} RPM`] = Math.round(maxRpm[i]);
            setStepVals('motor', v);
          }
        }
        await sleep(80);
      }
    } finally {
      clearInterval(keep);
      await stopMotors();
    }
    return { maxRpm, samples, samplesPer, safetyTripped };
  };

  const rpmLine = (maxRpm) => Array.from({ length: count }, (_, i) => Math.round(maxRpm[i] || 0));
  const fmtRpm = (arr) => arr.map((r, i) => `M${i + 1} ${r}`).join(' / ');
  const rpmVals = (arr) => Object.fromEntries(arr.map((r, i) => [`M${i + 1} RPM`, r]));

  // 第一步：全部电机同时输出，由 RPM 遥测自动判定（转速阈值 + 稳定性 / 遥测错误 / 同组偏差筛查）
  log('INFO', T`全部 ${count} 路电机同时输出 ${value}（${cfg.motorPct}% 油门）约 ${MOTOR_ALL_SPIN_MS} ms，采集 RPM…`);
  const allActive = Array.from({ length: count }, (_, i) => i);
  const all = await spinAndSample(allActive, T`全部电机 M1–M${count}`, MOTOR_ALL_SPIN_MS);
  if (all.safetyTripped) {
    log('WARN', T('已取消“已拆下全部螺旋桨”，电机输出已停止，电机测试项未完成'));
    return { ok: false, detail: T('已取消“已拆下全部螺旋桨”，电机输出已停止，电机测试项未完成'), vals: { 电机数: count, 输出值: value } };
  }
  if (state.abort) return { ok: false, detail: T('已中止'), vals: { 电机数: count, 输出值: value } };
  if (!via) {
    return {
      ok: false,
      detail: T('飞控未返回电机 RPM 遥测（MSP_MOTOR_TELEMETRY 139 / MSP_ESC_SENSOR_DATA 134 均无响应）：已输出电机但无法自动判定转速；请确认固件 MSP API ≥ 1.42 并开启双向 DShot / ESC 遥测'),
      vals: { 电机数: count, 输出值: value },
    };
  }
  const allRpm = rpmLine(all.maxRpm);
  const allAn = analyzeMotorGroup({ active: allActive, samples: all.samplesPer, preMaxRpm: null, rpmMin });
  const allDiagBad = allActive.filter((i) => allAn.perMotor[i].verdict !== 'pass');
  const allDiagText = (idx) => idx.map((i) => T`M${i + 1} ${motorReasonText(allAn.perMotor[i].reason)}（${motorStatsBrief(allAn.perMotor[i])}）`).join(T('；'));
  const baseVals = { 电机数: count, 输出值: value, 判定方式: T`RPM 遥测（${via}）`, 'RPM 下限': rpmMin + ' RPM' };
  const rpmOkAll = allRpm.every((r) => r >= rpmMin);
  if (rpmOkAll && allDiagBad.length === 0) {
    log('PASS', T`全部 ${count} 路电机同时输出 RPM 正常：${fmtRpm(allRpm)} RPM（转速波动 / 电流 / 温度筛查无异常）`);
    return {
      ok: true,
      detail: T`${count} 路电机同时输出 RPM 正常（${fmtRpm(allRpm)} RPM，阈值 ≥ ${rpmMin}；MSP 值 ${value}，油门 ${cfg.motorPct}%，采样 ${all.samples} 次；转速波动 / 电流 / 温度筛查无异常）`,
      vals: { ...baseVals, 方式: T('全部同时输出'), ...rpmVals(allRpm) },
    };
  }
  if (allDiagBad.length) log('WARN', T`电机筛查异常：${allDiagText(allDiagBad)}`);

  // 第二步：有电机 RPM 不达标或筛查异常 → 自动逐路定位
  if (rpmOkAll) log('WARN', T`全部输出 RPM 正常，但筛查发现异常（${allDiagText(allDiagBad)}），开始逐路定位…`);
  else log('WARN', T`全部输出 RPM 异常（${fmtRpm(allRpm)} RPM），开始逐路定位…`);
  let passed = 0;
  const failed = [];
  const failReasons = {};
  const eachRpm = new Array(count).fill(0);
  for (let m = 1; m <= count; m++) {
    if (state.abort) return { ok: false, detail: T('已中止'), vals: { ...baseVals, 正常: `${passed} / ${count}`, 异常: failed.length ? failed.join(T('、')) : '—' } };
    setStepVals('motor', { 进度: `${m} / ${count}`, 当前电机: `M${m}`, 正常: String(passed), 异常: failed.length ? failed.join(T('、')) : '—' });
    const one = await spinAndSample([m - 1], T`电机 M${m}`, MOTOR_EACH_SPIN_MS);
    if (one.safetyTripped) {
      log('WARN', T('已取消“已拆下全部螺旋桨”，电机输出已停止，电机测试项未完成'));
      return { ok: false, detail: T('已取消“已拆下全部螺旋桨”，电机输出已停止，电机测试项未完成'), vals: { ...baseVals, 正常: `${passed} / ${count}`, 异常: failed.length ? failed.join(T('、')) : '—' } };
    }
    const rpm = Math.round(one.maxRpm[m - 1] || 0);
    eachRpm[m - 1] = rpm;
    const oneAn = analyzeMotorGroup({ active: [m - 1], samples: one.samplesPer, preMaxRpm: null, rpmMin });
    const oneInfo = oneAn.perMotor[m - 1];
    const allInfo = allAn.perMotor[m - 1];
    const allFlagged = allInfo.verdict !== 'pass';
    if (!allFlagged && oneInfo.verdict === 'pass' && rpm >= rpmMin) {
      passed++;
      log('PASS', T`电机 M${m} RPM ${rpm}（≥ ${rpmMin}）`);
    } else {
      failed.push(m);
      const reason = allFlagged && allInfo.reason !== 'sampling'
        ? (oneInfo.reason === 'stutter' && allInfo.reason === 'weak_rpm' ? 'stutter' : allInfo.reason)
        : oneInfo.reason;
      failReasons[m - 1] = motorReasonText(reason);
      log('FAIL', T`电机 M${m} ${motorReasonText(reason)}（RPM ${rpm}，阈值 ≥ ${rpmMin}）`);
    }
    await sleep(150);
  }
  const eachText = fmtRpm(eachRpm);
  const vals = {
    ...baseVals,
    方式: T('逐路定位'),
    ...rpmVals(eachRpm),
    正常: `${passed} / ${count}`,
    异常: failed.length ? failed.join(T('、')) : '—',
  };
  if (failed.length === 0 && passed === count) {
    return { ok: true, detail: T`${count} 路电机逐路复检 RPM 均正常（${eachText} RPM，阈值 ≥ ${rpmMin}；MSP 值 ${value}，油门 ${cfg.motorPct}%）`, vals };
  }
  const reasonsText = failed.map((m) => `M${m} ${failReasons[m - 1] || motorReasonText('low_rpm')}`).join(T('；'));
  const hint = eachRpm.every((r) => r < rpmMin)
    ? T('；若电机实际在转但 RPM 全为 0，请在 Betaflight 中开启双向 DShot（dshot_bidir = ON）/ ESC 遥测（需 BLHeli_32 / AM32 / Bluejay 电调）并确认电调已供电')
    : '';
  return {
    ok: false,
    detail: T`异常电机：M${failed.join(T('、M'))}（${reasonsText}）；逐路 RPM：${eachText}；正常 ${passed} / ${count}${hint}`,
    vals,
  };
}

const STEP_RUNNERS = {
  firmware: runFirmware,
  accCal: runAccCal,
  imu: runIMU,
  attitude: runAttitude,
  baro: runBaro,
  blackbox: runBlackbox,
  sdcard: runSdCard,
  analog: runAnalog,
  rc: runRC,
  motor: runMotor,
};

/* =====================================================================
 * 配置读取 / 测试主流程
 * ===================================================================== */
function readConfig() {
  const num = (sel, dflt) => {
    const v = parseFloat($(sel).value);
    return Number.isFinite(v) ? v : dflt;
  };
  const pct = clampNum($('#inMotorPct').value, 5, 15, 10);
  $('#inMotorPct').value = pct;
  const snInput = $('#inSn');
  if (!snInput.value.trim()) snInput.value = `SN-${fileStamp()}`;
  let vmin = num('#inVmin', 4.6);
  let vmax = num('#inVmax', 5.4);
  if (vmin > vmax) [vmin, vmax] = [vmax, vmin];
  state.cfg = {
    model: $('#inModel').value.trim(),
    sn: snInput.value.trim(),
    order: $('#inOrder').value.trim() || '—',
    operator: $('#inOperator').value.trim() || '—',
    gyroBiasMax: num('#inGyroBias', 3),
    gyroNoiseMax: num('#inGyroNoise', 1.0),
    accMin: 0.85,
    accMax: 1.15,
    vmin,
    vmax,
    motorPct: pct,
    motorCount: parseInt($('#inMotorCount').value, 10) || 4,
    motorRpmMin: clampNum($('#inMotorRpmMin').value, 50, 50000, 500),
    baroNoiseMax: clampNum($('#inBaroNoise').value, 0.5, 500, 20),
    baroDeltaMin: clampNum($('#inBaroDelta').value, 20, 5000, 200),
  };
  state.enabled = {};
  for (const m of STEPS_META) {
    state.enabled[m.key] = m.locked ? true : $('#chk-' + m.key).checked;
  }
}

async function runTest() {
  if (state.running) return;
  if (motorTool.running || motorTool.manual) {
    log('WARN', T('请先停止电机输出再开始飞控测试'));
    return;
  }
  if (!state.connected) {
    log('WARN', T('请先连接设备（模拟器或串口）'));
    return;
  }
  readConfig();
  state.running = true;
  state.abort = false;
  state.results = [];
  state.executed = new Set();
  state.fwInfo = null;
  state.sensorInfo = null;
  state.startedAt = new Date();
  state.report = null;
  const reportEl = $('#report');
  reportEl.classList.add('hidden');
  reportEl.innerHTML = '';
  STEPS_META.forEach((m) => setStepStatus(m.key, 'idle'));
  imuChart.reset();
  log('INFO', T`━━ 开始测试 · SN ${state.cfg.sn} · ${state.cfg.model || T('未填型号')} · 操作员 ${state.cfg.operator} ━━`);
  updateControls();
  try {
    for (const meta of STEPS_META) {
      if (state.abort) break;
      if (!state.enabled[meta.key]) {
        state.executed.add(meta.key);
        state.results.push({ key: meta.key, name: T(meta.name), status: 'skipped', detail: T('未启用'), vals: {} });
        setStepStatus(meta.key, 'skipped');
        log('INFO', T`跳过：${T(meta.name)}`);
        continue;
      }
      setStepStatus(meta.key, 'running');
      log('INFO', '▶ ' + T(meta.name));
      let res;
      try {
        res = await STEP_RUNNERS[meta.key]();
      } catch (err) {
        res = state.abort
          ? { ok: false, detail: T('已中止'), vals: {} }
          : { ok: false, detail: T('异常：') + (err && err.message ? err.message : err), vals: {} };
      }
      state.executed.add(meta.key);
      state.results.push({
        key: meta.key,
        name: T(meta.name),
        status: res.ok ? 'pass' : 'fail',
        detail: res.detail,
        vals: res.vals || {},
      });
      setStepStatus(meta.key, res.ok ? 'pass' : 'fail', res.vals);
      log(res.ok ? 'PASS' : 'FAIL', T`${T(meta.name)}：${res.detail}`);
    }
  } finally {
    await stopMotors();
    for (const meta of STEPS_META) {
      if (state.executed.has(meta.key)) continue;
      state.executed.add(meta.key);
      if (state.enabled[meta.key]) {
        state.results.push({
          key: meta.key,
          name: T(meta.name),
          status: 'fail',
          detail: state.abort ? T('测试被操作员中止，未执行') : T('未执行'),
          vals: {},
        });
        setStepStatus(meta.key, 'fail');
      } else {
        state.results.push({ key: meta.key, name: T(meta.name), status: 'skipped', detail: T('未启用'), vals: {} });
        setStepStatus(meta.key, 'skipped');
      }
    }
    state.running = false;
    buildReport();
    updateControls();
  }
}

function abortRun() {
  if (!state.running) return;
  state.abort = true;
  Modal.close('stop');
  log('WARN', T('操作员请求中止测试'));
}

/* =====================================================================
 * 报告与导出
 * ===================================================================== */
function statusLabel(s) {
  return s === 'pass' ? T('通过') : s === 'fail' ? T('失败') : T('跳过');
}

function buildReport() {
  const steps = state.results;
  const passN = steps.filter((s) => s.status === 'pass').length;
  const failN = steps.filter((s) => s.status === 'fail').length;
  const skipN = steps.filter((s) => s.status === 'skipped').length;
  const verdict = failN === 0 && passN > 0 && !state.abort ? 'PASS' : 'FAIL';
  const finishedAt = new Date();
  const durationSec = Math.max(0.1, (finishedAt - state.startedAt) / 1000);
  const fw = state.fwInfo || { fw: '—', board: '—', target: '—', msp: '—' };
  state.report = {
    verdict,
    aborted: !!state.abort,
    mode: state.mode,
    info: {
      model: state.cfg.model || '—',
      sn: state.cfg.sn,
      order: state.cfg.order,
      operator: state.cfg.operator,
    },
    startedAt: state.startedAt.toISOString(),
    finishedAt: finishedAt.toISOString(),
    durationSec: +durationSec.toFixed(1),
    fw,
    steps: steps.map((s) => ({ ...s })),
    summary: { pass: passN, fail: failN, skipped: skipN },
  };
  const rep = state.report;
  const reportEl = $('#report');
  const fcView = $('#fcView');
  // 报告紧跟在工具栏下方（测试步骤之前），完成后回到页面顶部即可直接看到 PASS / FAIL 报告，无需下滑
  if (fcView && fcView.parentNode && reportEl.nextElementSibling !== fcView) fcView.parentNode.insertBefore(reportEl, fcView);
  reportEl.classList.remove('hidden');
  reportEl.innerHTML = renderReport(rep);
  log('INFO', T`━━ 测试完成：${verdict} · 通过 ${passN} / 失败 ${failN} / 跳过 ${skipN} · 耗时 ${rep.durationSec} s ━━`);
  window.scrollTo(0, 0);
}

function renderReportCore(rep) {
  const metaRows = [
    [T('工单号'), rep.info.order],
    [T('产品型号'), rep.info.model],
    ['SN', rep.info.sn],
    [T('操作员'), rep.info.operator],
    [T('开始时间'), nowStr(new Date(rep.startedAt))],
    [T('耗时'), rep.durationSec + ' s'],
    [T('固件'), rep.fw.fw],
    [T('飞控板'), rep.fw.board],
    ['Target', rep.fw.target],
    ['MSP API', rep.fw.msp],
    [T('测试通道'), rep.mode === 'sim' ? T('模拟器（演示数据）') : T('串口实测')],
  ];
  const rows = rep.steps
    .map(
      (s, i) => `<tr class="row-${s.status}">
        <td class="num">${pad(i + 1)}</td>
        <td class="name">${escapeHtml(T(s.name))}</td>
        <td><span class="res res-${s.status}">${statusLabel(s.status)}</span></td>
        <td class="detail">${escapeHtml(s.detail)}</td>
      </tr>`
    )
    .join('');
  return T`
    <div class="report-meta">
      ${metaRows.map(([k, v]) => `<div class="rm"><span>${escapeHtml(k)}</span><b>${escapeHtml(v)}</b></div>`).join('')}
    </div>
    <table class="report-table">
      <thead><tr><th>#</th><th>测试项目</th><th>结果</th><th>测量详情</th></tr></thead>
      <tbody>${rows}</tbody>
    </table>`;
}

function reportHeadline(rep) {
  if (rep.verdict === 'PASS') return T('测试通过');
  return rep.aborted ? T('测试未通过（已中止）') : T('测试未通过');
}

function renderReport(rep) {
  const pass = rep.verdict === 'PASS';
  return T`
    <div class="report-card ${pass ? 'is-pass' : 'is-fail'}">
      <div class="report-head">
        <div>
          <div class="eyebrow">PRODUCTION TEST REPORT · 生产测试报告</div>
          <h2>${reportHeadline(rep)}</h2>
          <p>通过 ${rep.summary.pass} 项 · 失败 ${rep.summary.fail} 项 · 跳过 ${rep.summary.skipped} 项 · 耗时 ${rep.durationSec} s</p>
        </div>
        <div class="stamp ${pass ? 'pass' : 'fail'}">${rep.verdict}</div>
      </div>
      ${renderReportCore(rep)}
      <div class="report-actions">
        <button class="btn primary" data-export="html">导出 HTML 报告</button>
        <button class="btn ghost" data-export="csv">导出 CSV</button>
        <button class="btn ghost" data-export="json">导出 JSON</button>
      </div>
      <p class="report-foot">本报告由飞控 · 电调产线测试上位机生成。电机判定阈值可在「电机测试 → 电机测试配置」中调整；正式投产前请按产线检验规范校准阈值并在目标飞控上验证。</p>
    </div>`;
}

function buildExportHtml(rep) {
  const pass = rep.verdict === 'PASS';
  return T`<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>FC 生产测试报告 · ${escapeHtml(rep.info.sn)}</title>
<style>
body{margin:0;background:#f3f5f8;color:#1b2633;font-family:"Segoe UI","Microsoft YaHei",sans-serif;font-size:14px}
.page{max-width:860px;margin:24px auto;background:#fff;border-radius:10px;padding:30px 34px;box-shadow:0 2px 12px rgba(0,0,0,.08)}
.report-head{display:flex;justify-content:space-between;align-items:flex-start;gap:16px;margin-bottom:18px}
.eyebrow{font-size:11px;letter-spacing:1.5px;color:#6b7a8d;font-family:Consolas,monospace}
h2{margin:6px 0 4px;font-size:24px}
.report-head p{margin:0;color:#5b6b7e}
.stamp{font-family:Consolas,monospace;font-weight:700;font-size:26px;letter-spacing:2px;border:3px solid;border-radius:10px;padding:8px 18px;transform:rotate(-4deg)}
.stamp.pass{color:#12915a;border-color:#12915a}.stamp.fail{color:#c93a3a;border-color:#c93a3a}
.report-meta{display:grid;grid-template-columns:repeat(auto-fill,minmax(180px,1fr));gap:8px;margin:16px 0 18px}
.rm{background:#f4f7fa;border:1px solid #e1e8ef;border-radius:6px;padding:6px 10px}
.rm span{display:block;font-size:11px;color:#6b7a8d}
.rm b{font-family:Consolas,monospace;font-size:13px;font-weight:600;word-break:break-word}
table{width:100%;border-collapse:collapse}
th,td{padding:8px 10px;border-bottom:1px solid #e4eaf0;text-align:left;vertical-align:top}
th{font-size:12px;color:#5b6b7e;background:#f4f7fa}
.num{font-family:Consolas,monospace;color:#6b7a8d;width:34px}
.name{white-space:nowrap;font-weight:600}
.detail{font-family:Consolas,monospace;font-size:12.5px;word-break:break-word}
.res{font-size:12px;font-weight:600;padding:2px 8px;border-radius:999px;white-space:nowrap}
.res-pass{background:#e3f7ec;color:#12915a}.res-fail{background:#fde8e8;color:#c93a3a}.res-skipped{background:#eef1f5;color:#5b6b7e}
.foot{margin-top:18px;font-size:12px;color:#6b7a8d}
</style></head><body><div class="page">
<div class="report-head"><div><div class="eyebrow">PRODUCTION TEST REPORT · 生产测试报告</div><h2>${reportHeadline(rep)}</h2><p>通过 ${rep.summary.pass} 项 · 失败 ${rep.summary.fail} 项 · 跳过 ${rep.summary.skipped} 项 · 耗时 ${rep.durationSec} s</p></div><div class="stamp ${pass ? 'pass' : 'fail'}">${rep.verdict}</div></div>
${renderReportCore(rep)}
<p class="foot">本报告由飞控 · 电调产线测试上位机生成 · ${escapeHtml(nowStr(new Date(rep.finishedAt)))}${rep.mode === 'sim' ? T(' · 模拟器演示数据') : ''}</p>
</div></body></html>`;
}

function buildCSV(rep) {
  const q = (v) => '"' + String(v ?? '').replace(/"/g, '""') + '"';
  const header = [T('工单号'), T('产品型号'), 'SN', T('操作员'), T('开始时间'), T('结束时间'), T('耗时(s)'), T('固件'), T('飞控板'), 'Target', 'MSP API', T('测试通道'), T('项目'), T('结果'), T('详情')];
  const base = [
    rep.info.order,
    rep.info.model,
    rep.info.sn,
    rep.info.operator,
    nowStr(new Date(rep.startedAt)),
    nowStr(new Date(rep.finishedAt)),
    rep.durationSec,
    rep.fw.fw,
    rep.fw.board,
    rep.fw.target,
    rep.fw.msp,
    rep.mode === 'sim' ? T('模拟器') : T('串口实测'),
  ];
  const all = [header, ...rep.steps.map((s) => [...base, T(s.name), statusLabel(s.status), s.detail])];
  return '﻿' + all.map((r) => r.map(q).join(',')).join('\r\n');
}

function downloadFile(content, filename, mime) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 3000);
}

function handleExport(kind) {
  const rep = state.report;
  if (!rep) return;
  const safeSn = rep.info.sn.replace(/[\\/:*?"<>|\s]+/g, '_');
  const stamp = fileStamp(new Date(rep.finishedAt));
  if (kind === 'html') {
    downloadFile(buildExportHtml(rep), T`FC测试报告_${safeSn}_${stamp}.html`, 'text/html;charset=utf-8');
    log('INFO', T('已导出 HTML 报告'));
  } else if (kind === 'csv') {
    downloadFile(buildCSV(rep), T`FC测试记录_${safeSn}_${stamp}.csv`, 'text/csv;charset=utf-8');
    log('INFO', T('已导出 CSV'));
  } else if (kind === 'json') {
    downloadFile(JSON.stringify(rep, null, 2), T`FC测试记录_${safeSn}_${stamp}.json`, 'application/json;charset=utf-8');
    log('INFO', T('已导出 JSON'));
  }
}

/* =====================================================================
 * 连接管理 / 控件状态
 * ===================================================================== */
function attachTransport(t, desc) {
  state.transport = t;
  state.connected = true;
  t.onClose = () => {
    state.connected = false;
    state.transport = null;
    if (motorTool.running) finishMotorTool();
    if (motorTool.manual) stopManualMotor(false);
    log('WARN', T('设备连接已断开'));
    updateControls();
    if (state.mode === 'serial' && !state.running) setTimeout(() => autoConnectSerial(), 800);
  };
  if (desc) log('INFO', desc);
}

async function verifyMspTransport(t) {
  const api = await t.request(MSP.API_VERSION, new Uint8Array(0), 700);
  if (!api || api.length < 3) throw new Error(T('未收到 MSP 响应'));
  return { proto: api[0], major: api[1], minor: api[2] };
}

function setModeUI(mode) {
  state.mode = mode;
  const radio = document.querySelector(`input[name="mode"][value="${mode}"]`);
  if (radio) radio.checked = true;
}

async function connect() {
  if (state.connected || state.running) return;
  const mode = state.mode;
  try {
    if (mode === 'sim') {
      const t = new SimTransport({ fault: $('#simFault').value });
      await t.open();
      attachTransport(t, T`已连接模拟飞控（${$('#simFault').selectedOptions[0].textContent}）`);
    } else {
      const t = new SerialTransport(parseInt($('#baud').value, 10));
      await t.open();
      let api;
      try {
        api = await verifyMspTransport(t);
      } catch (err) {
        try { await t.close(); } catch (e2) {}
        throw new Error(T('该串口未响应 MSP 协议：请确认选的是飞控串口，且飞控正常启动（非 DFU / CLI 模式）'));
      }
      attachTransport(t, T`已连接飞控：MSP API ${api.major}.${api.minor}（${$('#baud').value} bps）`);
    }
  } catch (e) {
    const msg = e && e.name === 'NotFoundError' ? T('已取消选择串口') : e && e.message ? e.message : String(e);
    log('FAIL', T('连接失败：') + msg);
    state.transport = null;
    state.connected = false;
  }
  updateControls();
}

// 自动识别：浏览器只返回已授权过的串口；逐个打开并做 MSP 握手，确认是飞控后自动连接
async function autoConnectSerial() {
  if (!('serial' in navigator) || !window.isSecureContext) return false;
  if (state.connected || state.running || state.autoConnecting) return false;
  state.autoConnecting = true;
  let attached = false;
  try {
    const ports = await navigator.serial.getPorts();
    if (!ports || !ports.length) return false;
    const baud = parseInt($('#baud').value, 10) || 115200;
    for (const port of ports) {
      if (state.connected || state.running) return false;
      const t = new SerialTransport(baud, port);
      try {
        await t.open();
        const api = await verifyMspTransport(t);
        setModeUI('serial');
        const info = typeof port.getInfo === 'function' ? port.getInfo() : {};
        const vid = info.usbVendorId !== undefined ? '0x' + info.usbVendorId.toString(16).padStart(4, '0') : '?';
        const pid = info.usbProductId !== undefined ? '0x' + info.usbProductId.toString(16).padStart(4, '0') : '?';
        attachTransport(t, T`自动识别并连接飞控（USB ${vid}:${pid}）· MSP API ${api.major}.${api.minor}`);
        attached = true;
        return true;
      } catch (e) {
        try { await t.close(); } catch (e2) {}
      }
    }
    return false;
  } catch (e) {
    return false;
  } finally {
    state.autoConnecting = false;
    updateControls();
  }
}

async function disconnect() {
  if (state.running) return;
  if (motorTool.manual) await stopManualMotor();
  if (motorTool.running) await stopMotorTool();
  const t = state.transport;
  state.connected = false;
  state.transport = null;
  if (t) {
    try { await t.close(); } catch (e) {}
  }
  log('INFO', T('已断开连接'));
  updateControls();
}

function safetyArmed() {
  const el = $('#safetyLatch');
  return !!(el && el.checked);
}

function requireSafetyArmed() {
  if (safetyArmed()) return true;
  log('WARN', T('未勾选「已拆下全部螺旋桨」，已禁止电机输出；确认拆桨后勾选再试'));
  return false;
}

function updateControls() {
  const c = state.connected;
  const r = state.running;
  const safe = safetyArmed();
  const mt = motorTool.running || motorTool.starting || motorTool.manual;
  const simText = $('#simFault').selectedOptions[0] ? $('#simFault').selectedOptions[0].textContent : '';
  $('#btnConnect').disabled = c || r || mt;
  $('#btnConnect').textContent = state.mode === 'sim' ? T('连接模拟器') : T('选择串口连接');
  $('#btnDisconnect').disabled = !c || r || motorTool.starting;
  $$('input[name="mode"]').forEach((el) => { el.disabled = c || r || mt; });
  $('#simFaultField').style.display = state.mode === 'sim' ? '' : 'none';
  $('#simFault').disabled = state.mode !== 'sim' || r || mt;
  $('#baud').disabled = state.mode !== 'serial' || r || c || mt;
  $('#btnStart').disabled = !c || r || mt;
  $('#btnStop').disabled = !r;
  if ($('#btnMotorStart')) $('#btnMotorStart').disabled = !c || r || motorTool.running || motorTool.starting || motorTool.manual || !safe;
  if ($('#btnMotorStop')) $('#btnMotorStop').disabled = !(motorTool.running || motorTool.manual);
  if ($('#motorThrottle')) $('#motorThrottle').disabled = motorTool.running || motorTool.starting || motorTool.manual;
  if ($('#motorThrottleRange')) $('#motorThrottleRange').disabled = motorTool.running || motorTool.starting || motorTool.manual;
  const manualDis = !c || r || motorTool.running || motorTool.starting || !safe;
  if ($('#motorManual')) $('#motorManual').disabled = manualDis;
  if ($('#motorManualRange')) $('#motorManualRange').disabled = manualDis;
  const busy = r || motorTool.running || motorTool.starting || motorTool.manual;
  if ($('#btnEscLearn')) $('#btnEscLearn').disabled = !c || busy || escTest.running || !safe;
  if ($('#btnEscTest')) $('#btnEscTest').disabled = !c || busy || escTest.running || !escTest.baseline || !safe;
  if ($('#btnEscStop')) $('#btnEscStop').disabled = !(escTest.running && (motorTool.running || motorTool.starting));
  if ($('#escChannel')) $('#escChannel').disabled = busy || escTest.running;
  if ($('#escThrottle')) $('#escThrottle').disabled = busy || escTest.running;
  $('#connDot').className = 'dot' + (c ? ' on' : '');
  $('#connText').textContent = c
    ? state.mode === 'sim'
      ? T`模拟器 · ${simText}`
      : T`串口 ${$('#baud').value} bps`
    : T('未连接');
  $('#modeHint').textContent = state.mode === 'sim'
    ? T('模拟器内置一块虚拟 F405 飞控，用于无硬件演示与流程验证。')
    : T('首次使用点“选择串口连接”并选中飞控串口完成授权；浏览器会记住授权，之后打开页面或重新插入飞控会自动识别并连接（需 MSP 握手通过）。');
}

/* =====================================================================
 * 独立电机测试（与飞控测试流程分开；含低油门起转检查与卡顿 / 缺相筛查）
 * ===================================================================== */
const MOTOR_TOOL_MAX_MS = 10000;
const MOTOR_PROFILE = { upMs: 1200, holdMs: 2500, downMs: 2000 };
// 油门与 Betaflight 电机测试滑块一致：MSP_SET_MOTOR 原始值 1000–2000（1000 = 停止 / 0%，2000 = 100%，每 10 = 1%）
const MOTOR_THR_MIN = 1000;
const MOTOR_THR_MAX = 2000;
const MOTOR_THR_PEAK_MIN = 1050; // 自动流程峰值下限 5%（起转检查同为 1050），上限 2000（100%，与 Betaflight 一致）
const MOTOR_THR_PEAK_DEFAULT = 1300; // 默认 30%
const motorThrPct = (v) => Math.round(((v - MOTOR_THR_MIN) / 10) * 100) / 100;
const motorThrPctText = (v) => String(motorThrPct(v));
const motorPreValue = () => MOTOR_THR_MIN + MOTOR_DIAG.precheckPct * 10; // 1050（5%）
const motorTool = {
  running: false,
  starting: false,
  manual: false,
  manualThrottle: MOTOR_THR_MIN,
  escKind: null, // 'learn' | 'test'：单电调测试复用本引擎时标记，抑制电机测试的启停日志
  manualKeep: null,
  manualPoll: null,
  manualPolling: false,
  manualVia: null,
  phase: 'idle', // 'precheck' 起转检查 | 'rampup' 升速 | 'hold' 峰值保持 | 'rampdown' 缓降
  keep: null,
  via: null,
  selected: [0, 1, 2, 3],
  maxRpm: new Array(8).fill(0),
  liveRpm: new Array(8).fill(0),
  liveCur: new Array(8).fill(0),
  liveVolt: new Array(8).fill(0),
  liveTemp: new Array(8).fill(0),
  liveErr: new Array(8).fill(0),
  preMaxRpm: new Array(8).fill(0),
  preSamples: Array.from({ length: 8 }, () => []),
  samples: Array.from({ length: 8 }, () => []),
  liveStats: null,
  diag: {},
  fcAnalog: null,
  fcSamples: [],
  startedAt: 0,
  peak: MOTOR_THR_PEAK_DEFAULT,
  rpmMin: 500,
  result: null,
};

function motorToolThrottle() {
  const el = $('#motorThrottle');
  return Math.round(clampNum(el ? el.value : MOTOR_THR_PEAK_DEFAULT, MOTOR_THR_PEAK_MIN, MOTOR_THR_MAX, MOTOR_THR_PEAK_DEFAULT));
}
function motorToolRpmMin() {
  return clampNum($('#motorRpmMin').value, 50, 50000, 500);
}
function resetMotorToolData() {
  motorTool.maxRpm.fill(0);
  motorTool.liveRpm.fill(0);
  motorTool.liveCur.fill(0);
  motorTool.liveVolt.fill(0);
  motorTool.liveTemp.fill(0);
  motorTool.liveErr.fill(0);
  motorTool.preMaxRpm.fill(0);
  motorTool.preSamples = Array.from({ length: 8 }, () => []);
  motorTool.samples = Array.from({ length: 8 }, () => []);
  motorTool.liveStats = null;
  motorTool.diag = {};
  motorTool.fcAnalog = null;
  motorTool.fcSamples = [];
}

function renderMotorPicks() {
  const wrap = $('#motorPicks');
  if (!wrap) return;
  wrap.innerHTML = Array.from({ length: 8 }, (_, i) => {
    const on = motorTool.selected.includes(i);
    return `<label class="motor-chip ${on ? 'on' : ''}" data-m="${i}"><input type="checkbox" ${on ? 'checked' : ''}><span>M${i + 1}</span></label>`;
  }).join('');
  $$('#motorPicks .motor-chip').forEach((el) => {
    el.addEventListener('change', () => {
      const i = +el.dataset.m;
      const cb = el.querySelector('input');
      if (motorTool.running || motorTool.manual) {
        cb.checked = motorTool.selected.includes(i);
        return;
      }
      if (cb.checked) {
        if (!motorTool.selected.includes(i)) motorTool.selected.push(i);
      } else {
        motorTool.selected = motorTool.selected.filter((x) => x !== i);
      }
      el.classList.toggle('on', cb.checked);
      motorTool.result = null;
      resetMotorToolData();
      setMotorToolState('idle');
      renderMotorRows();
    });
  });
}

function renderMotorRows() {
  const wrap = $('#motorRows');
  if (!wrap) return;
  const active = motorTool.selected.slice().sort((a, b) => a - b);
  const liveOn = motorTool.running || motorTool.manual;
  const liveAn = motorTool.running ? motorTool.liveStats : null;
  let html = '';
  for (let i = 0; i < 8; i++) {
    const sel = active.includes(i);
    const cur = Math.round(motorTool.liveRpm[i] || 0);
    const max = Math.round(motorTool.maxRpm[i] || 0);
    let st = T('未选择');
    let stCls = 'st-idle';
    let cv = '—';
    let dev = '—';
    let low = '—';
    let inv = '—';
    let curA = '—';
    let volt = '—';
    let temp = '—';
    let verdict = '—';
    let vCls = '';
    if (sel) {
      const d = liveOn ? (liveAn && liveAn.perMotor[i]) : motorTool.diag[i];
      const s = d ? d.stats : null;
      if (d && Number.isFinite(d.rpmDev)) dev = (d.rpmDev >= 0 ? '+' : '') + d.rpmDev.toFixed(1);
      if (s) {
        cv = s.cv.toFixed(1);
        low = String(s.dipCount);
        inv = s.hasInvalid ? s.maxInvalidPct.toFixed(2) : '—';
        curA = s.hasCurrent ? s.meanCurrent.toFixed(2) : '—';
        volt = s.hasVoltage ? s.meanVoltage.toFixed(2) : '—';
        temp = s.hasTemp ? String(Math.round(s.maxTemp)) : '—';
      }
      if (liveOn) {
        st = T('输出中');
        stCls = 'st-run';
        if (motorTool.manual) {
          verdict = T`手动 ${motorTool.manualThrottle}（${motorThrPctText(motorTool.manualThrottle)}%）`;
        } else {
          const phaseText = { precheck: '起转检查', rampup: '升速', hold: '采集中', rampdown: '缓降' };
          verdict = T(phaseText[motorTool.phase] || '采集中');
        }
        // 运行中电流 / 电压 / 温度 / Err 显示最新一次遥测读数（实时值；Err 与 Betaflight 电机页一致保留两位小数）
        inv = motorTool.liveErr[i] > 0 ? motorTool.liveErr[i].toFixed(2) : '0.00';
        curA = motorTool.liveCur[i] > 0 ? motorTool.liveCur[i].toFixed(2) : '0.00';
        volt = motorTool.liveVolt[i] > 0 ? motorTool.liveVolt[i].toFixed(2) : '—';
        temp = motorTool.liveTemp[i] > 0 ? String(Math.round(motorTool.liveTemp[i])) : '—';
        if (!s) {
          cv = '—';
          low = '—';
        }
      } else if (motorTool.result) {
        const ok = !!(d && d.verdict === 'pass');
        st = ok ? T('达标') : T('未达标');
        stCls = ok ? 'st-pass' : 'st-fail';
        if (ok) verdict = d.notes && d.notes.length ? T`正常（${d.notes.map(motorNoteText).join(T('、'))}）` : T('正常');
        else verdict = motorReasonText(d && d.reason);
        vCls = ok ? 'st-pass' : 'st-fail';
      } else {
        st = T('待测');
      }
    }
    html += `<tr class="${sel ? '' : 'm-off'}"><td>M${i + 1}</td><td class="${stCls}">${escapeHtml(st)}</td><td>${sel ? cur : '—'}</td><td>${sel ? max : '—'}</td><td>${sel ? dev : '—'}</td><td>${cv}</td><td>${low}</td><td>${inv}</td><td>${curA}</td><td>${volt}</td><td>${temp}</td><td class="${vCls}">${escapeHtml(verdict)}</td></tr>`;
  }
  wrap.innerHTML = html;
  updateMotorLive(active);
}

function updateMotorLive(active) {
  const on = motorTool.running || motorTool.manual;
  const escCur = active.reduce((a, i) => a + (motorTool.liveCur[i] || 0), 0);
  const escVolts = active.map((i) => motorTool.liveVolt[i] || 0).filter((v) => v > 0);
  const fc = motorTool.fcAnalog || { voltage: 0, current: 0 };
  const temps = active.map((i) => motorTool.liveTemp[i] || 0).filter((v) => v > 0);
  const errs = active.map((i) => motorTool.liveErr[i] || 0);
  const useEscCur = escCur > 0;
  const useFcVolt = fc.voltage > 0;
  const curVal = useEscCur ? escCur : (fc.current > 0 ? fc.current : 0);
  // 实时电压：优先飞控 MSP_ANALOG（与 Betaflight 地面站电池电压一致，随负载压降），无读数时回退电调单路电压平均
  const escVoltAvg = escVolts.length ? escVolts.reduce((a, b) => a + b, 0) / escVolts.length : 0;
  const voltVal = useFcVolt ? fc.voltage : escVoltAvg;
  // 平均转速：与 Betaflight 电机页主转速行一致，各路输出相同且无遥测错误（Err ≤ 1.00%）时显示所选路平均 RPM，否则「—」
  const rpms = active.map((i) => motorTool.liveRpm[i] || 0);
  const errMax = Math.max(0, ...errs);
  const avgOk = on && active.length > 0 && errMax <= 1 && rpms.some((v) => v > 0);
  const avgRpm = avgOk ? Math.round(rpms.reduce((a, b) => a + b, 0) / active.length) : null;
  const set = (id, txt) => { const el = $(id); if (el) el.textContent = txt; };
  set('#liveRpmAvg', avgRpm !== null ? String(avgRpm) : '—');
  set('#liveCur', on && curVal > 0 ? curVal.toFixed(2) : '—');
  set('#liveVolt', on && voltVal > 0 ? voltVal.toFixed(2) : '—');
  set('#liveTemp', on && temps.length ? String(Math.round(Math.max(...temps))) : '—');
  set('#liveErr', on ? errMax.toFixed(2) : '—');
  const src = $('#liveSrc');
  if (src) {
    const curSrc = useEscCur
      ? T('电流：电调 ESC 遥测（所选路合计）')
      : fc.current > 0
        ? T('电流：飞控 MSP_ANALOG 汇总')
        : T('电流：无读数');
    const voltSrc = useFcVolt
      ? T('电压：飞控 MSP_ANALOG 电池电压')
      : escVoltAvg > 0
        ? T('电压：电调 ESC 遥测（所选路平均）')
        : T('电压：无读数');
    src.textContent = on ? `${curSrc} · ${voltSrc}` : '';
  }
}

function setMotorToolState(st) {
  const el = $('#motorState');
  if (!el) return;
  const map = { running: 'run', pass: 'pass', fail: 'fail', idle: 'idle' };
  el.className = 'motor-state ' + (map[st] || 'idle');
  el.textContent = st === 'running' ? T('输出中') : st === 'pass' ? T('达标') : st === 'fail' ? T('未达标') : T('未输出');
}

function refreshMotorToolText() {
  const value = motorToolThrottle();
  motorTool.peak = value;
  const preValue = motorPreValue();
  const rpmMin = motorToolRpmMin();
  motorTool.rpmMin = rpmMin;
  const hint = $('#motorThrottleHint');
  if (hint) hint.textContent = T`峰值油门 ${value}（${motorThrPctText(value)}%）· 与 Betaflight 电机测试滑块值一致（1050–2000 = 5%–100%）· 判定 ≥ ${rpmMin} RPM（本页独立阈值）· 流程：${preValue}（${MOTOR_DIAG.precheckPct}%）起转检查 ${(MOTOR_DIAG.precheckMs / 1000).toFixed(1)} s → 升速 ${(MOTOR_PROFILE.upMs / 1000).toFixed(1)} s → 峰值保持 ${(MOTOR_PROFILE.holdMs / 1000).toFixed(1)} s → 缓降 ${(MOTOR_PROFILE.downMs / 1000).toFixed(1)} s → 停止`;
  const diagHint = $('#motorDiagHint');
  if (diagHint) {
    const startMin = motorStartMin(rpmMin);
    diagHint.textContent = T`筛查：低油门 ${MOTOR_DIAG.precheckPct}% 起转检查（≥ ${startMin} RPM，不超过 RPM 下限；波动 CV > ${MOTOR_DIAG.rippleCvPct}% 或较峰值低 > ${MOTOR_DIAG.dipPct}% 的采样 ≥ ${MOTOR_DIAG.dipCount} 次 → 疑似起转卡顿）· 主输出波动 CV > ${MOTOR_DIAG.rippleCvPct}% 或较峰值低 > ${MOTOR_DIAG.dipPct}% 的采样 ≥ ${MOTOR_DIAG.dipCount} 次 → 疑似卡顿 · 低于中位数 ${Math.round(MOTOR_DIAG.lowFactor * 100)}% 的采样 ≥ ${MOTOR_DIAG.lowCount} 次 → 疑似失速 · 遥测错误 > ${MOTOR_DIAG.invalidPct}% · 同组 RPM 偏离其余路中位数 > ${MOTOR_DIAG.rpmDevPct}% → 偏低「疑似缺相 / 偏弱」、偏高「RPM 偏高」（同一块 4 合 1 电调各路转速应接近一致；偏低伴随电流高 > ${MOTOR_DIAG.phaseCurPct}% / 温度高 > ${MOTOR_DIAG.phaseTempDelta} °C / 电压偏差 > ${MOTOR_DIAG.phaseVoltDev} V / CV > ${MOTOR_DIAG.phaseCvPct}% / Err > ${MOTOR_DIAG.phaseInvalidPct}% → 疑似缺相（可起转））· 电流偏离 > ${MOTOR_DIAG.currentDevPct}% → 电流偏高 / 偏低，偏弱 + 电流高 > ${MOTOR_DIAG.currentDevPct}% → 疑似缺相（偏弱、电流偏高）· 电流 < ${MOTOR_DIAG.currentMin} A 或同组有读数而该路无 → 电流计异常 · 电调电压偏差 > ${MOTOR_DIAG.voltDevMax} V 或跌落 > ${MOTOR_DIAG.voltSagMax} V · 温度 ≥ ${MOTOR_DIAG.tempMax} °C 或温升 > ${MOTOR_DIAG.tempRiseMax} °C 或高于同组 ${MOTOR_DIAG.tempDelta} °C；结论为疑似，确诊需示波器 / 换件复测`;
  }
  if (!motorTool.running) renderMotorRows();
  updateManualLabel(motorTool.manualThrottle);
  setMotorToolState(motorTool.running || motorTool.manual ? 'running' : motorTool.result || 'idle');
}

function setView(view) {
  if (view === state.view) return;
  // 切换任何页面时都先停止正在进行的电机 / 手动 / 单电调输出
  if (motorTool.running || motorTool.manual) stopMotorTool();
  state.view = view;
  $('#fcView').classList.toggle('hidden', view !== 'fc');
  $('#motorView').classList.toggle('hidden', view !== 'motor');
  if ($('#escView')) $('#escView').classList.toggle('hidden', view !== 'esc');
  if (view === 'esc') refreshEscText();
  $('#fcActions').classList.toggle('hidden', view !== 'fc');
  $('#cardChecks').classList.toggle('hidden', view !== 'fc');
  const th = $('#cardThresholds');
  if (th) th.classList.toggle('hidden', view !== 'fc');
  const rep = $('#report');
  if (rep) {
    if (view !== 'fc') rep.classList.add('hidden');
    else if (state.report) rep.classList.remove('hidden');
  }
  $$('#viewTabs .view-tab').forEach((b) => b.classList.toggle('active', b.dataset.view === view));
  window.scrollTo(0, 0);
  updateControls();
}

async function startMotorTool() {
  if (motorTool.running || motorTool.starting || motorTool.manual || state.running) return;
  if (!state.connected) { log('WARN', T('请先连接设备（模拟器或串口）')); return; }
  if (!requireSafetyArmed()) return;
  const active = motorTool.selected.slice().sort((a, b) => a - b);
  if (!active.length) { log('WARN', T('请至少选择一路电机')); return; }
  const value = motorToolThrottle();
  const pctText = motorThrPctText(value);
  const rpmMin = motorToolRpmMin();
  const startMin = motorStartMin(rpmMin);
  const prePct = MOTOR_DIAG.precheckPct;
  const preValue = motorPreValue();
  motorTool.peak = value;
  motorTool.rpmMin = rpmMin;
  motorTool.starting = true;
  updateControls();
  // 起转前同时探测 RPM 遥测与电池电压：USB 单独供电时电调没有动力电，电机不会转（只提示，不阻断）
  const [preAnalog, via] = await Promise.all([readAnalogOnce(), detectRpmTelemetry()]);
  motorTool.starting = false;
  if (state.mode !== 'sim' && (!preAnalog || preAnalog.voltage < 7)) {
    log('WARN', T`飞控当前电压 ${preAnalog && preAnalog.voltage > 0 ? preAnalog.voltage.toFixed(1) + ' V' : T('无读数')}：若仅 USB 供电（未接电池），电调没有动力电，电机不会转；请接电池或程控电源后重试`);
  }
  if (!via) {
    if (motorTool.escKind) {
      // 单电调测试靠 RPM / 电流 / 温度对比判定，没有遥测时输出没有意义
      updateControls();
      log('FAIL', T('飞控未返回电机 RPM 遥测（MSP_MOTOR_TELEMETRY 139 / MSP_ESC_SENSOR_DATA 134 均无响应）：请确认固件 MSP API ≥ 1.42；电机测试需要 RPM 遥测自动判定'));
      return;
    }
    log('WARN', T('未检测到电机 RPM 遥测（MSP_MOTOR_TELEMETRY 139 / MSP_ESC_SENSOR_DATA 134 均无响应）：仍按设定油门输出电机（最长 10 秒自动停止），但无法读取转速与自动判定；请确认飞控已开启双向 DShot / ESC 遥测'));
  }
  const usePre = !!via && motorChecks.start !== false;
  const makePayload = (v) => {
    const pl = new Uint8Array(16);
    const val = Math.max(MOTOR_THR_MIN, Math.min(MOTOR_THR_MAX, Math.round(v)));
    for (let i = 0; i < 8; i++) {
      const m = active.includes(i) ? val : 0;
      pl[i * 2] = m & 0xFF;
      pl[i * 2 + 1] = (m >> 8) & 0xFF;
    }
    return pl;
  };
  const sendPayload = (pl) => {
    try {
      const pr = state.transport && state.transport.send(MSP.SET_MOTOR, pl);
      if (pr && pr.catch) pr.catch(() => {});
    } catch (e) {}
  };
  const stepTimer = (txt) => { const tm = $('#motorTimer'); if (tm) tm.textContent = txt; };
  let payload = makePayload(preValue);
  motorTool.running = true;
  motorTool.result = null;
  motorTool.via = via;
  motorTool.phase = 'precheck';
  resetMotorToolData();
  motorTool.startedAt = performance.now();
  setMotorToolState('running');
  renderMotorRows();
  updateControls();
  const selText = active.map((i) => 'M' + (i + 1)).join(' / ');
  if (!motorTool.escKind) {
    if (usePre) log('INFO', T`独立电机测试启动：${selText} · 低油门 ${preValue}（${prePct}%）起转检查约 ${(MOTOR_DIAG.precheckMs / 1000).toFixed(1)} 秒`);
    else if (motorChecks.start === false) log('INFO', T`独立电机测试启动：${selText} · 已关闭起转检查，直接升速至峰值油门`);
    else log('INFO', T`独立电机测试启动：${selText} · 无 RPM 遥测，直接升速至峰值油门`);
  }
  const txLabel = usePre ? T`独立电机测试 ${selText}（起转检查）` : T`独立电机测试 ${selText}`;
  try { await mspSend(MSP.SET_MOTOR, payload, { label: txLabel }); } catch (e) {}
  motorTool.keep = setInterval(() => {
    if (!motorTool.running) return;
    sendPayload(payload);
  }, 120);

  const pollLive = async () => {
    if (!state.connected) return null;
    const list = via ? await readRpmOnce(via) : null;
    const analog = await readAnalogOnce();
    if (analog && motorTool.running) motorTool.fcAnalog = analog;
    if (list && motorTool.running) {
      for (let i = 0; i < list.length && i < 8; i++) {
        const d = list[i];
        motorTool.liveRpm[i] = d.rpm || 0;
        motorTool.liveCur[i] = d.current || 0;
        motorTool.liveVolt[i] = d.voltage || 0;
        motorTool.liveTemp[i] = d.temp || 0;
        motorTool.liveErr[i] = (d.invalidPct || 0) / 100;
        if (active.includes(i)) motorTool.maxRpm[i] = Math.max(motorTool.maxRpm[i], d.rpm || 0);
      }
      renderMotorRows();
    }
    return list;
  };

  // 第一步：低油门（5% = MSP 1050）起转检查（电调 / 电机检查）——起不来或起转不稳；可在「电机测试项」中关闭
  const preStart = performance.now();
  if (usePre) {
    while (motorTool.running && performance.now() - preStart < MOTOR_DIAG.precheckMs) {
      stepTimer(T`起转检查 ${((performance.now() - preStart) / 1000).toFixed(1)} s`);
      if (!state.connected) {
        log('WARN', T('设备连接已断开'));
        break;
      }
      const preElapsed = performance.now() - preStart;
      const list = await pollLive();
      if (list && motorTool.running) {
        for (let i = 0; i < list.length && i < 8; i++) {
          if (!active.includes(i)) continue;
          const d = list[i];
          const r = d.rpm || 0;
          motorTool.preMaxRpm[i] = Math.max(motorTool.preMaxRpm[i], r);
          if (preElapsed >= MOTOR_DIAG.preSkipMs && motorTool.preSamples[i].length < 60) {
            motorTool.preSamples[i].push({ rpm: r, invalidPct: d.invalidPct || 0, current: d.current || 0, temp: d.temp || 0, voltage: d.voltage || 0 });
          }
        }
      }
      await sleep(60);
    }
  } else if (motorChecks.start === false) {
    log('INFO', T('低油门起转检查已在「电机测试项」中关闭，跳过低速阶段直接升速'));
  }
  if (motorTool.running && state.connected) {
    if (usePre) {
      const preText = active.map((i) => `M${i + 1} ${Math.round(motorTool.preMaxRpm[i] || 0)}`).join(' / ');
      const preBad = active.filter((i) => (motorTool.preMaxRpm[i] || 0) < startMin);
      if (preBad.length) {
        log('WARN', T`低油门（${preValue}，${prePct}%）起转检查异常：${preBad.map((i) => 'M' + (i + 1)).join(' / ')} 未起转（最大 RPM 低于 ${startMin}）；${preText}`);
      } else {
        log('PASS', T`低油门（${preValue}，${prePct}%）起转检查通过：${preText}`);
      }
      const preStat = {};
      for (const i of active) preStat[i] = computeMotorStats(motorTool.preSamples[i]);
      const preUnstable = active.filter((i) => {
        const ps = preStat[i];
        if (!ps || ps.n < MOTOR_DIAG.preMinSamples || (motorTool.preMaxRpm[i] || 0) < startMin) return false;
        return ps.cv > MOTOR_DIAG.rippleCvPct || ps.dipCount >= MOTOR_DIAG.dipCount || ps.lowCount >= MOTOR_DIAG.lowCount || (ps.hasInvalid && ps.maxInvalidPct > MOTOR_DIAG.invalidPct);
      });
      if (preUnstable.length) {
        const txt = preUnstable.map((i) => {
          const ps = preStat[i];
          return T`M${i + 1} 波动 ${ps.cv.toFixed(1)}% · 掉速 ${ps.dipCount} 次`;
        }).join(T('；'));
        log('WARN', T`低油门（${preValue}，${prePct}%）起转检查转速不稳：${txt}（疑似起转卡顿）`);
      }
    }
    // 第二步：升速 → 峰值油门保持（大电流 / 高转速）→ 缓降回低油门 → 停止
    motorTool.startedAt = performance.now();
    log('INFO', T`电机输出：${selText} · 峰值油门 ${value}（${pctText}%）· 升速 ${(MOTOR_PROFILE.upMs / 1000).toFixed(1)} 秒 → 保持 ${(MOTOR_PROFILE.holdMs / 1000).toFixed(1)} 秒 → 缓降 ${(MOTOR_PROFILE.downMs / 1000).toFixed(1)} 秒`);
    let t0 = performance.now();
    let overCap = false;
    const capHit = () => {
      if (performance.now() - motorTool.startedAt < MOTOR_TOOL_MAX_MS) return false;
      log('WARN', T('独立电机测试到达最长输出时间，已自动停止'));
      overCap = true;
      return true;
    };
    // 升速：低油门（1050）→ 峰值油门
    motorTool.phase = 'rampup';
    while (motorTool.running && state.connected && !capHit()) {
      const el = performance.now() - t0;
      const k = Math.min(1, el / MOTOR_PROFILE.upMs);
      const cur = preValue + (value - preValue) * k;
      payload = makePayload(cur);
      sendPayload(payload);
      stepTimer(T`升速 ${Math.round(cur)} → ${value}`);
      await pollLive();
      if (el >= MOTOR_PROFILE.upMs) break;
      await sleep(50);
    }
    // 峰值保持：采集稳态样本用于卡顿 / 缺相 / 电调筛查
    if (motorTool.running && state.connected && !overCap) {
      motorTool.phase = 'hold';
      payload = makePayload(value);
      sendPayload(payload);
      log('INFO', T`到达峰值油门 ${value}（${pctText}%），保持 ${(MOTOR_PROFILE.holdMs / 1000).toFixed(1)} 秒采集 RPM / 电流 / 电压 / 温度…`);
      t0 = performance.now();
      while (motorTool.running && state.connected && !capHit()) {
        const el = performance.now() - t0;
        stepTimer(T`保持 ${value}（${pctText}%）· 剩余 ${(Math.max(0, MOTOR_PROFILE.holdMs - el) / 1000).toFixed(1)} s`);
        if (el >= MOTOR_PROFILE.holdMs) break;
        const list = await pollLive();
        if (list && motorTool.running && el >= MOTOR_DIAG.skipMs) {
          for (let i = 0; i < list.length && i < 8; i++) {
            if (!active.includes(i) || motorTool.samples[i].length >= 200) continue;
            const d = list[i];
            motorTool.samples[i].push({ rpm: d.rpm || 0, invalidPct: d.invalidPct || 0, current: d.current || 0, temp: d.temp || 0, voltage: d.voltage || 0 });
          }
          if (motorTool.fcAnalog) motorTool.fcSamples.push({ voltage: motorTool.fcAnalog.voltage, current: motorTool.fcAnalog.current });
          motorTool.liveStats = analyzeMotorGroup({ active, samples: motorTool.samples, preMaxRpm: null, rpmMin, checks: motorChecks });
          renderMotorRows();
        }
        await sleep(70);
      }
    }
    // 缓降：峰值油门 → 低油门（1050）
    if (motorTool.running && state.connected && !overCap) {
      motorTool.phase = 'rampdown';
      log('INFO', T`缓降：${value} → ${preValue}（约 ${(MOTOR_PROFILE.downMs / 1000).toFixed(1)} 秒）`);
      t0 = performance.now();
      while (motorTool.running && state.connected && !capHit()) {
        const el = performance.now() - t0;
        const k = Math.min(1, el / MOTOR_PROFILE.downMs);
        const cur = value - (value - preValue) * k;
        payload = makePayload(cur);
        sendPayload(payload);
        stepTimer(T`缓降 ${Math.round(cur)} → ${preValue}`);
        await pollLive();
        if (el >= MOTOR_PROFILE.downMs) break;
        await sleep(50);
      }
    }
  }
  await finishMotorTool();
}

async function finishMotorTool() {
  if (!motorTool.running) return;
  motorTool.running = false;
  if (motorTool.keep) { clearInterval(motorTool.keep); motorTool.keep = null; }
  await stopMotors();
  const active = motorTool.selected.slice().sort((a, b) => a - b);
  const rpmMin = motorTool.rpmMin || 500;
  const preStats = {};
  for (const i of active) preStats[i] = computeMotorStats(motorTool.preSamples[i]);
  const fcSummary = summarizeAnalog(motorTool.fcSamples);
  const usePre = motorChecks.start !== false;
  const an = analyzeMotorGroup({ active, samples: motorTool.samples, preMaxRpm: usePre ? motorTool.preMaxRpm : null, preStats: usePre ? preStats : null, fcAnalog: fcSummary, rpmMin, checks: motorChecks });
  motorTool.diag = an.perMotor;
  if (!motorTool.via && !motorTool.escKind) {
    for (const i of active) if (motorTool.diag[i]) motorTool.diag[i].reason = 'no_telemetry';
  }
  motorTool.liveStats = null;
  const anyEscCurrent = active.some((i) => motorTool.diag[i].stats && motorTool.diag[i].stats.hasCurrent);
  if (fcSummary && fcSummary.hasCurrent && !anyEscCurrent) {
    log('INFO', T`飞控 MSP_ANALOG 汇总电流：${fcSummary.meanCurrent.toFixed(2)} A · 电压 ${fcSummary.meanVoltage.toFixed(2)} V（电调未上报单路电流，使用飞控汇总值判定电流计）`);
  }
  const bad = active.filter((i) => motorTool.diag[i].verdict !== 'pass');
  motorTool.result = bad.length ? 'fail' : 'pass';
  motorTool.liveRpm.fill(0);
  const tm = $('#motorTimer');
  if (tm) tm.textContent = '';
  setMotorToolState(motorTool.result);
  renderMotorRows();
  if (motorTool.escKind) {
    // 单电调测试由调用方输出基准 / 合格判定日志
  } else if (!motorTool.via) {
    log('FAIL', T('独立电机测试未获得 RPM 遥测：电机已按设定油门输出，但无法读取转速 / 自动判定；请开启双向 DShot / ESC 遥测'));
  } else if (bad.length) {
    const badText = bad.map((i) => 'M' + (i + 1)).join(' / ');
    const details = active.map((i) => {
      const d = motorTool.diag[i];
      const txt = d.verdict === 'pass' ? T('正常') : motorReasonText(d.reason);
      return T`M${i + 1} ${txt}（${motorStatsBrief(d)}）`;
    }).join(T('；'));
    log('FAIL', T`独立电机测试异常：异常 ${badText}；${details}`);
  } else {
    const summary = active.map((i) => {
      const s = motorTool.diag[i].stats || {};
      return `M${i + 1} ${Math.round(s.max || 0)} RPM`;
    }).join(' / ');
    log('PASS', T`独立电机测试正常：${active.length} 路 RPM 均 ≥ ${rpmMin}，转速波动 / 电流 / 温度筛查无异常（${summary}）`);
  }
  updateControls();
}

/* ---------- 手动油门：不启动自动流程，直接拖动滑杆给所选电机输出（数值与 Betaflight 电机测试滑块一致 1000–2000） ---------- */
function motorManualPayload(active, thr) {
  const pl = new Uint8Array(16);
  const v = thr > MOTOR_THR_MIN ? Math.max(MOTOR_THR_MIN, Math.min(MOTOR_THR_MAX, Math.round(thr))) : 0;
  for (let i = 0; i < 8; i++) {
    const m = active.includes(i) ? v : 0;
    pl[i * 2] = m & 0xFF;
    pl[i * 2 + 1] = (m >> 8) & 0xFF;
  }
  return pl;
}

function sendManualPayload(pl) {
  try {
    const pr = state.transport && state.transport.send(MSP.SET_MOTOR, pl);
    if (pr && pr.catch) pr.catch(() => {});
  } catch (e) {}
}

function updateManualLabel(thr) {
  const msp = $('#motorManualMsp');
  if (msp) msp.textContent = thr > MOTOR_THR_MIN ? T`${thr}（${motorThrPctText(thr)}%）` : T('1000 · 停止');
  const box = $('#motorManualBox');
  if (box) box.classList.toggle('active', !!motorTool.manual);
}

function resetManualUi() {
  motorTool.manualThrottle = MOTOR_THR_MIN;
  const range = $('#motorManualRange');
  const num = $('#motorManual');
  if (range) range.value = MOTOR_THR_MIN;
  if (num) num.value = MOTOR_THR_MIN;
  updateManualLabel(MOTOR_THR_MIN);
}

function startManualTimers() {
  if (motorTool.manualKeep) clearInterval(motorTool.manualKeep);
  if (motorTool.manualPoll) clearInterval(motorTool.manualPoll);
  motorTool.manualKeep = setInterval(() => {
    if (!motorTool.manual || !state.connected) return;
    const active = motorTool.selected.slice().sort((a, b) => a - b);
    sendManualPayload(motorManualPayload(active, motorTool.manualThrottle));
  }, 120);
  motorTool.manualPoll = setInterval(async () => {
    if (!motorTool.manual || !state.connected || motorTool.manualPolling) return;
    motorTool.manualPolling = true;
    try {
      const active = motorTool.selected.slice().sort((a, b) => a - b);
      const list = motorTool.manualVia ? await readRpmOnce(motorTool.manualVia) : null;
      const analog = await readAnalogOnce();
      if (!motorTool.manual) return;
      if (analog) motorTool.fcAnalog = analog;
      if (list) {
        for (let i = 0; i < list.length && i < 8; i++) {
          const d = list[i];
          motorTool.liveRpm[i] = d.rpm || 0;
          motorTool.liveCur[i] = d.current || 0;
          motorTool.liveVolt[i] = d.voltage || 0;
          motorTool.liveTemp[i] = d.temp || 0;
          motorTool.liveErr[i] = (d.invalidPct || 0) / 100;
          if (active.includes(i)) motorTool.maxRpm[i] = Math.max(motorTool.maxRpm[i], d.rpm || 0);
        }
      }
      renderMotorRows();
    } finally {
      motorTool.manualPolling = false;
    }
  }, 120);
}

function setManualThrottle(raw) {
  const thr = Math.round(clampNum(raw, MOTOR_THR_MIN, MOTOR_THR_MAX, MOTOR_THR_MIN));
  const range = $('#motorManualRange');
  const num = $('#motorManual');
  const sync = (v) => {
    if (range) range.value = v;
    if (num) num.value = v;
    updateManualLabel(v);
  };
  if (!state.connected || state.running) {
    sync(MOTOR_THR_MIN);
    log('WARN', T('请先连接设备（模拟器或串口）'));
    return;
  }
  if (!requireSafetyArmed()) {
    sync(MOTOR_THR_MIN);
    return;
  }
  if (motorTool.running || motorTool.starting) {
    sync(motorTool.manualThrottle || MOTOR_THR_MIN);
    return;
  }
  if (thr <= MOTOR_THR_MIN) {
    sync(MOTOR_THR_MIN);
    if (motorTool.manual) stopManualMotor();
    return;
  }
  const active = motorTool.selected.slice().sort((a, b) => a - b);
  if (!active.length) {
    sync(MOTOR_THR_MIN);
    log('WARN', T('请至少选择一路电机'));
    return;
  }
  if (!motorTool.manual) {
    motorTool.manual = true;
    motorTool.result = null;
    motorTool.manualVia = null;
    resetMotorToolData();
    updateControls();
    const selText = active.map((i) => 'M' + (i + 1)).join(' / ');
    log('INFO', T`手动油门启动：${selText} · 油门 ${thr}（${motorThrPctText(thr)}%）`);
    detectRpmTelemetry().then((via) => { if (motorTool.manual && via) motorTool.manualVia = via; });
  }
  motorTool.manualThrottle = thr;
  sync(thr);
  setMotorToolState('running');
  const tm = $('#motorTimer');
  if (tm) tm.textContent = T`手动油门 ${thr}（${motorThrPctText(thr)}%）`;
  sendManualPayload(motorManualPayload(active, thr));
  if (!motorTool.manualKeep) startManualTimers();
  renderMotorRows();
}

async function stopManualMotor(sendZero = true) {
  const was = motorTool.manual;
  motorTool.manual = false;
  motorTool.manualThrottle = MOTOR_THR_MIN;
  if (motorTool.manualKeep) { clearInterval(motorTool.manualKeep); motorTool.manualKeep = null; }
  if (motorTool.manualPoll) { clearInterval(motorTool.manualPoll); motorTool.manualPoll = null; }
  if (sendZero && state.connected) await stopMotors();
  resetManualUi();
  const tm = $('#motorTimer');
  if (!was) {
    setMotorToolState(motorTool.running ? 'running' : motorTool.result || 'idle');
    renderMotorRows();
    return;
  }
  if (tm) tm.textContent = '';
  motorTool.liveRpm.fill(0);
  motorTool.liveCur.fill(0);
  motorTool.liveVolt.fill(0);
  motorTool.liveTemp.fill(0);
  motorTool.liveErr.fill(0);
  motorTool.fcAnalog = null;
  motorTool.manualVia = null;
  motorTool.result = null;
  motorTool.diag = {};
  setMotorToolState('idle');
  renderMotorRows();
  updateControls();
  log('INFO', T('手动油门已停止，电机输出归零'));
}

function stopMotorTool() {
  if (motorTool.manual) return stopManualMotor();
  if (!motorTool.running) return Promise.resolve();
  return finishMotorTool();
}

/* =====================================================================
 * 电机测试配置：测试项 + 本页 RPM 下限 + 判定阈值（配置方案只保存电机测试设置）
 * 「现在的配置设为默认配置1」：首次进入把当前默认值存为「默认配置1」，可另存多套并切换
 * 单电调对标容差单独记忆（ESC_TOL_KEY），不随配置方案变化
 * ===================================================================== */
const CFG_STORE_KEY = 'fc_test_profiles_v1';
const CFG_DEFAULT_NAME = '默认配置1';
const ESC_BASE_KEY = 'fc_esc_baseline_v1';
const ESC_TOL_KEY = 'fc_esc_tol_v1';

const MOTOR_THR_GROUPS = [
  { id: 'run', zh: '卡顿与失速（看单路转速）', subZh: '转速忽高忽低、掉速或突然跌下去，超过上限就判卡顿 / 失速。' },
  { id: 'group', zh: '多路一起转：同组对比（查缺相 / 偏弱）', subZh: '同一块 4 合 1 电调各路应接近一致；某一路明显偏离同组就判疑似缺相 / 偏弱。只测 1 路时本组不生效。' },
  { id: 'elec', zh: '电流、温度、电压（来自电调遥测）', subZh: '电调不上报的项自动跳过、只提示不误判。' },
];
const MOTOR_ADV_GROUP = {
  zh: '高级：轻缺相辅助判定（一般不用改）',
  subZh: '某路转速低于同组超过上面的「单路转速偏离同组上限」时，再满足下面任意一条，就判「疑似缺相（能转但偏弱）」。',
};

const MOTOR_THR_DEFS = [
  { key: 'rippleCvPct', id: 'mtRippleCv', group: 'run', zh: '转速波动 CV 上限 (%)', min: 0.5, max: 50, step: 0.5 },
  { key: 'dipPct', id: 'mtDipPct', group: 'run', zh: '掉速：比本轮峰值低 (%)', min: 1, max: 80, step: 1 },
  { key: 'dipCount', id: 'mtDipCount', group: 'run', zh: '掉速次数上限 (次)', min: 1, max: 500, step: 1 },
  { key: 'lowFactor', id: 'mtLowFactor', group: 'run', zh: '失速：比本轮中位转速低 (%)', min: 10, max: 95, step: 5, scale: 100 },
  { key: 'lowCount', id: 'mtLowCount', group: 'run', zh: '失速次数上限 (次)', min: 1, max: 500, step: 1 },
  { key: 'invalidPct', id: 'mtInvalidPct', group: 'run', zh: '遥测错误 Err 上限 (%)', min: 0.1, max: 100, step: 0.1 },
  { key: 'rpmDevPct', id: 'mtRpmDev', group: 'group', zh: '单路转速偏离同组上限 (%)', min: 0.5, max: 50, step: 0.5 },
  { key: 'currentDevPct', id: 'mtCurDev', group: 'group', zh: '单路电流偏离同组上限 (%)', min: 1, max: 200, step: 1 },
  { key: 'tempDelta', id: 'mtTempDelta', group: 'group', zh: '单路温度高于同组上限 (°C)', min: 1, max: 150, step: 1 },
  { key: 'voltDevMax', id: 'mtVoltDev', group: 'group', zh: '单路电压偏离同组上限 (V)', min: 0.05, max: 20, step: 0.05 },
  { key: 'currentMin', id: 'mtCurrentMin', group: 'elec', zh: '电流读数下限 (A)', min: 0.01, max: 10, step: 0.01 },
  { key: 'tempMax', id: 'mtTempMax', group: 'elec', zh: '电调温度上限 (°C)', min: 30, max: 150, step: 1 },
  { key: 'tempRiseMax', id: 'mtTempRise', group: 'elec', zh: '温升上限 (°C)', min: 1, max: 120, step: 1 },
  { key: 'voltSagMax', id: 'mtVoltSag', group: 'elec', zh: '电压跌落上限 (V)', min: 0.05, max: 20, step: 0.05 },
  { key: 'phaseCurPct', id: 'mtPhaseCur', group: 'adv', zh: '电流比同组高 (%)', min: 1, max: 200, step: 1 },
  { key: 'phaseTempDelta', id: 'mtPhaseTemp', group: 'adv', zh: '温度比同组高 (°C)', min: 0.5, max: 100, step: 0.5 },
  { key: 'phaseVoltDev', id: 'mtPhaseVolt', group: 'adv', zh: '电压与同组差 (V)', min: 0.05, max: 10, step: 0.05 },
  { key: 'phaseCvPct', id: 'mtPhaseCv', group: 'adv', zh: 'CV 高于 (%)', min: 0.5, max: 50, step: 0.5 },
  { key: 'phaseInvalidPct', id: 'mtPhaseErr', group: 'adv', zh: 'Err 高于 (%)', min: 0.1, max: 50, step: 0.1 },
];
const ESC_TOL_DEFS = [
  { key: 'rpmTolPct', id: 'escTolRpm', zh: 'RPM 允许偏差 ± (%)', min: 0.5, max: 50, step: 0.5, dflt: 5 },
  { key: 'curTolPct', id: 'escTolCur', zh: '电流允许偏差 ± (%)', min: 1, max: 100, step: 1, dflt: 15 },
  { key: 'tempTolC', id: 'escTolTemp', zh: '温度允许高于基准 (°C)', min: 0, max: 80, step: 0.5, dflt: 8 },
  { key: 'riseTolC', id: 'escTolRise', zh: '温升允许高于基准 (°C)', min: 0, max: 80, step: 0.5, dflt: 8 },
  { key: 'voltTolV', id: 'escTolVolt', zh: '电压跌落允许高于基准 (V)', min: 0, max: 10, step: 0.05, dflt: 0.3 },
  { key: 'cvTolPct', id: 'escTolCv', zh: 'CV 允许高于基准 (%)', min: 0, max: 50, step: 0.5, dflt: 2 },
  { key: 'errTolPct', id: 'escTolErr', zh: 'Err 允许高于基准 (%)', min: 0, max: 50, step: 0.1, dflt: 1 },
];

const escTol = Object.fromEntries(ESC_TOL_DEFS.map((d) => [d.key, d.dflt]));
const escTest = { running: false, kind: null, baseline: null, measured: null, result: null, learnOk: false, learnFail: false };
const cfgState = { profiles: {}, active: CFG_DEFAULT_NAME, dirty: false, applying: false };
let motorAdvOpen = false;

function defaultConfig() {
  return {
    motor: {
      thresholds: { ...MOTOR_DIAG_DEFAULTS },
      rpmMin: 500,
      checks: Object.fromEntries(MOTOR_CHECK_DEFS.map((d) => [d.key, true])),
    },
  };
}

function normalizeConfig(raw) {
  const d = defaultConfig();
  const out = { motor: { thresholds: { ...d.motor.thresholds }, rpmMin: d.motor.rpmMin, checks: { ...d.motor.checks } } };
  if (!raw || typeof raw !== 'object') return out;
  // 旧版本存过 fc / esc 字段的一律忽略，只取电机测试部分
  if (raw.motor && typeof raw.motor === 'object') {
    const th = raw.motor.thresholds || {};
    for (const k of Object.keys(d.motor.thresholds)) {
      if (typeof th[k] === 'number' && Number.isFinite(th[k])) out.motor.thresholds[k] = th[k];
    }
    out.motor.rpmMin = clampNum(raw.motor.rpmMin, 50, 50000, d.motor.rpmMin);
    const ck = raw.motor.checks || {};
    for (const k of Object.keys(d.motor.checks)) out.motor.checks[k] = ck[k] !== false;
  }
  return out;
}

function saveCfgStore() {
  try { localStorage.setItem(CFG_STORE_KEY, JSON.stringify({ profiles: cfgState.profiles, active: cfgState.active })); } catch (e) {}
}

function loadCfgStore() {
  let loaded = null;
  try {
    const raw = localStorage.getItem(CFG_STORE_KEY);
    if (raw) loaded = JSON.parse(raw);
  } catch (e) {}
  if (loaded && loaded.profiles && typeof loaded.profiles === 'object' && Object.keys(loaded.profiles).length) {
    cfgState.profiles = {};
    for (const [name, cfg] of Object.entries(loaded.profiles)) cfgState.profiles[name] = normalizeConfig(cfg);
    cfgState.active = loaded.active && cfgState.profiles[loaded.active] ? loaded.active : Object.keys(cfgState.profiles)[0];
  } else {
    // 首次使用：把当前默认配置保存为「默认配置1」
    cfgState.profiles = { [CFG_DEFAULT_NAME]: defaultConfig() };
    cfgState.active = CFG_DEFAULT_NAME;
    saveCfgStore();
  }
}

function collectConfig() {
  const cfg = defaultConfig();
  for (const d of MOTOR_THR_DEFS) {
    const el = $('#' + d.id);
    const dfltV = MOTOR_DIAG_DEFAULTS[d.key] * (d.scale || 1);
    const v = el ? clampNum(el.value, d.min, d.max, dfltV) : MOTOR_DIAG[d.key] * (d.scale || 1);
    cfg.motor.thresholds[d.key] = d.scale ? v / d.scale : v;
  }
  const rpmEl = $('#motorRpmMin');
  if (rpmEl) cfg.motor.rpmMin = clampNum(rpmEl.value, 50, 50000, 500);
  for (const d of MOTOR_CHECK_DEFS) cfg.motor.checks[d.key] = motorChecks[d.key] !== false;
  return cfg;
}

function applyConfig(raw) {
  const c = normalizeConfig(raw);
  cfgState.applying = true;
  try {
    for (const k of Object.keys(MOTOR_DIAG_DEFAULTS)) MOTOR_DIAG[k] = MOTOR_DIAG_DEFAULTS[k];
    for (const d of MOTOR_THR_DEFS) {
      const v = c.motor.thresholds[d.key];
      MOTOR_DIAG[d.key] = typeof v === 'number' && Number.isFinite(v) ? v : MOTOR_DIAG_DEFAULTS[d.key];
      const el = $('#' + d.id);
      if (el) el.value = String(Math.round(MOTOR_DIAG[d.key] * (d.scale || 1) * 100) / 100);
    }
    const rpmEl = $('#motorRpmMin');
    if (rpmEl) rpmEl.value = String(c.motor.rpmMin);
    for (const d of MOTOR_CHECK_DEFS) motorChecks[d.key] = c.motor.checks[d.key] !== false;
    renderMotorChecks();
  } finally {
    cfgState.applying = false;
  }
  refreshMotorToolText();
  refreshEscText();
  updateControls();
}

function cfgStatusText() {
  return cfgState.dirty ? T`方案「${T(cfgState.active)}」已修改（未保存）` : T`当前方案：${T(cfgState.active)}（已保存）`;
}

function updateCfgStatus() {
  const txt = cfgStatusText();
  $$('.cfg-bar').forEach((bar) => {
    const st = bar.querySelector('.cfg-status');
    if (st) { st.textContent = txt; st.classList.toggle('saved', !cfgState.dirty); }
  });
}

function markConfigDirty() {
  if (cfgState.applying) return;
  cfgState.dirty = true;
  updateCfgStatus();
}

function suggestCfgName() {
  for (let n = 2; n < 999; n++) {
    const nm = T`方案${n}`;
    if (!cfgState.profiles[nm]) return nm;
  }
  return T('新方案');
}

function renderCfgBars() {
  const bar = $('#cfgBarMotor');
  if (!bar) return;
  const names = Object.keys(cfgState.profiles);
  const opts = names.map((n) => `<option value="${escapeHtml(n)}"${n === cfgState.active ? ' selected' : ''}>${escapeHtml(T(n))}</option>`).join('');
  bar.innerHTML = `<span class="cfg-label">${escapeHtml(T('配置方案'))}</span>
      <select class="cfg-select">${opts}</select>
      <button type="button" class="btn ghost cfg-save">${escapeHtml(T('保存当前'))}</button>
      <button type="button" class="btn ghost cfg-saveas">${escapeHtml(T('另存为新方案…'))}</button>
      <button type="button" class="btn ghost cfg-del"${names.length <= 1 ? ' disabled' : ''}>${escapeHtml(T('删除方案'))}</button>
      <span class="cfg-status${cfgState.dirty ? '' : ' saved'}">${escapeHtml(cfgStatusText())}</span>`;
  bar.querySelector('.cfg-select').addEventListener('change', (e) => {
    const name = e.target.value;
    if (!cfgState.profiles[name]) return;
    cfgState.active = name;
    cfgState.dirty = false;
    applyConfig(cfgState.profiles[name]);
    saveCfgStore();
    renderCfgBars();
    log('INFO', T`已切换配置方案：${T(name)}`);
  });
  bar.querySelector('.cfg-save').addEventListener('click', () => {
    cfgState.profiles[cfgState.active] = collectConfig();
    cfgState.dirty = false;
    saveCfgStore();
    renderCfgBars();
    log('PASS', T`配置方案已保存：${T(cfgState.active)}`);
  });
  bar.querySelector('.cfg-saveas').addEventListener('click', async () => {
    const name = await modalPrompt({ title: T('另存为新方案'), label: T('方案名称'), value: suggestCfgName(), placeholder: T('例如：5 寸 2207 电机'), okLabel: T('保存') });
    if (name === null) return;
    const nm = name.trim();
    if (!nm) { log('WARN', T('方案名称不能为空')); return; }
    if (cfgState.profiles[nm]) {
      const ok = await modalConfirm({ title: T('覆盖配置方案'), body: `<p>${escapeHtml(T`方案「${T(nm)}」已存在，是否覆盖？`)}</p>`, okLabel: T('覆盖') });
      if (!ok) return;
    }
    cfgState.profiles[nm] = collectConfig();
    cfgState.active = nm;
    cfgState.dirty = false;
    saveCfgStore();
    renderCfgBars();
    log('PASS', T`配置方案已另存为：${T(nm)}`);
  });
  bar.querySelector('.cfg-del').addEventListener('click', async () => {
    if (Object.keys(cfgState.profiles).length <= 1) return;
    const nm = cfgState.active;
    const ok = await modalConfirm({ title: T('删除配置方案'), body: `<p>${escapeHtml(T`删除方案「${T(nm)}」？其余方案不受影响。`)}</p>`, okLabel: T('删除') });
    if (!ok) return;
    delete cfgState.profiles[nm];
    cfgState.active = Object.keys(cfgState.profiles)[0];
    cfgState.dirty = false;
    applyConfig(cfgState.profiles[cfgState.active]);
    saveCfgStore();
    renderCfgBars();
    log('INFO', T`已删除配置方案：${T(nm)}，当前方案：${T(cfgState.active)}`);
  });
}

/* ---------- 电机测试项勾选 / 电机判定阈值输入 ---------- */
function renderMotorChecks() {
  const wrap = $('#motorChecks');
  if (!wrap) return;
  wrap.innerHTML = MOTOR_CHECK_DEFS.map((d) => {
    const on = motorChecks[d.key] !== false;
    return `<label class="motor-chip${on ? ' on' : ''}" data-k="${d.key}"><input type="checkbox"${on ? ' checked' : ''}><span>${escapeHtml(T(d.zh))}</span></label>`;
  }).join('');
  $$('#motorChecks .motor-chip').forEach((el) => {
    el.addEventListener('change', () => {
      const cb = el.querySelector('input');
      motorChecks[el.dataset.k] = cb.checked;
      el.classList.toggle('on', cb.checked);
      markConfigDirty();
      refreshMotorToolText();
    });
  });
}

function applyMotorThrInput(d, v) {
  MOTOR_DIAG[d.key] = d.scale ? v / d.scale : v;
  refreshMotorToolText();
  if (escTest.result && escTest.measured) renderEscResult();
}

function motorThrFieldHtml(d) {
  const v = Math.round(MOTOR_DIAG[d.key] * (d.scale || 1) * 100) / 100;
  return `<label class="field"><span>${escapeHtml(T(d.zh))}</span><input id="${d.id}" type="number" min="${d.min}" max="${d.max}" step="${d.step}" value="${v}"></label>`;
}

function renderMotorThrGrid() {
  const wrap = $('#motorThrGrid');
  if (!wrap) return;
  const groups = MOTOR_THR_GROUPS.map((g) => {
    const fields = MOTOR_THR_DEFS.filter((d) => d.group === g.id).map(motorThrFieldHtml).join('');
    return `<div class="thr-group"><div class="thr-group-head"><b>${escapeHtml(T(g.zh))}</b><span>${escapeHtml(T(g.subZh))}</span></div><div class="motor-thr-grid">${fields}</div></div>`;
  }).join('');
  const advFields = MOTOR_THR_DEFS.filter((d) => d.group === 'adv').map(motorThrFieldHtml).join('');
  wrap.innerHTML = `${groups}<details class="thr-group thr-adv"${motorAdvOpen ? ' open' : ''}><summary><b>${escapeHtml(T(MOTOR_ADV_GROUP.zh))}</b><span>${escapeHtml(T(MOTOR_ADV_GROUP.subZh))}</span></summary><div class="motor-thr-grid">${advFields}</div></details>`;
  for (const d of MOTOR_THR_DEFS) {
    const el = wrap.querySelector('#' + d.id);
    if (!el) continue;
    el.addEventListener('input', () => {
      const v = parseFloat(el.value);
      if (!Number.isFinite(v)) return;
      applyMotorThrInput(d, clampNum(v, d.min, d.max, v));
      markConfigDirty();
    });
    el.addEventListener('change', () => {
      const dfltV = MOTOR_DIAG_DEFAULTS[d.key] * (d.scale || 1);
      const v = clampNum(el.value, d.min, d.max, dfltV);
      el.value = String(Math.round(v * 100) / 100);
      applyMotorThrInput(d, v);
      markConfigDirty();
    });
  }
  const det = wrap.querySelector('details.thr-adv');
  if (det) det.addEventListener('toggle', () => { motorAdvOpen = det.open; });
}

/* ---------- 单电调对标容差：独立记忆，不进配置方案 ---------- */
function saveEscTol() {
  try { localStorage.setItem(ESC_TOL_KEY, JSON.stringify(escTol)); } catch (e) {}
}

function loadEscTol() {
  try {
    const raw = localStorage.getItem(ESC_TOL_KEY);
    if (!raw) return;
    const o = JSON.parse(raw);
    for (const d of ESC_TOL_DEFS) {
      if (o && o[d.key] !== undefined) escTol[d.key] = clampNum(o[d.key], d.min, d.max, d.dflt);
    }
  } catch (e) {}
}

function renderEscTolGrid() {
  const wrap = $('#escTolGrid');
  if (!wrap) return;
  wrap.innerHTML = ESC_TOL_DEFS.map((d) => `<label class="field"><span>${escapeHtml(T(d.zh))}</span><input id="${d.id}" type="number" min="${d.min}" max="${d.max}" step="${d.step}" value="${escTol[d.key]}"></label>`).join('');
  for (const d of ESC_TOL_DEFS) {
    const el = $('#' + d.id);
    if (!el) continue;
    el.addEventListener('input', () => {
      const v = parseFloat(el.value);
      if (!Number.isFinite(v)) return;
      escTol[d.key] = clampNum(v, d.min, d.max, v);
      saveEscTol();
      if (escTest.result && escTest.measured) renderEscResult();
    });
    el.addEventListener('change', () => {
      const v = clampNum(el.value, d.min, d.max, d.dflt);
      el.value = String(v);
      escTol[d.key] = v;
      saveEscTol();
      if (escTest.result && escTest.measured) renderEscResult();
    });
  }
}

/* ---------- 单电调测试：优质电调基准采集 + 对标判定 ---------- */
function loadEscBaseline() {
  try {
    const raw = localStorage.getItem(ESC_BASE_KEY);
    if (raw) {
      const b = JSON.parse(raw);
      if (b && typeof b === 'object' && Number.isFinite(b.rpmMean) && b.rpmMean > 0 && Number.isFinite(b.peak)) { escTest.baseline = b; escTest.learnOk = true; }
    }
  } catch (e) {}
}

function saveEscBaseline() {
  try { localStorage.setItem(ESC_BASE_KEY, JSON.stringify(escTest.baseline)); } catch (e) {}
}

function escStatsSnapshot(s, ch, peak) {
  return {
    channel: ch,
    peak,
    rpmMean: s.mean,
    rpmMax: s.max,
    hasCurrent: !!(s.hasCurrent && s.meanCurrent > 0),
    current: s.meanCurrent || 0,
    hasTemp: !!(s.hasTemp && s.maxTemp > 0),
    maxTemp: s.maxTemp || 0,
    tempRise: s.hasTemp ? Math.max(0, s.maxTemp - s.minTemp) : 0,
    hasVoltage: !!(s.hasVoltage && s.maxVoltage > 0),
    voltSag: s.hasVoltage ? Math.max(0, s.maxVoltage - s.minVoltage) : 0,
    cv: s.cv || 0,
    errPct: s.maxInvalidPct || 0,
    samples: s.n || 0,
  };
}

function escStatsBrief(b) {
  const parts = [T`平均转速 ${Math.round(b.rpmMean)} RPM`];
  if (b.hasCurrent) parts.push(T`电流 ${b.current.toFixed(2)} A`);
  if (b.hasTemp) parts.push(T`温度 ${Math.round(b.maxTemp)} °C · 温升 ${b.tempRise.toFixed(1)} °C`);
  if (b.hasVoltage) parts.push(T`电压跌落 ${b.voltSag.toFixed(2)} V`);
  parts.push(T`CV ${b.cv.toFixed(1)}%`);
  parts.push(T`Err ${b.errPct.toFixed(2)}%`);
  return parts.join(' · ');
}

function renderEscBaseline() {
  const el = $('#escBaseline');
  if (!el) return;
  const b = escTest.baseline;
  if (!b) {
    el.innerHTML = `<div class="esc-empty">${escapeHtml(T('尚未采集基准。把优质电调接到所选通道，点「采集基准（优质电调）」，工具会按相同流程输出并记录其各项数值。'))}</div>`;
    return;
  }
  const kv = [
    [T('平均转速 (RPM)'), String(Math.round(b.rpmMean))],
    [T('最大转速 (RPM)'), String(Math.round(b.rpmMax || 0))],
  ];
  if (b.hasCurrent) kv.push([T('平均电流 (A)'), b.current.toFixed(2)]);
  if (b.hasTemp) {
    kv.push([T('最高温度 (°C)'), String(Math.round(b.maxTemp))]);
    kv.push([T('温升 (°C)'), b.tempRise.toFixed(1)]);
  }
  if (b.hasVoltage) kv.push([T('电压跌落 (V)'), b.voltSag.toFixed(2)]);
  kv.push([T('转速波动 CV (%)'), b.cv.toFixed(1)]);
  kv.push([T('最大 Err (%)'), b.errPct.toFixed(2)]);
  const meta = T`采集时间：${nowStr(new Date(b.at || Date.now()))} · 通道 M${(b.channel || 0) + 1} · 峰值油门 ${b.peak}（${motorThrPctText(b.peak)}%）· 采样 ${b.samples || 0} 次`;
  el.innerHTML = `<div class="esc-kv">${kv.map(([k, v]) => `<div><span>${escapeHtml(k)}</span><b>${escapeHtml(v)}</b></div>`).join('')}</div><div class="esc-meta">${escapeHtml(meta)}</div>`;
}

function evaluateEscTest(m, ref, tol, diag) {
  if (!ref) {
    return { ok: false, rows: [], screening: null, error: T('尚未采集优质电调基准'), summary: T('单电调测试未执行：尚未采集优质电调基准') };
  }
  if (m.peak !== ref.peak) {
    return {
      ok: false,
      rows: [],
      screening: null,
      error: T`测试油门 ${m.peak} 与基准采集油门 ${ref.peak} 不一致，请把峰值油门调到 ${ref.peak} 后重测`,
      summary: T`单电调测试不合格：测试油门 ${m.peak} 与基准采集油门 ${ref.peak} 不一致`,
    };
  }
  const rows = [];
  const add = (name, refTxt, valTxt, diffTxt, limitTxt, ok) => rows.push({ name, refTxt, valTxt, diffTxt, limitTxt, ok });
  const rpmDev = ref.rpmMean > 0 ? ((m.rpmMean - ref.rpmMean) / ref.rpmMean) * 100 : 0;
  add(T('平均转速 (RPM)'), String(Math.round(ref.rpmMean)), String(Math.round(m.rpmMean)), T`${rpmDev >= 0 ? '+' : ''}${rpmDev.toFixed(1)}%`, T`±${tol.rpmTolPct}%`, Math.abs(rpmDev) <= tol.rpmTolPct);
  if (ref.hasCurrent) {
    if (m.hasCurrent && ref.current > 0) {
      const d = ((m.current - ref.current) / ref.current) * 100;
      add(T('平均电流 (A)'), ref.current.toFixed(2), m.current.toFixed(2), T`${d >= 0 ? '+' : ''}${d.toFixed(1)}%`, T`±${tol.curTolPct}%`, Math.abs(d) <= tol.curTolPct);
    } else {
      add(T('平均电流 (A)'), ref.current.toFixed(2), T('未上报'), '—', T`±${tol.curTolPct}%`, false);
    }
  }
  if (ref.hasTemp) {
    if (m.hasTemp) {
      const dt = m.maxTemp - ref.maxTemp;
      add(T('最高温度 (°C)'), String(Math.round(ref.maxTemp)), String(Math.round(m.maxTemp)), T`${dt >= 0 ? '+' : ''}${dt.toFixed(1)} °C`, T`≤ 基准 +${tol.tempTolC} °C`, dt <= tol.tempTolC);
      const dr = m.tempRise - ref.tempRise;
      add(T('温升 (°C)'), ref.tempRise.toFixed(1), m.tempRise.toFixed(1), T`${dr >= 0 ? '+' : ''}${dr.toFixed(1)} °C`, T`≤ 基准 +${tol.riseTolC} °C`, dr <= tol.riseTolC);
    } else {
      add(T('最高温度 (°C)'), String(Math.round(ref.maxTemp)), T('未上报'), '—', T`≤ 基准 +${tol.tempTolC} °C`, false);
    }
  }
  if (ref.hasVoltage) {
    if (m.hasVoltage) {
      const dv = m.voltSag - ref.voltSag;
      add(T('电压跌落 (V)'), ref.voltSag.toFixed(2), m.voltSag.toFixed(2), T`${dv >= 0 ? '+' : ''}${dv.toFixed(2)} V`, T`≤ 基准 +${tol.voltTolV} V`, dv <= tol.voltTolV);
    } else {
      add(T('电压跌落 (V)'), ref.voltSag.toFixed(2), T('未上报'), '—', T`≤ 基准 +${tol.voltTolV} V`, false);
    }
  }
  const dcv = m.cv - ref.cv;
  add(T('转速波动 CV (%)'), ref.cv.toFixed(1), m.cv.toFixed(1), T`${dcv >= 0 ? '+' : ''}${dcv.toFixed(1)}%`, T`≤ 基准 +${tol.cvTolPct}%`, dcv <= tol.cvTolPct);
  const derr = m.errPct - ref.errPct;
  add(T('最大 Err (%)'), ref.errPct.toFixed(2), m.errPct.toFixed(2), T`${derr >= 0 ? '+' : ''}${derr.toFixed(2)}%`, T`≤ 基准 +${tol.errTolPct}%`, derr <= tol.errTolPct);
  const screenPass = !!(diag && diag.verdict === 'pass');
  const screenText = diag ? (diag.verdict === 'pass' ? T('筛查正常') : T`筛查异常：${motorReasonText(diag.reason)}（${motorStatsBrief(diag)}）`) : T('无筛查结果');
  const bad = rows.filter((r) => !r.ok).map((r) => r.name);
  const ok = bad.length === 0 && screenPass;
  const chTxt = 'M' + (m.channel + 1);
  const badText = bad.length ? T`超出容差：${bad.join(T('、'))}` : T('各项容差通过');
  const screenPart = screenPass ? '' : T`；${screenText}`;
  const summary = ok
    ? T`单电调测试合格：${chTxt} · 峰值油门 ${m.peak}（${motorThrPctText(m.peak)}%）· 各项指标均在优质基准容差内，筛查正常`
    : T`单电调测试不合格：${chTxt} · 峰值油门 ${m.peak}（${motorThrPctText(m.peak)}%）· ${badText}${screenPart}`;
  return { ok, rows, screening: diag ? { ok: screenPass, text: screenText } : null, bad, error: '', summary };
}

function renderEscResult() {
  const wrap = $('#escResult');
  if (!wrap) return;
  const r = escTest.result;
  if (!r) { wrap.innerHTML = ''; return; }
  const head = r.ok
    ? `<span class="esc-result-title ok">${escapeHtml(T('合格'))}</span>`
    : `<span class="esc-result-title bad">${escapeHtml(T('不合格'))}</span>`;
  let html = `<div class="esc-result"><div class="esc-result-head">${head}<span class="esc-result-msg">${escapeHtml(r.error || r.summary || '')}</span></div>`;
  if (r.rows && r.rows.length) {
    const th = ['指标', '优质基准', '实测', '偏差', '允许范围', '结果'].map((x) => `<th>${escapeHtml(T(x))}</th>`).join('');
    const body = r.rows.map((row) => `<tr><td>${escapeHtml(row.name)}</td><td>${escapeHtml(row.refTxt)}</td><td>${escapeHtml(row.valTxt)}</td><td>${escapeHtml(row.diffTxt)}</td><td>${escapeHtml(row.limitTxt)}</td><td class="${row.ok ? 'ok' : 'bad'}">${escapeHtml(row.ok ? T('达标') : T('不达标'))}</td></tr>`).join('');
    html += `<div class="motor-table-wrap"><table class="motor-table"><thead><tr>${th}</tr></thead><tbody>${body}</tbody></table></div>`;
  }
  if (r.screening) html += `<div class="esc-screening ${r.screening.ok ? 'ok' : 'bad'}">${escapeHtml(r.screening.text)}</div>`;
  html += '</div>';
  wrap.innerHTML = html;
}

function setEscState(kind, text) {
  const el = $('#escState');
  if (!el) return;
  const map = { running: 'run', pass: 'pass', fail: 'fail', idle: 'idle' };
  el.className = 'motor-state ' + (map[kind] || 'idle');
  el.textContent = text || (kind === 'running' ? T('输出中') : kind === 'pass' ? T('合格') : kind === 'fail' ? T('不合格') : T('未测试'));
}

function escThrottleValue() {
  const el = $('#escThrottle');
  return Math.round(clampNum(el ? el.value : MOTOR_THR_PEAK_DEFAULT, MOTOR_THR_PEAK_MIN, MOTOR_THR_MAX, MOTOR_THR_PEAK_DEFAULT));
}

function refreshEscText() {
  const v = escThrottleValue();
  const hint = $('#escThrottleHint');
  if (hint) hint.textContent = T`峰值油门 ${v}（${motorThrPctText(v)}%）· 与手动 / 电机测试同一 1000–2000 口径；测试时请与基准采集使用同一油门`;
  renderEscBaseline();
  renderEscResult();
  if (escTest.running) setEscState('running');
  else if (escTest.result) setEscState(escTest.result.ok ? 'pass' : 'fail');
  else if (escTest.learnOk) setEscState('pass', T('基准已保存'));
  else if (escTest.learnFail) setEscState('fail', T('基准采集失败'));
  else setEscState('idle');
}

async function runEscSequence(kind) {
  if (escTest.running || motorTool.running || motorTool.starting || motorTool.manual || state.running) return;
  if (!state.connected) { log('WARN', T('请先连接设备（模拟器或串口）')); return; }
  if (!requireSafetyArmed()) return;
  if (kind === 'test' && !escTest.baseline) { log('WARN', T('请先用优质电调采集基准')); return; }
  const ch = Math.round(clampNum($('#escChannel').value, 0, 7, 0));
  const peak = escThrottleValue();
  $('#escThrottle').value = String(peak);
  const chName = 'M' + (ch + 1);
  // 测试油门必须与采集基准时的峰值油门一致，否则直接判不合格、不输出电机
  if (kind === 'test' && escTest.baseline && peak !== escTest.baseline.peak) {
    escTest.measured = null;
    escTest.learnOk = false;
    escTest.learnFail = false;
    escTest.result = evaluateEscTest({ channel: ch, peak }, escTest.baseline, escTol, null);
    refreshEscText();
    updateControls();
    log('FAIL', escTest.result.summary);
    return;
  }
  const kindText = kind === 'learn' ? T('基准采集') : T('测试');
  escTest.running = true;
  escTest.kind = kind;
  escTest.measured = null;
  escTest.result = null;
  escTest.learnOk = false;
  escTest.learnFail = false;
  setEscState('running');
  const prevSel = motorTool.selected.slice();
  motorTool.escKind = kind;
  motorTool.diag = {};
  motorTool.selected = [ch];
  renderMotorPicks();
  $('#motorThrottle').value = String(peak);
  $('#motorThrottleRange').value = String(peak);
  refreshMotorToolText();
  const timer = setInterval(() => {
    const tm = $('#escTimer');
    const src = $('#motorTimer');
    if (tm) tm.textContent = src ? src.textContent : '';
  }, 100);
  updateControls();
  log('INFO', T`单电调${kindText}启动：${chName} · 峰值油门 ${peak}（${motorThrPctText(peak)}%）`);
  try {
    await startMotorTool();
  } finally {
    clearInterval(timer);
    const tm = $('#escTimer');
    if (tm) tm.textContent = '';
  }
  const d = motorTool.diag[ch];
  const s = d ? d.stats : null;
  // 还原电机测试页的选择与状态，避免单电调测试污染电机测试结果
  motorTool.escKind = null;
  motorTool.selected = prevSel;
  motorTool.result = null;
  motorTool.diag = {};
  resetMotorToolData();
  setMotorToolState('idle');
  renderMotorPicks();
  renderMotorRows();
  escTest.running = false;
  escTest.kind = null;
  if (!d || !s || s.n < MOTOR_DIAG.minSamples || !(s.mean > 0)) {
    log('FAIL', T`单电调${kindText}失败：未取得有效采样（${chName}）`);
    if (kind === 'learn') escTest.learnFail = true;
    else escTest.result = { ok: false, rows: [], screening: null, error: T('未取得有效采样（运行时间不足或电机未转）'), summary: T`单电调测试不合格：${chName} 未取得有效采样` };
    refreshEscText();
    updateControls();
    return;
  }
  const snap = escStatsSnapshot(s, ch, peak);
  escTest.measured = snap;
  if (kind === 'learn') {
    if (d.verdict !== 'pass') {
      escTest.learnFail = true;
      escTest.result = null;
      log('FAIL', T`基准采集失败：优质电调筛查未通过（${motorReasonText(d.reason)}：${motorStatsBrief(d)}），未保存基准`);
      refreshEscText();
      updateControls();
      return;
    }
    escTest.baseline = { name: T('优质电调基准'), at: Date.now(), ...snap };
    saveEscBaseline();
    escTest.learnOk = true;
    escTest.result = null;
    refreshEscText();
    updateControls();
    log('PASS', T`已采集优质电调基准：${chName} · 峰值油门 ${peak}（${motorThrPctText(peak)}%）· ${escStatsBrief(escTest.baseline)}`);
    return;
  }
  escTest.result = evaluateEscTest(snap, escTest.baseline, escTol, d);
  refreshEscText();
  updateControls();
  log(escTest.result.ok ? 'PASS' : 'FAIL', escTest.result.summary);
}

/* =====================================================================
 * 初始化
 * ===================================================================== */
function renderSteps() {
  const wrap = $('#steps');
  wrap.innerHTML = STEPS_META.map(
    (m) => T`
    <article class="step" id="step-${m.key}" data-status="idle">
      <div class="step-head">
        <span class="step-idx">${m.idx}</span>
        <div class="step-title"><h3>${escapeHtml(T(m.name))}</h3><p>${escapeHtml(T(m.desc))}</p></div>
        <span class="pill idle">待测</span>
      </div>
      <div class="step-vals"></div>
      ${m.key === 'imu' ? '<div class="chart-wrap"><canvas id="imuChart"></canvas><span class="chart-legend"><i class="lx"></i>X<i class="ly"></i>Y<i class="lz"></i>Z · °/s</span></div>' : ''}
    </article>`
  ).join('');
}

function renderChecks() {
  const wrap = $('#stepChecks');
  wrap.innerHTML = STEPS_META.filter((m) => !m.locked)
    .map(
      (m) => `
      <label class="chk">
        <input type="checkbox" id="chk-${m.key}" ${m.defaultOn ? 'checked' : ''}>
        <span class="chk-text">${escapeHtml(T(m.name))}</span>
      </label>`
    )
    .join('');
}

function translateStaticDom() {
  const skip = new Set(['consoleLog', 'steps', 'report', 'modalRoot', 'stepChecks', 'motorRows', 'motorPicks', 'motorThrGrid', 'motorChecks', 'escResult', 'escBaseline', 'escTolGrid', 'cfgBarMotor']);
  const walker = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT);
  const nodes = [];
  while (walker.nextNode()) nodes.push(walker.currentNode);
  for (const n of nodes) {
    let p = n.parentElement;
    let skipIt = false;
    while (p) {
      if (skip.has(p.id) || p.tagName === 'SCRIPT' || p.tagName === 'STYLE') { skipIt = true; break; }
      p = p.parentElement;
    }
    if (skipIt) continue;
    const raw = n.nodeValue || '';
    const m = raw.match(/^(\s*)([\s\S]*?)(\s*)$/);
    const core = m[2];
    if (!core) continue;
    const tr = T(core);
    if (tr !== core) n.nodeValue = m[1] + tr + m[3];
  }
  document.querySelectorAll('[placeholder],[title]').forEach((el) => {
    for (const attr of ['placeholder', 'title']) {
      const v = el.getAttribute(attr);
      if (v) {
        const tr = T(v);
        if (tr !== v) el.setAttribute(attr, tr);
      }
    }
  });
  document.title = T('飞控 · 电调产线测试上位机 · FPV 飞控 / 电调生产测试');
  document.documentElement.lang = I18N.lang === 'en' ? 'en' : 'zh-CN';
  const langBtn = $('#btnLang');
  if (langBtn) langBtn.textContent = I18N.lang === 'en' ? '中文' : 'EN';
}

function applyLanguage() {
  translateStaticDom();
  // 重新渲染测试项勾选列表时保留当前勾选状态
  const saved = {};
  for (const m of STEPS_META) {
    const el = $('#chk-' + m.key);
    if (el) saved[m.key] = el.checked;
  }
  renderChecks();
  for (const m of STEPS_META) {
    const el = $('#chk-' + m.key);
    if (el && m.key in saved) el.checked = saved[m.key];
  }
  for (const m of STEPS_META) {
    const card = $('#step-' + m.key);
    if (!card) continue;
    const h3 = card.querySelector('.step-title h3');
    const p = card.querySelector('.step-title p');
    if (h3) h3.textContent = T(m.name);
    if (p) p.textContent = T(m.desc);
    const pill = card.querySelector('.pill');
    if (pill && card.dataset.status) pill.textContent = T(STATUS_TEXT[card.dataset.status] || card.dataset.status);
    if (card.__vals && Object.keys(card.__vals).length) setStepVals(m.key, card.__vals);
  }
  updateControls();
  refreshMotorToolText();
  renderMotorChecks();
  renderMotorThrGrid();
  renderEscTolGrid();
  renderCfgBars();
  refreshEscText();
  if (state.report) {
    const repEl = $('#report');
    if (repEl) repEl.innerHTML = renderReport(state.report);
  }
}

function bindEvents() {
  $$('#viewTabs .view-tab').forEach((b) => b.addEventListener('click', () => setView(b.dataset.view)));
  $('#btnMotorStart').addEventListener('click', startMotorTool);
  $('#btnMotorStop').addEventListener('click', stopMotorTool);
  const syncThrottle = (src, commit) => {
    const range = $('#motorThrottleRange');
    const num = $('#motorThrottle');
    if (src === 'range') num.value = range.value;
    else {
      const v = Number(num.value);
      // 数字框逐字输入时（如输入 1300 的前几位）先不夹紧，失焦 / 回车（change）再提交，避免输入被改写
      if (num.value === '' || !Number.isFinite(v)) { if (!commit) return; }
      else if (!commit && v < MOTOR_THR_PEAK_MIN) return;
      num.value = Math.round(clampNum(num.value, MOTOR_THR_PEAK_MIN, MOTOR_THR_MAX, MOTOR_THR_PEAK_DEFAULT));
      range.value = num.value;
    }
    refreshMotorToolText();
  };
  $('#motorThrottleRange').addEventListener('input', () => syncThrottle('range', true));
  $('#motorThrottle').addEventListener('input', () => syncThrottle('num', false));
  $('#motorThrottle').addEventListener('change', () => syncThrottle('num', true));
  $('#motorRpmMin').addEventListener('input', () => { refreshMotorToolText(); markConfigDirty(); });
  $('#motorRpmMin').addEventListener('change', () => { refreshMotorToolText(); markConfigDirty(); });
  if ($('#btnEscLearn')) $('#btnEscLearn').addEventListener('click', () => runEscSequence('learn'));
  if ($('#btnEscTest')) $('#btnEscTest').addEventListener('click', () => runEscSequence('test'));
  if ($('#btnEscStop')) $('#btnEscStop').addEventListener('click', stopMotorTool);
  if ($('#escThrottle')) {
    const syncEsc = (commit) => {
      const el = $('#escThrottle');
      const v = Number(el.value);
      if (el.value === '' || !Number.isFinite(v)) { if (!commit) return; }
      else if (!commit && v < MOTOR_THR_PEAK_MIN) return;
      el.value = String(Math.round(clampNum(el.value, MOTOR_THR_PEAK_MIN, MOTOR_THR_MAX, MOTOR_THR_PEAK_DEFAULT)));
      refreshEscText();
    };
    $('#escThrottle').addEventListener('input', () => syncEsc(false));
    $('#escThrottle').addEventListener('change', () => syncEsc(true));
  }
  const syncManual = (src, commit) => {
    const range = $('#motorManualRange');
    const num = $('#motorManual');
    if (src === 'range') num.value = range.value;
    else {
      const v = Number(num.value);
      if (num.value === '' || !Number.isFinite(v)) { if (!commit) return; }
      else if (!commit && v < MOTOR_THR_MIN) return;
      num.value = Math.round(clampNum(num.value, MOTOR_THR_MIN, MOTOR_THR_MAX, MOTOR_THR_MIN));
      range.value = num.value;
    }
    setManualThrottle(+num.value);
  };
  $('#motorManualRange').addEventListener('input', () => syncManual('range', true));
  $('#motorManual').addEventListener('input', () => syncManual('num', false));
  $('#motorManual').addEventListener('change', () => syncManual('num', true));
  // 鼠标滚轮调节手动油门（对标 Betaflight 电机页：步进 25，向上滚增大 / 向下滚减小，对齐到 25 的倍数）
  // 鼠标悬停在手动油门滑杆 / 数字框 / 当前值这一行上直接滚动即可，无需先点选；滑杆禁用（未连接 / 自动流程运行中）时不拦截，页面正常滚动
  const onManualWheel = (e) => {
    const range = $('#motorManualRange');
    const num = $('#motorManual');
    if (!range || !num || range.disabled) return;
    if (!e.deltaY) return;
    e.preventDefault();
    const step = 25;
    const cur = Math.round(clampNum(num.value, MOTOR_THR_MIN, MOTOR_THR_MAX, MOTOR_THR_MIN));
    const dir = e.deltaY > 0 ? -1 : 1;
    let next = Math.max(MOTOR_THR_MIN, Math.min(MOTOR_THR_MAX, cur + dir * step));
    next = Math.round(next / step) * step;
    next = Math.max(MOTOR_THR_MIN, Math.min(MOTOR_THR_MAX, next));
    range.value = next;
    num.value = next;
    setManualThrottle(next);
  };
  const manualRow = $('#motorManualBox .manual-row');
  if (manualRow) manualRow.addEventListener('wheel', onManualWheel, { passive: false });
  $$('input[name="mode"]').forEach((r) =>
    r.addEventListener('change', () => {
      state.mode = document.querySelector('input[name="mode"]:checked').value;
      updateControls();
      if (state.mode === 'serial' && !state.connected) autoConnectSerial();
    })
  );
  if ('serial' in navigator) {
    navigator.serial.addEventListener('connect', () => {
      if (state.mode === 'serial' && !state.connected) setTimeout(() => autoConnectSerial(), 300);
    });
  }
  $('#btnLang').addEventListener('click', () => {
    I18N.lang = I18N.lang === 'zh' ? 'en' : 'zh';
    try { localStorage.setItem('fc_lang', I18N.lang); } catch (e) {}
    applyLanguage();
    log('INFO', I18N.lang === 'en' ? 'Language switched to English' : T('语言已切换为中文'));
  });
  $('#btnConnect').addEventListener('click', connect);
  $('#btnDisconnect').addEventListener('click', disconnect);
  $('#btnStart').addEventListener('click', runTest);
  $('#btnStop').addEventListener('click', abortRun);
  $('#btnClearLog').addEventListener('click', () => { $('#consoleLog').innerHTML = ''; });
  $('#simFault').addEventListener('change', () => {
    if (state.transport instanceof SimTransport) {
      state.transport.fault = $('#simFault').value;
      log('INFO', T`模拟板状态切换为：${$('#simFault').selectedOptions[0].textContent}`);
    }
    updateControls();
  });
  $('#report').addEventListener('click', (e) => {
    const btn = e.target.closest('[data-export]');
    if (btn) handleExport(btn.dataset.export);
  });
  window.addEventListener('resize', () => {
    imuChart.resize();
    imuChart.draw();
  });
  $('#safetyLatch').addEventListener('change', () => {
    const armed = $('#safetyLatch').checked;
    $('#safetyLatch').closest('.safety').classList.toggle('armed', armed);
    if (!armed) {
      if (motorTool.manual) {
        log('WARN', T('已取消“已拆下全部螺旋桨”，手动油门输出已停止'));
        stopManualMotor();
      }
      if (motorTool.running) {
        log('WARN', T('已取消“已拆下全部螺旋桨”，电机输出已停止'));
        stopMotorTool();
      } else if (state.running && state.connected) {
        stopMotors().catch(() => {});
      }
    }
    updateControls();
  });
}

function init() {
  state.mode = 'sim';
  renderSteps();
  renderChecks();
  renderMotorPicks();
  renderMotorRows();
  loadEscTol();
  renderMotorThrGrid();
  renderEscTolGrid();
  loadCfgStore();
  loadEscBaseline();
  applyConfig(cfgState.profiles[cfgState.active]);
  renderCfgBars();
  Modal.init();
  bindEvents();
  imuChart.attach($('#imuChart'));
  applyLanguage();
  const latch = $('#safetyLatch');
  latch.closest('.safety').classList.toggle('armed', latch.checked);
  log('INFO', T('飞控 · 电调产线测试上位机已就绪，默认使用模拟器。电机测试默认视为已拆桨，如未拆桨请取消“已拆下全部螺旋桨”。'));
  // 若浏览器里已有授权过的飞控串口，页面打开即自动识别并连接
  if ('serial' in navigator && window.isSecureContext) autoConnectSerial();
}

document.addEventListener('DOMContentLoaded', init);
