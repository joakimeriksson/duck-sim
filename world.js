// duck-sim's world in the browser: the JavaScript twin of ducksim/{dxl,bus,xl330,imu_board,world}.py,
// the clocked link of transport.py, and the senses and the pad of board.py (head IMU, time of flight,
// microphones, Pollen's UDP pad). The physics is MuJoCo's own WebAssembly build (@mujoco/mujoco),
// the same version duck-sim's Python uses, on the same compiled model (scripts/web-build.sh saves it
// as MJB): one step here is one step there, to the last bit (web/test/world.test.mjs checks it).
//
// The Python modules' docstrings say what is modelled and what is assumed; this file follows them
// line for line and only notes where JavaScript differs (rounding: Python's round() is half to even).

// ── Dynamixel protocol 2.0 (ducksim/dxl.py) ─────────────────────────────────────────────────────

export const BROADCAST = 0xfe;
export const PING = 0x01, READ = 0x02, WRITE = 0x03, FACTORY_RESET = 0x06, REBOOT = 0x08;
export const STATUS = 0x55, SYNC_READ = 0x82, SYNC_WRITE = 0x83, FAST_SYNC_READ = 0x8a, BULK_READ = 0x92, BULK_WRITE = 0x93;
export const ERR_INSTRUCTION = 2, ERR_LIMIT = 6, ERR_ACCESS = 7, ALERT = 0x80;

const CRC_TABLE = (() => {
  const t = new Uint16Array(256);
  for (let i = 0; i < 256; i++) {
    let crc = i << 8;
    for (let k = 0; k < 8; k++) crc = crc & 0x8000 ? (crc << 1) ^ 0x8005 : crc << 1;
    t[i] = crc & 0xffff;
  }
  return t;
})();

/** CRC-16/BUYPASS (poly 0x8005, init 0), the protocol 2.0 checksum. */
export function crc16(data, crc = 0, from = 0, to = data.length) {
  for (let i = from; i < to; i++) crc = ((crc << 8) ^ CRC_TABLE[((crc >> 8) ^ data[i]) & 0xff]) & 0xffff;
  return crc;
}

function stuff(body) {
  const out = [];
  for (const b of body) {
    out.push(b);
    const n = out.length;
    if (b === 0xfd && n >= 3 && out[n - 3] === 0xff && out[n - 2] === 0xff) out.push(0xfd);
  }
  return out;
}

function unstuff(body) {
  const out = [];
  for (let i = 0; i < body.length; i++) {
    out.push(body[i]);
    const n = out.length;
    if (body[i] === 0xfd && n >= 3 && out[n - 3] === 0xff && out[n - 2] === 0xff && i + 1 < body.length && body[i + 1] === 0xfd) i++;
  }
  return out;
}

/** One packet: header, id, length, instruction, stuffed params, CRC. */
export function packet(id, instruction, params = []) {
  const body = stuff([instruction, ...params]);
  const frame = [0xff, 0xff, 0xfd, 0x00, id, (body.length + 2) & 0xff, (body.length + 2) >> 8, ...body];
  const crc = crc16(frame);
  frame.push(crc & 0xff, crc >> 8);
  return frame;
}

export const status = (id, error, params = []) => packet(id, STATUS, [error, ...params]);

/** The one status packet that answers a Fast Sync Read (dxl.fast_status). */
export function fastStatus(blocks, expected) {
  const per = blocks.length ? blocks[0][2].length + 4 : 0;
  const size = per * (expected ?? blocks.length);
  const frame = [0xff, 0xff, 0xfd, 0x00, BROADCAST, (size + 1) & 0xff, (size + 1) >> 8, STATUS];
  for (const [id, error, data] of blocks) {
    frame.push(error, id, ...data);
    const crc = crc16(frame);
    frame.push(crc & 0xff, crc >> 8);
  }
  return frame;
}

/** Turns a byte stream into instruction packets, resynchronising on garbage (dxl.Parser). */
export class Parser {
  constructor() { this.buf = []; this.crcErrors = 0; this.dropped = 0; }
  #header() {
    const b = this.buf;
    for (let i = 0; i + 3 < b.length; i++) if (b[i] === 0xff && b[i + 1] === 0xff && b[i + 2] === 0xfd && b[i + 3] === 0x00) return i;
    return -1;
  }
  feed(data) {
    for (const x of data) this.buf.push(x);
    const found = [];
    for (;;) {
      const start = this.#header();
      if (start < 0) {
        const keep = 3;   // a header may be split across reads
        this.dropped += Math.max(0, this.buf.length - keep);
        this.buf = this.buf.slice(-keep);
        return found;
      }
      if (start) { this.dropped += start; this.buf = this.buf.slice(start); }
      if (this.buf.length < 7) return found;
      const length = this.buf[5] | (this.buf[6] << 8);
      if (length < 3 || length > 1024) { this.buf = this.buf.slice(1); continue; }
      const total = 7 + length;
      if (this.buf.length < total) return found;
      const frame = this.buf.slice(0, total);
      this.buf = this.buf.slice(total);
      if (crc16(frame, 0, 0, total - 2) !== (frame[total - 2] | (frame[total - 1] << 8))) { this.crcErrors++; continue; }
      const body = unstuff(frame.slice(7, total - 2));
      found.push({ id: frame[4], instruction: body[0], params: body.slice(1) });
    }
  }
}

const le = (p, at, n) => { let v = 0; for (let i = n - 1; i >= 0; i--) v = v * 256 + p[at + i]; return v; };

// ── the bus (ducksim/bus.py) ─────────────────────────────────────────────────────────────────────

const DEVICE_LATENCY_S = 30e-6;

export class Bus {
  constructor(devices, baud = 1_000_000) {
    this.devices = devices;
    this.baud = baud;
    this.stats = { packets: 0, byInstruction: {}, timeouts: 0, wireS: 0 };
  }
  byteTime() { return 10 / this.baud; }
  listening(id) { return this.devices.find((d) => d.id === id && d.baud === this.baud) ?? null; }
  #delay(dev) { return dev.table[9] * 2e-6 + DEVICE_LATENCY_S; }
  /** Answer one instruction packet: [reply bytes, seconds the line is busy replying]. */
  handle(ins) {
    const [reply, busy] = this.#handle(ins);
    const s = this.stats;
    s.packets++;
    s.byInstruction[ins.instruction] = (s.byInstruction[ins.instruction] ?? 0) + 1;
    s.wireS += busy;
    return [reply, busy];
  }
  #pingReply(dev) {
    const [, ident] = dev.read(0, 3);
    const fw = dev.read(6, 1)[1];
    return status(dev.id, dev.errorByte(), [ident[0], ident[1], fw[0]]);
  }
  #handle(ins) {
    const p = ins.params, t = ins.instruction, bt = this.byteTime();
    if (t === PING) {
      if (ins.id === BROADCAST) {
        let out = [], busy = 0;
        for (const dev of [...this.devices].sort((a, b) => a.id - b.id)) {
          if (dev.baud !== this.baud) continue;
          const pkt = this.#pingReply(dev);
          busy += this.#delay(dev) + pkt.length * bt;
          out = out.concat(pkt);
        }
        return [out, busy];
      }
      const dev = this.listening(ins.id);
      if (!dev) return [[], 0];
      const pkt = this.#pingReply(dev);
      return [pkt, this.#delay(dev) + pkt.length * bt];
    }
    if (t === SYNC_READ || t === FAST_SYNC_READ) {
      const addr = le(p, 0, 2), length = le(p, 2, 2), ids = p.slice(4);
      const answers = [];
      for (const id of ids) {
        const dev = this.listening(id);
        if (!dev) { if (t === FAST_SYNC_READ) break; continue; }
        const [err, data] = dev.read(addr, length);
        answers.push([dev, dev.errorByte(err), data]);
      }
      if (t === SYNC_READ) {
        let out = [];
        for (const [d, e, data] of answers) out = out.concat(status(d.id, e, data));
        const busy = answers.reduce((s, [d]) => s + this.#delay(d), 0) + out.length * bt;
        return [out, busy];
      }
      if (answers.length !== ids.length) this.stats.timeouts++;
      if (!answers.length) return [[], 0];
      const out = fastStatus(answers.map(([d, e, data]) => [d.id, e, data]), ids.length);
      const busy = this.#delay(answers[0][0]) + out.length * bt + DEVICE_LATENCY_S * (answers.length - 1);
      return [out, busy];
    }
    if (t === SYNC_WRITE) {
      const addr = le(p, 0, 2), length = le(p, 2, 2), body = p.slice(4);
      for (let i = 0; i < body.length - length; i += length + 1) {
        const dev = this.listening(body[i]);
        if (dev) dev.write(addr, body.slice(i + 1, i + 1 + length));
      }
      return [[], 0];
    }
    if (t === BULK_READ) {
      let out = [], busy = 0;
      for (let i = 0; i < p.length - 4; i += 5) {
        const dev = this.listening(p[i]);
        if (!dev) break;
        const [err, data] = dev.read(le(p, i + 1, 2), le(p, i + 3, 2));
        const pkt = status(dev.id, dev.errorByte(err), data);
        out = out.concat(pkt);
        busy += this.#delay(dev) + pkt.length * bt;
      }
      return [out, busy];
    }
    if (t === BULK_WRITE) {
      let i = 0;
      while (i + 5 <= p.length) {
        const addr = le(p, i + 1, 2), length = le(p, i + 3, 2);
        const dev = this.listening(p[i]);
        if (dev) dev.write(addr, p.slice(i + 5, i + 5 + length));
        i += 5 + length;
      }
      return [[], 0];
    }
    const targets = ins.id === BROADCAST ? this.devices.filter((d) => d.baud === this.baud) : [this.listening(ins.id)].filter(Boolean);
    if (!targets.length) return [[], 0];
    const dev = targets[0];
    let pkt;
    if (t === READ) {
      const [err, data] = dev.read(le(p, 0, 2), le(p, 2, 2));
      pkt = status(dev.id, dev.errorByte(err), data);
    } else if (t === WRITE) {
      const addr = le(p, 0, 2);
      const errs = targets.map((d) => d.write(addr, p.slice(2)));
      pkt = status(dev.id, dev.errorByte(errs[0]));
    } else if (t === REBOOT) {
      pkt = status(dev.id, 0);
      for (const d of targets) d.reboot();
    } else if (t === FACTORY_RESET) {
      pkt = status(dev.id, 0);
      for (const d of targets) d.factoryReset?.(p.length ? p[0] : 0xff);
    } else {
      pkt = status(dev.id, dev.errorByte(ERR_INSTRUCTION));
    }
    if (ins.id === BROADCAST) return [[], 0];
    return [pkt, this.#delay(dev) + pkt.length * bt];
  }
}

// ── one XL330-M288-T (ducksim/xl330.py) ──────────────────────────────────────────────────────────

const MODEL_NUMBER = 1200, FIRMWARE_GUARD_V4 = 4;
const BAUD_CODES = { 0: 9600, 1: 57600, 2: 115200, 3: 1_000_000, 4: 2_000_000, 5: 3_000_000, 6: 4_000_000 };
export const RAD_PER_SEC_PER_COUNT = 0.229 * 2 * Math.PI / 60;
const COUNTS_PER_REV = 4096;
// name: [address, size, default, eeprom]
const FIELDS = {
  model_number: [0, 2, MODEL_NUMBER, true], model_information: [2, 4, 0, true], firmware_version: [6, 1, FIRMWARE_GUARD_V4, true],
  id: [7, 1, 1, true], baud_rate: [8, 1, 1, true], return_delay_time: [9, 1, 250, true], drive_mode: [10, 1, 0, true],
  operating_mode: [11, 1, 3, true], secondary_id: [12, 1, 255, true], protocol_type: [13, 1, 2, true], homing_offset: [20, 4, 0, true],
  moving_threshold: [24, 4, 10, true], temperature_limit: [31, 1, 70, true], max_voltage_limit: [32, 2, 70, true],
  min_voltage_limit: [34, 2, 35, true], pwm_limit: [36, 2, 885, true], current_limit: [38, 2, 1750, true], guard_a: [40, 4, 0, true],
  velocity_limit: [44, 4, 445, true], max_position_limit: [48, 4, 4095, true], min_position_limit: [52, 4, 0, true],
  guard_b: [56, 4, 0, true], startup_configuration: [60, 1, 0, true], pwm_slope: [62, 1, 140, true], shutdown: [63, 1, 53, true],
  torque_enable: [64, 1, 0, false], led: [65, 1, 0, false], impact_guard_state: [66, 1, 0, false], impact_guard_enable: [67, 1, 0, false],
  status_return_level: [68, 1, 2, false], registered_instruction: [69, 1, 0, false], hardware_error_status: [70, 1, 0, false],
  velocity_i_gain: [76, 2, 1600, false], velocity_p_gain: [78, 2, 180, false], position_d_gain: [80, 2, 0, false],
  position_i_gain: [82, 2, 0, false], position_p_gain: [84, 2, 400, false], ff_2nd_gain: [88, 2, 0, false], ff_1st_gain: [90, 2, 0, false],
  bus_watchdog: [98, 1, 0, false], goal_pwm: [100, 2, 885, false], goal_current: [102, 2, 1750, false], goal_velocity: [104, 4, 0, false],
  profile_acceleration: [108, 4, 0, false], profile_velocity: [112, 4, 0, false], goal_position: [116, 4, 0, false],
  realtime_tick: [120, 2, 0, false], moving: [122, 1, 0, false], moving_status: [123, 1, 0, false], present_pwm: [124, 2, 0, false],
  present_current: [126, 2, 0, false], present_velocity: [128, 4, 0, false], present_position: [132, 4, 0, false],
  velocity_trajectory: [136, 4, 0, false], position_trajectory: [140, 4, 0, false], present_input_voltage: [144, 2, 0, false],
  present_temperature: [146, 1, 25, false],
};
const SIGNED = new Set(["homing_offset", "present_pwm", "present_current", "present_velocity", "present_position", "goal_position", "goal_velocity"]);
const READ_ONLY = new Set([0, 2, 6, 66, 69, 70, 120, 122, 123, 124, 126, 128, 132, 136, 140, 144, 146]);
const TABLE_END = 147, EEPROM_END = 64;
export const HW_OVERHEATING = 0x04;

export const countsToRad = (c) => 2 * Math.PI * c / COUNTS_PER_REV - Math.PI;
export const radToCounts = (r) => (r + Math.PI) * COUNTS_PER_REV / (2 * Math.PI);

/** Python's round(): to the nearest integer, halves to even. */
export function pyRound(x) {
  const f = Math.floor(x), d = x - f;
  if (d > 0.5) return f + 1;
  if (d < 0.5) return f;
  return f % 2 === 0 ? f : f + 1;
}

function putInt(table, addr, size, value) {
  // int(value).to_bytes(size, "little", signed=value < 0): two's complement for the negative
  let v = Math.trunc(value);
  if (v < 0) v += 2 ** (8 * size);
  for (let i = 0; i < size; i++) { table[addr + i] = v % 256; v = Math.floor(v / 256); }
}

export class Xl330 {
  constructor(id, joint, asBuiltOffset = 0, fresh = false) {
    this.joint = joint;
    this.asBuiltOffset = asBuiltOffset;
    this.table = new Uint8Array(TABLE_END);
    this.#defaults();
    if (!fresh) {
      this.set("id", id); this.set("baud_rate", 3); this.set("return_delay_time", 0); this.set("pwm_slope", 255);
      this.set("shutdown", 52); this.set("current_limit", 1000); this.set("homing_offset", asBuiltOffset);
    }
    this.temperature = 30.0;
    this.amps = 0;
    this.poweredAtBoot();
  }
  #defaults() { for (const [addr, size, value] of Object.values(FIELDS)) putInt(this.table, addr, size, value); }
  get(name) {
    const [addr, size] = FIELDS[name];
    const v = le(this.table, addr, size);
    return SIGNED.has(name) && v >= 2 ** (8 * size - 1) ? v - 2 ** (8 * size) : v;
  }
  set(name, value) { const [addr, size] = FIELDS[name]; putInt(this.table, addr, size, value); }
  get id() { return this.table[7]; }
  get baud() { return BAUD_CODES[this.table[8]] ?? 57600; }
  get torque() { return this.table[64] !== 0; }
  read(addr, length) {
    if (addr + length > TABLE_END || length === 0) {
      const data = new Array(length).fill(0);
      for (let i = 0; i < length && addr + i < TABLE_END; i++) data[i] = this.table[addr + i];
      return [addr >= TABLE_END ? ERR_LIMIT : 0, data];
    }
    return [0, Array.from(this.table.subarray(addr, addr + length))];
  }
  /** Apply a WRITE; returns the status error number (0 = ok). */
  write(addr, data) {
    const end = addr + data.length;
    if (end > TABLE_END) return ERR_LIMIT;
    if (addr < EEPROM_END && this.torque) return ERR_ACCESS;
    for (let a = addr; a < end; a++) if (READ_ONLY.has(a)) return ERR_ACCESS;
    if (addr <= 64 && 64 < end && data[64 - addr] && this.table[70]) return ERR_ACCESS;
    const wasTorque = this.torque, oldOffset = this.get("homing_offset");
    this.table.set(data, addr);
    if (addr < 24 && end > 20) this.set("present_position", this.get("present_position") + this.get("homing_offset") - oldOffset);
    if (this.torque && !wasTorque) this.onTorqueEnable();
    return 0;
  }
  poweredAtBoot() {
    for (const [name, [addr, size, value, eeprom]] of Object.entries(FIELDS)) if (!eeprom && name !== "present_temperature") putInt(this.table, addr, size, value);
    this.set("goal_pwm", this.get("pwm_limit"));
    this.set("goal_current", this.get("current_limit"));
    this.holdRequested = false;
  }
  onTorqueEnable() { this.set("goal_position", this.get("present_position")); this.holdRequested = true; }
  reboot() { this.table[70] = 0; this.poweredAtBoot(); }
  factoryReset(option) {
    const keepId = option === 0x01 || option === 0x02 ? this.id : 1;
    const keepBaud = option === 0x02 ? this.table[8] : 1;
    this.table = new Uint8Array(TABLE_END);
    this.#defaults();
    this.set("id", keepId); this.set("baud_rate", keepBaud);
    this.poweredAtBoot();
  }
  shaftToPresent(q) { return pyRound(radToCounts(q) - this.asBuiltOffset) + this.get("homing_offset"); }
  goalToAngle() {
    const lo = this.get("min_position_limit"), hi = this.get("max_position_limit");
    const shaft = Math.min(Math.max(this.get("goal_position"), lo), hi) - this.get("homing_offset");
    return countsToRad(shaft + this.asBuiltOffset);
  }
  errorByte(n = 0) { return n | (this.table[70] ? ALERT : 0); }
}

// ── quaternions ──────────────────────────────────────────────────────────────────────────────────

export function qmul([aw, ax, ay, az], [bw, bx, by, bz]) {
  return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw];
}
export const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
export const qrot = (q, v) => qmul(qmul(q, [0, ...v]), qconj(q)).slice(1);
/** The rotation matrix of a unit quaternion, row-major (mju_quat2Mat). */
export function quat2mat([w, x, y, z]) {
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}
/** The world's gravity direction in the body frame (world.gravity_in): MuJoCo's own quat2Mat when
 *  `mj` is given, so the numbers match Python's to the bit. */
export function gravityIn(quat, mj = null) {
  let m;
  if (mj) { const b = new mj.DoubleBuffer(9); mj.mju_quat2Mat(b, quat); m = Array.from(b.GetView()); b.delete(); }
  else m = quat2mat(quat);
  return [-m[6], -m[7], -m[8]];
}

/** A seeded generator (mulberry32) with normal draws (Box-Muller): the noise, repeatable. */
export class Rng {
  constructor(seed = 0) { this.s = seed >>> 0; this.spare = null; }
  next() {
    let t = (this.s = (this.s + 0x6d2b79f5) >>> 0);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  normal(mean = 0, sd = 1) {
    if (sd === 0) return mean;
    if (this.spare !== null) { const s = this.spare; this.spare = null; return mean + sd * s; }
    let u = 0; while (u === 0) u = this.next();
    const v = this.next(), r = Math.sqrt(-2 * Math.log(u));
    this.spare = r * Math.sin(2 * Math.PI * v);
    return mean + sd * r * Math.cos(2 * Math.PI * v);
  }
}

// ── the imu_to_dxl v2 board (ducksim/imu_board.py) ──────────────────────────────────────────────

export const IMU_ID = 200;
const IMU_MODEL = 0xd0c0, BLOCK_ADDR = 124, BLOCK_LEN = 20;
const GYRO_LSB = 0.0175 * Math.PI / 180, ACCEL_LSB = 0.000122 * 9.80665, SFLP_HZ = 120;
export const MOUNTS = { zero3: [Math.sqrt(0.5), 0, Math.sqrt(0.5), 0], beta: [1, 0, 0, 0] };
const i16 = (v) => { const x = Math.max(-32768, Math.min(32767, pyRound(v))); return [x & 0xff, (x >> 8) & 0xff]; };

export class ImuBoard {
  constructor(mount = "zero3", seed = 0, noise = true) {
    this.mount = MOUNTS[mount];
    this.table = new Uint8Array(256);
    this.table[0] = IMU_MODEL & 0xff; this.table[1] = IMU_MODEL >> 8;
    this.table[6] = 7; this.table[7] = IMU_ID; this.table[8] = 3;
    this.counter = 0;
    this.rng = new Rng(seed);
    this.gyroNoise = noise ? 0.02 * Math.PI / 180 : 0;
    this.quatNoise = noise ? 0.02 * Math.PI / 180 : 0;
    this.bootSamples = 0;
    this.nextSample = 0;
    this.referenceYaw = null;
    this.half = new DataView(new ArrayBuffer(2));
  }
  get id() { return IMU_ID; }
  get baud() { return 1_000_000; }
  sample(t, trunkQuat, gyroTrunk, accelTrunk) {
    if (t + 1 / SFLP_HZ < this.nextSample) this.nextSample = t;
    if (t < this.nextSample) return;
    this.nextSample = t + 1 / SFLP_HZ;
    this.counter = (this.counter + 1) & 0xff;
    this.bootSamples++;
    if (this.referenceYaw === null) {
      const [w, x, y, z] = trunkQuat;
      const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
      this.referenceYaw = [Math.cos(-yaw / 2), 0, 0, Math.sin(-yaw / 2)];
    }
    const qTrunk = qmul(this.referenceYaw, trunkQuat);
    let qSensor = qmul(qTrunk, this.mount);
    const j = [1, this.rng.normal(0, this.quatNoise / 2), this.rng.normal(0, this.quatNoise / 2), this.rng.normal(0, this.quatNoise / 2)];
    const jn = Math.hypot(...j);
    qSensor = qmul(qSensor, j.map((v) => v / jn));
    if (qSensor[0] < 0) qSensor = qSensor.map((v) => -v);
    const gyro = qrot(qconj(this.mount), gyroTrunk).map((v) => v + this.rng.normal(0, this.gyroNoise));
    const accel = qrot(qconj(this.mount), accelTrunk);
    const block = new Uint8Array(BLOCK_LEN);
    for (let i = 0; i < 3; i++) block.set(i16(gyro[i] / GYRO_LSB), 2 * i);
    if (this.bootSamples > 3) for (let i = 0; i < 3; i++) { this.half.setFloat16(0, qSensor[1 + i], true); block[6 + 2 * i] = this.half.getUint8(0); block[7 + 2 * i] = this.half.getUint8(1); }
    for (let i = 0; i < 3; i++) block.set(i16(accel[i] / ACCEL_LSB), 12 + 2 * i);
    block[18] = this.counter;
    block[19] = this.bootSamples > 3 ? 1 : 0;
    this.table.set(block, BLOCK_ADDR);
  }
  read(addr, length) {
    if (addr + length > this.table.length) return [ERR_LIMIT, new Array(length).fill(0)];
    return [0, Array.from(this.table.subarray(addr, addr + length))];
  }
  write() { return ERR_ACCESS; }
  reboot() { this.bootSamples = 0; this.referenceYaw = null; this.table.fill(0, BLOCK_ADDR, BLOCK_ADDR + BLOCK_LEN); }
  errorByte(n = 0) { return n; }
}

// ── the body in MuJoCo (ducksim/world.py) ────────────────────────────────────────────────────────

export const JOINT_NAMES = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
  "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
  "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"];
export const JOINT_IDS = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14];
const KNEE_HOMING_OFFSET = { 13: -512, 23: -512 };
const HOME_POSE = [0.0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0.0, 0.0, 0.0, 0.0, 0.0873, 0.4579, 0.0049, -0.4530];
const HOME_TRUNK_Z = 0.125;
export const TIMESTEP = 0.005;
const FIT_KP_REGISTER = 200, FIT_MOTOR_VOLTS = 6;
const STALL_A = 1.47, R_WINDING = 5.0 / 1.47, THERMAL_R = 25.0, THERMAL_TAU = 240.0, AMBIENT_C = 25.0, IDLE_MA = 20.0;
const OCV = [[0.0, 6.0], [0.05, 6.6], [0.1, 6.9], [0.3, 7.3], [0.5, 7.5], [0.7, 7.8], [0.9, 8.1], [1.0, 8.3]];
const PACK_MAH = 2600.0, PACK_R = 0.10, BOARD_W = 3.0;
/** The charge USB-C on Pollen's power board: what its charger puts into the pack (A, constant
 *  current to the top of the curve), when `charger` is on. An assumption: 1 A is a common 2S rate. */
export const CHARGE_A = 1.0;

export function ocv(soc) {
  soc = Math.min(Math.max(soc, 0), 1);
  for (let i = 0; i + 1 < OCV.length; i++) {
    const [s0, v0] = OCV[i], [s1, v1] = OCV[i + 1];
    if (soc <= s1) return v0 + (v1 - v0) * (soc - s0) / (s1 - s0);
  }
  return OCV.at(-1)[1];
}

export class World {
  /** `mj`: the loaded MuJoCo module; `model`: the compiled world (an MjModel). */
  constructor(mj, model, { keyframe = "SIT", imuMount = "zero3", soc = 0.9, hold = true, world = "livingroom", imuNoise = true, charger = false } = {}) {
    this.mj = mj;
    this.model = model;
    this.data = new mj.MjData(model);
    this.worldName = world;
    this.charger = charger;
    const m = model, O = mj.mjtObj;
    this.nGain = m.actuator_gainprm.length / m.nu;
    this.nBias = m.actuator_biasprm.length / m.nu;
    this.servos = []; this.act = []; this.qadr = []; this.dadr = [];
    JOINT_NAMES.forEach((name, i) => {
      const a = mj.mj_name2id(m, O.mjOBJ_ACTUATOR.value, name);
      if (a < 0) throw new Error(`the model has no actuator ${name}`);
      const j = m.actuator_trnid[2 * a];
      this.act.push(a); this.qadr.push(m.jnt_qposadr[j]); this.dadr.push(m.jnt_dofadr[j]);
      this.servos.push(new Xl330(JOINT_IDS[i], name, KNEE_HOMING_OFFSET[JOINT_IDS[i]] ?? 0));
    });
    this.fitKp = this.act.map((a) => m.actuator_gainprm[a * this.nGain]);
    this.fitForce = this.act.map((a) => [m.actuator_forcerange[2 * a], m.actuator_forcerange[2 * a + 1]]);
    this.imu = new ImuBoard(imuMount, 0, imuNoise);
    this.devices = [this.imu, ...this.servos];
    const free = mj.mj_name2id(m, O.mjOBJ_JOINT.value, "trunk_base_freejoint");
    this.trunkQ = m.jnt_qposadr[free];
    this.trunkD = m.jnt_dofadr[free];
    this.trunkBody = m.jnt_bodyid[free];
    this.accelAdr = m.sensor_adr[mj.mj_name2id(m, O.mjOBJ_SENSOR.value, "imu_accel")];
    this.headCam = mj.mj_name2id(m, O.mjOBJ_CAMERA.value, "head_camera");
    this.soc = soc;
    this.volts = ocv(soc);
    this.packAmps = 0;
    this.held = hold;
    this.place(keyframe);
    this.syncRegisters();
  }

  get time() { return this.data.time; }

  place(keyframe = "HOME") {
    const { mj, model: m, data: d } = this;
    mj.mj_resetData(m, d);
    if (keyframe.toUpperCase() === "HOME") {
      d.qpos.set([0, 0, HOME_TRUNK_Z, 1, 0, 0, 0], this.trunkQ);
      this.qadr.forEach((adr, i) => { d.qpos[adr] = HOME_POSE[i]; });
    } else {
      const k = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY.value, keyframe.toUpperCase());
      if (k < 0) throw new Error(`no keyframe ${keyframe}`);
      mj.mj_resetDataKeyframe(m, d, k);
    }
    this.act.forEach((a, i) => { d.ctrl[a] = d.qpos[this.qadr[i]]; });
    mj.mj_forward(m, d);
    this.heldQpos = Float64Array.from(d.qpos);
  }

  step() {
    const { mj, model: m, data: d } = this;
    if (this.held && this.servos.some((s) => s.torque)) this.held = false;
    this.applyRegisters();
    mj.mj_step(m, d);
    if (this.held) { d.qpos.set(this.heldQpos); d.qvel.fill(0); mj.mj_forward(m, d); }
    this.electrics(TIMESTEP);
    this.syncRegisters();
  }

  applyRegisters() {
    const { model: m, data: d } = this;
    this.servos.forEach((s, i) => {
      const a = this.act[i];
      if (!s.torque) {
        m.actuator_gainprm[a * this.nGain] = 0;
        m.actuator_biasprm[a * this.nBias + 1] = 0;
        d.ctrl[a] = d.qpos[this.qadr[i]];
        return;
      }
      const kp = this.fitKp[i] * s.get("position_p_gain") / FIT_KP_REGISTER;
      m.actuator_gainprm[a * this.nGain] = kp;
      m.actuator_biasprm[a * this.nBias + 1] = -kp;
      const pwm = Math.min(s.get("goal_pwm"), s.get("pwm_limit")) / 885;
      const scale = pwm * this.volts / FIT_MOTOR_VOLTS;
      m.actuator_forcerange[2 * a] = this.fitForce[i][0] * scale;
      m.actuator_forcerange[2 * a + 1] = this.fitForce[i][1] * scale;
      d.ctrl[a] = s.goalToAngle();
    });
  }

  electrics(dt) {
    const d = this.data;
    let watts = BOARD_W;
    this.servos.forEach((s, i) => {
      const tau = s.torque ? d.actuator_force[this.act[i]] : 0;
      const amps = Math.abs(tau) / this.fitForce[i][1] * STALL_A;
      s.amps = amps;
      const copper = amps * amps * R_WINDING;
      const omega = d.qvel[this.dadr[i]];
      watts += copper + Math.max(0, tau * omega) + IDLE_MA / 1000 * this.volts;
      const target = AMBIENT_C + copper * THERMAL_R;
      s.temperature += (target - s.temperature) * dt / THERMAL_TAU;
      if (s.temperature > s.get("temperature_limit") && s.get("shutdown") & HW_OVERHEATING) {
        s.table[70] |= HW_OVERHEATING;
        s.set("torque_enable", 0);
      }
    });
    const vOc = ocv(this.soc);
    const disc = Math.max(0, vOc * vOc - 4 * PACK_R * watts);
    let amps = (vOc - Math.sqrt(disc)) / (2 * PACK_R);
    // the charger (an addition to world.py's model, off by default as there): its current in
    // until the pack is full, the load's out
    if (this.charger && this.soc < 1) amps -= CHARGE_A;
    this.packAmps = amps;
    this.soc = Math.min(1, Math.max(0, this.soc - amps * dt / 3600 / (PACK_MAH / 1000)));
    this.volts = Math.max(0, vOc - amps * PACK_R);
  }

  syncRegisters() {
    const d = this.data;
    this.servos.forEach((s, i) => {
      const q = d.qpos[this.qadr[i]], v = d.qvel[this.dadr[i]];
      s.set("present_position", s.shaftToPresent(q));
      s.set("present_velocity", pyRound(v / RAD_PER_SEC_PER_COUNT));
      const tau = d.actuator_force[this.act[i]];
      s.set("present_current", pyRound(Math.sign(tau) === -1 || Object.is(tau, -0) ? -s.amps * 1000 : s.amps * 1000));
      let pwm = 0;
      if (s.torque && this.volts > 0) pwm = Math.trunc(Math.max(-885, Math.min(885, (tau / Math.max(this.fitForce[i][1], 1e-6)) * 885)));
      s.set("present_pwm", pwm);
      s.set("present_input_voltage", pyRound(this.volts * 10));
      s.set("present_temperature", pyRound(s.temperature));
      s.set("moving", Math.abs(v) > 10 * RAD_PER_SEC_PER_COUNT ? 1 : 0);
      s.set("realtime_tick", Math.trunc(d.time * 1000) % 32768);
    });
    const tq = this.trunkQ, td = this.trunkD;
    const quat = [d.qpos[tq + 3], d.qpos[tq + 4], d.qpos[tq + 5], d.qpos[tq + 6]];
    const gyro = [d.qvel[td + 3], d.qvel[td + 4], d.qvel[td + 5]];
    let acc = [d.sensordata[this.accelAdr], d.sensordata[this.accelAdr + 1], d.sensordata[this.accelAdr + 2]];
    if (this.held) acc = gravityIn(quat, this.mj).map((g) => -9.81 * g);
    this.imu.sample(d.time, quat, gyro, acc);
  }

  /** A shove of `force` N on the trunk, in the world frame, for `seconds` of world time. */
  push(force, seconds = 0.1) {
    const b = this.trunkBody * 6;
    this.data.xfrc_applied.set(force, b);
    this.pushUntil = this.data.time + seconds;
  }

  truth() {
    const d = this.data, tq = this.trunkQ;
    const quat = Array.from(d.qpos.subarray(tq + 3, tq + 7));
    const joints = {}, torque = {}, temps = {};
    JOINT_NAMES.forEach((n, i) => { joints[n] = d.qpos[this.qadr[i]]; torque[n] = this.servos[i].torque; temps[n] = Math.round(this.servos[i].temperature * 10) / 10; });
    return { t: d.time, trunk: Array.from(d.qpos.subarray(tq, tq + 3)), quat, gravity: gravityIn(quat, this.mj), joints, torque,
      volts: this.volts, soc: this.soc, amps: this.packAmps, temps, held: this.held, charger: this.charger };
  }
}

// ── the clocked link (ducksim/transport.py ClockedLink) ─────────────────────────────────────────

/** The board's bursts, each stamped with its virtual time: the world is stepped to that time and
 *  the burst answered. The first burst anchors the board's clock to the world's; a jump of more
 *  than MAX_JUMP s (a reset board, a reset world) re-anchors instead of stepping. `after(t)` runs
 *  after each step to that time (the senses). */
export class Clocked {
  static MAX_JUMP = 10.0;
  constructor(bus, world, after = () => {}) {
    this.bus = bus; this.world = world; this.after = after;
    this.parser = new Parser();
    this.offset = null;
    this.exchanges = 0;
  }
  stepTo(t) {
    const w = this.world, target = t + this.offset;
    if (target - w.time > Clocked.MAX_JUMP) { this.offset = w.time - t; return; }
    while (w.time < target) {
      w.step();
      if (w.pushUntil !== undefined && w.time >= w.pushUntil) { w.data.xfrc_applied.fill(0, w.trunkBody * 6, w.trunkBody * 6 + 3); w.pushUntil = undefined; }
      this.after(w.time);
    }
  }
  /** One exchange: [busy ns (the answer's wire time), answer bytes]. */
  exchange(tNs, data) {
    const t = tNs / 1e9;
    if (this.offset === null) this.offset = this.world.time - t;
    this.stepTo(t);
    let out = [], busy = 0;
    for (const ins of this.parser.feed(data)) {
      const [reply, b] = this.bus.handle(ins);
      if (reply.length) out = out.concat(reply);
      busy += b;
    }
    this.exchanges++;
    return [Math.trunc(busy * 1e9), out];
  }
}

// ── the senses (ducksim/board.py HeadCamera, Mic) ───────────────────────────────────────────────

/** A camera-feed message (rk3588::camera_feed): 16-byte header, then the payload. */
export function feedMessage(magic, a, b, seq, payload) {
  const msg = new Uint8Array(16 + payload.length), v = new DataView(msg.buffer);
  for (let i = 0; i < 4; i++) msg[i] = magic.charCodeAt(i);
  v.setUint16(4, a, true); v.setUint16(6, b, true); v.setUint32(8, seq >>> 0, true); v.setUint32(12, payload.length, true);
  msg.set(payload, 16);
  return msg;
}

/** What the face board senses in the world, on the world's clock: the head's motion for its IMU
 *  (DKHI, 120 Hz), the time-of-flight depth (DKTF, 15 Hz, MuJoCo rays out of the face), the
 *  microphones (DKAF, 20 ms chunks: a noise floor, the speaker's echo, what the page sends). `send`
 *  takes each message for the board (sbc_duck_feed). */
export class Senses {
  static IMU_HZ = 120; static TOF_HZ = 15; static TOF_FOV_DEG = 45; static TOF_RANGE_M = 4;
  static MIC_RATE = 16000; static MIC_CHUNK_S = 0.02; static NOISE_RMS = 32; static ECHO_GAIN = 0.35; static MAX_QUEUE_S = 0.5;
  // the LSM6DSV16X's mount on the face board (board.py HEAD_IMU_MOUNT)
  static HEAD_IMU_MOUNT = [0.5, 0.5, -0.5, -0.5];
  constructor(world, send) {
    this.world = world; this.send = send;
    const mj = world.mj;
    this.vel = new mj.DoubleBuffer(6);
    this.quat = new mj.DoubleBuffer(4);
    this.geomid = new mj.IntBuffer(1);
    this.nextImu = 0; this.nextTof = 0; this.nextMic = 0;
    this.lastT = null; this.lastV = null; this.accelW = [0, 0, 0];
    this.tofFrames = 0; this.micSent = 0; this.micLevel = 0;
    this.rng = new Rng(1);
    this.echo = []; this.heard = []; this.heardTotal = 0;
    this.duckRoot = world.model.body_rootid[world.trunkBody];
  }
  /** After each physics step: whatever is due at world time `t`. */
  tick(t) {
    if (this.world.headCam < 0) return;
    if (t + 1 < this.nextImu) this.nextImu = this.nextTof = this.nextMic = t;   // the world was reset
    if (t >= this.nextImu) { this.nextImu = t + 1 / Senses.IMU_HZ; this.imu(t); }
    if (t >= this.nextTof) { this.nextTof = t + 1 / Senses.TOF_HZ; this.tof(); }
    if (t >= this.nextMic) { this.nextMic = t + Senses.MIC_CHUNK_S; this.mic(); }
  }
  #headAxes() {
    const d = this.world.data, c = d.cam_xmat.subarray(9 * this.world.headCam, 9 * this.world.headCam + 9);
    // head = column_stack((-c[:,2], -c[:,0], c[:,1])), row-major
    return [-c[2], -c[0], c[1], -c[5], -c[3], c[4], -c[8], -c[6], c[7]];
  }
  imu(t) {
    const { mj, model: m, data: d } = this.world;
    const head = this.#headAxes();
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_CAMERA.value, this.world.headCam, this.vel, 0);
    const vel = this.vel.GetView(), omegaW = [vel[0], vel[1], vel[2]], vWorld = [vel[3], vel[4], vel[5]];
    if (this.lastT !== null && t > this.lastT + 1e-4) this.accelW = vWorld.map((v, i) => (v - this.lastV[i]) / (t - this.lastT));
    if (this.lastT === null || t > this.lastT + 1e-4) { this.lastT = t; this.lastV = vWorld; }
    mj.mju_mat2Quat(this.quat, head);
    const q = Array.from(this.quat.GetView());
    const hT = (v) => [0, 1, 2].map((k) => head[k] * v[0] + head[3 + k] * v[1] + head[6 + k] * v[2]);   // head.T @ v
    const gyroH = hT(omegaW), forceH = hT([this.accelW[0], this.accelW[1], this.accelW[2] + 9.81]);
    const mount = Senses.HEAD_IMU_MOUNT;
    const body = new Float32Array([...qmul(q, mount), ...qrot(qconj(mount), gyroH), ...qrot(qconj(mount), forceH)]);
    this.send(feedMessage("DKHI", 10, 0, 0, new Uint8Array(body.buffer)));
  }
  /** The 64 zones the ToF reports, row-major from the top left (board.py depth_mm). */
  depthMm() {
    const { mj, model: m, data: d, headCam: cam } = this.world;
    const pos = Array.from(d.cam_xpos.subarray(3 * cam, 3 * cam + 3)), rot = d.cam_xmat.subarray(9 * cam, 9 * cam + 9);
    const half = Math.tan(Senses.TOF_FOV_DEG / 2 * Math.PI / 180), out = [];
    for (let row = 0; row < 8; row++) for (let col = 0; col < 8; col++) {
      const u = (col + 0.5) / 8 * 2 - 1, v = 1 - (row + 0.5) / 8 * 2;
      const r0 = [u * half, v * half, -1];
      let ray = [0, 1, 2].map((k) => rot[3 * k] * r0[0] + rot[3 * k + 1] * r0[1] + rot[3 * k + 2] * r0[2]);
      const n = Math.hypot(...ray); ray = ray.map((x) => x / n);
      let travelled = 0, start = pos.slice(), dist = -1;
      for (let k = 0; k < 8; k++) {
        const hit = mj.mj_ray(m, d, start, ray, null, true, -1, this.geomid, null);
        if (hit < 0) break;
        const g = this.geomid.GetView()[0];
        if (m.body_rootid[m.geom_bodyid[g]] !== this.duckRoot) { dist = travelled + hit; break; }
        travelled += hit + 1e-4;
        start = start.map((s, i) => s + ray[i] * (hit + 1e-4));
      }
      out.push(dist > 0 && dist <= Senses.TOF_RANGE_M ? Math.trunc(dist * 1000) : 0);
    }
    return out;
  }
  tof() {
    this.tofFrames++;
    const mm = new Uint16Array(this.depthMm());
    this.send(feedMessage("DKTF", 8, 8, this.tofFrames, new Uint8Array(mm.buffer)));
  }
  static #toRate(x, rate) {
    if (rate === Senses.MIC_RATE || !x.length) return x;
    const out = [], step = rate / Senses.MIC_RATE;
    for (let p = 0; p < x.length - 1; p += step) { const i = Math.floor(p), f = p - i; out.push(x[i] * (1 - f) + x[i + 1] * f); }
    return out;
  }
  #queue(q, x) { const all = q.concat(x), keep = Math.trunc(Senses.MIC_RATE * Senses.MAX_QUEUE_S); return all.length > keep ? all.slice(-keep) : all; }
  /** What the board's speaker played (s16 stereo at `rate`): it comes back into the microphones. */
  speaker(rate, samples) {
    const mono = []; for (let i = 0; i + 1 < samples.length; i += 2) mono.push((samples[i] + samples[i + 1]) / 2 * Senses.ECHO_GAIN);
    this.echo = this.#queue(this.echo, Senses.#toRate(mono, rate));
  }
  /** Sound at the microphones, mono at `rate` (the page's microphone). */
  hear(rate, samples) { this.heard = this.#queue(this.heard, Senses.#toRate(Array.from(samples), rate)); this.heardTotal += samples.length; }
  mic() {
    const n = Math.trunc(Senses.MIC_RATE * Senses.MIC_CHUNK_S), pcm = new Int16Array(n);
    let sq = 0;
    for (let i = 0; i < n; i++) {
      const x = this.rng.normal(0, Senses.NOISE_RMS) + (this.echo[i] ?? 0) + (this.heard[i] ?? 0);
      pcm[i] = Math.max(-32768, Math.min(32767, Math.round(x)));
      sq += x * x;
    }
    this.echo = this.echo.slice(n); this.heard = this.heard.slice(n);
    this.micLevel = 20 * Math.log10(Math.max(Math.sqrt(sq / n), 1) / 32768);
    this.micSent++;
    this.send(feedMessage("DKAF", Senses.MIC_RATE, 1, this.micSent, new Uint8Array(pcm.buffer)));
  }
}

// ── Pollen's UDP pad (ducksim/board.py NetPad) ──────────────────────────────────────────────────

/** A gamepad on Pollen's UDP pad protocol: the whole state, 28 bytes, 30 times a second (wall
 *  time: it is the visitor's hand). `send(bytes)` carries a packet to netpadd; `answer(bytes)`
 *  takes netpadd's replies (DKST, DKRB). Start stands the duck up, then toggles the policy; A sits
 *  and stands; Y, LB and RB are the excited, yes and no emotions; RT quacks; D-pad right picks
 *  head + move, tapped after the first answer. */
export class NetPad {
  static A = 1; static B = 2; static X = 4; static Y = 8; static LB = 16; static RB = 32; static START = 64; static RIGHT = 1 << 11;
  static BOUND = { excited: "Y", yes: "LB", no: "RB" };
  static HZ = 30; static VX_MAX = 0.4; static VYAW_MAX = 1.0; static HEAD_MAX = 0.6;
  constructor(send, now = () => performance.now() / 1000, console = null) {
    this.sendPacket = send; this.now = now; this.console = console;
    this.seq = Math.floor(Math.random() * 2 ** 32);
    this.sticks = [0, 0, 0, 0];
    this.driveUntil = 0; this.taps = []; this.verdict = 0; this.answered = -1e9; this.modeSet = false;
    this.health = {}; this.started = 0; this.rtUntil = 0; this.last = ""; this.nextAt = 0;
  }
  get connected() { return this.now() - this.answered < 2; }
  get driving() { const p = this.health.posture ?? {}; return this.connected && this.verdict === 1 && ![undefined, null, "off", "none"].includes(p.policy); }
  tap(button, frames = 5) { this.taps.push([button, frames]); }
  drive(vx, vyaw) {
    this.sticks[1] = Math.max(-1, Math.min(1, vx / NetPad.VX_MAX));
    this.sticks[0] = Math.max(-1, Math.min(1, -vyaw / NetPad.VYAW_MAX));
    this.driveUntil = this.now() + 0.25;
  }
  look(head) {
    this.sticks[3] = Math.max(-1, Math.min(1, -Number(head[1]) / NetPad.HEAD_MAX));
    this.sticks[2] = Math.max(-1, Math.min(1, -Number(head[2]) / NetPad.HEAD_MAX));
  }
  start() { this.started++; this.tap(NetPad.START); }
  sitOrStand() {
    if (this.started === 0) { this.start(); this.after(2.5, () => this.start()); }
    else this.tap(NetPad.A);
  }
  emotion(name) {
    if (name in NetPad.BOUND) this.tap(NetPad[NetPad.BOUND[name]]);
    else if (name === "quack") this.rtUntil = this.now() + 0.3;
    else if (this.console && /^[a-z0-9_]+$/.test(name)) this.console(`robotctl robot do ${name} >/dev/null 2>&1\r`);
  }
  after(s, fn) { (this.timers ??= []).push([this.now() + s, fn]); }
  packet() {
    const now = this.now();
    if (now > this.driveUntil) this.sticks[0] = this.sticks[1] = 0;
    let buttons = 0; const taps = [];
    for (const [b, n] of this.taps) { buttons |= b; if (n > 1) taps.push([b, n - 1]); }
    this.taps = taps;
    const axes = [...this.sticks.map((v) => Math.trunc(v * 32767)), 0, now < this.rtUntil ? 32767 : 0];
    this.seq = (this.seq + 1) % 2 ** 32;
    const p = new Uint8Array(28), v = new DataView(p.buffer);
    p.set([0x44, 0x4b, 0x50, 0x44], 0);   // DKPD
    v.setUint8(4, 1); v.setUint8(5, 0); v.setUint32(6, this.seq, true); v.setUint32(10, Math.trunc(now * 1000) % 2 ** 32, true);
    axes.forEach((a, i) => v.setInt16(14 + 2 * i, a, true));
    v.setUint16(26, buttons, true);
    return p;
  }
  /** Due at wall time: the next packet, and any timers. */
  poll() {
    const now = this.now();
    for (const t of (this.timers ?? []).filter(([at]) => at <= now)) t[1]();
    this.timers = (this.timers ?? []).filter(([at]) => at > now);
    if (now < this.nextAt) return;
    this.nextAt = Math.max(this.nextAt + 1 / NetPad.HZ, now - 1);
    this.sendPacket(this.packet());
  }
  answer(data) {
    const tag = String.fromCharCode(...data.subarray(0, 4));
    if (tag === "DKST" && data.length >= 24) {
      const was = this.connected;
      this.verdict = data[5];
      this.answered = this.now();
      if (!was) this.modeSet = false;
      if (!this.modeSet && this.verdict === 1) { this.modeSet = true; this.after(0.5, () => this.tap(NetPad.RIGHT)); }
    } else if (tag === "DKRB" && data.length > 5) {
      try { this.health = JSON.parse(new TextDecoder().decode(data.subarray(5))); } catch { return; }
      const h = this.health.health ?? {}, p = this.health.posture ?? {};
      const bits = [`policy ${p.policy ?? "?"}`];
      if (p.fallen) bits.push("fallen");
      if (p.picked_up) bits.push("picked up");
      const loop = h.control_loop ?? {};
      if (loop.hz != null) bits.push(`${loop.hz.toFixed(0)} Hz`);
      const batt = h.battery ?? {};
      if (batt.volts != null) bits.push(`${batt.volts.toFixed(2)} V`);
      if (this.health.refused) bits.push(`refused ${this.health.refused.method}: ${this.health.refused.reason}`);
      this.last = "netpadd · " + bits.join(" · ");
    }
  }
}

// ── what the page draws (ducksim/sim.py model_blob, frame) ──────────────────────────────────────

const PRIM_TYPES = { 6: "box", 5: "cylinder", 2: "sphere" };   // mjGEOM_BOX, CYLINDER, SPHERE

/** The page's /model.bin: a JSON header (meshes, visual geoms, the room's primitives) and the
 *  meshes' vertices and faces. `extra` joins the header (emotions, what the board offers). */
export function modelBlob(world, extra = {}) {
  const { mj, model: m, data: d } = world;
  const q = new mj.DoubleBuffer(4);
  const meshes = [], geoms = [], prims = [];
  const r = (x, n) => Math.round(x * 10 ** n) / 10 ** n;
  for (let g = 0; g < m.ngeom; g++) {
    const kind = PRIM_TYPES[m.geom_type[g]];
    if (!kind || m.geom_group[g] !== 1) continue;
    mj.mju_mat2Quat(q, Array.from(d.geom_xmat.subarray(9 * g, 9 * g + 9)));
    prims.push({ id: g, type: kind, size: Array.from(m.geom_size.subarray(3 * g, 3 * g + 3), (x) => r(x, 4)),
      rgba: Array.from(m.geom_rgba.subarray(4 * g, 4 * g + 4), (x) => r(x, 3)), pos: Array.from(d.geom_xpos.subarray(3 * g, 3 * g + 3), (x) => r(x, 4)),
      quat: Array.from(q.GetView(), (x) => r(x, 5)), loose: m.geom_bodyid[g] !== 0, name: mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) });
  }
  for (let g = 0; g < m.ngeom; g++) {
    if (m.geom_type[g] !== 7 || m.geom_group[g] !== 2) continue;   // mjGEOM_MESH, the visual group
    const mat = m.geom_matid[g];
    const rgba = mat >= 0 ? m.mat_rgba.subarray(4 * mat, 4 * mat + 4) : m.geom_rgba.subarray(4 * g, 4 * g + 4);
    geoms.push({ id: g, mesh: m.geom_dataid[g], rgba: Array.from(rgba, (x) => r(x, 3)) });
  }
  q.delete();
  let nv = 0, nf = 0;
  for (let k = 0; k < m.nmesh; k++) {
    meshes.push({ v: nv, nv: m.mesh_vertnum[k], f: nf, nf: m.mesh_facenum[k] });
    nv += m.mesh_vertnum[k]; nf += m.mesh_facenum[k];
  }
  const verts = new Float32Array(nv * 3), faces = new Uint32Array(nf * 3);
  for (let k = 0; k < m.nmesh; k++) {
    verts.set(m.mesh_vert.subarray(3 * m.mesh_vertadr[k], 3 * (m.mesh_vertadr[k] + m.mesh_vertnum[k])), 3 * meshes[k].v);
    faces.set(m.mesh_face.subarray(3 * m.mesh_faceadr[k], 3 * (m.mesh_faceadr[k] + m.mesh_facenum[k])), 3 * meshes[k].f);
  }
  let header = new TextEncoder().encode(JSON.stringify({ meshes, geoms, prims, nv, nf, world: world.worldName, head_camera: world.headCam >= 0, ...extra }));
  const pad = (-header.length) & 3;
  if (pad) { const h = new Uint8Array(header.length + pad).fill(32); h.set(header); header = h; }
  const out = new Uint8Array(4 + header.length + verts.byteLength + faces.byteLength);
  new DataView(out.buffer).setUint32(0, header.length, true);
  out.set(header, 4);
  out.set(new Uint8Array(verts.buffer), 4 + header.length);
  out.set(new Uint8Array(faces.buffer), 4 + header.length + verts.byteLength);
  return out;
}

/** One frame for the page: the drawn geoms' poses, the head camera's, and the truth panel's. */
export function frame(world, geomIds, bus, q) {
  const { mj, data: d } = world;
  const r = (x, n) => Math.round(x * 10 ** n) / 10 ** n;
  const pos = [], quat = [];
  for (const g of geomIds) {
    pos.push(Array.from(d.geom_xpos.subarray(3 * g, 3 * g + 3), (x) => r(x, 5)));
    mj.mju_mat2Quat(q, Array.from(d.geom_xmat.subarray(9 * g, 9 * g + 9)));
    quat.push(Array.from(q.GetView(), (x) => r(x, 5)));
  }
  let cam = null;
  if (world.headCam >= 0) {
    const c = world.headCam;
    mj.mju_mat2Quat(q, Array.from(d.cam_xmat.subarray(9 * c, 9 * c + 9)));
    cam = [Array.from(d.cam_xpos.subarray(3 * c, 3 * c + 3), (x) => r(x, 4)), Array.from(q.GetView(), (x) => r(x, 5))];
  }
  const truth = world.truth();
  truth.servos = world.servos.map((s) => ({ id: s.id, joint: s.joint, baud: s.baud, torque: s.torque, kp: s.get("position_p_gain"),
    goal_pwm: s.get("goal_pwm"), err: s.table[70], ma: s.get("present_current"), temp: s.get("present_temperature") }));
  const st = bus.stats, by = {};
  for (const [k, v] of Object.entries(st.byInstruction)) by[`0x${Number(k).toString(16).padStart(2, "0")}`] = v;
  truth.bus = { packets: st.packets, timeouts: st.timeouts, wire_ms: Math.round(st.wireS * 10000) / 10, baud: bus.baud, by_instruction: by };
  return { pos, quat, cam, truth };
}
