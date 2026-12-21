// duck-sim's pilot in JavaScript: the twin of ducksim/host.py (a bus master that does what robotd's
// DynamixelIo does, transaction for transaction) and ducksim/pilot.py (robotd's control loop,
// reduced to the gait, the seat and the emotions, flying Pollen's ONNX policies). For the browser
// duck that needs no OS image: the world (world.js) with this on its bus, in lockstep.
//
// The policies run in onnxruntime-web, the same runtime family as the Python pilot's onnxruntime;
// `ort` is passed in (the page's copy, or Node's).

import { packet, Parser, crc16, PING, READ, WRITE, REBOOT, SYNC_WRITE, FAST_SYNC_READ, BROADCAST, STATUS, qmul, qconj, qrot } from "./world.js";

export const JOINT_IDS = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14];
export const IMU_ID = 200;
export const HOME = [0.0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0.0, 0.0, 0.0, 0.0, 0.0873, 0.4579, 0.0049, -0.4530];
const MOUNT = [Math.sqrt(0.5), 0, Math.sqrt(0.5), 0];   // SflpDecoder::DEFAULT_MOUNT (the Zero 3W's)
const GYRO_LSB = 0.0175 * Math.PI / 180;
const EXPECTED = { 9: 0, 8: 3, 62: 255, 63: 52 };
const MOUTH = 9;
const LEG_AND_TRUNK = [...Array(15).keys()].filter((j) => j !== MOUTH);
const HEAD = new Set([5, 6, 7, 8]);
const MOUTH_CLOSED = -5.0 * Math.PI / 180, MOUTH_OPEN = 30.0 * Math.PI / 180, MOUTH_LEAD_S = 0.1;
export const GAIN = 200, DT = 0.02;

export class BusError extends Error {}
const le = (p, at, n, signed = false) => { let v = 0; for (let i = n - 1; i >= 0; i--) v = v * 256 + p[at + i]; return signed && v >= 2 ** (8 * n - 1) ? v - 2 ** (8 * n) : v; };
const bytes = (v, n) => { const out = []; let x = v < 0 ? v + 2 ** (8 * n) : v; for (let i = 0; i < n; i++) { out.push(x % 256); x = Math.floor(x / 256); } return out; };

// ── the bus master (host.py LoopbackHost: wired straight to a Bus in this process) ─────────────

export class LoopbackHost {
  constructor(bus) { this.bus = bus; this.buf = []; this.parser = new Parser(); }
  send(id, ins, params = []) {
    this.buf = [];
    for (const i of this.parser.feed(packet(id, ins, params))) { const [reply] = this.bus.handle(i); this.buf.push(...reply); }
  }
  readExact(n) {
    if (this.buf.length < n) { this.buf = []; throw new BusError("timeout"); }
    return this.buf.splice(0, n);
  }
  status() {
    const head = this.readExact(7);
    if (head[0] !== 0xff || head[1] !== 0xff || head[2] !== 0xfd || head[3] !== 0x00) throw new BusError("bad header");
    const all = [...head, ...this.readExact(le(head, 5, 2))];
    if (crc16(all, 0, 0, all.length - 2) !== le(all, all.length - 2, 2)) throw new BusError("status: checksum");
    return [all[4], all[8], all.slice(9, all.length - 2)];
  }
  ping(id) { this.send(id, PING); try { const [, , p] = this.status(); return [le(p, 0, 2), p[2]]; } catch { return null; } }
  read(id, addr, length) {
    this.send(id, READ, [...bytes(addr, 2), ...bytes(length, 2)]);
    const [, err, p] = this.status();
    if (err & 0x7f) throw new BusError(`read ${addr} on ${id}: error ${err & 0x7f}`);
    return p;
  }
  write(id, addr, data) { this.send(id, WRITE, [...bytes(addr, 2), ...data]); const [, err] = this.status(); return err & 0x7f; }
  reboot(id) { this.send(id, REBOOT); try { this.status(); } catch { /* none */ } }
  syncWrite(ids, addr, values) {
    const body = ids.flatMap((id, k) => [id, ...values[k]]);
    this.send(BROADCAST, SYNC_WRITE, [...bytes(addr, 2), ...bytes(values[0].length, 2), ...body]);
  }
  fastSyncRead(ids, addr, length) {
    this.send(BROADCAST, FAST_SYNC_READ, [...bytes(addr, 2), ...bytes(length, 2), ...ids]);
    const block = length + 4, data = this.readExact(8 + block * ids.length);
    if (data[4] !== BROADCAST || data[7] !== STATUS) throw new BusError("not a fast sync read status");
    return ids.map((id, i) => {
      const at = 8 + i * block, crcAt = at + 2 + length;
      if (le(data, crcAt, 2) !== crc16(data, 0, 0, crcAt)) throw new BusError("fast sync read: checksum");
      if (data[at + 1] !== id) throw new BusError(`fast sync read: id ${data[at + 1]} where ${id} was expected`);
      return data.slice(at + 2, crcAt);
    });
  }
}

const half = new DataView(new ArrayBuffer(2));
/** duck_control::imu::SflpDecoder::decode, without the median and the hold (host.py decode_imu). */
export function decodeImu(raw) {
  const gyroS = [0, 2, 4].map((i) => le(raw, i, 2, true) * GYRO_LSB);
  const [x, y, z] = [6, 8, 10].map((i) => { half.setUint8(0, raw[i]); half.setUint8(1, raw[i + 1]); return half.getFloat16(0, true); });
  const w = Math.sqrt(Math.max(0, 1 - x * x - y * y - z * z));
  let q = qmul([w, x, y, z], qconj(MOUNT));
  const n = Math.hypot(...q); q = q.map((v) => v / n);
  return { gyro: qrot(MOUNT, gyroS), quat: q, gravity: qrot(qconj(q), [0, 0, -1]), ready: x !== 0 || y !== 0 || z !== 0 };
}

/** robotd's startup, as duck_control::bus does it (host.py bring_up). */
export function bringUp(h, kp = GAIN, volts = 7.4) {
  const report = { missing: [], fixed: 0 };
  if (!h.ping(IMU_ID)) throw new BusError("the IMU board (id 200) does not answer");
  for (const i of JOINT_IDS) if (!h.ping(i)) report.missing.push(i);
  if (report.missing.length) return report;
  for (const i of JOINT_IDS) {
    for (const [addr, want] of Object.entries(EXPECTED)) if (h.read(i, Number(addr), 1)[0] !== want) { h.write(i, Number(addr), [want]); report.fixed++; }
    if (le(h.read(i, 38, 2), 0, 2) !== 1000) { h.write(i, 38, bytes(1000, 2)); report.fixed++; }
    const want = i === 13 || i === 23 ? -512 : 0;
    if (le(h.read(i, 20, 4), 0, 4, true) !== want) { h.write(i, 20, bytes(want, 4)); report.fixed++; }
  }
  for (const i of JOINT_IDS) for (const [addr, value] of [[84, kp], [82, 0], [80, 0]]) if (h.write(i, addr, bytes(value, 2))) throw new BusError(`gain write refused on ${i}`);
  const pwm = Math.min(885, Math.trunc(885 * 6.0 / volts));   // duck_control::goal_pwm_for
  h.syncWrite(JOINT_IDS, 100, JOINT_IDS.map(() => bytes(pwm, 2)));
  report.goalPwm = pwm;
  return report;
}

export function torque(h, on) {
  for (const i of JOINT_IDS) {
    if (on && h.read(i, 6, 1)[0] === 4) h.write(i, 67, [1]);   // V4's Impact Guard Enable, before every torque on
    h.write(i, 64, [on ? 1 : 0]);
  }
}

// ── the emotions (pilot.py Emotion: robotd's emotion.rs keyframes) ──────────────────────────────

const FIELDS = ["t", "neck", "head_pitch", "head_yaw", "head_roll", "body_z", "body_pitch", "mouth"];
export class Emotion {
  constructor(name, json) {
    const keys = json.keyframes;
    this.name = name;
    this.keys = keys.map((k) => Object.fromEntries(FIELDS.map((f) => [f, Number(k[f] ?? 0) || 0])));
    const sit = keys.filter((k) => k.skill === "sit").map((k) => k.t ?? 0);
    this.sitAt = sit.length ? sit[0] : null;
    this.duration = this.keys.at(-1).t;
  }
  #around(t) {
    const ts = this.keys.map((k) => k.t);
    let nxt = ts.findIndex((x) => x >= t); if (nxt < 0) nxt = ts.length;
    const b = this.keys[Math.min(nxt, ts.length - 1)], a = this.keys[Math.max(nxt - 1, 0)];
    const w = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    return [a, b, Math.min(Math.max(w, 0), 1)];
  }
  frameAt(t) {
    if (t > this.duration) return null;
    const [a, b, w] = this.#around(t), lerp = (f) => a[f] + (b[f] - a[f]) * w;
    const head = [lerp("neck"), lerp("head_pitch"), lerp("head_yaw"), lerp("head_roll")];
    const body = [lerp("body_z"), 0, lerp("body_pitch")];
    const [ma, mb, mw] = this.#around(t + MOUTH_LEAD_S);
    const mouth = Math.min(Math.max(ma.mouth + (mb.mouth - ma.mouth) * mw, 0), 1);
    return [head, body, mouth];
  }
}

const median3 = (a, b, c) => a.map((_, i) => [a[i], b[i], c[i]].sort((x, y) => x - y)[1]);

// ── the controller (pilot.py Brain) ─────────────────────────────────────────────────────────────

export class Brain {
  /** walk, sitstand: onnxruntime-web sessions of velstand and alpha_sitstand; emotions: name →
   *  keyframes JSON; now(): seconds (the intent's lapse runs on it). */
  constructor({ ort, walk, sitstand, emotions = {}, seated = true, now = () => performance.now() / 1000 }) {
    Object.assign(this, { ort, walk, sitstand, emotionBank: emotions, now });
    this.reset(seated);
    this.seedPending = seated;   // pilot.py: only a seated start seeds from the pose
    this.lastAction = new Float32Array(15);
    this.previous = null;
    this.twist = [0, 0, 0]; this.twistUntil = Infinity;
    this.head = [0, 0, 0, 0]; this.body = [0, 0, 0]; this.mouth = 0;
    this.emotionSeq = 0; this.lastEmotion = null;
    this.gyroHist = [[0, 0, 0], [0, 0, 0]]; this.gravHist = [[0, 0, -1], [0, 0, -1]];
  }
  seedFromPose(pos) {
    this.lastAction = Float32Array.from(pos, (p, j) => p - HOME[j]);
    this.lastAction[MOUTH] = MOUTH_CLOSED - HOME[MOUTH];
    this.previous = pos.slice();
  }
  sitToggle() {
    if (this.mode === "walk") { this.mode = "sit"; this.sitSettle = 2.0; this.autoRise = false; }
    else if (this.mode === "sit" && this.sitSettle <= 0) { this.mode = "rise"; this.riseLeft = 1.0; }
  }
  async step(gyro, gravity, pos, vel) {
    if (this.seedPending) { this.seedFromPose(pos); this.seedPending = false; }
    const g = median3(this.gyroHist[0], this.gyroHist[1], gyro), grav = median3(this.gravHist[0], this.gravHist[1], gravity);
    this.gyroHist = [this.gyroHist[1], gyro]; this.gravHist = [this.gravHist[1], gravity];
    if (this.mode === "sit" && this.autoRise && this.sitSettle <= 0) { this.mode = "rise"; this.riseLeft = 1.0; this.autoRise = false; }
    if (this.mode === "rise" && this.riseLeft <= 0) this.mode = "walk";
    if (this.now() > this.twistUntil) this.twist = [0, 0, 0];
    let twist = this.twist.slice(), head = this.head, body = this.body, mouth = this.mouth;
    if (this.emotion) {
      const frame = this.emotion.frameAt(this.emotionT), sitAt = this.emotion.sitAt;
      if (sitAt !== null && this.emotionT >= sitAt && this.mode === "walk") { this.mode = "sit"; this.sitSettle = 2.0; this.autoRise = false; }
      this.emotionT += DT;
      if (!frame) this.emotion = null;
      else { [head, body, mouth] = frame; twist = [0, 0, 0]; }
    }
    if (this.mode === "sit") twist = [1, 0, 0];
    else if (this.mode === "rise") twist = [0, 0, 0];
    if (this.mode !== "walk") { head = [0, 0, 0, 0]; body = [0, 0, 0]; }
    const command = [...twist, ...head, 0, 0, ...body, 0];
    const obs = Float32Array.from([...g, ...grav, ...LEG_AND_TRUNK.map((j) => pos[j] - HOME[j]), ...LEG_AND_TRUNK.map((j) => vel[j]),
      ...LEG_AND_TRUNK.map((j) => this.lastAction[j]), ...command]);
    const net = this.mode === "walk" ? this.walk : this.sitstand;
    const out = await net.run({ [net.inputNames[0]]: new this.ort.Tensor("float32", obs, [1, obs.length]) });
    const action = out[net.outputNames[0]].data;
    const scale = this.mode === "walk" ? 0.9 : 1.0;
    const targets = HOME.slice();
    LEG_AND_TRUNK.forEach((j, k) => { targets[j] += scale * action[k]; });
    targets[MOUTH] = MOUTH_CLOSED + mouth * (MOUTH_OPEN - MOUTH_CLOSED);
    this.lastAction = new Float32Array(15);
    LEG_AND_TRUNK.forEach((j, k) => { this.lastAction[j] = action[k]; });
    this.lastAction[MOUTH] = (MOUTH_CLOSED - HOME[MOUTH]) / scale;
    if (this.previous) for (let j = 0; j < 15; j++) {
      if (HEAD.has(j)) targets[j] = 0.5 * targets[j] + 0.5 * this.previous[j];
      else if (j !== MOUTH) targets[j] = 0.7 * targets[j] + 0.3 * this.previous[j];
    }
    this.previous = targets.slice();
    this.riseLeft -= DT;
    this.sitSettle = Math.max(0, this.sitSettle - DT);
    return [targets, this.mode];
  }
  reset(seated) {
    this.mode = seated ? "sit" : "walk"; this.sitSettle = seated ? 2.0 : 0; this.autoRise = seated;
    this.riseLeft = 0; this.seedPending = true; this.emotion = null; this.twist = [0, 0, 0];
  }
  play(name) {
    if (!(name in this.emotionBank) || this.mode !== "walk") return false;
    this.emotion = new Emotion(name, this.emotionBank[name]); this.emotionT = 0;
    this.emotionSeq++; this.lastEmotion = name;
    return true;
  }
  move(vx, vyaw) { this.twist = [vx, 0, vyaw]; this.twistUntil = this.now() + 0.5; }
}

// ── brain + bus (pilot.py Pilot), in lockstep with the world ────────────────────────────────────

export class Pilot {
  constructor(h, brain) { this.h = h; this.brain = brain; this.ticks = 0; this.overruns = 0; }
  bringUp() {
    const r = bringUp(this.h, GAIN);
    if (r.missing.length) throw new BusError(`missing servos ${r.missing}`);
    torque(this.h, true);   // robot.enable: torque on, the policy from the very first tick
    return r;
  }
  async tick() {
    const blocks = this.h.fastSyncRead([IMU_ID, ...JOINT_IDS], 124, 12);
    const imu = decodeImu(blocks[0]);
    const pos = blocks.slice(1).map((b) => 2 * Math.PI * le(b, 8, 4, true) / 4096 - Math.PI);
    const vel = blocks.slice(1).map((b) => le(b, 4, 4, true) * 0.229 * 2 * Math.PI / 60);
    const [targets, mode] = await this.brain.step(imu.gyro, imu.gravity, pos, vel);
    this.h.syncWrite(JOINT_IDS, 116, targets.map((t) => bytes(Math.trunc(4096 * (Math.PI + t) / (2 * Math.PI)), 4)));
    this.ticks++;
    return mode;
  }
  /** What the page's truth panel shows (sim.py frame(): truth.pilot). */
  state() {
    const b = this.brain;
    return { mode: b.mode, ticks: this.ticks, late: this.overruns, twist: b.twist.map((v) => Math.round(v * 100) / 100),
      emotion: b.emotion ? b.emotion.name : null, emotion_seq: b.emotionSeq, last_emotion: b.lastEmotion };
  }
}
