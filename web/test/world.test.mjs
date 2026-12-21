// The JavaScript world against Python's: the same bus session (scripts/web-assets.py --reference)
// must give the same answers, byte for byte, and end in the same pose.
//   uv run python scripts/web-assets.py --reference && (cd web && npm test)
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync, existsSync } from "node:fs";
import { gunzipSync } from "node:zlib";
import loadMujoco from "@mujoco/mujoco";
import { World, Bus, Parser, Clocked, Senses, NetPad, crc16, packet, modelBlob, pyRound } from "../world.js";

const ROOT = new URL("../../", import.meta.url).pathname;
const MJB = ROOT + "web/assets/world.mjb.gz", REF = ROOT + "run/web-ref.json";
const ready = existsSync(MJB) && existsSync(REF);
const hex = (b) => Buffer.from(b).toString("hex");

let mj, model;
async function load() {
  if (model) return;
  mj = await loadMujoco();
  mj.FS.writeFile("/world.mjb", gunzipSync(readFileSync(MJB)));
  model = mj.MjModel.from_binary_path("/world.mjb", new mj.MjVFS());
}

test("protocol 2.0: CRC and packets as ROBOTIS's examples", () => {
  // ROBOTIS e-manual, protocol 2.0: a PING to ID 1 is FF FF FD 00 01 03 00 01 19 4E
  assert.equal(hex(packet(1, 1)), "fffffd00010300011" + "94e");
  assert.equal(crc16([0xff, 0xff, 0xfd, 0x00, 0x01, 0x03, 0x00, 0x01]), 0x4e19);
  const p = new Parser();
  assert.deepEqual(p.feed([0x00, 0x13, ...packet(1, 1), ...packet(2, 1).slice(0, 5)]).map((x) => x.id), [1]);
  assert.deepEqual(p.feed(packet(2, 1).slice(5)).map((x) => x.id), [2]);
});

test("rounding: half to even, as Python's round()", () => {
  assert.deepEqual([0.5, 1.5, 2.5, -0.5, -1.5, -2.5, 2.4, -2.6].map(pyRound), [0, 2, 2, 0, -2, -2, 2, -3]);
});

test("the world answers the reference session as Python's does", { skip: !ready && "run scripts/web-assets.py --reference" }, async () => {
  await load();
  const ref = JSON.parse(readFileSync(REF, "utf8"));
  const w = new World(mj, model, { keyframe: "SIT", imuMount: "beta", imuNoise: false });
  const bus = new Bus(w.devices), parser = new Parser();
  let first = -1;
  ref.rows.forEach((row, i) => {
    while (w.time < row.t) w.step();
    let out = [], busy = 0;
    for (const ins of parser.feed(Buffer.from(row.send, "hex"))) { const [r, b] = bus.handle(ins); out = out.concat(r); busy += b; }
    if (first < 0 && (hex(out) !== row.answer || Math.trunc(busy * 1e9) !== row.busy_ns)) first = i;
  });
  if (first >= 0) {
    const row = ref.rows[first];
    assert.fail(`burst ${first} at t=${row.t} differs:\n  python ${row.answer}\n  js     (see above)`);
  }
  assert.equal(w.time, ref.time);
  const dq = Math.max(...Array.from(w.data.qpos, (q, i) => Math.abs(q - ref.qpos[i])));
  // MuJoCo's WebAssembly build rounds differently from the native one in the last bits (4e-16 over
  // 200 steps with no duck-sim code involved): the bytes on the bus are what must be equal
  assert.ok(dq < 1e-12, `qpos differs by ${dq}`);
  assert.ok(Math.abs(w.volts - ref.volts) < 1e-12);
  w.servos.forEach((s, i) => assert.ok(Math.abs(s.temperature - ref.temps[i]) < 1e-12));
  w.data.delete();
});

test("the clocked link steps the world to the board's time and re-anchors on a jump", { skip: !ready }, async () => {
  await load();
  const w = new World(mj, model, { imuMount: "beta" });
  const c = new Clocked(new Bus(w.devices), w);
  const [busy, ans] = c.exchange(5e9, packet(10, 1));   // the first burst anchors: no step
  assert.equal(w.time, 0);
  assert.ok(ans.length === 14 && busy > 0);
  c.exchange(5.1e9, []);
  assert.ok(Math.abs(w.time - 0.1) < 0.0051, `stepped to ${w.time}`);
  c.exchange(500e9, []);   // a reset board: re-anchored, not 495 s of stepping
  assert.ok(w.time < 0.2);
  w.data.delete();
});

test("the senses: the head IMU feels 1 g up, the ToF sees the room, the mics hear the floor", { skip: !ready }, async () => {
  await load();
  const w = new World(mj, model, { imuMount: "beta" });
  const sent = [];
  const s = new Senses(w, (m) => sent.push(m));
  for (let k = 0; k < 40; k++) { w.step(); s.tick(w.time); }
  const tag = (m) => String.fromCharCode(...m.subarray(0, 4));
  const imu = sent.filter((m) => tag(m) === "DKHI"), tof = sent.filter((m) => tag(m) === "DKTF"), mic = sent.filter((m) => tag(m) === "DKAF");
  assert.ok(imu.length >= 20 && tof.length >= 2 && mic.length >= 8, `${imu.length} imu, ${tof.length} tof, ${mic.length} mic`);
  const f = new Float32Array(imu.at(-1).slice(16).buffer);
  const g = Math.hypot(f[7], f[8], f[9]);
  assert.ok(Math.abs(g - 9.81) < 0.3, `head accel |a| = ${g}`);
  const mm = new Uint16Array(tof.at(-1).slice(16).buffer);
  assert.ok(mm.some((x) => x > 0), "the ToF saw something");
  assert.ok(s.micLevel > -70 && s.micLevel < -50, `mic floor ${s.micLevel} dBFS`);
  w.data.delete();
});

test("the page's model and the pad's packets", { skip: !ready }, async () => {
  await load();
  const w = new World(mj, model, { imuMount: "beta" });
  const blob = modelBlob(w, { emotions: ["yes"] });
  const n = new DataView(blob.buffer).getUint32(0, true), head = JSON.parse(new TextDecoder().decode(blob.subarray(4, 4 + n)));
  assert.equal(blob.length, 4 + n + head.nv * 12 + head.nf * 12);
  assert.ok(head.geoms.length > 20 && head.prims.length > 10, `${head.geoms.length} geoms, ${head.prims.length} prims`);
  const out = [];
  let now = 100;
  const pad = new NetPad((p) => out.push(p), () => now);
  pad.drive(0.4, 0); pad.poll();
  assert.equal(out.length, 1);
  const v = new DataView(out[0].buffer);
  assert.equal(String.fromCharCode(...out[0].subarray(0, 4)), "DKPD");
  assert.equal(out[0].length, 28);
  assert.equal(v.getInt16(16, true), 32767);   // left stick up: full speed ahead
  w.data.delete();
});
