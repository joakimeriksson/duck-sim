// The browser duck, headless: what web/worker.js runs (duck-host.js: sbc-emu's WebAssembly build
// booting Pollen's microduck_yocto image, duck-sim's world in MuJoCo's WebAssembly build on its
// servo bus), run by Node, to time it and check it without a browser. Boots, waits for the setup,
// stands the duck up with the pad's Start, walks it, and checks robotd's own health.
//   node web/boot.mjs [seconds] [image.wic]
// SBC_EMU: the sbc-emu checkout (../sbc-emu); SBC_WASM: its WebAssembly build; ECHO=0 hides the
// console; WALK=0 only boots.
import fs from "node:fs";
import crypto from "node:crypto";
import { gunzipSync } from "node:zlib";
import loadMujoco from "@mujoco/mujoco";
import { DuckHost } from "./duck-host.js";

const ROOT = new URL("../", import.meta.url).pathname;
const SBC = process.env.SBC_EMU ?? ROOT + "../sbc-emu";
const secs = Number(process.argv[2] || 1800);
const image = process.argv[3] ?? fs.readdirSync(SBC + "/cache/microduck").filter((f) => f.endsWith(".wic")).map((f) => `${SBC}/cache/microduck/${f}`)[0];
if (!image) throw new Error("no Microduck .wic: give the image");
const wasmPath = process.env.SBC_WASM ?? SBC + "/target/wasm32-unknown-unknown/wasm/sbc_emu_wasm.wasm";
const echo = process.env.ECHO !== "0";

const mj = await loadMujoco();
mj.FS.writeFile("/world.mjb", gunzipSync(fs.readFileSync(ROOT + "web/assets/world.mjb.gz")));
const model = mj.MjModel.from_binary_path("/world.mjb", new mj.MjVFS());
const fd = fs.openSync(image, "r"), size = fs.fstatSync(fd).size;
let heard = 0;
const host = new DuckHost({
  mj, model, wasm: new WebAssembly.Module(fs.readFileSync(wasmPath)),
  readDisk: (off, view) => { const n = fs.readSync(fd, view, 0, view.length, off); if (n < view.length) view.fill(0, n); },
  sectors: size / 512, rand: (n) => crypto.randomBytes(n),
  on: { console: (b) => echo && process.stdout.write(b), speaker: (rate, pcm) => { heard += pcm.length / 2 / rate; },
    status: (t) => console.error(`\n[host] ${t}`), stopped: (w) => console.error(`\n[host] stopped: ${w}`) },
});
await host.boot();
console.error(`[host] ${image} (${(size / 1e9).toFixed(2)} GB), ${wasmPath}`);

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const t0 = performance.now(), el = () => (performance.now() - t0) / 1000;
const marks = [], mark = (what) => { const s = host.stats(); marks.push(`${what}: ${el().toFixed(1)} s wall, guest ${s.guest.toFixed(1)} s, world ${s.world.toFixed(2)} s`); console.error(`\n[host] ${marks.at(-1)}`); };
const trunk = () => host.world.truth().trunk;
// the script, once the setup has run: [wall seconds after it, what to do]
let plan = null, setupAt = 0, standZ = 0, walkFrom = null, speed = null, lastLog = 0;
const health = [];
while (el() < secs) {
  const r = host.run(50);
  if (r.stopped) break;
  if (r.wait) { await sleep(r.wait); host.wake(); }
  if (el() - lastLog > 15) {
    lastLog = el();
    const s = host.stats(), t = host.world.truth();
    console.error(`\n[host] ${el().toFixed(0)} s: ${s.mips.toFixed(0)} MIPS, guest ${s.guest.toFixed(1)} s, world ${s.world.toFixed(2)} s, bus ${s.exchanges}, trunk z ${t.trunk[2].toFixed(3)}, ${t.volts.toFixed(2)} V, ${host.pad.last || "pad: no answer yet"}, JIT ${s.jit.active ? "on" : "OFF"}: ${s.jit.blocks} blocks, ${s.jit.compiles} modules in ${(s.jit.ms / 1000).toFixed(1)} s, ${s.jit.resets} resets`);
  }
  if (host.setup === "done" && !plan) {
    mark("setup done");
    if (process.env.WALK === "0") break;
    setupAt = el();
    // world time is what counts (the duck's 50 Hz), so wait on it, not on the wall
    plan = [
      [() => true, () => { mark("Start: stand up"); host.pad.sitOrStand(); }],
      [() => host.pad.driving && host.world.time > 0, () => { mark("policy on"); }],
      [(w0) => host.world.time > w0 + 6, () => { standZ = trunk()[2]; mark(`standing, trunk z ${standZ.toFixed(3)}`); walkFrom = [trunk(), host.world.time, el()]; }],
      [(w0) => { host.pad.drive(0.3, 0); return host.world.time > w0 + 6; }, () => {
        const [p, w, e] = walkFrom, q = trunk();
        const moved = Math.hypot(q[0] - p[0], q[1] - p[1]);
        speed = (host.world.time - w) / (el() - e);
        mark(`walked ${moved.toFixed(2)} m in ${(host.world.time - w).toFixed(1)} s of world time (${speed.toFixed(2)}x real time)`);
        host.type("robotctl health 2>&1 | head -12; echo HEALTH_$((40+2))\r");
      }],
      [() => /HEALTH_42/.test(host.shell), () => { health.push(host.shell.slice(host.shell.lastIndexOf("robotctl health"))); mark("health read"); }],
    ];
    plan.w0 = host.world.time;
  }
  if (plan && plan.length) {
    const [when, then] = plan[0];
    if (when(plan.w0)) { then(); plan.shift(); plan.w0 = host.world.time; }
    if (!plan.length) break;
  }
}
const s = host.stats();
console.log(`\n--- ${plan && !plan.length ? "PASS" : "INCOMPLETE"}: wall ${el().toFixed(1)} s, ${s.mips.toFixed(0)} MIPS, guest ${s.guest.toFixed(1)} s, world ${s.world.toFixed(2)} s, ${s.exchanges} bus exchanges, disk ${s.disk.reads} reads ${(s.disk.bytes / 1e6).toFixed(0)} MB, speaker ${heard.toFixed(1)} s`);
for (const m of marks) console.log("  " + m);
if (health.length) console.log(health[0]);
console.log(host.report());
console.log("bus", JSON.stringify(host.bus.stats));
process.exit(plan && !plan.length ? 0 : 1);
