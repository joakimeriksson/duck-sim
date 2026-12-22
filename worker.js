// The browser duck's engine room, off the page's thread: MuJoCo's WebAssembly build with duck-sim's
// world (world.js), and one of two minds on its servo bus:
//  - mode "pilot": duck-sim's pilot (pilot.js) flying Pollen's ONNX policies in onnxruntime-web,
//    in lockstep with the world at real time: the duck stands up at once, no image needed;
//  - mode "os": sbc-emu's WebAssembly build booting Pollen's microduck_yocto image unmodified, once
//    the visitor gives it, with the world on its servo bus the clocked way (duck-host.js).
// The page (shim.js) talks to it in messages:
//  in:  {type:'init', mode}, {type:'boot', url | file, ramMb, jit}, {type:'post', path, body},
//       {type:'console', bytes}, {type:'picture', w, h, rgb}, {type:'mic', rate, samples}
//  out: {type:'model', blob}, {type:'frame', f}, {type:'console', bytes}, {type:'speaker', rate, pcm},
//       {type:'status', text, phase}, {type:'stats', stats}, {type:'error', text}
import loadMujoco from "./mujoco/mujoco.js";
import { World, Bus, frame, modelBlob } from "./world.js";

const status = (text, phase = "info") => postMessage({ type: "status", text, phase });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const ch = new MessageChannel();
const yieldNow = () => new Promise((r) => { ch.port1.onmessage = () => r(); ch.port2.postMessage(0); });

let mode = "pilot", mj, model, meta, world, bus, geomIds = [], q;
let host = null;    // os: the emulated board (DuckHost)
let pilot = null;   // pilot: the policies' pilot (Pilot)

async function fetchBytes(url, label) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  const total = Number(r.headers.get("Content-Length")) || 0, parts = [];
  let got = 0, shown = 0;
  for (const rd = r.body.getReader(); ;) {
    const { done, value } = await rd.read();
    if (done) break;
    parts.push(value); got += value.length;
    if (total && performance.now() - shown > 250) { shown = performance.now(); status(`${label}: ${(got / 1e6).toFixed(0)} of ${(total / 1e6).toFixed(0)} MB`, "download"); }
  }
  return new Blob(parts);
}

// ---- the world, at once: the page shows the duck seated in the living room
async function loadWorld() {
  status("loading MuJoCo (WebAssembly)…");
  mj = await loadMujoco();
  meta = await (await fetch("assets/world.json")).json();
  const gz = await fetchBytes("assets/world.mjb.gz", "the living room and the duck (MuJoCo model)");
  status("unpacking the model…");
  const mjb = new Uint8Array(await new Response(gz.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer());
  mj.FS.writeFile("/world.mjb", mjb);
  model = mj.MjModel.from_binary_path("/world.mjb", new mj.MjVFS());
  q = new mj.DoubleBuffer(4);
  // the IMU board's mount: the Microduck's face board ("beta") for Pollen's image; the Zero 3W's,
  // which the pilot's decoder assumes (SflpDecoder::DEFAULT_MOUNT), for the pilot
  world = new World(mj, model, { keyframe: "SIT", imuMount: mode === "os" ? "beta" : "zero3", charger: true });
  bus = new Bus(world.devices);
  const extra = mode === "os"
    ? { emotions: meta.emotions, console: true, nfc: true, mic: true, remote: true, speaker: true,
        board: "Microduck (emulated RK3566, WebAssembly) · microduck OS debug shell, ttyS3 · robotd drives the bus on ttyS2 · the page is a gamepad on netpadd over USB-C · Wi-Fi joins duck-sim" }
    : { emotions: meta.emotions };
  const blob = modelBlob(world, extra);
  const n = new DataView(blob.buffer).getUint32(0, true), head = JSON.parse(new TextDecoder().decode(blob.subarray(4, 4 + n)));
  geomIds = [...head.geoms.map((g) => g.id), ...head.prims.filter((p) => p.loose).map((p) => p.id)];
  postMessage({ type: "model", blob }, [blob.buffer]);
}

// ---- mode "pilot": Pollen's policies, flown by duck-sim's pilot, at real time
async function startPilot() {
  status("loading Pollen's policies (onnxruntime-web)…");
  const ort = await import("./ort/ort.wasm.min.mjs");
  ort.env.wasm.numThreads = 1;
  ort.env.wasm.wasmPaths = new URL("ort/", import.meta.url).href;
  const { LoopbackHost, Brain, Pilot } = await import("./pilot.js");
  const session = async (name) => ort.InferenceSession.create(new Uint8Array(await (await fetchBytes(`assets/policies/${name}.onnx`, `the ${name} policy`)).arrayBuffer()));
  const [walk, sitstand] = [await session("velstand"), await session("alpha_sitstand")];
  const emotions = {};
  await Promise.all(meta.emotions.map(async (e) => { emotions[e] = await (await fetch(`assets/emotions/${e}.json`)).json(); }));
  const brain = new Brain({ ort, walk, sitstand, emotions, seated: true, now: () => world.time });
  pilot = new Pilot(new LoopbackHost(bus), brain);
  pilot.bringUp();
  status("Pollen's policies are flying the duck: Space sits and stands, WASD walks, IJKL looks, 1–9 play emotions", "pilot");
  // lockstep at real time: a 50 Hz tick, then four 5 ms physics steps, run up to the wall clock on
  // each beat: the page's animation frames (shim.js), whose messages wake this thread on time where
  // its own timers may not (on a busy Mac a worker's 20 ms timeout fired up to 190 ms late), and a
  // slow timer for when the page is hidden. A slow stretch is dropped, not caught up (the duck
  // would race).
  pace = { t0: performance.now(), w0: world.time, lastFrame: 0, busy: false };
  setInterval(beat, 100);
}

let pace = null;
async function beat() {
  if (!pace || pace.busy) return;
  pace.busy = true;
  try {
    let due = pace.w0 + (performance.now() - pace.t0) / 1000;
    if (world.time < pace.w0 || due - world.time > 0.1) {   // a reset, or a slow stretch: count it, re-anchor
      if (world.time >= pace.w0) pilot.overruns++;
      pace.t0 = performance.now(); pace.w0 = world.time; due = pace.w0 + 0.02;
    }
    while (world.time < due) {
      const a = performance.now();
      await pilot.tick();
      const b = performance.now();
      for (let i = 0; i < 4; i++) world.step();
      timing.tick += b - a; timing.steps += performance.now() - b; timing.n++;
      if (world.pushUntil !== undefined && world.time >= world.pushUntil) { world.data.xfrc_applied.fill(0, world.trunkBody * 6, world.trunkBody * 6 + 3); world.pushUntil = undefined; }
    }
    const now = performance.now();
    if (now - pace.lastFrame > 33) { pace.lastFrame = now; sendFrame(); }
  } finally { pace.busy = false; }
}
// where the pilot's time goes (ms, per tick since the last frame): the page's truth.timing
const timing = { tick: 0, steps: 0, n: 0 };

// ---- mode "os": the eMMC image, read lazily: from the server in 1 MiB ranges (synchronous
// requests, which a worker may make), or from a file the visitor chose (FileReaderSync)
const CHUNK = 1 << 20, KEEP = 512;
function chunkReader(get) {
  const cache = new Map();
  return (off, view) => {
    let at = 0;
    while (at < view.length) {
      const i = Math.floor((off + at) / CHUNK), within = off + at - i * CHUNK, n = Math.min(view.length - at, CHUNK - within);
      let c = cache.get(i);
      if (c) { cache.delete(i); cache.set(i, c); }
      else { c = get(i); cache.set(i, c); if (cache.size > KEEP) cache.delete(cache.keys().next().value); }
      const part = c.subarray(within, within + n);
      view.set(part, at);
      if (part.length < n) view.fill(0, at + part.length, at + n);
      at += n;
    }
  };
}
function urlDisk(url) {
  const head = new XMLHttpRequest();
  head.open("HEAD", url, false); head.send();
  if (head.status !== 200) throw new Error(`the image at ${url}: ${head.status}`);
  const size = Number(head.getResponseHeader("Content-Length"));
  if (!size) throw new Error(`the image at ${url} has no length`);
  return { size, read: chunkReader((i) => {
    const x = new XMLHttpRequest();
    x.open("GET", url, false); x.responseType = "arraybuffer";
    x.setRequestHeader("Range", `bytes=${i * CHUNK}-${Math.min(size, (i + 1) * CHUNK) - 1}`);
    x.send();
    if (x.status !== 206 && !(x.status === 200 && size <= CHUNK)) throw new Error(`reading the image: ${x.status} (the server must answer range requests)`);
    return new Uint8Array(x.response);
  }) };
}
function fileDisk(file) {
  const fr = new FileReaderSync();
  return { size: file.size, read: chunkReader((i) => new Uint8Array(fr.readAsArrayBuffer(file.slice(i * CHUNK, (i + 1) * CHUNK)))) };
}

let consoleOut = [], speakerOut = [];
async function boot({ url, file, ramMb = 1024, jit = true }) {
  if (host) return;
  await worldReady;   // a boot asked for at once (?image=) waits for the world
  const disk = file ? fileDisk(file) : urlDisk(url);
  status(`the image: ${(disk.size / 1e9).toFixed(2)} GB, read as the board asks for it`);
  const wasm = await WebAssembly.compile(await (await fetchBytes("sbc-emu.wasm", "the emulator (sbc-emu, WebAssembly)")).arrayBuffer());
  const { DuckHost } = await import("./duck-host.js");
  world.data.delete();
  host = new DuckHost({ mj, model, wasm, readDisk: disk.read, sectors: disk.size / 512, ramMb, jit,
    rand: (n) => crypto.getRandomValues(new Uint8Array(n)),
    on: { console: (b) => consoleOut.push(b), speaker: (rate, pcm) => speakerOut.push([rate, pcm]),
      status: (t) => status(t, "board"), stopped: (w) => status(`the board stopped: ${w}`, "stopped") } });
  world = host.world; bus = host.bus;
  await host.boot();
  status("booting Pollen's microduck OS on the emulated RK3566…", "boot");
  runBoard();
}

let lastFrame = 0, lastStats = 0;
const marks = { linux: false, systemd: false, robotd: false };
function flush() {
  if (consoleOut.length) {
    const n = consoleOut.reduce((s, b) => s + b.length, 0), all = new Uint8Array(n);
    let o = 0; for (const b of consoleOut) { all.set(b, o); o += b.length; }
    consoleOut = [];
    postMessage({ type: "console", bytes: all }, [all.buffer]);
    if (!marks.linux && host.shell.includes("Booting Linux")) { marks.linux = true; status("Linux is starting (Rockchip's 6.1 kernel)", "boot"); }
    if (!marks.systemd && /systemd\[1\]|Welcome to/.test(host.shell)) { marks.systemd = true; status("systemd is starting Pollen's services (robotd, mediad, btd, …): several minutes in WebAssembly", "boot"); }
  }
  if (!marks.robotd && host.pad.connected) { marks.robotd = true; status("robotd answers the pad: Space stands the duck up, WASD walks, IJKL looks, 1–9 play emotions, ` opens the console", "ready"); }
  for (const [rate, pcm] of speakerOut.splice(0)) postMessage({ type: "speaker", rate, pcm }, [pcm.buffer]);
  const now = performance.now();
  if (now - lastFrame > 33) { lastFrame = now; sendFrame(); }
  if (now - lastStats > 1000) { lastStats = now; postMessage({ type: "stats", stats: host.stats() }); }
}
function sendFrame() {
  if (!world) return;
  const f = host ? host.frame(geomIds) : frame(world, geomIds, bus, q);
  if (pilot) {
    f.truth.pilot = pilot.state();
    f.truth.timing = { tick_ms: +(timing.tick / Math.max(timing.n, 1)).toFixed(2), steps_ms: +(timing.steps / Math.max(timing.n, 1)).toFixed(2), ticks: timing.n };
    Object.assign(timing, { tick: 0, steps: 0, n: 0 });
  }
  postMessage({ type: "frame", f });
}
async function runBoard() {
  for (;;) {
    const r = host.run(25);
    flush();
    if (r.stopped) { sendFrame(); return; }
    if (r.wait) { await sleep(r.wait); host.wake(); }
    else await yieldNow();
  }
}
// before anything drives it: the world as it is, a few times a second
setInterval(() => { if (!host && !pilot) sendFrame(); }, 250);

// ---- what the page asks for (sim.py's POST endpoints)
function post(path, body) {
  const req = typeof body === "string" && body ? JSON.parse(body) : {};
  const w = world, b = pilot?.brain, pad = host?.pad;
  if (path === "/push") w.push(req.force ?? [0, 1.5, 0], 0.1);
  else if (path === "/reset") {
    const kf = req.keyframe ?? "SIT";
    w.place(kf); w.held = true;
    b?.reset(kf.toUpperCase() === "SIT");
  } else if (b) {
    if (path === "/cmd") b.move(Number(req.vx ?? 0), Number(req.vyaw ?? 0));
    else if (path === "/sit") b.sitToggle();
    else if (path === "/head") b.head = (req.head ?? [0, 0, 0, 0]).slice(0, 4).map((v) => Math.min(0.6, Math.max(-0.6, Number(v) || 0)));
    else if (path === "/do") b.play(String(req.name ?? ""));
  } else if (pad) {
    if (path === "/cmd") pad.drive(Number(req.vx ?? 0), Number(req.vyaw ?? 0));
    else if (path === "/sit") pad.sitOrStand();
    else if (path === "/head") pad.look(req.head ?? [0, 0, 0, 0]);
    else if (path === "/do") pad.emotion(String(req.name ?? ""));
    else if (path === "/start") pad.start();
    else if (path === "/nfc") host.nfc(Number(req.antenna ?? 1), String(req.text ?? "").slice(0, 200));
    else if (path === "/button/down" || path === "/button/up") { host.buttonHeld = path.endsWith("down"); host.button(host.buttonHeld); }
  }
}

let worldReady = null;
onmessage = (e) => {
  const m = e.data;
  try {
    if (m.type === "init") {
      mode = m.mode === "os" ? "os" : "pilot";
      worldReady = loadWorld();
      worldReady.then(() => mode === "pilot" ? startPilot() : status("the world is ready: give the duck its OS image to boot", "world"))
        .catch((err) => postMessage({ type: "error", text: `${err.message ?? err}` }));
    } else if (m.type === "boot") boot(m).catch((err) => postMessage({ type: "error", text: String(err.message ?? err) }));
    else if (m.type === "beat") beat();
    else if (m.type === "post") post(m.path, m.body);
    else if (m.type === "console") host?.type(m.bytes);
    else if (m.type === "picture") host?.picture(m.w, m.h, m.rgb);
    else if (m.type === "mic") host?.hear(m.rate, m.samples);
  } catch (err) { postMessage({ type: "error", text: String(err.message ?? err) }); }
};
