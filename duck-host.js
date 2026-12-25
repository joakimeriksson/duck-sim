// The emulated Microduck and its world in one JavaScript process: sbc-emu's WebAssembly build
// boots Pollen's microduck_yocto image unmodified (its eMMC read a few sectors at a time through
// `readDisk`), and duck-sim's world (world.js) answers its servo bus, the clocked way: every burst
// the board's UART3 sends carries its virtual time, the world steps to that time and answers, so
// the world runs on the board's clock however fast or slow the emulator goes. The face board's
// senses go back as camera-feed messages; the page's keys go in as Pollen's UDP pad, from a PC on
// the USB-C link, to netpadd.
//
// Shared by the browser worker (worker.js) and Node (boot.mjs). The host owns the loop: call
// `run(ms)` again and again; it returns what to wait for.

import { World, Bus, Clocked, Senses, NetPad, feedMessage, modelBlob, frame } from "./world.js";

export const BUS = 1, USB = 2, WIFI = 4, AUDIO = 8;
/** Added to the image's command line: a root shell on the console (ttyS3), in place of its login. */
export const APPEND = "systemd.debug_shell=ttyS3 systemd.mask=serial-getty@ttyS3.service";
/** The access point sbc-emu puts in range (wasm/src/microduck.rs WIFI_SPEC). */
export const WIFI_SSID = "duck-sim", WIFI_PSK = "quackquack";
const NETPADD = 4210, PAD_PORT = 40210;
const SLICE = 2_000_000;   // instructions per sbc_run: about 2 ms of the board's time
const HISTORY = 256 * 1024;   // console bytes kept for a page that connects late

/** What is typed into the debug shell once it is up: scripts/microduck-setup.txt, the page's way.
 *  Pollen's UDP pad on (netpadd), and the Wi-Fi joined, as the duck's own onboarding would. */
export const SETUP = [
  "export SYSTEMD_COLORS=0 SYSTEMD_PAGER= PAGER=cat",
  "systemctl is-system-running --wait >/dev/null",
  "grep -qs '^\\[netpad\\]' /var/lib/robot/robotd.toml || printf '\\n[netpad]\\nenabled = true\\n' >> /var/lib/robot/robotd.toml; systemctl restart padd netpadd; systemctl is-active netpadd",
  `nmcli -c no dev wifi list --rescan yes >/dev/null; nmcli -c no dev wifi connect "${WIFI_SSID}" password "${WIFI_PSK}" | cat; touch /run/microduck-ssh-wifi`,
  "echo DUCK_SETUP_$((40+2))",
].join("\r") + "\r";

/** A new duck's identity (duck_board::Identity): a random chip id and key, a label of Pollen's
 *  SKU shape. `rand(n)` gives n random bytes. */
export function identity(rand) {
  const hex = (n) => Array.from(rand(n), (b) => b.toString(16).padStart(2, "0")).join("");
  const serial = String(1 + ((rand(4).reduce((a, b) => a * 256 + b, 0) >>> 0) % 99999)).padStart(5, "0");
  return `otp-id ${hex(16)}\nlabel 9990000012651${serial}\nkey ${hex(32)}\n`;
}

export class DuckHost {
  /**
   * mj, model: MuJoCo and the compiled world (web/assets/world.mjb.gz)
   * wasm: sbc-emu's module (a WebAssembly.Module)
   * readDisk(offset, view): fill `view` from the image at byte `offset`; sectors: its size / 512
   * rand(n): n random bytes; now(): ms, monotonic; unix(): ms since the epoch
   * on: { console(bytes), speaker(rate, Int16Array), status(text), stopped(why) }
   */
  constructor({ mj, model, wasm, readDisk, sectors, rand, now = () => performance.now(), unix = () => Date.now(), on = {}, ramMb = 1024, jit = true, charger = true }) {
    Object.assign(this, { mj, model, wasm, readDisk, sectors, rand, now, unix, on, ramMb, jitOn: jit });
    this.world = new World(mj, model, { keyframe: "SIT", imuMount: "beta", charger });
    this.bus = new Bus(this.world.devices);
    this.toBoard = [];   // feed messages, handed over after each sbc_run (the call into us is inside it)
    this.senses = new Senses(this.world, (m) => this.toBoard.push(m));
    this.clocked = new Clocked(this.bus, this.world, (t) => this.senses.tick(t));
    this.pad = new NetPad((p) => this.#padOut(p), () => this.now() / 1000, (line) => this.type(line));
    this.typed = [];
    this.history = [];
    this.historyBytes = 0;
    this.shell = "";   // the console's recent text, for what the host waits for
    this.setup = "waiting";   // waiting → typed → done
    this.leds = new Array(12).fill(0);
    this.ledChanges = -1;
    this.diskReads = 0; this.diskBytes = 0;
    this.speakerOn = true;
    this.stopped = null;
    this.jitFree = []; this.jitUsed = new Set();
    this.jitStats = { compiles: 0, failed: 0, resets: 0, bytes: 0, ms: 0 };   // the JIT's blocks as WebAssembly modules
  }

  async boot() {
    const env = {
      sbc_disk_read: (lba, count, ptr) => {
        const view = new Uint8Array(this.ex.memory.buffer, ptr >>> 0, count * 512);
        this.readDisk(lba * 512, view);
        this.diskReads++; this.diskBytes += count * 512;
      },
      sbc_jit_compile: (ptr, len) => this.#jitCompile(ptr, len),
      sbc_jit_reset: () => this.#jitReset(),
      sbc_host_now_ms: () => this.now(),
      sbc_bus_exchange: (t, out, len, ans, cap) => this.#exchange(t, out, len, ans, cap),
    };
    const inst = await WebAssembly.instantiate(this.wasm, { env });
    this.ex = inst.exports;
    const ex = this.ex;
    if (!ex.sbc_boot_microduck || !ex.sbc_duck_buf) throw new Error("this sbc-emu.wasm has no Microduck (build sbc-emu's main with the wasm crate's microduck feature)");
    const id = new TextEncoder().encode(identity(this.rand)), app = new TextEncoder().encode(APPEND);
    const ip = this.#alloc(id), ap = this.#alloc(app);
    ex.sbc_set_unix_ms(this.unix());
    const rc = ex.sbc_boot_microduck(this.ramMb, this.sectors, this.unix() / 1000, BUS | USB | WIFI | AUDIO, ip, id.length, ap, app.length);
    if (rc !== 0) throw new Error({ "-1": "bad arguments", "-2": "no RAUC slot A on this image (is it Pollen's microduck_yocto .wic?)", "-3": "bad identity" }[rc] ?? `boot setup failed (${rc})`);
    // after the board exists: before, sbc_jit finds no machine to switch (and the cores interpret)
    this.jitActive = ex.sbc_jit(this.jitOn ? 1 : 0) === 1;
    this.t0 = this.now();
    this.ledBuf = this.#alloc(new Uint8Array(12));
    this.padBuf = this.#alloc(new Uint8Array(2048));
  }

  #alloc(bytes) { const p = this.ex.sbc_alloc(bytes.length) >>> 0; new Uint8Array(this.ex.memory.buffer).set(bytes, p); return p; }
  #wall() { return (this.now() - this.t0) * 1e6; }

  #jitCompile(ptr, len) {
    ptr >>>= 0;
    const t0 = performance.now();
    this.jitStats.compiles++; this.jitStats.bytes += len;
    try {
      const t = this.ex.__indirect_function_table;
      const mod = new WebAssembly.Module(new Uint8Array(this.ex.memory.buffer).slice(ptr, ptr + len));
      const inst = new WebAssembly.Instance(mod, { env: { memory: this.ex.memory, table: t } });
      const idx = this.jitFree.length ? this.jitFree.pop() : t.grow(1);
      t.set(idx, inst.exports.f); this.jitUsed.add(idx);
      return idx;
    } catch (e) { this.jitStats.failed++; return -1; }
    finally { this.jitStats.ms += performance.now() - t0; }
  }
  #jitReset() { this.jitStats.resets++; const t = this.ex.__indirect_function_table; for (const i of this.jitUsed) { t.set(i, null); this.jitFree.push(i); } this.jitUsed.clear(); }

  // the board's burst at its time t (ns): the world steps there and answers
  #exchange(t, out, len, ans, cap) {
    const burst = new Uint8Array(this.ex.memory.buffer, out >>> 0, len).slice();
    const [busy, answer] = this.clocked.exchange(t, burst);
    const n = Math.min(answer.length, cap - 4), mem = new Uint8Array(this.ex.memory.buffer);
    new DataView(this.ex.memory.buffer).setUint32(ans >>> 0, n, true);
    for (let i = 0; i < n; i++) mem[(ans >>> 0) + 4 + i] = answer[i];
    return busy;
  }

  #toBoard(msg) {
    const p = this.ex.sbc_duck_buf(msg.length) >>> 0;
    new Uint8Array(this.ex.memory.buffer).set(msg, p);
    return this.ex.sbc_duck_feed(p, msg.length);
  }
  #padOut(p) {
    new Uint8Array(this.ex.memory.buffer).set(p, this.padBuf);
    this.ex.sbc_duck_pad(PAD_PORT, NETPADD, this.padBuf, p.length);
  }

  /** Keys for the console (a string, or bytes). */
  type(text) { for (const b of typeof text === "string" ? new TextEncoder().encode(text) : text) this.typed.push(b); }
  /** The head camera's picture (RGB24, w×h) for the emulated GC2093. */
  picture(w, h, rgb) { this.pictures = (this.pictures ?? 0) + 1; this.toBoard.push(feedMessage("DKCF", w, h, this.pictures, rgb)); }
  /** Sound at the duck's microphones: mono at `rate`. */
  hear(rate, samples) { this.senses.hear(rate, samples); }
  /** An NFC tag at antenna 1 (the beak) or 2 (the head), or none (0). */
  nfc(antenna, text) { this.toBoard.push(feedMessage("DKNF", antenna, 0, 0, antenna ? new TextEncoder().encode(text) : new Uint8Array(0))); }
  /** The face board's button. */
  button(down) { this.toBoard.push(feedMessage("DKBT", down ? 1 : 0, 0, 0, new Uint8Array(0))); }

  /** Run the board for up to `ms` of wall time. Returns { wait } (ms to sleep: the board is idle)
   *  or { stopped }. */
  run(ms) {
    const ex = this.ex, end = this.now() + ms;
    if (this.stopped) return { stopped: this.stopped };
    while (this.now() < end) {
      while (this.typed.length && ex.sbc_uart_room()) ex.sbc_uart_in(this.typed.shift());
      const r = ex.sbc_run(SLICE, this.#wall());
      this.#drain();
      if (r === 2) {
        this.stopped = ex.sbc_stop_kind() === 1 ? `an instruction the emulator lacks at ${ex.sbc_stop_pc().toString(16)}` : "the board powered off";
        this.on.stopped?.(this.stopped);
        return { stopped: this.stopped };
      }
      if (r === 1) {
        const wait = Math.min(ex.sbc_wait_ms(), 5);
        if (wait > 0.5 && !this.typed.length) return { wait };
        ex.sbc_wake(this.#wall());
      }
    }
    return { wait: 0 };
  }
  /** After a wait: let the board's idle time catch up with the wall clock. */
  wake() { this.ex.sbc_wake(this.#wall()); }

  #drain() {
    const ex = this.ex;
    for (const m of this.toBoard.splice(0)) this.#toBoard(m);
    const n = ex.sbc_uart_take();
    if (n) {
      const bytes = new Uint8Array(ex.memory.buffer, ex.sbc_uart_ptr() >>> 0, n).slice();
      this.history.push(bytes); this.historyBytes += n;
      while (this.historyBytes > HISTORY && this.history.length > 1) this.historyBytes -= this.history.shift().length;
      this.on.console?.(bytes);
      this.#watch(new TextDecoder().decode(bytes));
    }
    const a = ex.sbc_audio_take();
    if (a) {
      const pcm = new Int16Array(ex.memory.buffer, ex.sbc_audio_ptr() >>> 0, a).slice(), rate = ex.sbc_audio_rate();
      this.senses.speaker(rate, pcm);   // it comes back into the microphones
      if (this.speakerOn) this.on.speaker?.(rate, pcm);
    }
    for (;;) {
      const k = ex.sbc_duck_pad_take(this.padBuf, 2048);
      if (k < 0) break;
      this.pad.answer(new Uint8Array(ex.memory.buffer, this.padBuf, k).slice());
    }
    this.pad.poll();
    const changes = ex.sbc_duck_leds(this.ledBuf);
    if (changes !== this.ledChanges) { this.ledChanges = changes; this.leds = Array.from(new Uint8Array(ex.memory.buffer, this.ledBuf, 12)); }
  }

  // the console's text: type the setup once the shell is up, and note when it has run
  #watch(text) {
    this.shell = (this.shell + text).slice(-4096);
    if (this.setup === "waiting" && this.shell.includes("sh-5.3#")) {
      this.setup = "typed"; this.type(SETUP);
      this.on.status?.("the debug shell is up: enabling Pollen's UDP pad and joining the Wi-Fi");
    } else if (this.setup === "typed" && /DUCK_SETUP_42/.test(this.shell)) {
      this.setup = "done";
      this.on.status?.("set up: the page's keys drive the duck through netpadd");
    }
  }

  /** The page's /model.bin. */
  modelBlob(extra) { return modelBlob(this.world, extra); }
  /** One frame for the page (sim.py frame()), with the board's side. */
  frame(geomIds) {
    this.q ??= new this.mj.DoubleBuffer(4);
    const f = frame(this.world, geomIds, this.bus, this.q);
    f.truth.remote = { connected: this.pad.connected, driving: this.pad.driving, last: this.pad.last, via: "netpad" };
    f.truth.leds = this.leds;
    f.truth.button = this.buttonHeld ?? false;
    f.truth.mic = { dbfs: Math.round(this.senses.micLevel * 10) / 10, chunks: this.senses.micSent, heard: this.senses.heardTotal };
    f.truth.board = this.stats();
    return f;
  }
  stats() {
    const ex = this.ex, el = (this.now() - this.t0) / 1000;
    return { wall: el, guest: ex.sbc_now_ns() / 1e9, insns: ex.sbc_insns(), mips: ex.sbc_insns() / Math.max(el, 1e-3) / 1e6,
      world: this.world.time, exchanges: this.clocked.exchanges, disk: { reads: this.diskReads, bytes: this.diskBytes }, setup: this.setup,
      jit: { active: this.jitActive, ...this.jitStats, ms: Math.round(this.jitStats.ms), blocks: ex.sbc_jit_blocks?.() ?? 0 } };
  }
  report() { const n = this.ex.sbc_duck_report(); return new TextDecoder().decode(new Uint8Array(this.ex.memory.buffer, this.ex.sbc_duck_report_ptr() >>> 0, n)); }
}
