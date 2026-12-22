// duck-sim's two-minute walk-through, filmed by the page itself. One 1280x720 canvas combines:
//
// - the world: this page's 3D view, the duck kept in the middle;
// - Pollen's console (/duck-console/: the page a duckctl of the duck's release serves) with the
//   duck's real camera, the WebRTC stream mediad sends (GC2093 -> ISP -> H.264, all emulated).
//   Filmed by scripts/film-demo.mjs, the console is a window of its own whose screen streams in
//   (window.duckFilm), shown whole in one scene and driven there by its own keys, a drag on its
//   picture and its skill and sound buttons; run alone, the page plays the console in a hidden
//   frame and only its video is shown;
// - the board's console, when the script types into it;
// - panels drawn from the sim's state: how the parts connect, the 15 servos, the clocked bus;
// - a status strip (what robotd says it is doing, the face LEDs), captions, and the repositories.
//
// It is recorded with the duck's speaker (the emulated RK809's output, /speaker) and posted to
// duck-sim, which keeps it under run/. From the page's console:
//
//     (await import("/demo.js")).run()
//
// The page must have been clicked once first: a browser starts no sound without that.
const W = 1280, H = 720, FPS = 30;
const sleep = ms => new Promise(r => setTimeout(r, ms));
const SANS = "ui-sans-serif, -apple-system, Helvetica", MONO = "ui-monospace, Menlo, monospace";

const REPOS_MINE = [
  ["github.com/joakimeriksson/sbc-emu", "the board emulator: the RK3566 and every chip on the duck (PR #162)"],
  ["github.com/joakimeriksson/duck-sim", "the MuJoCo world, the servo bus and this page"],
  ["github.com/joakimeriksson/ugv-rover-twin", "roversim: the same approach, for a rover"],
];
const REPOS_POLLEN = "github.com/pollen-robotics/microduck · microduck_yocto · microduck_rl · huggingface.co/pollen-robotics/microduck-policies";

export async function run({ seconds = 120 } = {}) {
  const D = window.duckDemo;
  if (!D) throw new Error("the page has no duckDemo hook: reload it");

  // ── what the film shows ──────────────────────────────────────────────────────────────────────
  let state = null;
  const samples = [];   // [wall s, board s, bus packets, fast sync reads, sync writes], for the rates
  const events = new EventSource("/events");
  events.onmessage = e => {
    state = JSON.parse(e.data);
    const tr = state.truth, bus = tr && tr.bus;
    if (bus) {
      const by = bus.by_instruction || {};
      samples.push([performance.now() / 1000, tr.t, bus.packets, by["0x8a"] || 0, by["0x83"] || 0]);
      while (samples.length > 2 && samples[samples.length - 1][0] - samples[0][0] > 3) samples.shift();
    }
  };
  const rates = () => {
    if (samples.length < 2) return null;
    const a = samples[0], b = samples[samples.length - 1], dt = b[0] - a[0];
    const bt = b[1] - a[1];   // per second of the board's time: what robotd lives by
    return dt > 0.5 && bt > 0 ? { speed: bt / dt, packets: (b[2] - a[2]) / bt, reads: (b[3] - a[3]) / bt, writes: (b[4] - a[4]) / bt } : null;
  };

  // the console: a window of its own (film-demo.mjs streams its screen into duckFilm), or a hidden frame
  const ext = window.duckFilm && window.duckFilm.console ? window.duckFilm : null;
  let frame = null, haveCamera = false;
  const video = () => { try { return frame && frame.contentDocument.querySelector("video"); } catch { return null; } };
  if (ext) {
    for (let k = 0; k < 60 && !(ext.frame && ext.rect); k++) await sleep(250);
    haveCamera = !!(ext.frame && ext.rect);
  } else {
    frame = document.createElement("iframe");
    frame.src = "/duck-console/";
    Object.assign(frame.style, { position: "fixed", left: "-1400px", top: "0", width: "1280px", height: "720px", border: "0" });
    document.body.appendChild(frame);
    // Pollen's console waits for its own "connect"; the stream then takes ~15 s to arrive
    for (let k = 0; k < 40; k++) {
      await sleep(250);
      const doc = frame.contentDocument, b = doc && [...doc.querySelectorAll("button")].find(x => x.textContent.trim() === "connect");
      if (b) { b.click(); break; }
    }
    for (let k = 0; k < 90 && !(video() && video().readyState >= 2); k++) await sleep(500);
    haveCamera = !!(video() && video().readyState >= 2);
    if (haveCamera) { video().muted = true; await video().play().catch(() => {}); }
  }

  // the page's own head-camera window renders into the 3D canvas: out of the way while filming
  const eyes = document.getElementById("eyes");
  const eyesDisplay = eyes ? eyes.style.display : "";
  if (eyes) eyes.style.display = "none";

  const canvas = document.createElement("canvas");
  canvas.width = W; canvas.height = H;
  const g = canvas.getContext("2d");

  // the camera picture into a box: cut from the console's screen, or the hidden frame's video
  const drawCamera = (x, y, w, h) => {
    if (ext && ext.frame && ext.rect) { const r = ext.rect; g.drawImage(ext.frame, r.x, r.y, r.w, r.h, x, y, w, h); return true; }
    const v = video();
    if (v && v.readyState >= 2) { g.drawImage(v, x, y, w, h); return true; }
    return false;
  };

  let caption = null, captionAt = 0, consoleOn = false, consoleWide = false, pip = 0, pipTarget = 0;
  let endCard = false, endAt = 0, ledBig = false, imuBadge = false;
  // panels that fade: Pollen's console whole, the diagram, the servo table, the clocked bus
  const fade = { pollen: [0, 0], diagram: [0, 0], servos: [0, 0], clock: [0, 0] };
  let diagramAt = 0;
  const t0 = performance.now();
  const now = () => (performance.now() - t0) / 1000;
  const show = (name, on) => { fade[name][1] = on ? 1 : 0; if (name === "diagram" && on) diagramAt = now(); };
  const cap = (title, sub) => { caption = title ? { title, sub } : null; captionAt = now(); };

  function consoleLines(n) {
    const t = D.term();
    if (!t) return [];
    // the screen only: what `clear` cleared stays gone
    const b = t.buffer.active, end = b.baseY + b.cursorY, out = [];
    for (let y = Math.max(b.baseY, end - n + 1); y <= end; y++) {
      const l = b.getLine(y);
      out.push(l ? l.translateToString(true) : "");
    }
    return out;
  }

  function roundRect(x, y, w, h, r) {
    g.beginPath(); g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r);
    g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath();
  }
  const panel = (x, y, w, h, title) => {
    g.fillStyle = "rgba(8,10,14,0.84)"; roundRect(x, y, w, h, 10); g.fill();
    if (title) { g.fillStyle = "#7f8c99"; g.font = `600 12px ${SANS}`; g.fillText(title, x + 12, y + 18); }
  };
  // the head camera's pitch in MuJoCo, robotctl's convention (positive: nose down)
  const physicsPitch = () => {
    const c = state && state.cam;
    if (!c) return null;
    const [, x, y] = c[1], czz = 1 - 2 * (x * x + y * y);
    return Math.asin(Math.max(-1, Math.min(1, czz))) * 180 / Math.PI;
  };

  // ── how it fits together ─────────────────────────────────────────────────────────────────────
  function drawDiagram(a, ts) {
    g.globalAlpha = a;
    g.fillStyle = "rgba(8,10,14,0.88)"; g.fillRect(0, 0, W, H);
    g.fillStyle = "#ffffff"; g.font = `700 30px ${SANS}`; g.textAlign = "center";
    g.fillText("How it fits together", W / 2, 58);
    g.fillStyle = "#9fb0c0"; g.font = `17px ${SANS}`;
    g.fillText("as on the robot, the only wire between the computer and the body is the servo bus", W / 2, 86);
    g.textAlign = "left";
    const box = (x, y, w, h, head, sub, lines, colour) => {
      g.fillStyle = "rgba(255,255,255,0.05)"; roundRect(x, y, w, h, 12); g.fill();
      g.strokeStyle = colour; g.lineWidth = 2; roundRect(x, y, w, h, 12); g.stroke();
      g.fillStyle = colour; g.font = `700 19px ${SANS}`; g.fillText(head, x + 16, y + 30);
      g.fillStyle = "#c9d4de"; g.font = `14px ${SANS}`; g.fillText(sub, x + 16, y + 52);
      g.font = `15px ${SANS}`; g.fillStyle = "#e8edf2";
      lines.forEach((s, i) => g.fillText(s, x + 16, y + 86 + i * 27));
    };
    box(36, 112, 320, 430, "duck-sim", "a MuJoCo world, on the board's clock", [
      "the body: Pollen's MJCF and meshes",
      "15 ROBOTIS XL330 servos, register by",
      "   register, and the IMU board (ID 200)",
      "battery, motor heat, the living room",
      "the head camera's picture",
      "the speaker and the microphones",
      "the face LEDs, head IMU, button",
      "time of flight, NFC tags",
      "a Wi-Fi access point",
      "this page",
    ], "#5fb3ff");
    box(924, 112, 320, 430, "sbc-emu", "an emulated RK3566, 4× Cortex-A55", [
      "Pollen's microduck OS 1.5.0,",
      "   unmodified, from its eMMC",
      "robotd: 50 Hz control, RL policies",
      "mediad: camera, H.264, WebRTC",
      "btd · configd · netpadd",
      "tofd · nfcd · updaterd",
      "Linux 6.1, Rockchip's and Pollen's",
      "   drivers, on emulated chips",
    ], "#ffb44d");
    // the links, revealed one by one
    const links = [
      ["Dynamixel 2.0 bus · UART3 · 1 Mbps · clocked", 0, "#ff8a3d"],
      ["picture → GC2093 sensor → ISP → H.264", 1, "#e8edf2"],
      ["speaker (RK809) ← · → microphones (PDM)", 0, "#e8edf2"],
      ["face LEDs (AW21009, AW2023)", -1, "#e8edf2"],
      ["head IMU (LSM6DSV16X) · face button", 1, "#e8edf2"],
      ["time of flight (VL53L8CX) · NFC (ST25R100)", 1, "#e8edf2"],
      ["Wi-Fi (WQ9201S) · Bluetooth (HCI)", 0, "#e8edf2"],
      ["USB-C gadget (DWC3): the page's gamepad", 1, "#e8edf2"],
    ];
    const x0 = 372, x1 = 908;
    links.forEach(([label, dir, colour], i) => {
      const shown = Math.max(0, Math.min(1, (ts - 0.8 - i * 0.55) / 0.5));
      if (!shown) return;
      const y = 150 + i * 50;
      g.globalAlpha = a * shown;
      g.strokeStyle = colour; g.lineWidth = i === 0 ? 3 : 1.5;
      g.beginPath(); g.moveTo(x0, y); g.lineTo(x0 + (x1 - x0) * shown, y); g.stroke();
      const head = (x, d) => { g.beginPath(); g.moveTo(x, y); g.lineTo(x - 10 * d, y - 6); g.lineTo(x - 10 * d, y + 6); g.closePath(); g.fillStyle = colour; g.fill(); };
      if (shown === 1) { if (dir >= 0) head(x1, 1); if (dir <= 0) head(x0, -1); }
      g.fillStyle = colour; g.font = `${i === 0 ? "600 " : ""}15px ${SANS}`; g.textAlign = "center";
      g.fillText(label, (x0 + x1) / 2, y - 9);
      g.textAlign = "left";
      if (i === 0 && shown === 1) {
        // bursts on the bus, each way
        for (let k = 0; k < 4; k++) {
          const p = ((ts * 0.9 + k / 4) % 1), px = k % 2 ? x1 - (x1 - x0) * p : x0 + (x1 - x0) * p;
          g.fillStyle = "#ffd3a8"; g.beginPath(); g.arc(px, y, 4, 0, 7); g.fill();
        }
      }
    });
    // the console, from outside
    const shown = Math.max(0, Math.min(1, (ts - 6.0) / 0.6));
    if (shown) {
      g.globalAlpha = a * shown;
      g.strokeStyle = "#7ee0a0"; g.lineWidth = 2; roundRect(372, 572, 536, 64, 12); g.stroke();
      g.fillStyle = "#7ee0a0"; g.font = `600 17px ${SANS}`; g.textAlign = "center";
      g.fillText("Pollen's console (duckctl open)", 640, 598);
      g.fillStyle = "#c9d4de"; g.font = `14px ${SANS}`;
      g.fillText("camera and control over WebRTC, through the duck's gateway on its Wi-Fi", 640, 622);
      g.textAlign = "left";
      g.beginPath(); g.moveTo(908, 604); g.lineTo(1084, 604); g.lineTo(1084, 548); g.stroke();
    }
    g.globalAlpha = 1;
  }

  // ── the 15 servos, as the sim's XL330s hold them ─────────────────────────────────────────────
  function drawServos(a) {
    const tr = state && state.truth;
    if (!tr || !tr.servos) return;
    g.globalAlpha = a;
    const x = 24, y = 112, w = 420, rows = tr.servos.length;
    panel(x, y, w, 64 + rows * 18 + 46, "the 15 emulated XL330s · what robotd reads every 20 ms");
    g.font = `600 12px ${MONO}`; g.fillStyle = "#9fb0c0";
    const cols = [x + 12, x + 46, x + 210, x + 280, x + 342, x + 392];
    ["ID", "joint", "angle", "mA", "°C", "err"].forEach((s, i) => g.fillText(s, cols[i], y + 42));
    g.font = `13px ${MONO}`;
    tr.servos.forEach((s, i) => {
      const yy = y + 62 + i * 18, deg = ((tr.joints || {})[s.joint] || 0) * 180 / Math.PI;
      g.fillStyle = "#e8edf2";
      g.fillText(String(s.id), cols[0], yy);
      g.fillText(s.joint.replace(/_/g, " "), cols[1], yy);
      g.fillText(`${deg >= 0 ? "+" : ""}${deg.toFixed(1)}°`, cols[2], yy);
      g.fillText(String(Math.abs(s.ma)), cols[3], yy);
      g.fillStyle = s.temp >= 45 ? "#ffb44d" : "#e8edf2";
      g.fillText(String(s.temp), cols[4], yy);
      g.fillStyle = s.err ? "#ff6b6b" : "#7ee0a0";
      g.fillText(String(s.err), cols[5], yy);
    });
    const r = rates(), yb = y + 62 + rows * 18 + 10;
    g.fillStyle = "#c9d4de"; g.font = `13px ${SANS}`;
    g.fillText(`bus ${r ? Math.round(r.packets) : "–"} packets/s · ${tr.bus.timeouts} timeouts · battery ${tr.volts.toFixed(2)} V, ${tr.amps.toFixed(2)} A`, x + 12, yb + 12);
    g.globalAlpha = 1;
  }

  // ── the clocked bus ──────────────────────────────────────────────────────────────────────────
  function drawClock(a) {
    const tr = state && state.truth;
    if (!tr) return;
    const r = rates();
    g.globalAlpha = a;
    const x = 24, y = 112, w = 520;
    panel(x, y, w, 186, "the clocked bus · live · rates per second of the board's time");
    const row = (k, v, i) => {
      g.fillStyle = "#9fb0c0"; g.font = `14px ${MONO}`; g.fillText(k, x + 14, y + 48 + i * 30);
      g.fillStyle = "#e8edf2"; g.font = `600 17px ${MONO}`; g.fillText(v, x + 200, y + 48 + i * 30);
    };
    row("board time", `${tr.t.toFixed(2)} s`, 0);
    row("world speed", r ? `${r.speed.toFixed(2)}× real time` : "–", 1);
    row("control ticks", r ? `${r.writes.toFixed(1)} Hz  (a sync write each)` : "–", 2);
    row("state reads", r ? `${r.reads.toFixed(0)}/s fast sync · ${tr.bus.timeouts} timeouts` : "–", 3);
    row("wire time", `${(tr.bus.wire_ms / 1000).toFixed(1)} s at 1 Mbps`, 4);
    g.globalAlpha = 1;
  }

  function draw() {
    const t = now();
    for (const k in fade) fade[k][0] += (fade[k][1] - fade[k][0]) * 0.1;
    const pollen = fade.pollen[0];
    // the world, cropped to 16:9 around the middle (where the page keeps the duck)
    const src = D.renderer.domElement, sw = src.width, sh = src.height;
    let cw = sw, ch = sw * 9 / 16;
    if (ch > sh) { ch = sh; cw = sh * 16 / 9; }
    g.drawImage(src, (sw - cw) / 2, (sh - ch) / 2, cw, ch, 0, 0, W, H);

    // the status strip
    const tr = state && state.truth;
    if (pollen < 0.98 && fade.diagram[0] < 0.98 && !endCard) {
      g.fillStyle = "rgba(10,12,16,0.72)"; roundRect(20, 18, 540, 74, 10); g.fill();
      g.fillStyle = "#ff4d4d"; g.beginPath(); g.arc(40, 40, 6, 0, 7); g.fill();
      g.fillStyle = "#e8edf2"; g.font = `600 17px ${SANS}`;
      g.fillText("duck-sim · live", 54, 46);
      g.fillStyle = "#9fb0c0"; g.font = `14px ${MONO}`;
      g.fillText(`emulated RK3566 · virtual time ${tr ? tr.t.toFixed(1) : "–"} s`, 210, 46);
      const remote = tr && tr.remote && tr.remote.last ? tr.remote.last : "robotd";
      g.fillText(`robotd: ${remote}`.slice(0, 62), 34, 76);
      // the face LEDs, as the board's drivers set them
      const l = (tr && tr.leds) || new Array(12).fill(0);
      const dots = [[l[7], l[6], 0], [l[0], l[1], 0], [0, l[2], 0], [0, l[3], 0], [0, l[4], l[5]], [l[8], 0, 0], [l[11], l[10], l[9]]];
      const r0 = ledBig ? 9 : 6;
      dots.forEach((c, i) => {
        const lit = Math.max(...c) > 0, shade = v => v ? Math.round(120 + 135 * Math.min(1, Math.sqrt(v / 64))) : 50;
        const x = (ledBig ? 410 : 450) + i * (ledBig ? 21 : 15), y = 72;
        if (lit) { g.shadowColor = `rgb(${c.map(shade)})`; g.shadowBlur = ledBig ? 16 : 8; }
        g.fillStyle = lit ? `rgb(${c.map(shade)})` : "#2a3038";
        g.beginPath(); g.arc(x, y, r0, 0, 7); g.fill();
        g.shadowBlur = 0;
      });
    }

    // the duck's own camera, as mediad streams it
    pip += (pipTarget - pip) * 0.08;
    if (haveCamera && pollen < 0.5 && fade.diagram[0] < 0.5 && !endCard) {
      const pw = 384 + (720 - 384) * pip, ph = pw * 9 / 16, px = W - pw - 24, py = H - ph - 24;
      g.globalAlpha = 1 - 2 * Math.max(pollen, fade.diagram[0]);
      g.fillStyle = "rgba(10,12,16,0.8)"; roundRect(px - 6, py - 30, pw + 12, ph + 36, 10); g.fill();
      drawCamera(px, py, pw, ph);
      g.fillStyle = "#e8edf2"; g.font = `600 13px ${SANS}`;
      g.fillText("the duck's own camera · Pollen's mediad · WebRTC H.264", px + 2, py - 11);
      g.globalAlpha = 1;
    }

    if (fade.servos[0] > 0.02) drawServos(fade.servos[0]);
    if (fade.clock[0] > 0.02) drawClock(fade.clock[0]);

    // the board's console
    if (consoleOn) {
      const n = consoleWide ? 8 : 11, lines = consoleLines(n), x = 24, y = 112, w = consoleWide ? 1010 : 640, h = 22 + lines.length * 19;
      panel(x, y, w, h + 8, "the board's console · microduck OS (ttyS3)");
      g.fillStyle = "#d6f5d6"; g.font = `${consoleWide ? 13 : 14}px ${MONO}`;
      lines.forEach((s, i) => g.fillText(s.slice(0, consoleWide ? 122 : 74), x + 12, y + 40 + i * 19));
    }
    if (imuBadge) {
      const p = physicsPitch();
      panel(24, 300, 420, 56, "MuJoCo, live");
      g.fillStyle = "#ffffff"; g.font = `600 20px ${MONO}`;
      g.fillText(`head pitch ${p === null ? "–" : (p >= 0 ? "+" : "") + p.toFixed(1)}°`, 36, 344);
    }

    // Pollen's console, whole: a browser window over the world, the world in a corner
    if (ext && ext.frame && pollen > 0.02) {
      const a = Math.min(1, pollen), cw = 960, chh = 540, cx = 24, cy = 24 + (1 - a) * 40, sc = cw / ext.frame.width;
      g.globalAlpha = a;
      g.fillStyle = "rgba(0,0,0,0.35)"; g.fillRect(0, 0, W, H);
      g.fillStyle = "#2b3038"; roundRect(cx - 1, cy - 1, cw + 2, chh + 30, 10); g.fill();
      ["#ff5f57", "#febc2e", "#28c840"].forEach((c, i) => { g.fillStyle = c; g.beginPath(); g.arc(cx + 16 + i * 18, cy + 14, 5.5, 0, 7); g.fill(); });
      g.fillStyle = "#c9d4de"; g.font = `13px ${SANS}`; g.textAlign = "center";
      g.fillText("duckctl open · Pollen's console, through the duck's gateway", cx + cw / 2, cy + 18);
      g.textAlign = "left";
      g.drawImage(ext.frame, 0, 0, ext.frame.width, ext.frame.height, cx, cy + 28, cw, chh);
      // where the film's pointer is in the console: a drag on the picture, a click on a button
      const ptr = ext.pointer;
      if (ptr && performance.now() - ptr.at < 1500) {
        const px = cx + ptr.x * sc, py = cy + 28 + ptr.y * sc;
        g.strokeStyle = "#ffffff"; g.lineWidth = 3; g.beginPath(); g.arc(px, py, ptr.down ? 14 : 10, 0, 7); g.stroke();
        g.fillStyle = ptr.down ? "rgba(255,180,77,0.75)" : "rgba(255,255,255,0.45)"; g.beginPath(); g.arc(px, py, ptr.down ? 12 : 8, 0, 7); g.fill();
      }
      // the world, small
      const ww = 264, wh = 149, wx = W - ww - 18, wy = 52;
      g.fillStyle = "rgba(10,12,16,0.85)"; roundRect(wx - 6, wy - 30, ww + 12, wh + 36, 10); g.fill();
      let sw2 = src.width, sh2 = sw2 * 9 / 16; if (sh2 > src.height) { sh2 = src.height; sw2 = sh2 * 16 / 9; }
      g.drawImage(src, (src.width - sw2) / 2, (src.height - sh2) / 2, sw2, sh2, wx, wy, ww, wh);
      g.fillStyle = "#e8edf2"; g.font = `600 13px ${SANS}`;
      g.fillText("the world (MuJoCo)", wx + 2, wy - 11);
      g.globalAlpha = 1;
    }

    if (fade.diagram[0] > 0.02) drawDiagram(fade.diagram[0], t - diagramAt);

    // the caption
    if (caption && !endCard) {
      const a = Math.min(1, (t - captionAt) / 0.5);
      g.globalAlpha = a;
      const grad = g.createLinearGradient(0, H - 150, 0, H);
      grad.addColorStop(0, "rgba(0,0,0,0)"); grad.addColorStop(1, "rgba(0,0,0,0.75)");
      g.fillStyle = grad; g.fillRect(0, H - 150, W, 150);
      g.fillStyle = "#ffffff"; g.font = `700 34px ${SANS}`;
      g.fillText(caption.title, 36, H - 62);
      g.fillStyle = "#c9d4de"; g.font = `20px ${SANS}`;
      g.fillText(caption.sub, 36, H - 28);
      g.globalAlpha = 1;
    }

    // the end: what it is, and where it comes from
    if (endCard) {
      const a = Math.min(1, (t - endAt) / 1.0);
      g.fillStyle = `rgba(8,10,14,${0.9 * a})`; g.fillRect(0, 0, W, H);
      g.globalAlpha = a; g.textAlign = "center";
      g.fillStyle = "#ffffff"; g.font = `700 50px ${SANS}`;
      g.fillText("duck-sim", W / 2, 118);
      g.fillStyle = "#c9d4de"; g.font = `21px ${SANS}`;
      g.fillText("Pollen Robotics' Microduck: its own OS, unmodified, on an emulated RK3566 in a MuJoCo world", W / 2, 160);
      g.fillText("on one MacBook: real time, and slower while it films itself, as the clock panel showed", W / 2, 190);
      g.fillStyle = "#ffb44d"; g.font = `700 20px ${SANS}`;
      g.fillText("My repositories in it", W / 2, 262);
      REPOS_MINE.forEach(([name, what], i) => {
        const y = 302 + i * 64;
        g.fillStyle = "#ffffff"; g.font = `600 22px ${MONO}`; g.fillText(name, W / 2, y);
        g.fillStyle = "#9fb0c0"; g.font = `17px ${SANS}`; g.fillText(what, W / 2, y + 25);
      });
      g.fillStyle = "#5fb3ff"; g.font = `700 20px ${SANS}`;
      g.fillText("Pollen Robotics' open source it runs", W / 2, 528);
      g.fillStyle = "#e8edf2"; g.font = `16px ${MONO}`;
      g.fillText(REPOS_POLLEN, W / 2, 562);
      g.fillStyle = "#7f8c99"; g.font = `16px ${SANS}`;
      g.fillText("also emulated: Wi-Fi · Bluetooth · NFC · time of flight · head IMU · microphones · face button", W / 2, 630);
      g.textAlign = "left"; g.globalAlpha = 1;
    }
  }

  let drawing = true;
  const loop = () => { if (!drawing) return; draw(); requestAnimationFrame(loop); };
  requestAnimationFrame(loop);

  // ── the duck's speaker, into the film ────────────────────────────────────────────────────────
  const actx = new AudioContext({ sampleRate: 48000 });
  await actx.resume();
  const dest = actx.createMediaStreamDestination();
  // a silent source, so the track has samples before the duck makes a sound (a recorder with an
  // audio track that has none yet writes nothing at all)
  const hush = actx.createConstantSource();
  hush.offset.value = 0; hush.connect(dest); hush.start();
  let nextAt = 0;
  const speaker = new EventSource("/speaker");
  speaker.onmessage = e => {
    const i = e.data.indexOf(","), rate = +e.data.slice(0, i), bin = atob(e.data.slice(i + 1)), n = bin.length >> 2;
    if (!n) return;
    const buf = actx.createBuffer(2, n, rate || 48000), L = buf.getChannelData(0), R = buf.getChannelData(1);
    for (let k = 0, o = 0; k < n; k++, o += 4) {
      L[k] = ((bin.charCodeAt(o) | bin.charCodeAt(o + 1) << 8) << 16 >> 16) / 32768;
      R[k] = ((bin.charCodeAt(o + 2) | bin.charCodeAt(o + 3) << 8) << 16 >> 16) / 32768;
    }
    const s = actx.createBufferSource(); s.buffer = buf; s.connect(dest);
    const tn = actx.currentTime;
    if (nextAt < tn + 0.02 || nextAt > tn + 0.6) nextAt = tn + 0.08;
    s.start(nextAt); nextAt += buf.duration;
  };

  // ── record ───────────────────────────────────────────────────────────────────────────────────
  const stream = canvas.captureStream(FPS);
  stream.addTrack(dest.stream.getAudioTracks()[0]);
  const mime = ["video/webm;codecs=vp9,opus", "video/webm;codecs=vp8,opus", "video/webm"].find(m => MediaRecorder.isTypeSupported(m));
  const rec = new MediaRecorder(stream, { mimeType: mime, videoBitsPerSecond: 8_000_000 });
  const chunks = [];
  rec.ondataavailable = e => { if (e.data.size) chunks.push(e.data); };

  const key = (k, type = "keydown") => dispatchEvent(new KeyboardEvent(type, { key: k }));
  const hold = async (keys, ms) => { keys.forEach(k => key(k)); await sleep(ms); keys.forEach(k => key(k, "keyup")); };
  const tap = async (k, times, gap = 350) => { for (let i = 0; i < times; i++) { key(k); key(k, "keyup"); await sleep(gap); } };
  const typeLine = async text => {
    for (const c of text) { await fetch("/console", { method: "POST", body: c }); await sleep(30); }
    await fetch("/console", { method: "POST", body: "\r" });
  };
  const send = body => fetch("/console", { method: "POST", body });
  const at = async s => { const d = s * 1000 - (performance.now() - start); if (d > 0) await sleep(d); };

  // a three-quarter view, slowly turning
  D.follow(true);
  const tg = D.controls.target;
  D.camera.position.set(tg.x + 0.62, tg.y - 0.62, tg.z + 0.36);
  D.controls.autoRotate = true; D.controls.autoRotateSpeed = 1.2;
  const spin = setInterval(() => D.controls.update(), 1000 / 60);

  rec.start(1000);
  const start = performance.now();
  let emotion = null;

  // 0: what this is
  cap("duck-sim", "Pollen Robotics' Microduck, fully emulated: its own OS on an emulated RK3566, in a MuJoCo world");
  // kernel messages off the console (until the next boot), so they don't scroll robotctl away
  await send("dmesg -n 1; clear\r");
  await at(5.5);

  // 5.5: how the parts connect
  cap(null);
  show("diagram", true);
  await at(22);
  show("diagram", false);

  // 22: the board boots Pollen's OS; the gamepad's Start stands the duck up
  D.post("/sit");
  cap("It boots Pollen's own microduck OS", "on the emulated RK3566 · robotd's 50 Hz loop drives the 15 emulated servos");
  consoleOn = true;
  await send("clear\r");
  await sleep(300);
  await typeLine("robotctl health | head -8");
  await at(32);

  // 32: walking, with the servos' own numbers
  consoleOn = false;
  D.controls.autoRotate = false;
  show("servos", true);
  cap("Walking: robotd's RL policy", "keys on this page -> emulated USB-C gamepad -> the policy -> the servo bus -> MuJoCo");
  await hold(["w"], 4500);
  await hold(["w", "a"], 3500);
  await hold(["w"], 2500);
  await at(43);

  // 43: why it keeps time
  show("servos", false);
  show("clock", true);
  cap("The clocked bus keeps the world in step", "each burst carries the board's time; MuJoCo steps to it before it answers, so no tick is late");
  await tap("j", 4);
  await sleep(800);
  await tap("l", 8);
  await sleep(800);
  key("h"); key("h", "keyup");
  await at(54);
  show("clock", false);

  // 54: Pollen's console, driven from its own keys, a drag on its picture, its buttons
  if (ext && haveCamera) {
    cap("Pollen's own console, from the duck", "its camera over WebRTC · live telemetry · its W/A/S/D drive robotd (robot.move)");
    show("pollen", true);
    await sleep(1500);
    const drive = async (keys, ms) => { keys.forEach(k => ext.key(k, "keydown")); await sleep(ms); keys.forEach(k => ext.key(k, "keyup")); };
    await drive(["w"], 3500);
    await drive(["w", "q"], 3000);
    await at(63.5);
    cap("Drag on the picture to look", "robot.look: the duck solves its head's IK for the point you drag to");
    await ext.call({ a: "look" });
    await at(70);
    cap("Skills and sounds, from its buttons", "robot.do kick left · robot.sound greet, through the emulated RK809 codec");
    emotion = await ext.call({ a: "do", want: ["kick_left", "kick_right"] });
    await at(76);
    await ext.call({ a: "play", tag: "greet" });
    await at(80);
    show("pollen", false);
  } else {
    cap("What the duck sees", "its GC2093 sensor -> the RK3566's ISP and H.264 encoder -> WebRTC, as mediad streams it");
    pipTarget = haveCamera ? 1 : 0;
    const names = window.emotionNames || [];
    emotion = ["excited", "happy", "curious"].find(n => names.includes(n)) || names[0];
    await at(70);
    if (emotion) D.post("/do", { name: emotion });
    await at(80);
    pipTarget = 0;
  }

  // 80: the head IMU, beside the physics
  cap("The head IMU: an emulated LSM6DSV16X", "fused on the chip, read by robotd at 60 Hz · beside it, MuJoCo's head pitch, live");
  consoleOn = true; consoleWide = true; imuBadge = true;
  await send("clear\r");
  await sleep(300);
  await typeLine("timeout 9 robotctl head-imu");
  await sleep(800);
  await tap("k", 4, 250);
  await sleep(2600);   // still: the two readings meet
  await tap("i", 7, 250);
  await sleep(2600);
  key("h"); key("h", "keyup");
  await at(91);
  imuBadge = false; consoleWide = false;

  // 91: the radios
  cap("Wi-Fi and Bluetooth: an emulated WQ9201S", "Pollen's driver loads its firmware · NetworkManager joins WPA2 · BlueZ and btd come up");
  await send("clear\r");
  await sleep(300);
  await typeLine("nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device | head -3; ip -4 -br addr show wlan0; bluetoothctl show | grep -E 'Name|Powered'");
  await at(101);

  // 101: the face
  cap("Face LEDs and flashlight", "Pollen's kernel drivers on emulated Awinic LED chips, shown in the strip above");
  ledBig = true;
  await send("clear\r");
  await sleep(300);
  await typeLine("robotctl flashlight on");
  await at(106);
  await typeLine("robotctl flashlight off");
  await at(108);

  // 108: the repositories
  consoleOn = false; ledBig = false; caption = null;
  endCard = true; endAt = now();
  await at(seconds);

  rec.stop();
  await new Promise(r => { rec.onstop = r; });
  drawing = false; clearInterval(spin); D.controls.autoRotate = false;
  events.close(); speaker.close(); actx.close(); if (frame) frame.remove();
  if (eyes) eyes.style.display = eyesDisplay;
  const blob = new Blob(chunks, { type: mime });
  const res = await fetch("/recording", { method: "POST", body: blob });
  return { ...(await res.json()), bytes: blob.size, mime, camera: haveCamera, emotion };
}
