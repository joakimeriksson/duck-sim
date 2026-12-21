#!/usr/bin/env node
// Film the one-minute walk-through (viewer/demo.js) in a headless Chrome of its own: a window on
// the desktop stops painting whenever another covers it, and a film needs every frame. The page
// records itself and posts the film to duck-sim, which keeps it under run/; this prints its path.
//
// Pollen's console (/duck-console/) gets a window of its own beside the film's: its screen is
// streamed into the film page (window.duckFilm.frame, and where its video sits, .rect). The film
// drives it through duckFilm.key (a key press) and duckFilm.call (a drag on its picture, a skill
// or a sound from its own menus and buttons, with the mouse; where the mouse is goes back as
// duckFilm.pointer, since a screencast has no cursor). One WebRTC viewer, as on a laptop.
//
//     node scripts/film-demo.mjs [http://127.0.0.1:8100]
//
// The duck should be running (scripts/microduck-run.sh). It is seated and put back at its start
// first, so the film opens on it standing up.
import { spawn } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

const SIM = process.argv[2] || "http://127.0.0.1:8100";
const CHROME = process.env.CHROME || "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
const PORT = 9333;
const sleep = ms => new Promise(r => setTimeout(r, ms));
const post = (path, body = {}) => fetch(SIM + path, { method: "POST", body: JSON.stringify(body) });
const truth = async () => (await (await fetch(SIM + "/state")).json()).truth;

// seated, at the start
if (/walk|stand/.test((await truth()).remote?.last || "")) { await post("/sit"); await sleep(10000); }
await post("/reset"); await sleep(5000);
console.log("duck seated at its start:", (await truth()).remote?.last);

const profile = mkdtempSync(join(tmpdir(), "duck-film-"));
// at a lower priority than the emulator: the film must not slow the duck it films
const chrome = spawn("nice", ["-n", "10", CHROME,
  "--headless=new", `--remote-debugging-port=${PORT}`, `--user-data-dir=${profile}`,
  "--window-size=1280,720", "--autoplay-policy=no-user-gesture-required",
  "--no-first-run", "--no-default-browser-check", "--mute-audio",
  "--disable-renderer-backgrounding", "--disable-background-timer-throttling", "--disable-backgrounding-occluded-windows",
  "about:blank",
], { stdio: "ignore" });
try {
  let target;
  for (let k = 0; k < 50 && !target; k++) {
    await sleep(200);
    try { target = (await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json()).find(t => t.type === "page"); } catch {}
  }
  if (!target) throw new Error("headless Chrome did not come up");
  const connect = async (url, onEvent = () => {}) => {
    const ws = new WebSocket(url);
    await new Promise((r, j) => { ws.onopen = r; ws.onerror = j; });
    let id = 0;
    const waiting = new Map();
    ws.onmessage = e => {
      const m = JSON.parse(e.data);
      if (m.id && waiting.has(m.id)) { waiting.get(m.id)(m); waiting.delete(m.id); }
      if (m.method) onEvent(m);
    };
    const cdp = (method, params = {}) => new Promise(r => { const i = ++id; waiting.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
    cdp.close = () => ws.close();
    return cdp;
  };
  const value = async (cdp, expression) => (await cdp("Runtime.evaluate", { expression, returnByValue: true, awaitPromise: true })).result?.result?.value;

  // the film's page
  let consoleTab = null;
  const film = await connect(target.webSocketDebuggerUrl, m => {
    if (m.method === "Runtime.exceptionThrown") console.log("page exception:", m.params.exceptionDetails.text, m.params.exceptionDetails.exception?.description?.slice(0, 300));
    if (m.method === "Runtime.consoleAPICalled" && m.params.type === "error") console.log("page error:", m.params.args.map(a => a.value ?? a.description).join(" ").slice(0, 300));
    if (m.method === "Runtime.bindingCalled" && m.params.name === "duckFilmCall" && consoleTab) {
      const req = JSON.parse(m.params.payload);
      act(req).then(
        r => film("Runtime.evaluate", { expression: `duckFilm.done(${+req.id || 0}, ${JSON.stringify(r ?? null)})` }),
        e => { console.log("console action failed:", req.a, String(e).slice(0, 200)); film("Runtime.evaluate", { expression: `duckFilm.done(${+req.id || 0}, null)` }); });
    }
  });

  // what the film asks of Pollen's console
  const pointer = (x, y, down) => film("Runtime.evaluate", { expression: `duckFilm.pointer = { x: ${x}, y: ${y}, down: ${down}, at: performance.now() }, 1` });
  const mouse = (type, x, y) => consoleTab("Input.dispatchMouseEvent", { type, x, y, button: "left", buttons: type === "mouseReleased" ? 0 : 1, clickCount: 1 });
  const centre = async sel => value(consoleTab, `(() => { const r = document.querySelector(${JSON.stringify(sel)}).getBoundingClientRect(); return { x: r.x + r.width / 2, y: r.y + r.height / 2, w: r.width, h: r.height }; })()`);
  const click = async sel => {
    const c = await centre(sel);
    await pointer(c.x, c.y, false); await sleep(500);
    await mouse("mousePressed", c.x, c.y); await pointer(c.x, c.y, true); await sleep(150);
    await mouse("mouseReleased", c.x, c.y); await pointer(c.x, c.y, false);
  };
  async function act(req) {
    if (req.a === "key") {
      if (/^[a-z]$|^arrow/.test(req.key) && /^key(down|up)$/.test(req.type))
        await consoleTab("Runtime.evaluate", { expression: `dispatchEvent(new KeyboardEvent(${JSON.stringify(req.type)}, { key: ${JSON.stringify(req.key)} }))` });
      return true;
    }
    if (req.a === "look") {
      // a drag on the picture: left, right, up, home; robot.look at 10 Hz while it is held
      const v = await centre("video");
      const path = [[0, 0, 300], [-0.3, 0.05, 1200], [-0.3, 0.05, 600], [0.3, 0.05, 2000], [0.3, 0.05, 500], [0, -0.3, 900], [0, 0, 700]];
      let [px, py] = [v.x, v.y];
      await pointer(px, py, false); await sleep(300);
      await mouse("mousePressed", px, py); await pointer(px, py, true);
      for (const [fx, fy, ms] of path) {
        const [tx, ty] = [v.x + fx * v.w, v.y + fy * v.h], steps = Math.max(1, Math.round(ms / 50));
        for (let i = 1; i <= steps; i++) {
          const x = px + (tx - px) * i / steps, y = py + (ty - py) * i / steps;
          await mouse("mouseMoved", x, y); await pointer(x, y, true); await sleep(50);
        }
        [px, py] = [tx, ty];
      }
      await mouse("mouseReleased", px, py); await pointer(px, py, false);
      return true;
    }
    if (req.a === "do") {
      // the robot fills the skill menu: take the first wanted one it has
      const want = JSON.stringify(req.want || []);
      const skill = await value(consoleTab, `(() => { const s = document.getElementById("skill"), have = [...s.options].map(o => o.value).filter(Boolean);
        const pick = ${want}.find(w => have.includes(w)) || have[0]; if (pick) s.value = pick; return pick || null; })()`);
      if (skill) await click("#do");
      return skill;
    }
    if (req.a === "play") {
      const tag = await value(consoleTab, `(() => { const s = document.getElementById("sound"); if (![...s.options].some(o => o.value === ${JSON.stringify(req.tag)})) return null; s.value = ${JSON.stringify(req.tag)}; return s.value; })()`);
      if (tag) await click("#play");
      return tag;
    }
    return null;
  }
  await film("Runtime.enable");
  await film("Page.enable");
  await film("Runtime.addBinding", { name: "duckFilmCall" });
  await film("Page.navigate", { url: SIM + "/" });
  for (let k = 0; k < 60 && !(await value(film, "!!(window.duckDemo && window.emotionNames)")); k++) await sleep(500);
  await value(film, `window.duckFilm = { console: true, frame: null, rect: null, pointer: null, n: 0, waits: {},
    key: (key, type) => duckFilmCall(JSON.stringify({ a: "key", key, type })),
    call(req) { return new Promise(r => { const id = ++this.n; this.waits[id] = r; duckFilmCall(JSON.stringify({ ...req, id })); }); },
    done(id, v) { const r = this.waits[id]; delete this.waits[id]; if (r) r(v); },
    put(b64) { return fetch("data:image/jpeg;base64," + b64).then(r => r.blob()).then(createImageBitmap)
      .then(bm => { if (this.frame) this.frame.close(); this.frame = bm; }); } }, 1`);

  // Pollen's console, in a window of its own (a background tab would stop painting)
  const browser = await connect((await (await fetch(`http://127.0.0.1:${PORT}/json/version`)).json()).webSocketDebuggerUrl);
  const made = await browser("Target.createTarget", { url: "about:blank", newWindow: true });
  const tid = made.result.targetId;
  const tabs = await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json();
  let busy = false;
  consoleTab = await connect(tabs.find(t => t.id === tid).webSocketDebuggerUrl, m => {
    if (m.method !== "Page.screencastFrame") return;
    consoleTab("Page.screencastFrameAck", { sessionId: m.params.sessionId });
    if (busy) return;
    busy = true;
    film("Runtime.evaluate", { expression: `duckFilm.put("${m.params.data}")`, awaitPromise: true }).then(() => { busy = false; });
  });
  await consoleTab("Page.enable");
  await consoleTab("Emulation.setDeviceMetricsOverride", { width: 1280, height: 720, deviceScaleFactor: 1, mobile: false });
  await consoleTab("Page.navigate", { url: SIM + "/duck-console/" });
  const btn = `[...document.querySelectorAll("button")].find(b => b.textContent.trim() === "connect")`;
  for (let k = 0; k < 40 && !(await value(consoleTab, `!!${btn}`)); k++) await sleep(250);
  await value(consoleTab, `(${btn}).click(), 1`);
  const ready = `(() => { const v = document.querySelector("video"); return !!(v && v.readyState >= 2); })()`;
  let camera = false;
  for (let k = 0; k < 90 && !(camera = await value(consoleTab, ready)); k++) await sleep(500);
  // ready is not yet a picture: the first frames can be black until a keyframe (the console reconnects
  // when frames stall), so wait for one with something in it
  const lit = `(() => { const v = document.querySelector("video"); if (!v || v.readyState < 2) return 0;
    const c = document.createElement("canvas"); c.width = 64; c.height = 36; const g = c.getContext("2d");
    g.drawImage(v, 0, 0, 64, 36); const d = g.getImageData(0, 0, 64, 36).data; let s = 0;
    for (let i = 0; i < d.length; i += 4) s += d[i] + d[i + 1] + d[i + 2]; return s / (d.length / 4) / 3; })()`;
  let level = 0;
  for (let k = 0; k < 90 && (level = await value(consoleTab, lit)) < 20; k++) await sleep(500);
  console.log("Pollen's console:", camera ? `connected, camera streaming (picture level ${Math.round(level)})` : "no camera stream");
  const rect = `(() => { const r = document.querySelector("video").getBoundingClientRect(); return { x: r.x, y: r.y, w: r.width, h: r.height }; })()`;
  const putRect = async () => { const r = await value(consoleTab, rect); if (r) await value(film, `duckFilm.rect = ${JSON.stringify(r)}, 1`); };
  await putRect();
  const rectTimer = setInterval(putRect, 1000);
  await consoleTab("Page.startScreencast", { format: "jpeg", quality: 82, maxWidth: 1280, maxHeight: 720, everyNthFrame: 1 });
  await sleep(2000);
  console.log("filming (about two and a half minutes: the camera stream, then two minutes)...");
  const r = await film("Runtime.evaluate", {
    expression: "import('/demo.js?' + Date.now()).then(m => m.run()).then(r => JSON.stringify(r))",
    awaitPromise: true, returnByValue: true, timeout: 400000,
  });
  if (r.result?.exceptionDetails) throw new Error(r.result.exceptionDetails.exception?.description || r.result.exceptionDetails.text);
  console.log(r.result?.result?.value);
  clearInterval(rectTimer);
  await consoleTab("Page.stopScreencast");
  consoleTab.close(); film.close(); browser.close();
} finally {
  chrome.kill();
  await sleep(500);
  rmSync(profile, { recursive: true, force: true });
}
