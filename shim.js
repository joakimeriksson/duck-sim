// duck-sim's page, served by no duck-sim: viewer/index.html as it is, with this script ahead of it.
// It answers the page's requests to duck-sim's server (/model.bin, /events, /speaker, /console, and
// the POSTs) from a worker in this tab (worker.js), where MuJoCo runs in WebAssembly with one of two
// minds on the duck's servo bus:
//   index.html      duck-sim's pilot flying Pollen's policies (onnxruntime-web): no image needed
//   index.html?os   Pollen's own OS, unmodified, on sbc-emu's emulated RK3566 (WebAssembly): the
//                   page asks for its microduck_yocto .wic (or ?image=URL boots it at once)
// In the second it also renders what the head camera sees, for the emulated camera sensor.
(() => {
  "use strict";
  const params = new URLSearchParams(location.search);
  const MODE = params.has("os") || params.has("image") ? "os" : "pilot";
  const base = document.currentScript.src;
  const worker = new Worker(new URL("worker.js", base), { type: "module" });
  worker.postMessage({ type: "init", mode: MODE });
  const prevStats = [];
  // the pilot's clock: a beat every animation frame wakes the worker on time (its own timers may
  // fire late on a busy machine)
  if (MODE === "pilot") requestAnimationFrame(function beat() { worker.postMessage({ type: "beat" }); requestAnimationFrame(beat); });
  // the page plays an emotion's sound from duck-sim's /sound/<name>.wav: the build's copy here
  const RealAudio = window.Audio;
  window.Audio = function (src) {
    const m = typeof src === "string" && src.match(/^\/sound\/([a-z0-9_]+)\.wav$/);
    return new RealAudio(m ? new URL(`assets/emotions/${m[1]}.wav`, base).href : src);
  };
  const realFetch = window.fetch.bind(window), RealEventSource = window.EventSource;
  const streams = { "/events": new Set(), "/speaker": new Set(), "/console": new Set() };
  const consoleHistory = [];
  let historyBytes = 0, lastFrame = null, booted = false;
  let modelReady;
  const model = new Promise((r) => { modelReady = r; });

  const b64 = (bytes) => { let s = ""; for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000)); return btoa(s); };
  const emit = (path, data) => { for (const es of streams[path]) es._message(data); };

  // ---- EventSource, for duck-sim's three streams
  class DuckEventSource extends EventTarget {
    constructor(url) {
      super();
      this.url = String(url); this.readyState = 1; this.onmessage = null; this.onerror = null; this.onopen = null;
      this.path = new URL(this.url, location.href).pathname;
      streams[this.path].add(this);
      if (this.path === "/console" && consoleHistory.length) {
        const all = new Uint8Array(historyBytes); let o = 0;
        for (const b of consoleHistory) { all.set(b, o); o += b.length; }
        queueMicrotask(() => this._message(b64(all)));
      }
      if (this.path === "/events" && lastFrame) queueMicrotask(() => this._message(JSON.stringify(lastFrame)));
    }
    _message(data) { const e = new MessageEvent("message", { data }); this.onmessage?.(e); this.dispatchEvent(e); }
    close() { this.readyState = 2; streams[this.path]?.delete(this); }
  }
  window.EventSource = function (url, opts) {
    const path = new URL(String(url), location.href).pathname;
    return path in streams ? new DuckEventSource(url) : new RealEventSource(url, opts);
  };

  // ---- fetch, for duck-sim's endpoints
  const ok = (body = null, type = "application/json") => new Response(body, { status: body === null ? 204 : 200, headers: { "Content-Type": type } });
  window.fetch = async (input, init = {}) => {
    const url = new URL(typeof input === "string" || input instanceof URL ? String(input) : input.url, location.href);
    const method = (init.method ?? (input instanceof Request ? input.method : "GET")).toUpperCase();
    const path = url.pathname;
    if (url.origin !== location.origin || !(path === "/model.bin" || path === "/state" || method === "POST")) return realFetch(input, init);
    if (path === "/model.bin") return ok(await model, "application/octet-stream");
    if (path === "/state") return ok(JSON.stringify(lastFrame ?? {}));
    const body = init.body;
    if (path === "/console") { worker.postMessage({ type: "console", bytes: new TextEncoder().encode(String(body ?? "")) }); return ok(); }
    if (path === "/mic") {
      const bytes = new Uint8Array(body instanceof ArrayBuffer ? body : await new Response(body).arrayBuffer());
      const samples = new Int16Array(bytes.buffer, bytes.byteOffset, bytes.length >> 1).slice();
      worker.postMessage({ type: "mic", rate: Number(url.searchParams.get("rate") ?? 16000), samples }, [samples.buffer]);
      return ok();
    }
    if (path === "/recording") {   // a film of the page (viewer/demo.js): download it here
      const blob = body instanceof Blob ? body : new Blob([body]);
      const a = Object.assign(document.createElement("a"), { href: URL.createObjectURL(blob), download: `duck-sim-${Date.now()}.webm` });
      a.click();
      return ok(JSON.stringify({ path: a.download }));
    }
    worker.postMessage({ type: "post", path, body: typeof body === "string" ? body : "" });
    return ok();
  };

  // ---- the head camera's picture, for the emulated GC2093: the page's scene from the page's
  // camera at the duck's head (window.duckView), 30 times a second of the world's time. Rendered
  // linear into a float target, then ACES and sRGB as the page's own canvas gets them.
  const PIC_W = 1280, PIC_H = 720, PIC_DT = 1 / 30;
  let pic = null, nextPicT = 0;
  function picture(t) {
    const v = window.duckView;
    if (!v || !booted || t < nextPicT) return;
    if (t + 1 < nextPicT) nextPicT = t;
    nextPicT = t + PIC_DT;
    const { THREE, renderer, scene, eyes } = v;
    if (!pic) {
      const lin = new THREE.WebGLRenderTarget(PIC_W, PIC_H, { type: THREE.HalfFloatType, samples: 4 });
      const out = new THREE.WebGLRenderTarget(PIC_W, PIC_H);
      const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({
        uniforms: { src: { value: lin.texture } }, depthTest: false, depthWrite: false, toneMapped: false,
        vertexShader: "varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }",
        // three.js r160's ACESFilmicToneMapping (exposure 1) and the sRGB transfer function
        fragmentShader: `uniform sampler2D src; varying vec2 vUv;
          vec3 fit(vec3 v) { vec3 a = v * (v + 0.0245786) - 0.000090537; vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081; return a / b; }
          void main() {
            vec3 c = texture2D(src, vUv).rgb / 0.6;
            c = mat3(vec3(0.59719, 0.07600, 0.02840), vec3(0.35458, 0.90834, 0.13383), vec3(0.04823, 0.01566, 0.83777)) * c;
            c = fit(c);
            c = clamp(mat3(vec3(1.60475, -0.10208, -0.00327), vec3(-0.53108, 1.10813, -0.07276), vec3(-0.07367, -0.00605, 1.07602)) * c, 0.0, 1.0);
            c = mix(pow(c, vec3(0.41666)) * 1.055 - 0.055, c * 12.92, vec3(lessThanEqual(c, vec3(0.0031308))));
            gl_FragColor = vec4(c, 1.0);
          }` }));
      const cam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1), post = new THREE.Scene();
      post.add(quad);
      pic = { lin, out, post, cam, view: eyes.clone(), rgba: new Uint8Array(PIC_W * PIC_H * 4) };
    }
    const c = pic.view;
    c.position.copy(eyes.position); c.quaternion.copy(eyes.quaternion);
    c.fov = eyes.fov; c.aspect = PIC_W / PIC_H; c.near = eyes.near; c.far = eyes.far; c.updateProjectionMatrix();
    const before = renderer.getRenderTarget();
    renderer.setRenderTarget(pic.lin); renderer.render(scene, c);
    renderer.setRenderTarget(pic.out); renderer.render(pic.post, pic.cam);
    renderer.readRenderTargetPixels(pic.out, 0, 0, PIC_W, PIC_H, pic.rgba);
    renderer.setRenderTarget(before);
    const rgb = new Uint8Array(PIC_W * PIC_H * 3), src = pic.rgba;
    for (let y = 0; y < PIC_H; y++) {   // GL rows run bottom-up
      let o = y * PIC_W * 3, i = (PIC_H - 1 - y) * PIC_W * 4;
      for (let x = 0; x < PIC_W; x++, o += 3, i += 4) { rgb[o] = src[i]; rgb[o + 1] = src[i + 1]; rgb[o + 2] = src[i + 2]; }
    }
    worker.postMessage({ type: "picture", w: PIC_W, h: PIC_H, rgb }, [rgb.buffer]);
  }

  // ---- the worker's side
  worker.onmessage = (e) => {
    const m = e.data;
    if (m.type === "model") modelReady(m.blob);
    else if (m.type === "frame") {
      lastFrame = m.f;
      emit("/events", JSON.stringify(m.f));   // the page's show(): poses, and the head camera's
      picture(m.f.truth.t);
    } else if (m.type === "console") {
      consoleHistory.push(m.bytes); historyBytes += m.bytes.length;
      while (historyBytes > 256 * 1024 && consoleHistory.length > 1) historyBytes -= consoleHistory.shift().length;
      emit("/console", b64(m.bytes));
    } else if (m.type === "speaker") {
      const bytes = new Uint8Array(m.pcm.buffer, m.pcm.byteOffset, m.pcm.byteLength);
      emit("/speaker", `${m.rate},${b64(bytes)}`);
    } else if (m.type === "status") panel.status(m.text, m.phase);
    else if (m.type === "stats") panel.stats(m.stats);
    else if (m.type === "error") panel.status(m.text, "error");
  };

  // ---- the panel: what is happening, and the duck's OS image
  const panel = (() => {
    let el, line, statsEl, logEl, form;
    const css = `#wasmpanel { position: fixed; z-index: 1000; left: 50%; top: 14px; transform: translateX(-50%); width: min(620px, 92vw);
        background: rgba(15,18,22,.94); color: #d8dee6; border: 1px solid #2c333c; border-radius: 10px; padding: 12px 16px;
        font: 13px/1.45 ui-sans-serif, system-ui, sans-serif; box-shadow: 0 8px 30px rgba(0,0,0,.45); }
      #wasmpanel h1 { font-size: 14px; margin: 0 0 4px; font-weight: 600; }
      #wasmpanel p { margin: 4px 0; color: #9aa6b2; }
      #wasmpanel .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-top: 8px; }
      #wasmpanel button, #wasmpanel label.btn { background: #233042; color: #d8dee6; border: 1px solid #3a4a5e; border-radius: 6px; padding: 5px 10px; cursor: pointer; font: inherit; }
      #wasmpanel button:hover, #wasmpanel label.btn:hover { background: #2c3c52; }
      #wasmpanel input[type=text] { flex: 1; min-width: 200px; background: #0b0d10; color: #d8dee6; border: 1px solid #2c333c; border-radius: 6px; padding: 5px 8px; font: 12px ui-monospace, monospace; }
      #wasmpanel .line { font: 12px ui-monospace, SFMono-Regular, Menlo, monospace; color: #b7c4d1; margin-top: 8px; }
      #wasmpanel .line.error { color: #ff8a80; } #wasmpanel .stats { font: 11px ui-monospace, monospace; color: #7d8a97; margin-top: 2px; }
      #wasmpanel .x { position: absolute; right: 8px; top: 6px; background: none; border: 0; color: #7d8a97; font-size: 16px; cursor: pointer; padding: 2px 6px; }
      #wasmpanel .credits { font-size: 11px; color: #7d8a97; margin-top: 10px; } #wasmpanel code { font: 11px ui-monospace, monospace; color: #b7c4d1; }
      #wasmpanel.small { width: auto; padding: 6px 30px 6px 12px; } #wasmpanel.small h1, #wasmpanel.small p, #wasmpanel.small .row { display: none; }`;
    function build() {
      const style = document.createElement("style"); style.textContent = css; document.head.appendChild(style);
      el = document.createElement("div"); el.id = "wasmpanel";
      el.innerHTML = MODE === "os" ? `<button class="x" title="smaller">–</button>
        <h1>duck-sim in your browser: Pollen's own OS</h1>
        <p>Pollen Robotics' Microduck: its own OS, unmodified, on an RK3566 emulated by sbc-emu, and its body in MuJoCo, both in WebAssembly in this tab. Nothing is uploaded. <a href="?">The quick duck</a> needs no image.</p>
        <p>Give it Pollen's <code>microduck_yocto</code> eMMC image (the .wic, about 9.7 GB). Booting takes many minutes; then the keys drive it through Pollen's own robotd, as on the real duck.</p>
        <div class="row"><label class="btn">Choose the .wic…<input type="file" accept=".wic,.img" hidden></label>
          <input type="text" placeholder="or the image's URL (it must answer range requests)" value=""><button class="go">Boot</button></div>
        <p class="get" hidden>Pollen publishes it: download <code>microduck-image-microduck-face-board-v1.rootfs-…wic.zst</code> (290 MB) from
          <a href="https://github.com/pollen-robotics/microduck_yocto/releases/tag/microduck-os-v1.5.0" target="_blank" rel="noopener">microduck_yocto's microduck-os v1.5.0 release</a>
          (the one tested here), decompress it with <code>zstd -d</code>, and choose the <code>.wic</code>.</p>
        <div class="line">loading…</div><div class="stats"></div>
        <p class="credits">Microduck 3D models © <a href="https://github.com/pollen-robotics/microduck_rl" target="_blank" rel="noopener">Pollen Robotics</a>, <a href="https://creativecommons.org/licenses/by-nc-sa/4.0/" target="_blank" rel="noopener">CC BY-NC-SA 4.0</a> · <a href="credits.html" target="_blank">credits and licences</a> · source: <a href="https://github.com/joakimeriksson/duck-sim" target="_blank" rel="noopener">duck-sim</a>, <a href="https://github.com/joakimeriksson/sbc-emu" target="_blank" rel="noopener">sbc-emu</a> · not affiliated with Pollen Robotics</p>`
      : `<button class="x" title="smaller">–</button>
        <h1>duck-sim in your browser</h1>
        <p>Pollen Robotics' Microduck in MuJoCo, its servo bus emulated byte for byte, flown by Pollen's own walking and sit-stand policies in this tab. <a href="?os">Boot Pollen's own OS</a> on an emulated RK3566 instead (it needs the OS image).</p>
        <div class="line">loading…</div><div class="stats"></div>
        <p class="credits">Microduck 3D models © <a href="https://github.com/pollen-robotics/microduck_rl" target="_blank" rel="noopener">Pollen Robotics</a>, <a href="https://creativecommons.org/licenses/by-nc-sa/4.0/" target="_blank" rel="noopener">CC BY-NC-SA 4.0</a> · <a href="credits.html" target="_blank">credits and licences</a> · source: <a href="https://github.com/joakimeriksson/duck-sim" target="_blank" rel="noopener">duck-sim</a>, <a href="https://github.com/joakimeriksson/sbc-emu" target="_blank" rel="noopener">sbc-emu</a> · not affiliated with Pollen Robotics</p>`;
      document.body.appendChild(el);
      line = el.querySelector(".line"); statsEl = el.querySelector(".stats");
      el.querySelector(".x").onclick = () => el.classList.toggle("small");
      for (const a of el.querySelectorAll("a")) a.style.color = "#8ab4f8";
      if (MODE !== "os") return;
      const pick = el.querySelector("input[type=file]"), url = el.querySelector("input[type=text]");
      pick.onchange = () => pick.files[0] && start({ file: pick.files[0] });
      el.querySelector(".go").onclick = () => start({ url: new URL(url.value, location.href).href });
      if (params.has("image")) { url.value = params.get("image"); start({ url: new URL(url.value, location.href).href }); return; }
      realFetch(new URL("image.wic", base), { method: "HEAD" }).then((r) => r.ok, () => false).then((here) => {
        if (here && !url.value) url.value = "image.wic";
        el.querySelector(".get").hidden = here;
      });
    }
    function start(src) {
      if (booted) return;
      booted = true;
      el.querySelector(".row").style.display = "none";
      el.querySelector(".get").hidden = true;
      worker.postMessage({ type: "boot", ...src, ramMb: Number(params.get("ram") ?? 1024), jit: params.get("jit") !== "0" });
    }
    if (document.body) build(); else addEventListener("DOMContentLoaded", build);
    return {
      status(text, phase) {
        if (!line) return;
        line.textContent = text; line.classList.toggle("error", phase === "error");
        if (phase === "error" && booted && /image|range|RAUC/.test(text)) { booted = false; el.querySelector(".row").style.display = ""; }
      },
      stats(s) {
        if (!statsEl) return;
        // the speed now: over the last few seconds, not since the boot began
        const p = prevStats.length ? prevStats[0] : null;
        prevStats.push(s); if (prevStats.length > 5) prevStats.shift();
        const dw = p ? s.wall - p.wall : 0, now = dw > 0 ? (s.guest - p.guest) / dw : s.guest / Math.max(s.wall, 1e-3);
        const mips = dw > 0 ? (s.insns - p.insns) / dw / 1e6 : s.mips;
        const jit = s.jit ? (s.jit.active ? ` (JIT, ${s.jit.blocks} blocks)` : " (interpreted)") : "";
        statsEl.textContent = `board ${s.guest.toFixed(1)} s in ${s.wall.toFixed(0)} s · now ${now < 0.1 ? now.toFixed(3) : now.toFixed(2)}× real time · ${mips.toFixed(0)} MIPS${jit} · ${(s.disk.bytes / 1e6).toFixed(0)} MB read`;
      },
    };
  })();
})();
