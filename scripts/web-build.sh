#!/bin/sh
# Assemble the browser duck in web/dist: duck-sim's page (viewer/index.html, with web/shim.js ahead
# of its script), the world's JavaScript (web/*.js), MuJoCo's WebAssembly build, duck-sim's world
# as MJB (scripts/web-assets.py), and its two minds: duck-sim's pilot with Pollen's policies in
# onnxruntime-web (index.html), and sbc-emu's WebAssembly build, its RK3566 (index.html?os).
#   sh scripts/web-build.sh && uv run python scripts/web-serve.py   # then http://127.0.0.1:8790/
# SBC_EMU: the sbc-emu checkout (default ../sbc-emu), with the Microduck's WebAssembly exports.
# DUCK_IMAGE: Pollen's microduck_yocto .wic, linked as web/dist/image.wic for the page's Boot
# button (default: the one in $SBC_EMU/cache/microduck). The image is never copied or published.
set -e
cd "$(dirname "$0")/.."
SBC="${SBC_EMU:-$(cd .. && pwd)/sbc-emu}"
OUT=web/dist
[ -f web/assets/world.mjb.gz ] || uv run python scripts/web-assets.py
[ -d web/node_modules/@mujoco/mujoco ] && [ -d web/node_modules/onnxruntime-web ] || (cd web && npm install --no-audit --no-fund)
[ -f upstream/policies/velstand.onnx ] || { echo "web-build: no policies: run scripts/fetch-upstream.sh" >&2; exit 1; }
# sbc-emu's WebAssembly build, its tools/wasm-build.sh's way (rustup's toolchain, not Homebrew's),
# with the `microduck` feature: the servo bus's import, env.sbc_bus_exchange, which web/worker.js gives
(
  cd "$SBC"
  RUSTC="$(rustup which rustc)"; export RUSTC
  DYLD_FALLBACK_LIBRARY_PATH="$(dirname "$(dirname "$RUSTC")")/lib${DYLD_FALLBACK_LIBRARY_PATH:+:$DYLD_FALLBACK_LIBRARY_PATH}"; export DYLD_FALLBACK_LIBRARY_PATH
  RUSTFLAGS="-C target-feature=+bulk-memory,+simd128 -C link-arg=--max-memory=4294967296 -C link-arg=--export-table -C link-arg=--growable-table" \
    "$(rustup which cargo)" build -q --profile wasm --target wasm32-unknown-unknown -p sbc-emu-wasm --features microduck
)
WASM="$SBC/target/wasm32-unknown-unknown/wasm/sbc_emu_wasm.wasm"
node -e "const m = new WebAssembly.Module(require('fs').readFileSync(process.argv[1])); if (!WebAssembly.Module.imports(m).some((i) => i.name === 'sbc_bus_exchange')) { console.error('web-build: ' + process.argv[1] + ' has no Microduck servo bus (sbc-emu needs its wasm crate\'s microduck feature, PR #163)'); process.exit(1); }" "$WASM"
# everything but the image's link, which a page booting from it may be reading this moment
mkdir -p "$OUT"; find "$OUT" -mindepth 1 -maxdepth 1 ! -name image.wic -exec rm -rf {} +
mkdir -p "$OUT/mujoco" "$OUT/ort" "$OUT/assets/policies"
cp web/node_modules/@mujoco/mujoco/mujoco.js web/node_modules/@mujoco/mujoco/mujoco.wasm web/node_modules/@mujoco/mujoco/package.json "$OUT/mujoco/"
ORT=web/node_modules/onnxruntime-web/dist
cp "$ORT/ort.wasm.min.mjs" "$ORT/ort-wasm-simd-threaded.mjs" "$ORT/ort-wasm-simd-threaded.wasm" web/node_modules/onnxruntime-web/package.json "$OUT/ort/"
cp web/world.js web/duck-host.js web/pilot.js web/worker.js web/shim.js viewer/demo.js "$OUT/"
cp web/assets/world.mjb.gz web/assets/world.json "$OUT/assets/"
cp -R web/assets/emotions "$OUT/assets/"
cp upstream/policies/velstand.onnx upstream/policies/alpha_sitstand.onnx "$OUT/assets/policies/"
cp "$WASM" "$OUT/sbc-emu.wasm"
# the page: the viewer, the shim ahead of its script (after the import map, which it may use)
python3 - "$OUT/index.html" <<'PY'
import sys
s = open("viewer/index.html").read()
mark = '<script type="module">'
assert s.count(mark) == 1, "viewer/index.html: expected one module script"
s = s.replace(mark, '<script src="shim.js"></script>\n' + mark)
s = s.replace("<title>", "<title>(browser) ", 1)
open(sys.argv[1], "w").write(s)
PY
IMAGE="${DUCK_IMAGE:-$(ls "$SBC"/cache/microduck/*.wic 2>/dev/null | head -n1)}"
if [ -n "$IMAGE" ] && [ -f "$IMAGE" ]; then [ "$(readlink "$OUT/image.wic" 2>/dev/null)" = "$IMAGE" ] || ln -sfn "$IMAGE" "$OUT/image.wic"; echo "web-build: image.wic -> $IMAGE"; else echo "web-build: no .wic found: the page asks for one"; fi
du -sh "$OUT" | sed 's/^/web-build: /'
