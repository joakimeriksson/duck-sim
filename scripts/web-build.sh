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
  # --remap-path-prefix: the module names its dependencies' sources from ~ (~/.cargo/registry/...),
  # not from this machine's home directory, as the build is published (scripts/web-publish.sh)
  RUSTFLAGS="-C target-feature=+bulk-memory,+simd128 -C link-arg=--max-memory=4294967296 -C link-arg=--export-table -C link-arg=--growable-table --remap-path-prefix=$HOME=~" \
    "$(rustup which cargo)" build -q --profile wasm --target wasm32-unknown-unknown -p sbc-emu-wasm --features microduck
)
WASM="$SBC/target/wasm32-unknown-unknown/wasm/sbc_emu_wasm.wasm"
node -e "const m = new WebAssembly.Module(require('fs').readFileSync(process.argv[1])); if (!WebAssembly.Module.imports(m).some((i) => i.name === 'sbc_bus_exchange')) { console.error('web-build: ' + process.argv[1] + ' has no Microduck servo bus (sbc-emu needs its wasm crate\'s microduck feature, on its main)'); process.exit(1); }" "$WASM"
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
# credits and licences (web/credits.html): duck-sim's and sbc-emu's, Pollen's (the models' CC BY-NC-SA
# 4.0 notice, Apache-2.0 for the policies and emotions, as for MuJoCo), onnxruntime-web's MIT, and
# each crates.io crate in the module, with the licence files it ships, from Cargo's registry
cp web/credits.html "$OUT/"
RUST="$OUT/licenses/rust"
mkdir -p "$RUST"
cp LICENSE "$OUT/licenses/duck-sim.txt"
cp "$SBC/LICENSE" "$OUT/licenses/sbc-emu.txt"
cp upstream/microduck/LICENSE "$OUT/licenses/Apache-2.0.txt"
cp upstream/microduck_rl/LICENSE-MODELS.md "$OUT/licenses/pollen-models-CC-BY-NC-SA-4.0.md"
cp web/licenses/onnxruntime-web-MIT.txt "$OUT/licenses/"
(cd "$SBC" && RUSTC="$(rustup which rustc)" "$(rustup which cargo)" tree -q -p sbc-emu-wasm --target wasm32-unknown-unknown \
  --features microduck -e normal --prefix none --format '{p}|{l}') | sed 's/ (\*)$//' | grep -v ' (/' | sort -u > "$RUST/crates.txt"
REG="${CARGO_HOME:-$HOME/.cargo}/registry/src"
printf "The crates.io crates in sbc-emu.wasm (sbc-emu's own crates are under its licence), each with\nthe licence files it ships, in the folder of its name and version.\n\n" > "$RUST/README.txt"
while IFS='|' read -r pkg lic; do
  name=${pkg% v*}; ver=${pkg##* v}
  dir=$(ls -d "$REG"/*/"$name-$ver" 2>/dev/null | head -n1)
  [ -n "$dir" ] || { echo "web-build: no source of $name $ver in $REG, for its licence" >&2; exit 1; }
  files=$(cd "$dir" && ls -d LICEN[CS]E* COPYING* NOTICE* UNLICENSE* 2>/dev/null || true)
  [ -n "$files" ] || { echo "web-build: $name $ver ships no licence file" >&2; exit 1; }
  mkdir -p "$RUST/$name-$ver"
  for f in $files; do cp -R "$dir/$f" "$RUST/$name-$ver/"; done
  echo "$name $ver: $lic: $(for f in $files; do printf '%s ' "$name-$ver/$f"; done)" >> "$RUST/README.txt"
done < "$RUST/crates.txt"
rm "$RUST/crates.txt"
# what this build is, for the credits page, and for scripts/web-publish.sh, which publishes commits only
dirty() { [ -n "$(git -C "$1" status --porcelain 2>/dev/null)" ] && echo true || echo false; }
ver() { node -p "require('./web/node_modules/$1/package.json').version"; }
printf '{"duck_sim": "%s", "duck_sim_dirty": %s, "sbc_emu": "%s", "sbc_emu_dirty": %s, "mujoco": "%s", "onnxruntime_web": "%s", "built": "%s"}\n' \
  "$(git rev-parse --short=7 HEAD)" "$(dirty .)" "$(git -C "$SBC" rev-parse --short=7 HEAD)" "$(dirty "$SBC")" \
  "$(ver @mujoco/mujoco)" "$(ver onnxruntime-web)" "$(date -u +%Y-%m-%d)" > "$OUT/build.json"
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
