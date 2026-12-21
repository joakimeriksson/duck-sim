#!/bin/sh
# Pollen's robotd, unmodified, on the emulated bus. Runs ON LINUX (natively, or in the container
# scripts/robotd-docker.sh starts): robotd opens its Dynamixel bus on Linux only
# (`#[cfg(target_os = "linux")] fn open_bus`), and on macOS `serialport` could not set 1 Mbps on a
# pty anyway (IOSSIOSPEED answers ENOTTY there).
#
#   DUCK_BUS=/path/to/pty sh scripts/robotd-linux.sh          # duck-sim on the same Linux host
#   DUCK_BUS=host:7810    sh scripts/robotd-linux.sh          # duck-sim elsewhere, --tcp: bridged with socat
#
# Then, from another shell on the same machine:
#   sh scripts/robotd-linux.sh enable    # robot.enable: the policy stands the duck up from SIT
#   sh scripts/robotd-linux.sh walk      # robot.move vx 0.3 for 8 s (velstand barely steps below ~0.2 here)
#   sh scripts/robotd-linux.sh ctl health
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
REPO="$ROOT/upstream/microduck"
STATE="${DUCK_STATE:-/tmp/duck-sim}"
SOCK="$STATE/duck.sock"
TARGET="${CARGO_TARGET_DIR:-$REPO/target}"
say() { printf '== %s\n' "$*"; }
die() { printf 'duck-sim: %s\n' "$*" >&2; exit 1; }

rpc() {  # rpc METHOD JSON-PARAMS
    python3 - "$SOCK" "$1" "$2" <<'PY'
import json, socket, sys
s = socket.socket(socket.AF_UNIX); s.settimeout(5); s.connect(sys.argv[1])
f = s.makefile("rw")
f.write(json.dumps({"jsonrpc": "2.0", "id": 1, "method": sys.argv[2], "params": json.loads(sys.argv[3])}) + "\n"); f.flush()
print(f.readline().strip())
PY
}

case "${1:-up}" in
enable) rpc robot.enable '{"on": true}'; exit ;;
walk)
    python3 - "$SOCK" "${2:-0.3}" "${3:-0.0}" <<'PY'
import json, socket, sys, time
s = socket.socket(socket.AF_UNIX); s.connect(sys.argv[1]); f = s.makefile("w")
for _ in range(80):  # robotd drops an intent 500 ms after the last one
    f.write(json.dumps({"jsonrpc": "2.0", "method": "robot.move",
                        "params": {"vx": float(sys.argv[2]), "vy": 0.0, "vyaw": float(sys.argv[3])}}) + "\n"); f.flush()
    time.sleep(0.1)
PY
    exit ;;
ctl) shift; exec "$TARGET/debug/robotctl" --robot-socket "$SOCK" "$@" ;;
up) ;;
*) die "unknown command $1" ;;
esac

[ "$(uname -s)" = Linux ] || die "robotd opens its bus on Linux only. On a Mac: sh scripts/robotd-docker.sh"
[ -d "$REPO" ] || die "no $REPO: sh scripts/fetch-upstream.sh"
[ -n "${DUCK_BUS:-}" ] || die "set DUCK_BUS: the bus's pty path, or HOST:PORT of duck-sim --tcp"
mkdir -p "$STATE"

say "building robotd and robotctl"
(cd "$REPO" && cargo build -p robotd -p robotctl)

POLICIES="$STATE/policies/current"
[ -f "$POLICIES/velstand.onnx" ] || { say "fetching the official policy set"; sh "$REPO/scripts/seed-policies.sh" "$STATE/policies" || true; }
[ -f "$POLICIES/velstand.onnx" ] || die "no policies in $POLICIES (seed-policies.sh needs the Hugging Face Hub once)"

ORT="${ORT_DYLIB_PATH:-$(python3 -c 'import onnxruntime, glob, os; print((glob.glob(os.path.join(os.path.dirname(onnxruntime.__file__), "capi", "libonnxruntime.so*")) or [""])[0])' 2>/dev/null || true)}"
[ -n "$ORT" ] || die "no libonnxruntime: pip install onnxruntime, or set ORT_DYLIB_PATH"

case "$DUCK_BUS" in
*:*)
    command -v socat >/dev/null || die "bridging to $DUCK_BUS needs socat"
    PORT="$STATE/ttyDUCK"
    say "bridging $PORT <-> tcp:$DUCK_BUS"
    socat "pty,link=$PORT,raw,echo=0" "tcp:$DUCK_BUS" &
    SOCAT=$!
    trap 'kill $SOCAT 2>/dev/null' EXIT
    sleep 0.5 ;;
*) PORT="$DUCK_BUS" ;;
esac

cat > "$STATE/robotd.toml" <<TOML
# robotd's own defaults otherwise (deploy/robotd.toml). The board the emulated duck is: a Zero 3W
# robot, whose IMU board stands on edge (duck-sim --imu-mount zero3).
[board]
version = "zero3"

[bus]
port = "$PORT"

[policy]
enabled = true
walk = "$POLICIES/velstand.onnx"
stand = "none"
sitstand = "$POLICIES/alpha_sitstand.onnx"
ground_pick = "$POLICIES/alpha_ground_pick.onnx"
kick_left = "$POLICIES/ball_kick_left.onnx"
kick_right = "$POLICIES/ball_kick_right.onnx"
roulade = "$POLICIES/roulade.onnx"

[audio]
device = "default"

[emotions]
dir = "$REPO/robotd/emotions"

[theremin]
socket = "$STATE/tof.sock"
TOML

say "starting robotd on $PORT (the real DynamixelIo path)"
DUCK_IDENTITY="${DUCK_IDENTITY:-duck-sim}" DUCK_RUNTIME_DIR="$STATE" ORT_DYLIB_PATH="$ORT" \
    RUST_LOG="${RUST_LOG:-info}" "$TARGET/debug/robotd" --params "$STATE/robotd.toml" --socket "$SOCK"
