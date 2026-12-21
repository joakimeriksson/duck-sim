#!/bin/sh
# The whole Microduck, emulated: the Radxa Zero 3W (sbc-emu, RK3566) boots the Microduck card and
# runs Pollen's robotd on its UART2, which is duck-sim's servo bus on the clocked link, so the
# MuJoCo world runs on the board's clock.
#
#   sh scripts/zero3-image.sh     # once: the card (Armbian + robotd + policies), needs Docker
#   sh scripts/zero3-run.sh       # the duck and Armbian's console at http://127.0.0.1:8100/
#
# On the page: Space stands the duck up (robot.enable, the gamepad's Start) and then sits/stands it,
# WASD walks, IJKL looks, 1-9 are emotions: robotd calls, over the board's UART4 (duck-remote on the
# card). ` opens Armbian's console (root is logged in): `duck walk 0.3 0 8`, `systemctl status
# robotd`, `/opt/robot/daemon/current/bin/robotctl health`. Run from a terminal, that terminal is
# the console too, and Ctrl-A x there quits.
# Extra arguments go to sbc-emu (e.g. --script scripts/zero3-showcase.txt). The card is not
# written to: every run boots it as built (sbc-emu's --sd-persist would keep the guest's writes).
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SBC="${SBC_EMU:-$(cd "$(dirname "$0")/../.." && pwd)/sbc-emu}"   # sbc-emu beside duck-sim, or SBC_EMU
[ -f "$SBC/rk3588/src/rk3566.rs" ] || { echo "no sbc-emu with the RK3566 boards at $SBC: set SBC_EMU to a checkout with them (sbc-emu PR #162, until it is merged)" >&2; exit 1; }
IMG="${IMG:-$SBC/cache/radxa-zero3/microduck.img}"
BUS="${DUCK_BUS:-127.0.0.1:7820}"
REMOTE="${DUCK_REMOTE:-127.0.0.1:7821}"
HTTP="${DUCK_HTTP:-127.0.0.1:8100}"
EMU="$SBC/target/release/sbc-emu"

[ -f "$IMG" ] || { echo "no card at $IMG: run sh scripts/zero3-image.sh first" >&2; exit 1; }
[ -x "$EMU" ] || (cd "$SBC" && cargo build --release -p sbc-emu)

mkdir -p "$ROOT/run"
echo "duck-sim: the duck and Armbian's console at http://$HTTP/ (log: run/zero3-sim.log, console: run/zero3-console.log)"
cd "$ROOT"
exec uv run duck-sim --no-pty --sbc "$BUS" --remote "$REMOTE" --http "$HTTP" \
    --console-log run/zero3-console.log ${DUCK_SIM_ARGS:-} \
    -- "$EMU" run --board radxa-zero3 --sd "$IMG" --ram-mb 2048 \
       --dynamixel "clocked:$BUS" --uart4 "$REMOTE" "$@" 2> run/zero3-sim.log
