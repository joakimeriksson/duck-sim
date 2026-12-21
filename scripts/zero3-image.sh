#!/bin/sh
# The Microduck's SD card for the emulated Radxa Zero 3W (sbc-emu --board radxa-zero3).
#
#   sh scripts/zero3-image.sh            # -> $IMGDIR/microduck.img
#
# Armbian 26.8.1 for the Radxa Zero 3, Trixie, Rockchip's 6.1.115 kernel: the image and kernel
# Pollen's updater-design.md names. Fetched and checksummed once, then cloned and provisioned in a
# privileged Linux container (scripts/zero3-provision.sh: robotd, the policies, onnxruntime, its
# config and service, the console off UART2). Needs Docker; builds robotd in the duck-sim-robotd
# image (docker/robotd.Dockerfile), sharing its cargo volumes with scripts/robotd-docker.sh.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SBC="${SBC_EMU:-$(cd "$(dirname "$0")/../.." && pwd)/sbc-emu}"   # sbc-emu beside duck-sim, or SBC_EMU
[ -f "$SBC/rk3588/src/rk3566.rs" ] || { echo "no sbc-emu with the RK3566 boards at $SBC: set SBC_EMU to a checkout with them (sbc-emu PR #162, until it is merged)" >&2; exit 1; }
IMGDIR="${IMGDIR:-$SBC/cache/radxa-zero3}"
BASE=Armbian_26.8.1_Radxa-zero3_trixie_vendor_6.1.115_minimal.img
SHA=e78de9cb4b2d8ff1710c65c509d08faef1ba88c07fc3276b9dd637597e8234e8
URL="https://archive.armbian.com/radxa-zero3/archive/$BASE.xz"
OUT="$IMGDIR/microduck.img"
say() { printf '== %s\n' "$*"; }

mkdir -p "$IMGDIR"
if [ ! -f "$IMGDIR/$BASE" ]; then
    [ -f "$IMGDIR/$BASE.xz" ] || { say "fetching $BASE.xz"; curl -fL -o "$IMGDIR/$BASE.xz" "$URL"; }
    [ "$(shasum -a 256 "$IMGDIR/$BASE.xz" | cut -d' ' -f1)" = "$SHA" ] || { echo "checksum mismatch: $IMGDIR/$BASE.xz" >&2; exit 1; }
    say "decompressing"; xz -dk "$IMGDIR/$BASE.xz"
fi

say "cloning the image"
rm -f "$OUT.tmp"
cp -c "$IMGDIR/$BASE" "$OUT.tmp" 2>/dev/null || cp "$IMGDIR/$BASE" "$OUT.tmp"
# a 1 GiB larger card: Armbian's first boot grows its root partition into it, as on a real one
python3 -c "import os,sys; p=sys.argv[1]; os.truncate(p, os.path.getsize(p) + (1 << 30))" "$OUT.tmp"

docker image inspect duck-sim-robotd >/dev/null 2>&1 || docker build -t duck-sim-robotd -f "$ROOT/docker/robotd.Dockerfile" "$ROOT/docker"
docker run --rm --privileged \
    -v "$ROOT:/duck" -v "$IMGDIR:/img" \
    -v duck-sim-cargo:/usr/local/cargo/registry -v duck-sim-target:/target -e CARGO_TARGET_DIR=/target \
    duck-sim-robotd sh /duck/scripts/zero3-provision.sh /img/microduck.img.tmp
mv "$OUT.tmp" "$OUT"
say "ready: $OUT"
