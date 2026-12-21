#!/bin/sh
# Fetch Pollen's own Microduck OS image (microduck_yocto, the face-board-v1 build) and check it:
# the .wic.zst from the GitHub release, its published SHA-256, then decompressed next to it.
# The image is used as shipped: scripts/microduck-run.sh boots it read-only (an in-memory
# overlay takes the writes).
#
#   sh scripts/microduck-image.sh          # into $SBC_EMU/cache/microduck (sbc-emu's cache)
#
# MICRODUCK_OS=v1.5.0 and MICRODUCK_STAMP pick another release.
set -eu
SBC="${SBC_EMU:-$(cd "$(dirname "$0")/../.." && pwd)/sbc-emu}"   # sbc-emu beside duck-sim, or SBC_EMU
[ -f "$SBC/rk3588/src/rk3566.rs" ] || { echo "no sbc-emu with the RK3566 boards at $SBC: set SBC_EMU to a checkout with them (sbc-emu PR #162, until it is merged)" >&2; exit 1; }
DIR="${DIR:-$SBC/cache/microduck}"
TAG="${MICRODUCK_OS:-v1.5.0}"
STAMP="${MICRODUCK_STAMP:-20261214114550}"
NAME="microduck-image-microduck-face-board-v1.rootfs-$STAMP.wic"
BASE="https://github.com/pollen-robotics/microduck_yocto/releases/download/microduck-os-$TAG"

mkdir -p "$DIR"
cd "$DIR"
if [ -f "$NAME" ]; then
    echo "already there: $DIR/$NAME"
    exit 0
fi
command -v zstd >/dev/null || { echo "needs zstd (brew install zstd)" >&2; exit 1; }
echo "fetching $NAME.zst from $BASE"
curl -fL --retry 3 -o "$NAME.zst.sha256sum" "$BASE/$NAME.zst.sha256sum"
curl -fL --retry 3 -C - -o "$NAME.zst" "$BASE/$NAME.zst"
want=$(cut -d' ' -f1 "$NAME.zst.sha256sum")
have=$(shasum -a 256 "$NAME.zst" | cut -d' ' -f1)
[ "$want" = "$have" ] || { echo "SHA-256 mismatch: $have, the release says $want" >&2; exit 1; }
echo "SHA-256 ok ($have); decompressing"
zstd -d -o "$NAME.part" "$NAME.zst"
mv "$NAME.part" "$NAME"
echo "ready: $DIR/$NAME"
