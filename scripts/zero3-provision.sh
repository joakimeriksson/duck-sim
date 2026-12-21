#!/bin/sh
# Runs INSIDE the privileged Linux container that scripts/zero3-image.sh starts: puts the robot's
# software onto Armbian's own Radxa Zero 3 image, where Pollen's install.sh and setup-board.sh put
# it on a real dev board. Nothing of Armbian is replaced: the kernel, the userland and systemd are
# the image's.
#
#   /opt/robot/daemon/current/bin/robotd, robotctl     this checkout's robotd, built for aarch64
#   /opt/robot/daemon/current/emotions/                the emotions the release ships
#   /opt/robot/policies/current/                       the official policy set (seed-policies.sh)
#   /usr/lib/aarch64-linux-gnu/libonnxruntime.so.1     the runtime robotd.service names
#   /etc/robot/robotd.toml                             deploy/robotd.toml as it ships (bus: /dev/ttyS2)
#   robotd.service, enabled; the robot group           robotd/systemd, updater/systemd/sysusers.d
#   no getty on ttyS2; armbianEnv as setup-board.sh    UART2 is the servo bus
#   no first-login wizard; root on the console         what the Armbian imager's profile does
#   /usr/local/bin/duck                                duck-sim's bench helper for robotd's socket
#   duck-remote.service                                duck-sim's remote line: ttyS4 (UART4) to robotd's socket
set -eu
IMG="$1"
R=/mnt/rootfs
REPO=/duck/upstream/microduck
say() { printf '== %s\n' "$*"; }

say "building robotd and robotctl (release, aarch64 Linux)"
(cd "$REPO" && cargo build --release -p robotd -p robotctl 2>&1 | tail -1)

OFF=$(python3 - "$IMG" <<'PY'
import struct, sys
f = open(sys.argv[1], "rb"); f.seek(512); h = f.read(92)
lba = struct.unpack("<Q", h[72:80])[0]; n, size = struct.unpack("<II", h[80:88]); f.seek(lba * 512)
for _ in range(n):
    e = f.read(size)
    if e[56:128].decode("utf-16le").rstrip("\0") == "rootfs":
        print(struct.unpack("<Q", e[32:40])[0] * 512); break
PY
)
[ -n "$OFF" ] || { echo "no rootfs partition in $IMG" >&2; exit 1; }
mkdir -p "$R"
mount -o loop,offset="$OFF" "$IMG" "$R"
trap 'sync; umount "$R"' EXIT
say "mounted the image's rootfs (offset $OFF): $(df -h "$R" | awk 'NR==2 {print $4 " free"}')"

say "robotd release"
REL="$R/opt/robot/daemon/releases/duck-sim"
rm -rf "$REL"; install -d "$REL/bin"
install -m 755 "$CARGO_TARGET_DIR/release/robotd" "$CARGO_TARGET_DIR/release/robotctl" "$REL/bin/"
cp -r "$REPO/robotd/emotions" "$REL/emotions"
ln -sfn releases/duck-sim "$R/opt/robot/daemon/current"

if [ ! -e "$R/opt/robot/policies/current/manifest.json" ]; then
    say "official policy set"
    sh "$REPO/scripts/seed-policies.sh" "$R/opt/robot/policies"
fi

say "onnxruntime"
ORT=$(ls /opt/ort/lib/python3*/site-packages/onnxruntime/capi/libonnxruntime.so.1.* | head -1)
install -m 644 "$ORT" "$R/usr/lib/aarch64-linux-gnu/"
ln -sfn "$(basename "$ORT")" "$R/usr/lib/aarch64-linux-gnu/libonnxruntime.so.1"

say "configuration and the service"
install -d "$R/etc/robot"
install -m 644 "$REPO/deploy/robotd.toml" "$R/etc/robot/robotd.toml"
# declared, as provision-board.sh --board does: otherwise `robotctl health` stops to ask
sed -i 's/^# version = "zero3"$/version = "zero3"/' "$R/etc/robot/robotd.toml"
grep -q '^version = "zero3"$' "$R/etc/robot/robotd.toml"
install -m 644 "$REPO/robotd/systemd/robotd.service" "$R/etc/systemd/system/robotd.service"
install -d "$R/etc/systemd/system/multi-user.target.wants"
ln -sfn ../robotd.service "$R/etc/systemd/system/multi-user.target.wants/robotd.service"
install -m 644 "$REPO/updater/systemd/sysusers.d/robot.conf" "$R/usr/lib/sysusers.d/robot.conf"

install -m 755 /duck/scripts/guest/duck "$R/usr/local/bin/duck"   # bench helper: duck walk, duck enable
# duck-sim's remote-control line: the page's keys over the emulator's UART4 to robotd's socket
install -m 755 /duck/scripts/guest/duck-remote "$R/usr/local/bin/duck-remote"
install -m 644 /duck/scripts/guest/duck-remote.service "$R/etc/systemd/system/duck-remote.service"
ln -sfn ../duck-remote.service "$R/etc/systemd/system/multi-user.target.wants/duck-remote.service"

say "setup-board.sh: UART2 is the servo bus"
ln -sfn /dev/null "$R/etc/systemd/system/serial-getty@ttyS2.service"
ENV="$R/boot/armbianEnv.txt"
sed -i 's/^console=.*/console=display/; s/^overlay_prefix=rk35xx$/overlay_prefix=rk3568/' "$ENV"
grep -q '^overlays=' "$ENV" || echo 'overlays=uart2-m0' >> "$ENV"

say "first login: none (the console logs in as root)"
rm -f "$R/root/.not_logged_in_yet"
echo microduck > "$R/etc/hostname"
sed -i 's/radxa-zero3/microduck/g' "$R/etc/hosts"

say "done: $(du -sh "$REL" | cut -f1) of robot software, $(df -h "$R" | awk 'NR==2 {print $4 " free"}')"
