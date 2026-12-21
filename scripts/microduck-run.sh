#!/bin/sh
# The whole Microduck as it ships, emulated: sbc-emu's `microduck` board (Seeed's RK3566 board with
# the V1.0 face board) boots Pollen's own microduck_yocto image, unmodified, from RAUC slot A, and
# its robotd drives duck-sim's servo bus on UART3 (/dev/ttyS2) over the clocked link, so the
# MuJoCo world runs on the board's clock.
#
#   sh scripts/microduck-image.sh   # once: fetch and check Pollen's face-board-v1 release image
#   sh scripts/microduck-run.sh     # the duck and its console at http://127.0.0.1:8100/
#
# The image's root account is locked (as shipped), so the console is systemd's debug shell, a
# root shell on ttyS3 asked for on the kernel command line (systemd.debug_shell): nothing on the
# image changes. ` on the page opens it: `robotctl health`, `systemctl status robotd`.
#
# The page drives the duck as a gamepad would: a PC is plugged into its USB-C port (sbc-emu
# --usb-device), the image's own gadget gives it a network link and a DHCP lease, and duck-sim
# sends Pollen's UDP pad datagrams to netpadd over it (host port $PAD is the board's 4210).
# The speaker (the RK809 behind I2S1) plays in the page: sbc-emu streams it to duck-sim on $SPK.
# netpadd is off on a shipped duck: scripts/microduck-setup.txt switches it on, from the console,
# in the writable config layer on the data partition, as `robotctl configure` would.
#
# Radios: the WQ9201S's Bluetooth comes up by itself (Pollen's wq9201s-bt attaches hci0 on ttyS1;
# btd serves its GATT). Its Wi-Fi has an access point in range, $WIFI_SSID (WPA2-PSK), with DHCP
# behind it: the setup joins it with nmcli (the profile lands on the data partition, as Pollen's
# onboarding puts it there) and opens ssh on Wi-Fi until reboot (Pollen's /run/microduck-ssh-wifi).
# Host port $WIFI_SSH reaches the duck's sshd over Wi-Fi. The duck does not reach the host's
# network or the internet (sbc-emu --wifi-nat stays off).
#
# Identity: sbc-emu plays the factory (--identity): the RK3566's OTP chip id, from which the image
# derives the duck's serial and first name, and the ID EEPROM with its label serial and setup code.
# Kept in run/microduck-identity.txt so the duck keeps its name and key between runs.
# Camera: the head camera's picture (MuJoCo, rendered by duck-sim on $CAM) is what the emulated
# GC2093 sensor sees; Pollen's mediad captures it through the ISP and streams it over WebRTC.
# Its console (Pollen's page, as `duckctl open` serves it) is at http://$HTTP/duck-console/, through
# the duck's authenticated gateway (host port $GATEWAY reaches its 9443 over Wi-Fi).
# Extra arguments go to sbc-emu. The eMMC image is not written to: every run boots it as shipped.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SBC="${SBC_EMU:-$(cd "$(dirname "$0")/../.." && pwd)/sbc-emu}"   # sbc-emu beside duck-sim, or SBC_EMU
[ -f "$SBC/rk3588/src/rk3566.rs" ] || { echo "no sbc-emu with the RK3566 boards at $SBC: set SBC_EMU to a checkout with them (sbc-emu PR #162, until it is merged)" >&2; exit 1; }
IMG="${IMG:-$SBC/cache/microduck/microduck-image-microduck-face-board-v1.rootfs-20261214114550.wic}"
BUS="${DUCK_BUS:-127.0.0.1:7820}"
HTTP="${DUCK_HTTP:-127.0.0.1:8100}"
PAD="${DUCK_PAD:-127.0.0.1:4210}"
SPK="${DUCK_SPEAKER:-127.0.0.1:7830}"
WIFI_SSID="${DUCK_WIFI_SSID:-duck-sim}"
WIFI_PSK="${DUCK_WIFI_PSK:-quackquack}"
WIFI_SSH="${DUCK_WIFI_SSH:-127.0.0.1:2222}"
GATEWAY="${DUCK_GATEWAY:-127.0.0.1:9443}"
CAM="${DUCK_CAMERA:-127.0.0.1:7840}"
IDENTITY="${DUCK_IDENTITY:-$ROOT/run/microduck-identity.txt}"
# the logs: run/$NAME-sim.log (sbc-emu) and run/$NAME-console.log (the board's console)
NAME="${DUCK_RUN_NAME:-microduck}"
# the console setup joins the access point with these
export DUCK_WIFI_SSID="$WIFI_SSID" DUCK_WIFI_PSK="$WIFI_PSK"
EMU="$SBC/target/release/sbc-emu"

[ -f "$IMG" ] || { echo "no image at $IMG: run sh scripts/microduck-image.sh first" >&2; exit 1; }
[ -x "$EMU" ] || (cd "$SBC" && cargo build --release -p sbc-emu)

mkdir -p "$ROOT/run"
echo "duck-sim: the duck and its console at http://$HTTP/ (log: run/$NAME-sim.log, console: run/$NAME-console.log)"
cd "$ROOT"
# Seeed's board lies flat in the body: robotd decodes the IMU board with its BETA_MOUNT
exec uv run duck-sim --no-pty --sbc "$BUS" --http "$HTTP" --imu-mount beta --charger \
    --netpad "$PAD" --console-setup scripts/microduck-setup.txt --speaker "$SPK" \
    --board-label "Microduck (emulated RK3566) · microduck OS debug shell, ttyS3 · robotd drives the bus on ttyS2 · the page is a gamepad on netpadd over USB-C · Wi-Fi joins $WIFI_SSID · Bluetooth hci0 on ttyS1" \
    --console-log "run/$NAME-console.log" --camera-feed "$CAM" --duck-console "$IDENTITY" ${DUCK_SIM_ARGS:-} \
    -- "$EMU" run --board microduck --emmc "$IMG" --ram-mb 1024 \
       --dynamixel "clocked:$BUS" --usb-device-fwd "udp:$PAD-:4210" --audio-out "tcp:$SPK" \
       --wifi "ssid=$WIFI_SSID,psk=$WIFI_PSK" --wifi-fwd "tcp:$WIFI_SSH-:22" --wifi-fwd "tcp:$GATEWAY-:9443" \
       --identity "$IDENTITY" --camera-feed "tcp:$CAM" \
       --append "systemd.debug_shell=ttyS3 systemd.mask=serial-getty@ttyS3.service" "$@" 2> "run/$NAME-sim.log"
