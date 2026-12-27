# duck-sim: Pollen Robotics' Microduck, emulated at its servo bus

> An independent, non-commercial project: not affiliated with or endorsed by Pollen Robotics.

The Microduck is a 25 cm, 800 g biped from Pollen Robotics (Hugging Face). On the robot,
the duck's software never talks to anything except one serial line:

| On the robot | Emulated here by | Software |
|---|---|---|
| Radxa Zero 3W (Rockchip RK3566) running `robotd` | [sbc-emu](https://github.com/joakimeriksson/sbc-emu)'s `radxa-zero3` board: Armbian booting on an emulated RK3566 (or, more simply, the host or a Linux container) | Pollen's [microduck](https://github.com/pollen-robotics/microduck) `robotd`, unmodified (Apache-2.0) |
| 15× ROBOTIS XL330-M288 on `/dev/ttyS2`, Dynamixel protocol 2.0 at 1 Mbps, IDs 10–14, 20–24, 30–34 | `ducksim/xl330.py`: their control tables, through MuJoCo actuators | |
| The `imu_to_dxl` v2 board (LSM6DSV16X) on the same bus as ID 200 | `ducksim/imu_board.py`: gyro and SFLP quaternion block at register 124 | |
| The body, the floor, the battery, the heat | `ducksim/world.py`: MuJoCo with Pollen's MJCF ([microduck_rl](https://github.com/pollen-robotics/microduck_rl)) | |

Pollen has its own simulation, `robotd --sim` against `duck-body`. It replaces the bus with a JSON
call above the driver. Their design doc lists what that leaves out: "the Dynamixel bus driver, …
thermals and battery". duck-sim emulates that layer. The emulated devices answer the bytes
rustypot puts on the wire, including the fast sync read (0x8A) of all sixteen devices every 20 ms,
sync writes, EEPROM checks and corrections, homing offsets, the V4 impact-guard switch, reboots, and a
factory-fresh servo at 57 600 baud for the adoption flow. The serial port is the boundary, as
the UART between the Orin and the ESP32 is in [roversim](https://github.com/joakimeriksson/ugv-rover-twin). And the computer is
emulated too: sbc-emu's RK3566 boots Pollen's own `microduck_yocto` image, unmodified, and its
`robotd` drives this bus ([below](#run-the-microduck-as-it-ships)).

## Run: the Microduck as it ships

The emulated board is [sbc-emu](https://github.com/joakimeriksson/sbc-emu), checked out and built
(`cargo build --release`) beside this one as `../sbc-emu`, or wherever `SBC_EMU` points. Its `main`
has the RK3566 boards and the Microduck.

```sh
sh scripts/fetch-upstream.sh        # Pollen's repos, policy set and console page into upstream/
uv sync
sh scripts/microduck-image.sh       # once: Pollen's face-board-v1 release image (microduck-os 1.5.0)
sh scripts/microduck-run.sh         # the duck at http://127.0.0.1:8100/ (boots in about 80 s)
```

sbc-emu's `microduck` board boots the release image from its eMMC as shipped, and every daemon on it
runs against emulated hardware:
- `robotd` drives this bus on UART3, over the clocked link;
- `mediad` streams the head camera (GC2093 → ISP → H.264) over WebRTC;
- the RK809 plays the duck's voice in the page;
- Wi-Fi, Bluetooth, NFC, time of flight, the head IMU, the face LEDs and the button all work.

sbc-emu's [`docs/microduck.md`](https://github.com/joakimeriksson/sbc-emu/blob/main/docs/microduck.md) has the device list, the world
link and what is not modelled (the NPU, above all).

On the page, Space stands the duck up, WASD walks, IJKL looks, 1–9 play emotions, and **`** opens
a root shell on the board's console. **http://127.0.0.1:8100/duck-console/** is Pollen's own
console: the page a `duckctl` of the duck's release (daemon 0.24.2) serves, through the duck's
authenticated gateway. It has the live camera, telemetry, posture buttons, skills and sounds, and
W/A/S/D driving over the WebRTC control channel.

**A two-minute film** of all of it: `node scripts/film-demo.mjs` while the duck runs (about two and
a half minutes). It films in a headless Chrome of its own (a desktop window stops drawing when
covered), with Pollen's console in a window of its own, and leaves `run/demo-*.webm`. The scenes
are in `viewer/demo.js`: how the pieces fit, the boot, walking with the servo table, the clocked
bus, Pollen's console (driving, looking, a skill, a sound), the head IMU beside the physics, the
radios, the LEDs, and the repositories it all comes from. To make an MP4:

```sh
ffmpeg -i run/demo-*.webm -c:v libx264 -crf 20 -pix_fmt yuv420p -r 30 -c:a aac -movflags +faststart duck-sim-demo.mp4
```

`scripts/film-music.py` writes an original background track for it (synthesised, no samples); its
docstring has the ffmpeg line that mixes it under the duck's own sound, ducking under its voice.

## Run: in the browser

**Hosted on GitHub Pages: <https://joakimeriksson.github.io/duck-sim/>** (the quick duck, at once)
and [`?os`](https://joakimeriksson.github.io/duck-sim/?os) (Pollen's own OS, from a copy of its image
you download from Pollen: the page says where). Its [credits page](https://joakimeriksson.github.io/duck-sim/credits.html)
lists what it carries and under which licence: Pollen's 3D models are CC BY-NC-SA 4.0, so the
site is non-commercial and credits them.

`web/` is duck-sim without duck-sim's server: the same page (`viewer/index.html`), with MuJoCo's
WebAssembly build ([`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco), the version the
Python side uses) and a JavaScript twin of the world and its bus (`web/world.js`, checked byte for
byte against the Python one) in a worker. It has two minds for the duck's bus:

- **`index.html`, the quick duck:** duck-sim's pilot (`web/pilot.js`, the twin of
  `ducksim/pilot.py`) flies Pollen's policies in [onnxruntime-web](https://www.npmjs.com/package/onnxruntime-web),
  at real time, from the moment the page loads. No OS image is needed.
- **`index.html?os`, Pollen's own OS:** sbc-emu's WebAssembly build boots Pollen's
  `microduck_yocto` image, unmodified, on its emulated RK3566, with the world on its servo bus the
  clocked way (`web/duck-host.js`). The page asks for the image's `.wic` (a file from your disk,
  read in pieces as the board asks for them, or a URL that answers range requests), or
  `?image=URL` boots it at once. The head camera's picture is rendered in the page for the
  emulated sensor, the speaker plays in the page, and the keys reach `robotd` as a gamepad over
  the emulated USB-C link, as with the native board.

```sh
sh scripts/fetch-upstream.sh                              # Pollen's repos and policies (once)
SBC_EMU=../sbc-emu sh scripts/web-build.sh                # web/dist: the page, the world, the emulator
uv run python scripts/web-serve.py                        # http://127.0.0.1:8790/  (and /?os)
uv run python scripts/web-assets.py --reference           # once, for the tests: Python's answers
cd web && npm test                                        # the world, the bus and the pilot against Python
```

`web-build.sh` links Pollen's image into `web/dist` when it finds it (sbc-emu's
`cache/microduck/*.wic`, or `DUCK_IMAGE`), so `/?image=image.wic` boots it. `node web/boot.mjs`
boots the same thing headless and checks that the duck stands and walks.

`sh scripts/web-publish.sh` puts `web/dist` on the `gh-pages` branch, which GitHub Pages serves,
without the image's link. It publishes only a build of pushed commits (`web/dist/build.json`
records them), and stops if a file names a path under your home directory or holds your git email.
To keep paths out, `web-assets.py` names the meshes in the world file from `upstream/`, and
`web-build.sh` builds the WebAssembly module with `--remap-path-prefix`.

How fast, measured on an M-series MacBook (one core each, the machine otherwise busy):
- **The quick duck** keeps real time: 50 ticks a second, four MuJoCo steps each (about 1.5 ms
  of work per tick), with nothing late.
- **Pollen's OS** in `node web/boot.mjs`: about 70 million emulated instructions a second with
  sbc-emu's JIT, which turns hot blocks of ARM code into WebAssembly modules. Booting to a duck
  `robotd` drives takes about 7 minutes (the board runs at about 0.04× real time while all four
  cores are busy starting services, faster where they wait). Then `robotd` keeps its loop at
  50.0 of 50.0 Hz with none missed, and the duck stands and walks at about 0.3× real time: the
  world follows the board's clock, so it is slow motion, not a stumbling duck.
- **In Chrome** the same, a little slower: 40–80 million instructions a second, ready to drive
  after 17.5 minutes (with another emulator running beside it for part of that), then standing
  on Space and walking on W at about 0.3× real time. Inside, the booted board is 93% idle
  (`robotd` and Rockchip's camera 3A daemon about 5% each, the kernel as much again): that small
  load is about 260 million instructions a second of the emulated A55s, which one WebAssembly
  thread runs at 60–80 million.

The hosted site carries Pollen's meshes (CC BY-NC-SA 4.0, inside the world model) and their
policies and emotions (Apache-2.0), credited on its credits page. Pollen's image is never hosted:
it is theirs to distribute, so a visitor brings their own copy.

## Run: robotd on Armbian, the emulated Radxa Zero 3W

The older setup: Armbian on a Radxa Zero 3W card, with only `robotd` installed.

```sh
sh scripts/fetch-upstream.sh        # Pollen's repos and policy set into upstream/
uv sync
sh scripts/zero3-image.sh           # once, needs Docker: the duck's microSD card
sh scripts/zero3-run.sh             # the duck and Armbian's console at http://127.0.0.1:8100/
```

On the page, once the board has booted (about 80 s):
- **Space** stands the duck up. It is `robot.enable`, the gamepad's Start; after that, Space sits and stands (`robot.do sit_toggle`).
- **WASD** walks (`robot.move` at 10 Hz) and **IJKL** looks (`robot.head`).
- **1–9** and the buttons play emotions (`robot.do`). Every key is a call to the real `robotd` inside the board.
- **`** opens Armbian's serial console in a terminal (root is logged in). There, `duck walk 0.3 0 8`
  walks the duck (vx m/s, yaw rad/s, seconds) and `/opt/robot/daemon/current/bin/robotctl health`
  is `robotd`'s own account.

Run from a terminal, that terminal is the console too, and Ctrl-A x quits. Unattended:
`--script scripts/zero3-demo.txt --timeout 300`, or `--script scripts/zero3-showcase.txt` for a duck
that walks loops until stopped.

What runs, and where:

| | |
|---|---|
| The card | Armbian 26.8.1 for the Radxa Zero 3, Debian 13 Trixie, Rockchip's 6.1.115 kernel: the OS Pollen's dev boards run (`updater-design.md`), fetched and checksummed, unmodified. `zero3-image.sh` adds what Pollen's `install.sh` and `setup-board.sh` add: `robotd` and `robotctl` built for aarch64 from `upstream/microduck`, the emulated release's emotions, the official policy set (`seed-policies.sh`), onnxruntime, `/etc/robot/robotd.toml` (board `zero3`, bus `/dev/ttyS2`), `robotd.service` enabled, the `robot` group, and no getty on UART2. Plus `/usr/local/bin/duck`, a bench helper for `robotd`'s socket (`scripts/guest/duck`); robotctl has no move command |
| The board | sbc-emu `--board radxa-zero3`: four Cortex-A55, GIC-600, the DW UARTs and SD host at the RK3566's addresses, the kernel and initramfs from the card, a generated DT with the root `compatible` of Armbian's own (`radxa,zero3-aic8800ds2`), so `robotd` detects a `zero3` |
| The bus | UART2 (`/dev/ttyS2`, the kernel's `8250_dw`) on duck-sim's **clocked link**: `duck-sim --sbc HOST:PORT` and `sbc-emu --dynamixel clocked:HOST:PORT`. The console is UART3 |
| The console | duck-sim starts the board itself (`duck-sim ... -- sbc-emu run ...`) on a pty. The page streams it (`/console`) into an xterm.js terminal and types into it (`ducksim/board.py` `Console`) |
| The page's keys | UART4 (`/dev/ttyS4`, `sbc-emu --uart4 HOST:PORT`) is a raw line to duck-sim's `--remote` server. On the card, `duck-remote.service` pipes it to `robotd`'s socket, so the page's keys are JSON-RPC calls to `robotd` (`ducksim/board.py` `Remote`). This path is duck-sim's addition: a real duck gets the same calls from its console (`mediad`) or the gamepad (`padd`) |

The clocked link puts the world on the board's clock. The emulator stamps every burst UART2 sends
with its virtual time. duck-sim steps MuJoCo to that time and answers with the reply and the time the
wire would take to carry it. The board holds still until it has the answer. A Dynamixel bus only
speaks when spoken to, so that one exchange is the whole synchronisation. The emulator's speed then
cannot make a control tick late: a slow stretch of emulation is a slow stretch of the world too.
(The raw `--tcp` link has no clock. Physics runs on the host's clock and `robotd` on the board's, so
the board's boot lag and idle catch-up made it miss a quarter of its ticks and drop the duck.) The
emulator holds each burst until the line goes quiet and sends it in one exchange; one per piece the
serial driver writes would cost about 76 round trips per tick. With a clocked bus the emulator also
gets `--no-catch-up`: time the board lost computing, beyond 100 ms, is never raced back. Without
it, the world would fast-forward after the slow boot.

Measured: `robotctl health` reports healthy at 50.0 of 50.0 Hz with 0 missed ticks, and the world
runs at 1.00× real time once the board has booted. The policy stands the duck up from sitting.
WASD walks it 1.0 m in 7 s.

Booting takes about 80 s of wall time (14 s of the board's). It is the emulator computing, not the
duck. This card has only `robotd`, and the Zero 3W board models none of the duck's other hardware:
`robotd` reports each part missing and carries on. The full image above has all of it.

## Run: the demo with the host's pilot

```sh
sh scripts/fetch-upstream.sh        # Pollen's repos and policy set into upstream/
uv sync
uv run duck-sim --pilot             # open http://127.0.0.1:8100/
```

The duck starts seated, the way Pollen's own sim starts it, held in place until torque comes on.
With `--pilot`, Pollen's ONNX policies fly it over the emulated bus. The pilot connects to the bus
over its own socket, runs `robotd`'s bring-up, turns torque on, and then runs the daemon's 50 Hz
loop: one fast sync read of all 16 devices, the 61-value observation, the network, and one sync
write. The duck settles into its seat, rises with `alpha_sitstand`, and stands with `velstand`.

It lives in a living room (`--world livingroom`, the default; `--world bare` is Pollen's floor
alone). The room has a sofa, a coffee table the duck can walk under, a bookshelf, plants, a TV, a
ramp up to a platform, a doorway to a hall, and a ball, toy blocks and a rubber duck that it can push.

| Key | |
|---|---|
| <kbd>W</kbd> <kbd>A</kbd> <kbd>S</kbd> <kbd>D</kbd> | walk and turn: `robot.move` intents at 10 Hz, dropped 0.5 s after you let go, as in `robotd` |
| <kbd>I</kbd> <kbd>J</kbd> <kbd>K</kbd> <kbd>L</kbd> · <kbd>H</kbd> | look up / left / down / right: the head command (`robot.head`) · look ahead again |
| <kbd>1</kbd>–<kbd>9</kbd>, or the buttons | Pollen's emotions (`robot.do yes`): their keyframes drive the head, body and beak through the gait network, and the page plays their sound |
| <kbd>V</kbd> | through the duck's eyes: the head camera full screen (it is always in the corner) |
| <kbd>Space</kbd> | sit down / stand up (the sitstand network's posture flag) |
| <kbd>P</kbd> <kbd>F</kbd> | push the duck sideways / forward |
| <kbd>R</kbd> | put it back where it started, held |
| <kbd>C</kbd> | camera follows the duck, on/off |

The page shows the duck, each servo's torque, gain, Goal PWM, current, temperature and error byte,
the pack's voltage and current, and the bus traffic.

**The head camera** is MuJoCo's `head_camera`, turned to face forward as Pollen's own sim turns it,
and drawn by the page (three.js) at the real lens's ~62° across 16:9. It is a picture for people.
It is not a camera device: on the real duck, `mediad` captures the camera and serves it, and no
`mediad` runs here. With the head at its home pose the camera looks about 40° down, as on the robot.

**The emotions** are the 13 files that ship in `robotd/emotions/`: keyframes and a `.wav`. The
pilot samples them as `emotion.rs` does, with twist zero and the beak 0.1 s ahead of its sound.
`devastated` ends seated. The sound plays as shipped, in the voice of the duck it was designed on.
`robotd` re-sings each emotion in its own duck's voice at startup (the `sounds` crate); that part
does not run here.

`ducksim/pilot.py` is a stand-in for `robotd`'s control loop, built from `duck_control::obs`,
`robotd/src/control.rs` and their numbers. It covers the gait, the seat, the IMU median filter, the
low-pass filters, the seat seeding and the intent expiry. It leaves out safety, fall detection,
skills and IPC. The real daemon is below.

Without the policies, a Python host runs the bus transactions of `duck_control::bus`:

```sh
uv run duck-sim --no-pty --tcp 127.0.0.1:7810 &
uv run python -m ducksim.host 127.0.0.1:7810 --scan   # who answers, at which baud
uv run python -m ducksim.host 127.0.0.1:7810          # robotd's bring-up, torque on, 50 Hz ticks
uv run python -m ducksim.pilot 127.0.0.1:7810 --vx 0.3   # or the policies, from another process
uv run pytest     # framing vs rustypot's vectors, the bus end to end, the duck rising and walking
```

Without `upstream/` the tests that need Pollen's files skip, saying so. CI
(`.github/workflows/ci.yml`) fetches it and runs them all with `NO_SKIPS=1`, so a skip fails there.
It also runs pyflakes (`uvx ruff check`) and builds `tools/duck-console` against the pinned robotd crates.

The world is Pollen's `scene_backlash.xml`, as in their own sim: velstand was trained with gear
backlash and does not step without it. The MJCF's position actuators are not the BAM motor model
the policies were trained with. As in Pollen's sim, the duck walks slower than commanded (about
0.15–0.2 m/s for 0.3 asked), barely steps below about 0.2, and turns weakly on the spot. Turning
while walking arcs well.

### The real `robotd`

`robotd` opens its bus on Linux only (`#[cfg(target_os = "linux")] fn open_bus`). On macOS a pty
would not work anyway: `serialport` sets 1 Mbps with the `IOSSIOSPEED` ioctl, which a pty refuses
with `ENOTTY`. So the daemon runs in Linux:

```sh
# on a Mac: robotd in an arm64 Linux container, bridged to the bus over TCP
uv run duck-sim --no-pty --tcp 0.0.0.0:7810
sh scripts/robotd-docker.sh              # builds the image and robotd once, fetches the policies, starts it
sh scripts/robotd-docker.sh enable       # robot.enable: the policy stands the duck up
sh scripts/robotd-docker.sh walk 0.3     # robot.move vx 0.3 m/s for 8 s
sh scripts/robotd-docker.sh ctl health

# on Linux: directly on the pty
uv run duck-sim &
DUCK_BUS=$PWD/run/ttyDUCK sh scripts/robotd-linux.sh
```

`scripts/robotd-linux.sh` writes a `robotd.toml` for a `zero3` board whose `[bus] port` is the
emulated bus, and names the policies fetched by Pollen's `seed-policies.sh`. Then it starts
`robotd`, which goes through the same `open_bus`, `check_registers`, census and 50 Hz loop as on a robot.

## Options

| | |
|---|---|
| `--tcp HOST:PORT` | serve the bus as raw bytes on TCP too (`--no-pty` for TCP only) |
| `--sbc HOST:PORT` | serve sbc-emu's clocked bus link (`--dynamixel clocked:HOST:PORT`): the world runs on the emulated board's clock (`ducksim/transport.py` `ClockedLink`) |
| `--remote HOST:PORT` | serve the emulated board's UART4 (`sbc-emu --uart4`): the page's keys go to `robotd` |
| `-- COMMAND...` | run the emulated board: its console goes to the page and, from a terminal, to that terminal (`--console-log FILE` also writes it there); duck-sim exits with it |
| `--fresh ID` | replace that joint's servo with a factory-fresh XL330 (ID 1, 57 600 baud, return delay 250, no homing offset), to exercise `robotd`'s motor-swap adoption |
| `--imu-mount zero3\|beta` | how the IMU board sits in the trunk (`robotd` picks the inverse by board) |
| `--keyframe SIT\|STAND\|FOLD\|HOME` | where the duck is placed (default SIT) |
| `--soc 0.9` | battery state of charge at start |
| `--no-wire-time` | answer at once instead of when a 1 Mbps line would have carried the reply |
| `--speed 1.0` | sim seconds per wall second |
| `--trace` | log every packet |
| `--pilot` | fly the duck with Pollen's policies over the bus; WASD and Space on the page |

What is modelled and what is assumed (motor current, heat, pack, the IMU board's unpublished
parts) is in [docs/model.md](docs/model.md).

## Sources

- `robotd`, `duck_control::{bus, imu, model, sim}`: [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck), Apache-2.0
- MJCF and meshes: [pollen-robotics/microduck_rl](https://github.com/pollen-robotics/microduck_rl) `src/mjlab_microduck/robot/microduck/`. The models are CC-BY-NC-SA-4.0 and are fetched, not copied here
- Wire format: [rustypot](https://crates.io/crates/rustypot) 1.8.0 (`dynamixel_protocol/v2.rs`) and the ROBOTIS protocol 2.0 e-manual
- XL330 control table and ratings: ROBOTIS e-manual, XL330-M288-T

## Licence

duck-sim is BSD 3-Clause ([LICENSE](LICENSE)). Nothing of Pollen Robotics' is in this repository:
`scripts/fetch-upstream.sh` fetches their code, models, policies and console page into `upstream/`,
under their own licences (the code Apache-2.0, the robot models CC-BY-NC-SA-4.0), and
`tools/duck-console` compiles duckctl's sources from there.
