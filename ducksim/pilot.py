"""Pollen's ONNX policies flying the emulated duck over its Dynamixel bus.

A stand-in for `robotd`'s control loop, in Python, for demos and tests where `robotd` cannot run
(it opens its bus on Linux only). It reads and writes the bus exactly as `DynamixelIo` does
(`ducksim.host`), and builds the policy's inputs as `duck_control::obs` and `robotd/src/control.rs`
do, with their numbers:

    obs[61] = gyro(3) · gravity(3) · joint pos − home (14, mouth skipped) · joint vel (14)
              · previous raw action (14) · command(13: vx vy vyaw · head 4 · body x y z roll pitch yaw)
    targets = home + scale × action;  walk: scale 0.9, kp 200;  sit/rise (alpha_sitstand): scale 1.0, kp 200
    low-pass: head joints α 0.5, legs α 0.7  (Tuning::default)
    sit/stand: the posture flag rides twist.vx (1 sit, 0 stand); a seated start seeds the previous
              action from the seat (Controller::seed_from_pose), settles 2 s, rises for 1 s, then velstand
    IMU: SflpDecoder's median of three on gyro and gravity (of the raw samples)

    emotions: robotd's `emotion.rs` — the shipped keyframes (robotd/emotions/*.json) drive the
              head command, body pose and beak, twist zero, the beak 0.1 s ahead of its sound;
              "skill": "sit" sits the duck. The sound is the .wav beside them (the page plays it).

What it leaves out of `robotd`: safety clamps, fall detection, the trick skills, odometry and IPC.

    uv run python -m ducksim.pilot 127.0.0.1:7810          # stand up, then take commands
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import host as H

ROOT = Path(__file__).resolve().parent.parent
POLICIES = ROOT / "upstream/policies"
EMOTIONS = ROOT / "upstream/microduck/robotd/emotions"
HOME = np.array(H.HOME)
MOUTH = 9
LEG_AND_TRUNK = [j for j in range(15) if j != MOUTH]      # policy joint order: mouth skipped
HEAD = range(5, 9)

MOUTH_CLOSED = -5.0 * math.pi / 180
MOUTH_OPEN = 30.0 * math.pi / 180
MOUTH_LEAD_S = 0.1
GAIN = 200
DT = 0.02


def emotions() -> list[str]:
    return sorted(p.stem for p in EMOTIONS.glob("*.json") if p.with_suffix(".wav").exists())


class Emotion:
    """One emotion's keyframes, sampled as `Emotion::frame_at` does."""

    def __init__(self, name: str):
        import json
        keys = json.loads((EMOTIONS / f"{name}.json").read_text())["keyframes"]
        self.name = name
        self.keys = [{f: float(k.get(f) or 0.0) for f in ("t", "neck", "head_pitch", "head_yaw", "head_roll",
                                                         "body_z", "body_pitch", "mouth")} for k in keys]
        sit = [k.get("t", 0.0) for k in keys if k.get("skill") == "sit"]
        self.sit_at = sit[0] if sit else None
        self.duration = self.keys[-1]["t"]

    def _around(self, t: float):
        ts = [k["t"] for k in self.keys]
        nxt = next((i for i, x in enumerate(ts) if x >= t), len(ts))
        b = self.keys[min(nxt, len(ts) - 1)]
        a = self.keys[max(nxt - 1, 0)]
        w = (t - a["t"]) / (b["t"] - a["t"]) if b["t"] > a["t"] else 0.0
        return a, b, min(max(w, 0.0), 1.0)

    def frame_at(self, t: float):
        if t > self.duration:
            return None
        a, b, w = self._around(t)
        lerp = lambda f: a[f] + (b[f] - a[f]) * w
        head = np.array([lerp("neck"), lerp("head_pitch"), lerp("head_yaw"), lerp("head_roll")])
        body = np.array([lerp("body_z"), 0.0, lerp("body_pitch")])        # z, roll, pitch
        ma, mb, mw = self._around(t + MOUTH_LEAD_S)
        mouth = min(max(ma["mouth"] + (mb["mouth"] - ma["mouth"]) * mw, 0.0), 1.0)
        return head, body, mouth


def _load(name: str):
    import onnxruntime as ort
    path = POLICIES / f"{name}.onnx"
    if not path.exists():
        raise SystemExit(f"no {path}: run scripts/fetch-upstream.sh (it fetches the policy set)")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.log_severity_level = 3
    return ort.InferenceSession(str(path), opts)


class Brain:
    """robotd's controller, reduced to the gait and the seat."""

    def __init__(self, seated: bool = True):
        self.walk = _load("velstand")
        self.sitstand = _load("alpha_sitstand")
        self.mode = "sit" if seated else "walk"   # sit → rise → walk
        self.rise_left = 0.0
        self.sit_settle = 2.0 if seated else 0.0  # sitstand ramp_s: settle in the seat first
        self.auto_rise = seated
        self.last_action = np.zeros(15, dtype=np.float32)
        self.previous = None
        self.twist = np.zeros(3)
        self.twist_until = float("inf")   # robotd drops an intent 500 ms after the last one
        self.head = np.zeros(4)
        self.body = np.zeros(3)            # z, roll, pitch: the standing body pose
        self.mouth = 0.0                   # 0 closed .. 1 open
        self.emotion: Emotion | None = None
        self.emotion_t = 0.0
        self.emotion_seq = 0               # counts plays, so a page knows when to start the sound
        self.last_emotion = None
        self.gyro_hist = [np.zeros(3), np.zeros(3)]
        self.grav_hist = [np.array([0, 0, -1.0])] * 2
        self.seed_pending = seated

    def seed_from_pose(self, pos) -> None:
        """Controller::seed_from_pose: a robot found seated starts from the seat it holds, not from
        an action that says "I just commanded home" (the sitstand network runs at scale 1)."""
        pos = np.asarray(pos)
        self.last_action = (pos - HOME).astype(np.float32)
        self.last_action[MOUTH] = (MOUTH_CLOSED - HOME[MOUTH])
        self.previous = pos.copy()

    def sit_toggle(self) -> None:
        if self.mode == "walk":
            self.mode, self.sit_settle, self.auto_rise = "sit", 2.0, False
        elif self.mode == "sit" and self.sit_settle <= 0:
            self.mode, self.rise_left = "rise", 1.0

    def step(self, gyro, gravity, pos, vel) -> tuple[np.ndarray, str]:
        if self.seed_pending:
            self.seed_from_pose(pos)
            self.seed_pending = False
        # SflpDecoder's spike rejection: a median of three per component.
        gyro_raw, gravity_raw = np.asarray(gyro, float), np.asarray(gravity, float)
        gyro = np.median([*self.gyro_hist, gyro_raw], axis=0)
        gravity_m = np.median([*self.grav_hist, gravity_raw], axis=0)
        self.gyro_hist = [self.gyro_hist[1], gyro_raw]       # the raw samples, not the medians
        self.grav_hist = [self.grav_hist[1], gravity_raw]

        if self.mode == "sit" and self.auto_rise and self.sit_settle <= 0:
            self.mode, self.rise_left, self.auto_rise = "rise", 1.0, False
        if self.mode == "rise" and self.rise_left <= 0:
            self.mode = "walk"

        if time.monotonic() > self.twist_until:
            self.twist[:] = 0.0
        twist = self.twist.copy()
        head, body, mouth = self.head, self.body, self.mouth
        if self.emotion is not None:
            frame = self.emotion.frame_at(self.emotion_t)
            sit_at = self.emotion.sit_at
            if sit_at is not None and self.emotion_t >= sit_at and self.mode == "walk":
                self.mode, self.sit_settle, self.auto_rise = "sit", 2.0, False
            self.emotion_t += DT
            if frame is None:
                self.emotion = None
            else:
                head, body, mouth = frame
                twist = np.zeros(3)
        if self.mode == "sit":
            twist = np.array([1.0, 0.0, 0.0])
        elif self.mode == "rise":
            twist = np.zeros(3)
        if self.mode != "walk":
            head, body = np.zeros(4), np.zeros(3)
        command = np.concatenate([twist, head, [0.0, 0.0], body, [0.0]])   # body x y · z roll pitch · yaw

        rel = np.asarray(pos) - HOME
        obs = np.concatenate([gyro, gravity_m, rel[LEG_AND_TRUNK], np.asarray(vel)[LEG_AND_TRUNK],
                              self.last_action[LEG_AND_TRUNK], command]).astype(np.float32)[None]
        net = self.walk if self.mode == "walk" else self.sitstand
        action = net.run(None, {"obs": obs})[0][0]
        scale = 0.9 if self.mode == "walk" else 1.0

        targets = HOME.copy()
        targets[LEG_AND_TRUNK] += scale * action
        targets[MOUTH] = MOUTH_CLOSED + mouth * (MOUTH_OPEN - MOUTH_CLOSED)
        self.last_action = np.zeros(15, dtype=np.float32)
        self.last_action[LEG_AND_TRUNK] = action
        self.last_action[MOUTH] = (MOUTH_CLOSED - HOME[MOUTH]) / scale
        if self.previous is not None:
            for j in range(15):
                if j in HEAD:
                    targets[j] = 0.5 * targets[j] + 0.5 * self.previous[j]
                elif j != MOUTH:
                    targets[j] = 0.7 * targets[j] + 0.3 * self.previous[j]
        self.previous = targets.copy()

        self.rise_left -= DT
        self.sit_settle = max(0.0, self.sit_settle - DT)
        return targets, self.mode


    def reset(self, seated: bool) -> None:
        """The duck was put down somewhere new: start over from its pose, as on a fresh enable."""
        self.mode = "sit" if seated else "walk"
        self.sit_settle = 2.0 if seated else 0.0
        self.auto_rise = seated
        self.seed_pending = True
        self.emotion = None
        self.twist[:] = 0.0

    def play(self, name: str) -> bool:
        """robot.do <emotion>: plays while standing; the sticks do nothing until it is over."""
        if name not in emotions() or self.mode != "walk":
            return False
        self.emotion, self.emotion_t = Emotion(name), 0.0
        self.emotion_seq += 1
        self.last_emotion = name
        return True

    def move(self, vx: float, vyaw: float) -> None:
        """robot.move: an intent that lapses 0.5 s after the last one."""
        self.twist = np.array([vx, 0.0, vyaw])
        self.twist_until = time.monotonic() + 0.5


class Pilot:
    """Brain + bus: bring-up, torque on, then 50 Hz ticks until stopped."""

    def __init__(self, h: H.Host, seated: bool = True, log=print):
        self.h, self.log = h, log
        self.brain = Brain(seated)
        self.stop = threading.Event()
        self.ticks = 0
        self.overruns = 0

    def bring_up(self) -> None:
        report = H.bring_up(self.h, kp=GAIN, log=self.log)
        if report["missing"]:
            raise H.BusError(f"missing servos {report['missing']}")
        # Torque on, then the policy from the very first tick (robot.enable, not robot.init).
        H.torque(self.h, True)

    def tick(self) -> str:
        blocks = self.h.fast_sync_read([H.IMU_ID, *H.JOINT_IDS], 124, 12)
        imu = H.decode_imu(blocks[0])
        pos = [2 * math.pi * int.from_bytes(b[8:12], "little", signed=True) / 4096 - math.pi for b in blocks[1:]]
        vel = [int.from_bytes(b[4:8], "little", signed=True) * 0.229 * 2 * math.pi / 60 for b in blocks[1:]]
        targets, mode = self.brain.step(imu["gyro"], imu["gravity"], pos, vel)
        goal = [int(4096 * (math.pi + t) / (2 * math.pi)).to_bytes(4, "little", signed=True) for t in targets]
        self.h.sync_write(H.JOINT_IDS, 116, goal)
        self.ticks += 1
        return mode

    def run(self) -> None:
        next_tick = time.perf_counter()
        while not self.stop.is_set():
            try:
                self.tick()
            except H.BusError as e:
                self.log(f"pilot: {e}")
            next_tick += DT
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                self.overruns += 1
                next_tick = time.perf_counter()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="the bus: a pty path, or HOST:PORT of duck-sim --tcp")
    ap.add_argument("--vx", type=float, default=0.0, help="walk forward at this speed after standing (m/s)")
    ap.add_argument("--vyaw", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0: run until ^C)")
    args = ap.parse_args()
    pilot = Pilot(H.Host(args.port, timeout=0.05))
    pilot.bring_up()
    print("pilot: torque on, standing up")
    start = time.perf_counter()
    threading.Thread(target=pilot.run, daemon=True).start()
    try:
        while not args.seconds or time.perf_counter() - start < args.seconds:
            time.sleep(0.5)
            if pilot.brain.mode == "walk":
                pilot.brain.twist = np.array([args.vx, 0.0, args.vyaw])
            print(f"pilot: {pilot.brain.mode} · {pilot.ticks} ticks · {pilot.overruns} late")
    except KeyboardInterrupt:
        pass
    pilot.stop.set()


if __name__ == "__main__":
    main()
