"""The emulated board's other two lines, besides the servo bus: its console and a remote control.

- **Console**: duck-sim runs the board (`sbc-emu run --board radxa-zero3 ...`) on a pty. The page
  shows Armbian's console in a terminal and types into it, and when duck-sim's own stdin is a
  terminal, that terminal is the console too, as if sbc-emu had been run there.
- **NetPad** (the Microduck image): Pollen's own UDP pad (`netpadd`, docs/robot/udp-pad.md) over
  the board's USB-C network link (sbc-emu `--usb-device-fwd udp:...-:4210`). The page's keys become
  a gamepad's sticks and buttons, and Pollen's `pad-map` decides what they mean, as it does for a
  laptop running `duckctl udp-pad`.
- **Speaker**: what the board's speaker plays (sbc-emu `--audio-out tcp:HOST:PORT`, chunks of
  16-bit stereo with their sample rate), batched for the page, which plays it with WebAudio.
- **Remote**: the board's UART4 (`sbc-emu --uart4 HOST:PORT`, `/dev/ttyS4`) is a raw TCP line to
  `duck-remote` on the card (scripts/guest/duck-remote), which pipes it to robotd's JSON-RPC
  socket. The page's keys become robot.move / robot.enable / robot.do / robot.head lines. This is
  duck-sim's own path in: on a real duck the same calls come from the console (mediad) or the
  gamepad (padd).
"""
from __future__ import annotations

import fcntl
import itertools
import json
import os
import random
import re
import time
import socket
import struct
import subprocess
import sys
import termios
import threading
import tty

import numpy as np


class Remote:
    """One board at a time on `host:port`; JSON-RPC lines both ways."""

    def __init__(self, host: str, port: int):
        self.server = socket.create_server((host, port), reuse_port=False)
        self.port = self.server.getsockname()[1]
        self.conn: socket.socket | None = None
        self.lock = threading.Lock()
        self.ids = itertools.count(1)
        self.sent: dict[int, str] = {}
        self.last = ""          # robotd's latest answer, for the page
        self.driving = False    # robotd said "enabled — driving"
        threading.Thread(target=self._run, daemon=True, name="remote").start()

    def _run(self) -> None:
        while True:
            conn, _ = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                self.conn = conn
            print("remote: the board's UART4 is connected (robotd via duck-remote)", flush=True)
            buf = b""
            while True:
                try:
                    data = conn.recv(65536)
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._answer(line)
            with self.lock:
                self.conn = None
            print("remote: disconnected", flush=True)

    def _answer(self, line: bytes) -> None:
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if not isinstance(msg, dict) or "id" not in msg:
            return
        method = self.sent.pop(msg["id"], "?")
        result = msg.get("result", msg.get("error"))
        if method == "robot.enable" and isinstance(result, dict) and "accepted" in result:
            self.driving = bool(result.get("accepted")) and "driving" in str(result.get("reason", ""))
        self.last = f"{method}: {json.dumps(result, ensure_ascii=False)}"[:160]

    @property
    def connected(self) -> bool:
        return self.conn is not None

    def call(self, method: str, params: dict, notify: bool = False) -> bool:
        msg = {"jsonrpc": "2.0", "method": method, "params": params}
        if not notify:
            msg["id"] = n = next(self.ids)
            self.sent[n] = method
        with self.lock:
            if self.conn is None:
                return False
            try:
                self.conn.sendall((json.dumps(msg) + "\n").encode())
                return True
            except OSError:
                return False

    def sit_or_stand(self) -> None:
        """Space on the page: the gamepad's Start the first time (the policy stands the duck up
        from sitting), then robotd's sit toggle."""
        if self.driving:
            self.call("robot.do", {"skill": "sit_toggle"})
        else:
            self.call("robot.enable", {"on": True})


class HeadCamera:
    """The duck's senses of the world, for sbc-emu's emulated sensors (`--camera-feed
    tcp:HOST:PORT`), each message a 16-byte header (4-byte magic, u16, u16, u32 sequence, u32
    payload length, little-endian) and its payload:

    - b"DKCF": what the head camera sees. MuJoCo renders it offscreen, FPS times a second, RGB24
      rows, top first; the board keeps the latest and its sensor reads it out at its own frame
      rate, the way light reaches a real one.
    - b"DKTF": what the face's VL53L8CX time-of-flight sensor measures, 8x8 zones of u16 mm over
      its 45° square field of view, from MuJoCo rays out of the face (0: nothing within 4 m),
      TOF_HZ times a second.
    - b"DKNF": the NFC tag held to the beak (antenna 1) or the head (2), one Text record; antenna 0
      takes it away (`hold_tag`).
    - b"DKAF": what the microphones hear (`Mic`).
    - b"DKBT": the face board's button, held (1) or let go (0).
    - b"DKHI": the head's motion for the face board's LSM6DSV16X, in the chip's own axes (the
      mount applied, HEAD_IMU_MOUNT): orientation (w, x, y, z, chip -> world, z up), angular rate
      (rad/s) and specific force (m/s², +9.81 up at rest); ten f32, IMU_HZ times a second.

    The board answers on the same connection with b"DKLS": what the face LEDs show (`leds`), twelve
    levels 0..255 in LED_NAMES order, whenever they change."""

    #: the AW21009's nine channels (the DT's led@1..9), then the AW2023's flashlight b, g, r
    LED_NAMES = ("gr1:red", "gr1:green", "green2:green", "green1:green", "gb:green", "gb:blue",
                 "gr2:green", "gr2:red", "cam:red", "rgb:blue", "rgb:green", "rgb:red")

    W, H, FPS = 1280, 720, 30
    IMU_HZ = 120
    TOF_HZ, TOF_FOV_DEG, TOF_RANGE_M = 15, 45.0, 4.0

    def __init__(self, world, host: str, port: int):
        self.world = world
        self.server = socket.create_server((host, port))
        self.port = self.server.getsockname()[1]
        self.sent = 0
        self.tof_frames = 0
        self.tag = None          # (antenna, text) held to the duck, or None
        self.leds = [0] * 12     # what the face LEDs show (DKLS), LED_NAMES order
        self.button_held = False
        self.led_changes = 0
        self._send_lock = threading.Lock()
        self._conn = None
        threading.Thread(target=self._run, daemon=True, name="head-camera").start()
        threading.Thread(target=self._imu, daemon=True, name="head-imu").start()

    def hold_tag(self, antenna: int, text: str) -> None:
        """Hold an NFC tag with one Text record to the beak (1) or the head (2); 0 takes it away."""
        self.tag = (antenna, text) if antenna else None
        self._send_tag()

    def _send_tag(self) -> None:
        antenna, text = self.tag or (0, "")
        body = text.encode()
        self._send(struct.pack("<4sHHII", b"DKNF", antenna, 0, 0, len(body)) + body)

    def _send(self, data: bytes) -> None:
        with self._send_lock:
            conn = self._conn
            if conn is None:
                return
            try:
                conn.sendall(data)
            except OSError:
                pass

    #: the LSM6DSV16X's mount on the face board, as robotd undoes it (`head_imu.rs` MOUNT: head =
    #: [−z, −x, +y] of the sensor's): head vector = MOUNT · sensor vector
    HEAD_IMU_MOUNT = np.array([0.5, 0.5, -0.5, -0.5])

    def _imu(self) -> None:
        """The face board's IMU, IMU_HZ times a second while the board is connected: the head's
        motion in the chip's own axes. The head frame is robotd's — x forward, y left, z up with the
        head level — taken from the camera in the face (it looks along -z with y up)."""
        import mujoco
        from .imu_board import qmul, qconj, qrot
        m, d = self.world.model, self.world.data
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
        if cam < 0:
            return
        vel = np.zeros(6)
        quat = np.zeros(4)
        last_t, last_v, accel_w = None, None, np.zeros(3)
        nxt = time.monotonic()
        while True:
            nxt += 1.0 / self.IMU_HZ
            time.sleep(max(0.0, nxt - time.monotonic()))
            if nxt < time.monotonic() - 1.0:
                nxt = time.monotonic()
            if self._conn is None:
                continue
            with self.world.lock:
                t = float(d.time)
                c = d.cam_xmat[cam].reshape(3, 3)
                head = np.column_stack((-c[:, 2], -c[:, 0], c[:, 1]))   # head axes in the world
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_CAMERA, cam, vel, 0)
                omega_w, v_world = vel[:3].copy(), vel[3:].copy()
            # the acceleration from the world's own clock (the board's, when clocked)
            if last_t is not None and t > last_t + 1e-4:
                accel_w = (v_world - last_v) / (t - last_t)
            if last_t is None or t > last_t + 1e-4:
                last_t, last_v = t, v_world
            mujoco.mju_mat2Quat(quat, head.flatten())
            gyro_h = head.T @ omega_w
            force_h = head.T @ (accel_w + np.array([0.0, 0.0, 9.81]))
            mount = self.HEAD_IMU_MOUNT
            q_sensor = qmul(quat, mount)          # robotd: q_head = q_sensor ⊗ MOUNT⁻¹
            gyro = qrot(qconj(mount), gyro_h)
            force = qrot(qconj(mount), force_h)
            body_msg = struct.pack("<10f", *q_sensor, *gyro, *force)
            self._send(struct.pack("<4sHHII", b"DKHI", 10, 0, 0, len(body_msg)) + body_msg)

    def _listen(self, conn) -> None:
        """What the board sends back: the face LEDs."""
        buf = b""
        try:
            while True:
                data = conn.recv(4096)
                if not data:
                    return
                buf += data
                while len(buf) >= 16:
                    magic, a, b, seq, n = struct.unpack_from("<4sHHII", buf)
                    if len(buf) < 16 + n:
                        break
                    body, buf = buf[16:16 + n], buf[16 + n:]
                    if magic == b"DKLS" and n == 12:
                        self.leds = list(body)
                        self.led_changes = seq
        except OSError:
            return

    def depth_mm(self) -> list:
        """The 64 zones the ToF reports, row-major from the top left as the sensor sees the scene."""
        import mujoco
        m, d = self.world.model, self.world.data
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
        with self.world.lock:
            pos = d.cam_xpos[cam].copy()
            rot = d.cam_xmat[cam].reshape(3, 3).copy()
        # a camera looks down its -z axis, x to the right, y up; start the rays clear of the face
        half = np.tan(np.radians(self.TOF_FOV_DEG / 2))
        # the duck's own geoms (its head shell around the sensor) are not in the scene it measures
        duck_root = m.body_rootid[self.world.trunk_body]
        out = []
        geomid = np.zeros(1, dtype=np.int32)
        for row in range(8):
            for col in range(8):
                u = (col + 0.5) / 8 * 2 - 1
                v = 1 - (row + 0.5) / 8 * 2
                ray = rot @ np.array([u * half, v * half, -1.0])
                ray /= np.linalg.norm(ray)
                travelled, start, dist = 0.0, pos.copy(), -1.0
                for _ in range(8):
                    with self.world.lock:
                        hit = mujoco.mj_ray(m, d, start, ray, None, 1, -1, geomid)
                    if hit < 0:
                        break
                    if m.body_rootid[m.geom_bodyid[geomid[0]]] != duck_root:
                        dist = travelled + hit
                        break
                    travelled += hit + 1e-4
                    start = start + ray * (hit + 1e-4)
                out.append(int(dist * 1000) if 0 < dist <= self.TOF_RANGE_M else 0)
        return out

    def _run(self) -> None:
        import mujoco
        m = self.world.model
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
        m.vis.global_.offwidth = max(m.vis.global_.offwidth, self.W)
        m.vis.global_.offheight = max(m.vis.global_.offheight, self.H)
        renderer = mujoco.Renderer(m, self.H, self.W)   # its GL context belongs to this thread
        while True:
            conn, _ = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print("camera: the board's sensor is connected", flush=True)
            with self._send_lock:
                self._conn = conn
            threading.Thread(target=self._listen, args=(conn,), daemon=True, name="head-camera-in").start()
            if self.tag:
                self._send_tag()
            period, nxt = 1.0 / self.FPS, time.monotonic()
            next_tof = 0.0
            try:
                while True:
                    with self.world.lock:
                        renderer.update_scene(self.world.data, camera=cam)
                    rgb = renderer.render()
                    self.sent += 1
                    msg = struct.pack("<4sHHII", b"DKCF", self.W, self.H, self.sent & 0xFFFFFFFF, rgb.nbytes) + rgb.tobytes()
                    if time.monotonic() >= next_tof:
                        next_tof = time.monotonic() + 1.0 / self.TOF_HZ
                        self.tof_frames += 1
                        mm = self.depth_mm()
                        msg += struct.pack("<4sHHII", b"DKTF", 8, 8, self.tof_frames & 0xFFFFFFFF, 128) + struct.pack("<64H", *mm)
                    with self._send_lock:
                        conn.sendall(msg)
                    nxt += period
                    time.sleep(max(0.0, nxt - time.monotonic()))
                    if nxt < time.monotonic() - 1.0:
                        nxt = time.monotonic()
            except OSError:
                pass
            with self._send_lock:
                self._conn = None
            print("camera: the board's sensor disconnected", flush=True)
            conn.close()


class Mic:
    """What the duck's microphones hear, for sbc-emu's emulated codecs: b"DKAF" messages on the
    camera link (`HeadCamera`), mono i16 at RATE, one every CHUNK_S. A real microphone in a quiet
    room, which never reads digital zero:

    - a noise floor of about -60 dBFS;
    - the duck's own speaker coming back (`speaker`), loud, since it sits a few centimetres from
      the microphones: Pollen's autonomous brain expects to hear itself and discounts it;
    - whatever the page sends (`hear`): the browser's microphone, or a test tone.

    On the board the face-mic PDM pair and the RK809's ADC (ALSA's default capture, where
    `robotd`'s petting classifier and ambient-sound watcher record) both play it."""

    RATE, CHUNK_S = 16000, 0.02
    NOISE_RMS = 32
    ECHO_GAIN = 0.35
    MAX_QUEUE_S = 0.5

    def __init__(self, camera: "HeadCamera"):
        self.camera = camera
        self.lock = threading.Lock()
        self.echo = np.zeros(0, dtype=np.float32)
        self.heard = np.zeros(0, dtype=np.float32)
        self.rng = np.random.default_rng(1)
        self.sent = 0
        self.heard_total = 0
        self.level = 0.0          # rms of the last chunk sent, dBFS
        threading.Thread(target=self._run, daemon=True, name="mic").start()

    @classmethod
    def _to_rate(cls, x: np.ndarray, rate: int) -> np.ndarray:
        if rate == cls.RATE or len(x) == 0:
            return x
        if rate % cls.RATE == 0:   # 48 kHz: the mean of each three, a crude anti-alias
            k = rate // cls.RATE
            return x[:len(x) // k * k].reshape(-1, k).mean(axis=1)
        idx = np.arange(0, len(x), rate / cls.RATE)
        return np.interp(idx, np.arange(len(x)), x).astype(np.float32)

    def _queue(self, q: np.ndarray, x: np.ndarray) -> np.ndarray:
        q = np.concatenate((q, x.astype(np.float32)))
        return q[-int(self.RATE * self.MAX_QUEUE_S):]

    def speaker(self, rate: int, data: bytes) -> None:
        """What the board's speaker played: s16le stereo at `rate`."""
        x = np.frombuffer(data[:len(data) // 4 * 4], dtype="<i2").reshape(-1, 2).mean(axis=1)
        with self.lock:
            self.echo = self._queue(self.echo, self._to_rate(x, rate) * self.ECHO_GAIN)

    def hear(self, rate: int, samples: np.ndarray) -> None:
        """Sound at the microphones, mono at `rate` (int16 or float in the int16 range)."""
        with self.lock:
            self.heard = self._queue(self.heard, self._to_rate(samples.astype(np.float32), rate))
            self.heard_total += len(samples)

    def _take(self, q: np.ndarray, n: int) -> tuple[np.ndarray, np.ndarray]:
        out = np.zeros(n, dtype=np.float32)
        k = min(n, len(q))
        out[:k] = q[:k]
        return out, q[k:]

    def _run(self) -> None:
        n = int(self.RATE * self.CHUNK_S)
        nxt = time.monotonic()
        while True:
            nxt += self.CHUNK_S
            time.sleep(max(0.0, nxt - time.monotonic()))
            if nxt < time.monotonic() - 1.0:
                nxt = time.monotonic()
            with self.lock:
                echo, self.echo = self._take(self.echo, n)
                heard, self.heard = self._take(self.heard, n)
            x = self.rng.normal(0, self.NOISE_RMS, n) + echo + heard
            pcm = np.clip(np.round(x), -32768, 32767).astype("<i2")
            rms = float(np.sqrt(np.mean(x * x)))
            self.level = 20 * np.log10(max(rms, 1.0) / 32768)
            self.sent += 1
            self.camera._send(struct.pack("<4sHHII", b"DKAF", self.RATE, 1, self.sent & 0xFFFFFFFF, pcm.nbytes) + pcm.tobytes())


class Speaker:
    """sbc-emu's speaker stream on `host:port`, regrouped into ~40 ms chunks for the page."""

    CHUNK_S = 0.04

    def __init__(self, host: str, port: int):
        self.server = socket.create_server((host, port))
        self.port = self.server.getsockname()[1]
        self.cond = threading.Condition()
        self.chunks: list[tuple[int, int, bytes]] = []   # (seq, rate, s16le stereo)
        self.seq = 0
        self.played = 0.0       # seconds of sound received
        self.on_sound = None    # also told each piece as it arrives: (rate, s16le stereo)
        threading.Thread(target=self._run, daemon=True, name="speaker").start()

    def _publish(self, rate: int, data: bytes) -> None:
        with self.cond:
            self.seq += 1
            self.chunks.append((self.seq, rate, data))
            del self.chunks[:-50]
            self.played += len(data) / 4 / max(rate, 1)
            self.cond.notify_all()

    def _run(self) -> None:
        while True:
            conn, _ = self.server.accept()
            print("speaker: the board's speaker is connected", flush=True)
            buf, pending, rate, last = b"", bytearray(), 48000, time.monotonic()
            conn.settimeout(self.CHUNK_S)
            while True:
                try:
                    data = conn.recv(65536)
                    if not data:
                        break
                    buf += data
                except socket.timeout:
                    pass
                except OSError:
                    break
                while len(buf) >= 8:
                    r, n = struct.unpack_from("<II", buf)
                    if len(buf) < 8 + 2 * n:
                        break
                    if r != rate and pending:
                        self._publish(rate, bytes(pending))
                        pending.clear()
                    rate = r or 48000
                    pending += buf[8:8 + 2 * n]
                    if self.on_sound is not None:
                        self.on_sound(rate, buf[8:8 + 2 * n])
                    buf = buf[8 + 2 * n:]
                now = time.monotonic()
                if pending and (len(pending) >= rate * 4 * self.CHUNK_S or now - last >= self.CHUNK_S):
                    self._publish(rate, bytes(pending))
                    pending.clear()
                    last = now
                elif not pending:
                    last = now
            print("speaker: disconnected", flush=True)

    def after(self, seq: int, timeout: float = 15.0) -> list[tuple[int, int, bytes]]:
        """The chunks after `seq`, waiting for one."""
        with self.cond:
            self.cond.wait_for(lambda: self.seq > seq, timeout)
            return [c for c in self.chunks if c[0] > seq]


class NetPad:
    """A gamepad on Pollen's UDP pad protocol: the whole state, 28 bytes, 30 times a second.

    Its buttons are the pad's; what they do is `pad-map`'s, on the board (`padd`'s crate doc):
    Start stands the duck up, then toggles the policy; A sits and stands; Y, LB and RB are the
    excited, yes and no emotions; RT quacks. On the first answer it taps D-pad right, for
    head + move: the left stick walks and turns, the right stick looks around.
    """

    A, B, X, Y, LB, RB, START, SELECT, UP, DOWN, LEFT, RIGHT, HOME = (1 << i for i in range(13))
    #: page emotion names the default `[pad]` bindings play
    BOUND = {"excited": "Y", "yes": "LB", "no": "RB"}
    HZ = 30
    #: full stick, as `[pad_drive]`'s defaults: 0.4 m/s forward, 1.0 rad/s turn
    VX_MAX, VYAW_MAX = 0.4, 1.0
    HEAD_MAX = 0.6

    def __init__(self, host: str, port: int, console: "Console | None" = None):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xB8)
        self.sock.settimeout(1 / self.HZ)
        self.console = console
        self.lock = threading.Lock()
        self.seq = random.getrandbits(32)
        self.sticks = [0.0] * 4          # lx ly rx ry, -1..1, up positive
        self.drive_until = 0.0           # the left stick goes back to centre after this
        self.taps: list[tuple[int, int]] = []   # (button, frames left) presses being sent
        self.verdict = 0                 # netpadd's last answer: 1 driving, 2 busy
        self.answered = 0.0              # when it last answered
        self.mode_set = False            # D-pad right tapped this session
        self.health: dict = {}
        self.started = 0                 # Start taps sent: the first stands up, the second drives
        self.rt_until = 0.0              # the right trigger held until (a quack)
        self.last = ""
        threading.Thread(target=self._run, daemon=True, name="netpad").start()

    @property
    def connected(self) -> bool:
        return time.monotonic() - self.answered < 2.0

    @property
    def driving(self) -> bool:
        posture = self.health.get("posture") or {}
        return self.connected and self.verdict == 1 and posture.get("policy") not in (None, "off", "none")

    def tap(self, button: int, frames: int = 5) -> None:
        with self.lock:
            self.taps.append((button, frames))

    def drive(self, vx: float, vyaw: float) -> None:
        with self.lock:
            self.sticks[1] = max(-1.0, min(1.0, vx / self.VX_MAX))
            self.sticks[0] = max(-1.0, min(1.0, -vyaw / self.VYAW_MAX))   # stick right turns right
            self.drive_until = time.monotonic() + 0.25

    def look(self, head) -> None:
        """robot.head as the page has it (neck pitch, head pitch, head yaw, roll; pitch > 0 beak
        down) on the right stick, which head + move maps inverted: up looks up, right looks right."""
        with self.lock:
            self.sticks[3] = max(-1.0, min(1.0, -float(head[1]) / self.HEAD_MAX))
            self.sticks[2] = max(-1.0, min(1.0, -float(head[2]) / self.HEAD_MAX))

    def start(self) -> None:
        self.started += 1
        self.tap(self.START)

    def sit_or_stand(self) -> None:
        """Space: the first time, Start and Start again 2.5 s later (stand up, then the policy
        on); after that A, `pad-map`'s sit and stand."""
        if self.started == 0:
            self.start()
            threading.Timer(2.5, self.start).start()
        else:
            self.tap(self.A)

    def emotion(self, name: str) -> None:
        """A bound button where the pad has one, else robotctl on the board's console."""
        if name in self.BOUND:
            self.tap(getattr(self, self.BOUND[name]))
        elif name == "quack":
            with self.lock:
                self.rt_until = time.monotonic() + 0.3
        elif self.console is not None and re.fullmatch(r"[a-z0-9_]+", name):
            self.console.write(f"robotctl robot do {name} >/dev/null 2>&1\r".encode())

    def _packet(self) -> bytes:
        now = time.monotonic()
        with self.lock:
            if now > self.drive_until:
                self.sticks[0] = self.sticks[1] = 0.0
            buttons = 0
            taps = []
            for b, n in self.taps:
                buttons |= b
                if n > 1:
                    taps.append((b, n - 1))
            self.taps = taps
            rt = 32767 if now < self.rt_until else 0
            axes = [int(v * 32767) for v in self.sticks] + [0, rt]
        self.seq = (self.seq + 1) % 2**32
        t_ms = int(now * 1000) % 2**32
        return b"DKPD" + struct.pack("<BBII6hH", 1, 0, self.seq, t_ms, *axes, buttons)

    def _answer(self, data: bytes) -> None:
        if data[:4] == b"DKST" and len(data) >= 24:
            was = self.connected
            self.verdict = data[5]
            self.answered = time.monotonic()
            if not was:
                self.mode_set = False
                print(f"netpad: netpadd answers ({'driving' if self.verdict == 1 else 'busy'})", flush=True)
            if not self.mode_set and self.verdict == 1:
                self.mode_set = True
                threading.Timer(0.5, self.tap, (self.RIGHT,)).start()   # head + move
        elif data[:4] == b"DKRB" and len(data) > 5:
            try:
                self.health = json.loads(data[5:])
            except ValueError:
                return
            h, p = self.health.get("health") or {}, self.health.get("posture") or {}
            bits = [f"policy {p.get('policy', '?')}"]
            if p.get("fallen"):
                bits.append("fallen")
            if p.get("picked_up"):
                bits.append("picked up")
            loop = (h.get("control_loop") or {})
            if loop.get("hz") is not None:
                bits.append(f"{loop['hz']:.0f} Hz")
            batt = h.get("battery") or {}
            if batt.get("volts") is not None:
                bits.append(f"{batt['volts']:.2f} V")
            if self.health.get("refused"):
                r = self.health["refused"]
                bits.append(f"refused {r.get('method')}: {r.get('reason')}")
            self.last = "netpadd · " + " · ".join(bits)

    def _run(self) -> None:
        next_at = time.monotonic()
        while True:
            try:
                self.sock.sendto(self._packet(), self.addr)
            except OSError:
                pass
            next_at += 1 / self.HZ
            while (left := next_at - time.monotonic()) > 0:
                self.sock.settimeout(left)
                try:
                    self._answer(self.sock.recv(2048))
                except (socket.timeout, OSError):
                    break
            if next_at < time.monotonic() - 1:
                next_at = time.monotonic()


class Console:
    """The board's console on a pty, kept for the page (the last `KEEP` bytes)."""

    KEEP = 1 << 20

    def __init__(self, argv: list[str], log: str | None = None, rows: int = 32, cols: int = 120):
        master, slave = os.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))
        self.proc = subprocess.Popen(argv, stdin=slave, stdout=slave, stderr=slave, start_new_session=True)
        os.close(slave)
        self.master = master
        self.buf = bytearray()
        self.base = 0                 # stream offset of buf[0]
        self.done = False
        self.cond = threading.Condition()
        self.log = open(log, "ab") if log else None
        self.term = sys.stdin.isatty() and sys.stdout.isatty()
        if self.term:                 # this terminal is the console too: raw, as sbc-emu sets it
            self.saved = termios.tcgetattr(0)
            tty.setraw(0)
            threading.Thread(target=self._keys, daemon=True, name="console-keys").start()
        threading.Thread(target=self._read, daemon=True, name="console").start()

    def _read(self) -> None:
        while True:
            try:
                data = os.read(self.master, 65536)
            except OSError:
                data = b""
            if not data:
                break
            with self.cond:
                self.buf += data
                if len(self.buf) > self.KEEP:
                    cut = len(self.buf) - self.KEEP
                    del self.buf[:cut]
                    self.base += cut
                self.cond.notify_all()
            if self.term:
                os.write(1, data)
            if self.log:
                self.log.write(data)
                self.log.flush()
        self.proc.wait()
        with self.cond:
            self.done = True
            self.cond.notify_all()

    def _keys(self) -> None:
        while True:
            try:
                data = os.read(0, 1024)
            except OSError:
                return
            if not data:
                return
            self.write(data)

    def write(self, data: bytes) -> None:
        try:
            os.write(self.master, data)
        except OSError:
            pass

    def type_when(self, prompt: bytes, lines: list[str]) -> None:
        """Type `lines` once `prompt` shows on the console (the board's shell is up)."""
        def run() -> None:
            offset = 0
            seen = b""
            while not self.done:
                data, offset = self.since(offset, timeout=5.0)
                seen = (seen + data)[-4096:]
                if prompt in seen:
                    break
            time.sleep(1.0)
            for line in lines:
                self.write(line.encode() + b"\r")
                time.sleep(0.3)
        threading.Thread(target=run, daemon=True, name="console-setup").start()

    def since(self, offset: int, timeout: float = 15.0) -> tuple[bytes, int]:
        """What came after `offset` (from the start of what is kept), waiting for some."""
        with self.cond:
            self.cond.wait_for(lambda: self.done or self.base + len(self.buf) > offset, timeout)
            start = max(offset, self.base)
            return bytes(self.buf[start - self.base:]), self.base + len(self.buf)

    def wait(self) -> int:
        code = self.proc.wait()
        with self.cond:
            self.cond.wait_for(lambda: self.done, 2.0)
        self.restore()
        return code

    def restore(self) -> None:
        if self.term:
            termios.tcsetattr(0, termios.TCSADRAIN, self.saved)
            self.term = False

    def stop(self) -> None:
        if self.proc.poll() is None:
            self.proc.terminate()
        self.restore()
