"""A bus host that does what `robotd`'s `DynamixelIo` does, transaction for transaction.

Not a replacement for `robotd`: it is how this repository checks its own bus without building
Pollen's workspace, and a probe to point at a duck (emulated or not) from Python.

    uv run python -m ducksim.host run/ttyDUCK            # the startup checks, then 3 s of 50 Hz ticks
    uv run python -m ducksim.host run/ttyDUCK --scan     # who answers, at which baud

The sequence mirrors `duck_control::bus` and `robotd/src/main.rs`: ping the IMU board and the fifteen
servos, read model/firmware, assert the EEPROM registers (return delay 0, 1 Mbps, PWM slope 255,
shutdown 52, current limit 1000, the knees' homing offset −512), write kp 200 / ki 0 / kd 0 and Goal
PWM for the pack, switch V4's impact guard on, torque on, then each tick one fast sync read of
[200, *ids] at 124 × 12 and one sync write of goal positions.
"""
from __future__ import annotations

import argparse
import math
import os
import select
import socket
import termios
import time
import tty

import numpy as np

from . import dxl

JOINT_IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
IMU_ID = 200
HOME = (0.0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0.0, 0.0, 0.0,
        0.0, 0.0873, 0.4579, 0.0049, -0.4530)
MOUNT = np.array([math.sqrt(0.5), 0, math.sqrt(0.5), 0])  # SflpDecoder::DEFAULT_MOUNT
GYRO_LSB = 0.0175 * math.pi / 180
EXPECTED = {9: 0, 8: 3, 62: 255, 63: 52}


class BusError(Exception):
    pass


class Host:
    def __init__(self, path: str, timeout: float = 0.03):
        """`path` is a serial device (or the sim's pty), or `HOST:PORT` for the sim's TCP bus."""
        self.sock = None
        if not os.path.exists(path) and ":" in path:
            host, port = path.rsplit(":", 1)
            self.sock = socket.create_connection((host, int(port)))
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.fd = self.sock.fileno()
        else:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
            tty.setraw(self.fd)
        self.timeout = timeout
        self.buf = bytearray()

    def _write(self, data: bytes) -> None:
        if self.sock:
            self.sock.sendall(data)
        else:
            os.write(self.fd, data)

    def _recv(self) -> bytes:
        return self.sock.recv(4096) if self.sock else os.read(self.fd, 4096)

    def set_baud(self, baud: int) -> None:
        if self.sock:
            return  # TCP carries no line speed: the bus stays at 1 Mbps
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, f"B{baud}", None)
        if speed is None:
            return  # 1 Mbps: a pty has no such constant; the bus treats unknown as its own speed
        attrs[4] = attrs[5] = speed
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def close(self) -> None:
        if self.sock:
            self.sock.close()
        else:
            os.close(self.fd)

    # ── raw packets ───────────────────────────────────────────────────────

    def send(self, dev_id: int, ins: int, params: bytes = b"") -> None:
        self.buf.clear()
        self._write(dxl.packet(dev_id, ins, params))

    def _read_exact(self, n: int) -> bytes:
        deadline = time.perf_counter() + self.timeout
        while len(self.buf) < n:
            left = deadline - time.perf_counter()
            if left <= 0:
                raise BusError("timeout")
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                self.buf += self._recv()
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def status(self) -> tuple[int, int, bytes]:
        head = self._read_exact(7)
        if head[:4] != dxl.HEADER:
            raise BusError(f"bad header {head.hex()}")
        rest = self._read_exact(int.from_bytes(head[5:7], "little"))
        return dxl.parse_status(head + rest)

    # ── what rustypot offers ──────────────────────────────────────────────

    def ping(self, dev_id: int) -> tuple[int, int] | None:
        self.send(dev_id, dxl.PING)
        try:
            _, _, p = self.status()
        except BusError:
            return None
        return int.from_bytes(p[0:2], "little"), p[2]

    def read(self, dev_id: int, addr: int, length: int) -> bytes:
        self.send(dev_id, dxl.READ, addr.to_bytes(2, "little") + length.to_bytes(2, "little"))
        _, err, p = self.status()
        if err & 0x7F:
            raise BusError(f"read {addr} on {dev_id}: error {err & 0x7F}")
        return p

    def write(self, dev_id: int, addr: int, data: bytes) -> int:
        self.send(dev_id, dxl.WRITE, addr.to_bytes(2, "little") + data)
        _, err, _ = self.status()
        return err & 0x7F

    def reboot(self, dev_id: int) -> None:
        self.send(dev_id, dxl.REBOOT)
        try:
            self.status()
        except BusError:
            pass

    def sync_write(self, ids, addr: int, values: list[bytes]) -> None:
        length = len(values[0])
        body = b"".join(bytes([i]) + v for i, v in zip(ids, values))
        self.send(dxl.BROADCAST, dxl.SYNC_WRITE, addr.to_bytes(2, "little") + length.to_bytes(2, "little") + body)

    def fast_sync_read(self, ids, addr: int, length: int) -> list[bytes]:
        self.send(dxl.BROADCAST, dxl.FAST_SYNC_READ,
                  addr.to_bytes(2, "little") + length.to_bytes(2, "little") + bytes(ids))
        block = length + 4
        data = self._read_exact(8 + block * len(ids))
        if data[4] != dxl.BROADCAST or data[7] != dxl.STATUS:
            raise BusError("not a fast sync read status")
        out = []
        for i, dev_id in enumerate(ids):
            at = 8 + i * block
            crc_at = at + 2 + length
            if int.from_bytes(data[crc_at:crc_at + 2], "little") != dxl.crc16(data[:crc_at]):
                raise BusError("fast sync read: checksum")
            if data[at + 1] != dev_id:
                raise BusError(f"fast sync read: id {data[at + 1]} where {dev_id} was expected")
            out.append(data[at + 2:crc_at])
        return out


class LoopbackHost(Host):
    """A Host wired straight to a `Bus` in this process: the same packets, no transport, no clock.

    For lockstep runs (tests, offline checks): the caller steps the world between ticks.
    """

    def __init__(self, bus, timeout: float = 0.0):
        from . import dxl as _dxl
        self.bus, self.sock, self.fd, self.timeout = bus, None, -1, timeout
        self.buf = bytearray()
        self.parser = _dxl.Parser()

    def _write(self, data: bytes) -> None:
        for ins in self.parser.feed(data):
            reply, _ = self.bus.handle(ins)
            self.buf += reply

    def _read_exact(self, n: int) -> bytes:
        if len(self.buf) < n:
            self.buf.clear()
            raise BusError("timeout")
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def send(self, dev_id: int, ins: int, params: bytes = b"") -> None:
        self.buf.clear()
        self._write(dxl.packet(dev_id, ins, params))

    def set_baud(self, baud: int) -> None:
        self.bus.baud = baud

    def close(self) -> None:
        pass


def half(bits: int) -> float:
    return float(np.frombuffer(bits.to_bytes(2, "little"), dtype="<f2")[0])


def decode_imu(raw: bytes) -> dict:
    """`duck_control::imu::SflpDecoder::decode`, without the median and the hold."""
    from .imu_board import qconj, qmul, qrot
    gyro_s = [int.from_bytes(raw[i:i + 2], "little", signed=True) * GYRO_LSB for i in (0, 2, 4)]
    x, y, z = (half(int.from_bytes(raw[i:i + 2], "little")) for i in (6, 8, 10))
    w = math.sqrt(max(0.0, 1 - x * x - y * y - z * z))
    q = qmul(np.array([w, x, y, z]), qconj(MOUNT))
    q /= np.linalg.norm(q)
    return {"gyro": qrot(MOUNT, gyro_s), "quat": q, "gravity": qrot(qconj(q), [0, 0, -1.0]),
            "ready": (x, y, z) != (0.0, 0.0, 0.0)}


def bring_up(h: Host, kp: int = 200, volts: float = 7.4, log=print) -> dict:
    """robotd's startup, as `duck_control::bus` does it. Returns what it found and fixed."""
    report = {"missing": [], "fixed": 0, "identity": {}}
    if not h.ping(IMU_ID):
        raise BusError("the IMU board (id 200) does not answer")
    for i in JOINT_IDS:
        found = h.ping(i)
        if not found:
            report["missing"].append(i)
        else:
            report["identity"][i] = found
    if report["missing"]:
        log(f"missing servos: {report['missing']}")
        return report
    for i in JOINT_IDS:
        for addr, want in EXPECTED.items():
            if h.read(i, addr, 1)[0] != want:
                h.write(i, addr, bytes([want]))
                report["fixed"] += 1
        if int.from_bytes(h.read(i, 38, 2), "little") != 1000:
            h.write(i, 38, (1000).to_bytes(2, "little"))
            report["fixed"] += 1
        want = -512 if i in (13, 23) else 0
        if int.from_bytes(h.read(i, 20, 4), "little", signed=True) != want:
            h.write(i, 20, want.to_bytes(4, "little", signed=True))
            report["fixed"] += 1
    for i in JOINT_IDS:
        for addr, value in ((84, kp), (82, 0), (80, 0)):
            if h.write(i, addr, value.to_bytes(2, "little")):
                raise BusError(f"gain write refused on {i}")
    pwm = min(885, int(885 * 6.0 / volts))  # duck_control::goal_pwm_for
    h.sync_write(JOINT_IDS, 100, [pwm.to_bytes(2, "little")] * len(JOINT_IDS))
    report["goal_pwm"] = pwm
    return report


def torque(h: Host, on: bool) -> None:
    for i in JOINT_IDS:
        if on and h.read(i, 6, 1)[0] == 4:
            h.write(i, 67, b"\x01")  # V4's Impact Guard Enable, RAM, before every torque on
        h.write(i, 64, b"\x01" if on else b"\x00")


def tick(h: Host, targets=HOME) -> tuple[dict, list[float]]:
    blocks = h.fast_sync_read([IMU_ID, *JOINT_IDS], 124, 12)
    imu = decode_imu(blocks[0])
    pos = [2 * math.pi * int.from_bytes(b[8:12], "little", signed=True) / 4096 - math.pi for b in blocks[1:]]
    goal = [int(4096 * (math.pi + t) / (2 * math.pi)).to_bytes(4, "little", signed=True) for t in targets]
    h.sync_write(JOINT_IDS, 116, goal)
    return imu, pos


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()
    h = Host(args.port)
    if args.scan:
        for baud in (1_000_000, 57600):
            h.set_baud(baud)
            ids = [i for i in range(253) if h.ping(i)]
            print(f"{baud}: {ids}")
        h.set_baud(1_000_000)
        return
    t0 = time.perf_counter()
    report = bring_up(h)
    print(f"bring-up {1000 * (time.perf_counter() - t0):.0f} ms: fixed {report['fixed']}, "
          f"goal_pwm {report.get('goal_pwm')}, missing {report['missing']}")
    if report["missing"]:
        return
    torque(h, True)
    ticks, worst, start = 0, 0.0, time.perf_counter()
    while time.perf_counter() - start < args.seconds:
        t = time.perf_counter()
        imu, pos = tick(h)
        worst = max(worst, time.perf_counter() - t)
        ticks += 1
        time.sleep(max(0.0, 0.02 - (time.perf_counter() - t)))
    g = imu["gravity"]
    print(f"{ticks} ticks, worst bus time {1000 * worst:.2f} ms; gravity [{g[0]:+.3f} {g[1]:+.3f} {g[2]:+.3f}]")
    torque(h, False)


if __name__ == "__main__":
    main()
