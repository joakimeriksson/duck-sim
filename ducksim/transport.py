"""How bytes reach the bus: a pseudo-terminal (`robotd --port /path`) or a TCP socket (an emulated
SoC's UART, e.g. sbc-emu's `--uart-tcp`-style links, or anything that speaks raw bytes).

A UART on the Radxa is half duplex through a direction buffer, so the host never sees its own
transmission; neither does it here. Answers are held back until the wire would have carried them
(`wire_time`), counted from the end of the request, so a daemon's tick costs what it costs on a robot.
"""
from __future__ import annotations

import os
import select
import socket
import termios
import threading
import time
import tty

from . import dxl
from .bus import Bus

# termios speed → bits/s, for reading the baud rate a daemon set on the pty.
_SPEEDS = {getattr(termios, f"B{b}"): b for b in
           (9600, 19200, 38400, 57600, 115200, 230400) if hasattr(termios, f"B{b}")}


def _sleep_until(deadline: float) -> None:
    while True:
        left = deadline - time.perf_counter()
        if left <= 0:
            return
        time.sleep(left if left > 0.002 else 0)


class _Link:
    def __init__(self, bus: Bus, wire_time: bool):
        self.bus = bus
        self.wire_time = wire_time
        self.parser = dxl.Parser()

    def serve_bytes(self, data: bytes, send) -> None:
        received = time.perf_counter()
        for ins in self.parser.feed(data):
            reply, busy = self.bus.handle(ins)
            if self.wire_time:
                _sleep_until(received + busy)
            if reply:
                send(reply)
            received = time.perf_counter()


class PtyLink(_Link):
    """A pty whose slave end is symlinked at `path`: the device the daemon opens as its port."""

    def __init__(self, bus: Bus, path: str, wire_time: bool = True, follow_baud: bool = True):
        super().__init__(bus, wire_time)
        self.master, slave = os.openpty()
        tty.setraw(self.master)
        self.slave_name = os.ttyname(slave)
        self._slave = slave          # held open so the pty survives the daemon reopening it
        self.path = path
        if os.path.lexists(path):
            os.unlink(path)
        os.symlink(self.slave_name, path)
        self.follow_baud = follow_baud
        threading.Thread(target=self._run, daemon=True, name="pty").start()

    def _baud(self) -> int | None:
        """The speed the daemon set on its end. On macOS a pty reports what was asked of it for
        the standard rates; anything else (1 Mbps is set with IOSSIOSPEED) reads as unknown."""
        try:
            speed = termios.tcgetattr(self._slave)[5]
        except termios.error:
            return None
        if speed in _SPEEDS:
            return _SPEEDS[speed]
        if speed > 230400:
            return speed
        return None

    def _run(self) -> None:
        while True:
            r, _, _ = select.select([self.master], [], [], 0.5)
            if not r:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                time.sleep(0.05)
                continue
            if self.follow_baud:
                baud = self._baud()
                # 57 600 is the factory servos' speed; anything unrecognised is the bus's own 1 Mbps.
                self.bus.baud = baud if baud in (57600, 115200, 2_000_000, 3_000_000, 4_000_000) else 1_000_000
            self.serve_bytes(data, lambda b: os.write(self.master, b))


class TcpLink(_Link):
    """One client at a time on `host:port`, raw bytes both ways (always at the bus's 1 Mbps)."""

    def __init__(self, bus: Bus, host: str, port: int, wire_time: bool = True):
        super().__init__(bus, wire_time)
        self.server = socket.create_server((host, port), reuse_port=False)
        self.port = self.server.getsockname()[1]
        threading.Thread(target=self._run, daemon=True, name="tcp").start()

    def _run(self) -> None:
        while True:
            conn, peer = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"bus: {peer[0]}:{peer[1]} connected", flush=True)
            self.parser = dxl.Parser()
            with conn:
                while True:
                    try:
                        data = conn.recv(4096)
                    except OSError:
                        break
                    if not data:
                        break
                    self.serve_bytes(data, conn.sendall)
            print("bus: disconnected", flush=True)


class ClockedLink:
    """sbc-emu's clocked bus link (`sbc-emu --dynamixel clocked:HOST:PORT`): the world runs on the
    emulated board's clock, not the host's. Every burst the board's UART sends is stamped with its
    virtual time; the world is stepped to that time, the burst is answered, and the board holds
    still until the answer is back. A Dynamixel bus speaks only when spoken to, so that one
    exchange is the whole synchronisation: however fast or slow the emulator runs, robotd's 50 Hz
    is the world's 50 Hz.

        board -> sim   u64 t_ns  u32 len  bytes      (len 0: time only, sent while the bus is quiet)
        sim -> board   u32 busy_ns  u32 len  bytes   (when, from t, the answer has finished arriving)

    One answer per burst, little-endian. The first burst anchors the board's clock to the world's
    time; a jump of more than `MAX_JUMP` seconds (a reset board) re-anchors instead of stepping."""

    MAX_JUMP = 10.0

    def __init__(self, bus: Bus, world, host: str, port: int):
        self.bus = bus
        self.world = world
        self.server = socket.create_server((host, port), reuse_port=False)
        self.port = self.server.getsockname()[1]
        self.exchanges = 0
        threading.Thread(target=self._run, daemon=True, name="clocked").start()

    @staticmethod
    def _recv(conn, n: int) -> bytes | None:
        buf = b""
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf += chunk
        return buf

    def _step_to(self, t: float) -> None:
        w = self.world
        target = t + self.offset
        if target - w.data.time > self.MAX_JUMP:
            self.offset = w.data.time - t
            return
        while w.data.time < target:
            w.step()

    def _run(self) -> None:
        import struct
        while True:
            conn, peer = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"bus: {peer[0]}:{peer[1]} connected (clocked: the world follows the board's clock)", flush=True)
            parser = dxl.Parser()
            self.offset = None
            with conn:
                while True:
                    try:
                        head = self._recv(conn, 12)
                        if head is None:
                            break
                        t_ns, n = struct.unpack("<QI", head)
                        data = self._recv(conn, n) if n else b""
                        if data is None:
                            break
                    except OSError:
                        break
                    t = t_ns / 1e9
                    if self.offset is None:
                        self.offset = self.world.data.time - t
                    self._step_to(t)
                    out, busy = b"", 0.0
                    for ins in parser.feed(data):
                        reply, b = self.bus.handle(ins)
                        out += reply
                        busy += b
                    self.exchanges += 1
                    try:
                        conn.sendall(struct.pack("<II", int(busy * 1e9), len(out)) + out)
                    except OSError:
                        break
            print("bus: disconnected", flush=True)
