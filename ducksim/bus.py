"""The Microduck's one Dynamixel bus: fifteen XL330s and the IMU board on a half-duplex UART.

`Bus.handle(instruction)` returns the bytes the devices would put on the wire, in the order they
would put them there, and how long the line was busy doing it. Devices whose baud rate is not the
line's do not hear the packet at all, which is what makes `robotd`'s factory-servo adoption (ID 1 at
57 600 baud) work against this bus the way it works against a real one.

Wire time: at 1 Mbps a byte is 10 µs (8N1); each device waits `return_delay_time` × 2 µs before
answering. With `wire_time` on, transports hold the answer back until the line would have carried
it, so `robotd`'s tick budget is spent the way it is on the robot.
"""
from __future__ import annotations

import threading
from dataclasses import dataclass, field

from . import dxl

# What a device takes to start answering beyond its return delay (firmware latency, a guess).
DEVICE_LATENCY_S = 30e-6


@dataclass
class Stats:
    packets: int = 0
    by_instruction: dict = field(default_factory=dict)
    timeouts: int = 0
    wire_s: float = 0.0


class Bus:
    def __init__(self, devices: list, lock: threading.Lock | None = None, baud: int = 1_000_000):
        self.devices = devices
        self.lock = lock or threading.Lock()
        self.baud = baud
        self.stats = Stats()
        self.trace = None   # callable(str) for --trace

    def byte_time(self) -> float:
        return 10.0 / self.baud

    def listening(self, dev_id: int):
        for dev in self.devices:
            if dev.id == dev_id and dev.baud == self.baud:
                return dev
        return None

    def _delay(self, dev) -> float:
        rdt = dev.table[9] if hasattr(dev, "table") else 0
        return rdt * 2e-6 + DEVICE_LATENCY_S

    def handle(self, ins: dxl.Instruction) -> tuple[bytes, float]:
        """Answer one instruction packet: `(reply bytes, seconds the line is busy replying)`."""
        with self.lock:
            reply, busy = self._handle(ins)
        self.stats.packets += 1
        self.stats.by_instruction[ins.instruction] = self.stats.by_instruction.get(ins.instruction, 0) + 1
        self.stats.wire_s += busy
        if self.trace:
            self.trace(f"id={ins.id} ins=0x{ins.instruction:02x} params={ins.params.hex()} -> {reply.hex()}")
        return reply, busy

    def _handle(self, ins: dxl.Instruction) -> tuple[bytes, float]:
        p, t = ins.params, ins.instruction
        bt = self.byte_time()

        if t == dxl.PING:
            if ins.id == dxl.BROADCAST:
                out, busy = b"", 0.0
                for dev in sorted(self.devices, key=lambda d: d.id):
                    if dev.baud == self.baud:
                        pkt = self._ping_reply(dev)
                        busy += self._delay(dev) + len(pkt) * bt
                        out += pkt
                return out, busy
            dev = self.listening(ins.id)
            if not dev:
                return b"", 0.0
            pkt = self._ping_reply(dev)
            return pkt, self._delay(dev) + len(pkt) * bt

        if t in (dxl.SYNC_READ, dxl.FAST_SYNC_READ):
            addr, length = int.from_bytes(p[0:2], "little"), int.from_bytes(p[2:4], "little")
            ids = list(p[4:])
            answers = []
            for dev_id in ids:
                dev = self.listening(dev_id)
                if dev is None:
                    if t == dxl.FAST_SYNC_READ:
                        # One status packet or none: a silent device breaks the chain after it.
                        break
                    continue
                err, data = dev.read(addr, length)
                answers.append((dev, dev.error_byte(err), data))
            if t == dxl.SYNC_READ:
                out = b"".join(dxl.status(d.id, e, data) for d, e, data in answers)
                busy = sum(self._delay(d) for d, _, _ in answers) + len(out) * bt
                return out, busy
            if len(answers) != len(ids):
                # The devices before the silent one send their blocks; the packet never completes
                # and the host times out on it, as rustypot does on a robot.
                self.stats.timeouts += 1
            if not answers:
                return b"", 0.0
            out = dxl.fast_status([(d.id, e, data) for d, e, data in answers], expected=len(ids))
            # Every device after the first waits only its turnaround, not a fresh return delay.
            busy = self._delay(answers[0][0]) + len(out) * bt + DEVICE_LATENCY_S * (len(answers) - 1)
            return out, busy

        if t == dxl.SYNC_WRITE:
            addr, length = int.from_bytes(p[0:2], "little"), int.from_bytes(p[2:4], "little")
            body = p[4:]
            for i in range(0, len(body) - length, length + 1):
                dev = self.listening(body[i])
                if dev:
                    dev.write(addr, body[i + 1:i + 1 + length])
            return b"", 0.0

        if t == dxl.BULK_READ:
            out, busy = b"", 0.0
            for i in range(0, len(p) - 4, 5):
                dev = self.listening(p[i])
                if not dev:
                    break
                addr, length = int.from_bytes(p[i + 1:i + 3], "little"), int.from_bytes(p[i + 3:i + 5], "little")
                err, data = dev.read(addr, length)
                pkt = dxl.status(dev.id, dev.error_byte(err), data)
                out += pkt
                busy += self._delay(dev) + len(pkt) * bt
            return out, busy

        if t == dxl.BULK_WRITE:
            i = 0
            while i + 5 <= len(p):
                addr, length = int.from_bytes(p[i + 1:i + 3], "little"), int.from_bytes(p[i + 3:i + 5], "little")
                dev = self.listening(p[i])
                if dev:
                    dev.write(addr, p[i + 5:i + 5 + length])
                i += 5 + length
            return b"", 0.0

        # Everything else is unicast (or broadcast with no answer).
        targets = ([d for d in self.devices if d.baud == self.baud] if ins.id == dxl.BROADCAST
                   else [d for d in [self.listening(ins.id)] if d])
        if not targets:
            return b"", 0.0
        dev = targets[0]
        if t == dxl.READ:
            addr, length = int.from_bytes(p[0:2], "little"), int.from_bytes(p[2:4], "little")
            err, data = dev.read(addr, length)
            pkt = dxl.status(dev.id, dev.error_byte(err), data)
        elif t == dxl.WRITE:
            addr = int.from_bytes(p[0:2], "little")
            errs = [d.write(addr, p[2:]) for d in targets]
            pkt = dxl.status(dev.id, dev.error_byte(errs[0]))
        elif t == dxl.REBOOT:
            pkt = dxl.status(dev.id, 0)
            for d in targets:
                d.reboot()
        elif t == dxl.FACTORY_RESET:
            pkt = dxl.status(dev.id, 0)
            for d in targets:
                if hasattr(d, "factory_reset"):
                    d.factory_reset(p[0] if p else 0xFF)
        else:
            pkt = dxl.status(dev.id, dev.error_byte(dxl.ERR_INSTRUCTION))
        if ins.id == dxl.BROADCAST:
            return b"", 0.0
        return pkt, self._delay(dev) + len(pkt) * bt

    @staticmethod
    def _ping_reply(dev) -> bytes:
        err, ident = dev.read(0, 3)  # model number (2), firmware version is at 6
        fw = dev.read(6, 1)[1]
        return dxl.status(dev.id, dev.error_byte(), ident[:2] + fw)
