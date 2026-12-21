"""Dynamixel protocol 2.0 framing: CRC, byte stuffing, instruction parsing, status packets.

Written against ROBOTIS' protocol 2.0 e-manual and checked against `rustypot` 1.8.0
(`src/dynamixel_protocol/v2.rs`), the crate `robotd`'s `DynamixelIo` drives the bus with:
the tests reproduce its fast-sync-read status vector byte for byte.

    FF FF FD 00 | ID | LEN_L LEN_H | INST | PARAMS (stuffed) | CRC_L CRC_H

LEN counts INST + PARAMS + CRC, after stuffing. Stuffing: wherever FF FF FD would appear in
INST..PARAMS, an extra FD follows it.
"""
from __future__ import annotations

from dataclasses import dataclass

HEADER = b"\xff\xff\xfd\x00"
BROADCAST = 0xFE

# Instructions
PING, READ, WRITE, REG_WRITE, ACTION, FACTORY_RESET, REBOOT, CLEAR = (
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x08, 0x10)
STATUS = 0x55
SYNC_READ, SYNC_WRITE, FAST_SYNC_READ, BULK_READ, BULK_WRITE, FAST_BULK_READ = (
    0x82, 0x83, 0x8A, 0x92, 0x93, 0x9A)

# Status error byte (low 7 bits a number, bit 7 the hardware alert)
ERR_NONE, ERR_RESULT, ERR_INSTRUCTION, ERR_CRC, ERR_RANGE, ERR_LENGTH, ERR_LIMIT, ERR_ACCESS = range(8)
ALERT = 0x80


def _table() -> list[int]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return table


CRC_TABLE = _table()


def crc16(data: bytes, crc: int = 0) -> int:
    """CRC-16/BUYPASS (poly 0x8005, init 0), the protocol 2.0 checksum."""
    for byte in data:
        crc = ((crc << 8) ^ CRC_TABLE[((crc >> 8) ^ byte) & 0xFF]) & 0xFFFF
    return crc


def stuff(body: bytes) -> bytes:
    out = bytearray()
    for b in body:
        out.append(b)
        if b == 0xFD and len(out) >= 3 and out[-3] == 0xFF and out[-2] == 0xFF:
            out.append(0xFD)
    return bytes(out)


def unstuff(body: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(body):
        out.append(body[i])
        if (body[i] == 0xFD and len(out) >= 3 and out[-3] == 0xFF and out[-2] == 0xFF
                and i + 1 < len(body) and body[i + 1] == 0xFD):
            i += 1  # drop the stuffed FD
        i += 1
    return bytes(out)


def packet(dev_id: int, instruction: int, params: bytes = b"") -> bytes:
    """One packet: header, id, length, instruction, stuffed params, CRC."""
    body = stuff(bytes([instruction]) + params)
    head = HEADER + bytes([dev_id]) + (len(body) + 2).to_bytes(2, "little")
    frame = head + body
    return frame + crc16(frame).to_bytes(2, "little")


def status(dev_id: int, error: int, params: bytes = b"") -> bytes:
    return packet(dev_id, STATUS, bytes([error]) + params)


def fast_status(blocks: list[tuple[int, int, bytes]], expected: int | None = None) -> bytes:
    """The one status packet that answers a Fast Sync Read: `(id, error, data)` per device.

    Body after the `0x55`: `[ERROR ID DATA CRC_L CRC_H]` per device, where each CRC is the CRC of
    the whole packet up to and including that block — so the last one is the packet's CRC and
    there is no separate trailer. Not stuffed (the SDK and rustypot both read it unstuffed).

    `expected`: how many devices were asked. The first device writes the header for all of them,
    so when one is silent the packet announces more blocks than it carries.
    """
    per = len(blocks[0][2]) + 4 if blocks else 0  # error + id + data + crc
    size = per * (expected if expected is not None else len(blocks))
    frame = bytearray(HEADER + bytes([BROADCAST]) + (size + 1).to_bytes(2, "little") + bytes([STATUS]))
    for dev_id, error, data in blocks:
        frame += bytes([error, dev_id]) + data
        frame += crc16(bytes(frame)).to_bytes(2, "little")
    return bytes(frame)


@dataclass
class Instruction:
    id: int
    instruction: int
    params: bytes


class Parser:
    """Turns a byte stream into instruction packets, resynchronising on garbage."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0
        self.dropped = 0

    def feed(self, data: bytes) -> list[Instruction]:
        self.buf += data
        found = []
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                keep = 3  # a header may be split across reads
                self.dropped += max(0, len(self.buf) - keep)
                del self.buf[:-keep or None]
                return found
            if start:
                self.dropped += start
                del self.buf[:start]
            if len(self.buf) < 7:
                return found
            length = int.from_bytes(self.buf[5:7], "little")
            if length < 3 or length > 1024:
                del self.buf[:1]
                continue
            total = 7 + length
            if len(self.buf) < total:
                return found
            frame = bytes(self.buf[:total])
            del self.buf[:total]
            if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                self.crc_errors += 1
                continue
            body = unstuff(frame[7:-2])
            found.append(Instruction(frame[4], body[0], body[1:]))


def parse_status(frame: bytes) -> tuple[int, int, bytes]:
    """`(id, error, params)` of one plain status packet (for tests and clients)."""
    if frame[:4] != HEADER or frame[7] != STATUS:
        raise ValueError("not a status packet")
    if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
        raise ValueError("bad crc")
    body = unstuff(frame[7:-2])
    return frame[4], body[1], body[2:]
