"""Protocol 2.0 framing, checked against the vectors in rustypot 1.8.0's `dynamixel_protocol/v2.rs`.

rustypot is what `robotd` drives the bus with, so byte-identical here means `robotd` parses us.
"""
from ducksim import dxl


def b(*xs):
    return bytes(xs)


def test_crc():
    assert dxl.crc16(b(0xFF, 0xFF, 0xFD, 0x00, 0x2A, 0x3, 0x0, 0x1)).to_bytes(2, "little") == b(0x16, 0xD2)


def test_instruction_packets():
    assert dxl.packet(2, dxl.PING) == b(0xFF, 0xFF, 0xFD, 0, 2, 3, 0, 1, 0x19, 0x72)
    assert dxl.packet(2, dxl.REBOOT) == b(0xFF, 0xFF, 0xFD, 0, 2, 3, 0, 8, 0x2F, 0x72)
    assert dxl.packet(1, dxl.READ, b(0x2B, 0, 2, 0)) == b(
        0xFF, 0xFF, 0xFD, 0, 1, 7, 0, 2, 0x2B, 0, 2, 0, 0x2E, 0xCD)
    assert dxl.packet(1, dxl.WRITE, b(116, 0) + (512).to_bytes(4, "little")) == b(
        0xFF, 0xFF, 0xFD, 0, 1, 9, 0, 3, 0x74, 0, 0, 2, 0, 0, 0xCA, 0x89)
    assert dxl.packet(0xFE, dxl.SYNC_READ, b(0x84, 0, 4, 0, 1, 2)) == b(
        0xFF, 0xFF, 0xFD, 0, 0xFE, 9, 0, 0x82, 0x84, 0, 4, 0, 1, 2, 0xCE, 0xFA)
    sync_write = b(0x74, 0, 4, 0, 1, 0x96, 0, 0, 0, 2, 0xAA, 0, 0, 0)
    assert dxl.packet(0xFE, dxl.SYNC_WRITE, sync_write) == b(
        0xFF, 0xFF, 0xFD, 0, 0xFE, 0x11, 0, 0x83, *sync_write, 0x82, 0x87)


def test_stuffing():
    pkt = dxl.packet(1, dxl.WRITE, b(116, 0, 0xFF, 0xFF, 0xFD, 0x00))
    assert pkt[5:7] == b(0x0A, 0)
    assert pkt[8:14] == b(0x74, 0, 0xFF, 0xFF, 0xFD, 0xFD)
    [ins] = dxl.Parser().feed(pkt)
    assert ins.params == b(116, 0, 0xFF, 0xFF, 0xFD, 0x00)
    assert dxl.unstuff(dxl.stuff(b(1, 2, 0xFF, 0xFF, 0xFD, 3))) == b(1, 2, 0xFF, 0xFF, 0xFD, 3)


def test_fast_sync_read_status_matches_the_emanual():
    expected = b(
        0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x19, 0x00, 0x55,
        0x00, 0x03, 0xA6, 0x00, 0x00, 0x00, 0x84, 0x08,
        0x00, 0x07, 0x1F, 0x08, 0x00, 0x00, 0x16, 0xCA,
        0x00, 0x04, 0xFF, 0x03, 0x00, 0x00, 0xD1, 0x9E)
    got = dxl.fast_status([(3, 0, (166).to_bytes(4, "little")),
                           (7, 0, (2079).to_bytes(4, "little")),
                           (4, 0, (1023).to_bytes(4, "little"))])
    assert got == expected


def test_parser_resyncs_and_counts_bad_crc():
    good = dxl.packet(5, dxl.PING)
    bad = bytearray(dxl.packet(6, dxl.PING))
    bad[-1] ^= 1
    p = dxl.Parser()
    found = p.feed(b"\x00\x13" + bytes(bad) + good[:4]) + p.feed(good[4:])
    assert [i.id for i in found] == [5]
    assert p.crc_errors == 1
