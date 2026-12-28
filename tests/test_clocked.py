"""sbc-emu's clocked bus link (`duck-sim --sbc`): the world runs on the board's clock."""
import socket
import struct

import pytest

from ducksim import dxl
from ducksim.bus import Bus
from ducksim.transport import ClockedLink
from ducksim.world import DEFAULT_SCENE, World

pytestmark = pytest.mark.skipif(not DEFAULT_SCENE.exists(),
                                reason="no Pollen scene: scripts/fetch-upstream.sh")


def exchange(s: socket.socket, t_ns: int, data: bytes = b"") -> tuple[int, bytes]:
    s.sendall(struct.pack("<QI", t_ns, len(data)) + data)
    head = b""
    while len(head) < 8:
        head += s.recv(8 - len(head))
    busy, n = struct.unpack("<II", head)
    body = b""
    while len(body) < n:
        body += s.recv(n - len(body))
    return busy, body


def test_world_follows_the_boards_clock_and_answers_carry_their_wire_time():
    w = World(world="bare")
    link = ClockedLink(Bus(w.devices, w.lock), w, "127.0.0.1", 0)
    with socket.create_connection(("127.0.0.1", link.port)) as s:
        t0 = 50_000_000_000                      # the board booted a while ago: its clock anchors
        exchange(s, t0)
        start = w.data.time
        busy, body = exchange(s, t0 + 1_000_000_000)          # one quiet second of board time
        assert (busy, body) == (0, b"")
        assert abs(w.data.time - start - 1.0) < 0.006, "the world stepped one board second"
        busy, body = exchange(s, t0 + 1_000_000_000, dxl.packet(20, dxl.PING))
        dev, err, params = dxl.parse_status(body)
        assert (dev, err) == (20, 0) and len(params) == 3
        assert 100_000 < busy < 1_000_000, "a ping's answer takes its 1 Mbps wire time"
        assert abs(w.data.time - start - 1.0) < 0.006, "no board time passed: the world waited"
        exchange(s, t0 + 60_000_000_000)          # a reset board's clock jump re-anchors
        assert w.data.time - start < 1.1
