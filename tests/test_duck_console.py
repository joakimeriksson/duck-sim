"""The duck console's signalling relay takes only the page's own WebSocket (ducksim/duck_console.py).

It drops the Origin header on the way into duckctl's tunnel, so it checks it first: another site's
page in the browser must neither reach the duck nor start duckctl.
"""
from __future__ import annotations

import socket

import pytest

from ducksim.duck_console import DuckConsole, relay_ok

PAGE_PORT = 8100


def handshake(origin: str | None = "http://127.0.0.1:8100", host: str = "127.0.0.1:41234", extra: tuple[str, ...] = ()) -> list[str]:
    lines = ["GET / HTTP/1.1", f"Host: {host}", "Upgrade: websocket", "Connection: Upgrade",
             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==", "Sec-WebSocket-Version: 13"]
    if origin is not None:
        lines.append(f"Origin: {origin}")
    return lines + list(extra)


@pytest.mark.parametrize("origin,host", [
    ("http://127.0.0.1:8100", "127.0.0.1:41234"),
    ("http://localhost:8100", "localhost:41234"),
    ("http://[::1]:8100", "[::1]:41234"),
    ("http://duck.localhost:8100", "127.0.0.1:41234"),
])
def test_the_pages_own_websocket_is_let_through(origin, host):
    assert relay_ok(handshake(origin, host), PAGE_PORT)


@pytest.mark.parametrize("why,lines", [
    ("another site", handshake("https://evil.example")),
    ("another site, rebound to 127.0.0.1 by DNS", handshake("http://evil.example:8100")),
    ("a remote host on the same port", handshake("http://203.0.113.5:8100")),
    ("another local server's page", handshake("http://127.0.0.1:9999")),
    ("an opaque origin", handshake("null")),
    ("no Origin (browsers always send one)", handshake(None)),
    ("two Origins", handshake(extra=("Origin: https://evil.example",))),
    ("a Host that is not loopback", handshake(host="evil.example:41234")),
    ("a malformed Host", handshake(host="[::1")),
    ("a malformed request line", ["GET /"] + handshake()[1:]),
    ("a malformed header", handshake(extra=("no colon here",))),
])
def test_anything_else_is_refused(why, lines):
    assert not relay_ok(lines, PAGE_PORT), why


def test_no_page_port_takes_the_page_at_any_loopback_port():
    assert relay_ok(handshake("http://127.0.0.1:9999"), None)
    assert not relay_ok(handshake("http://evil.example:9999"), None)


def ask(port: int, lines: list[str]) -> bytes:
    with socket.create_connection(("127.0.0.1", port), timeout=10) as s:
        s.sendall(("\r\n".join(lines) + "\r\n\r\n").encode("latin-1"))
        return s.recv(4096)


def test_a_foreign_page_is_refused_before_the_tunnel_starts(tmp_path):
    console = DuckConsole(tmp_path / "no-identity.txt", page_port=PAGE_PORT)
    tunnels = []
    console.ensure_tunnel = lambda: tunnels.append(1) or False   # no duck here: 502 if it got this far
    try:
        assert ask(console.relay_port, handshake("https://evil.example")).startswith(b"HTTP/1.1 403")
        assert ask(console.relay_port, handshake(None)).startswith(b"HTTP/1.1 403")
        assert tunnels == []
        assert ask(console.relay_port, handshake()).startswith(b"HTTP/1.1 502")
        assert tunnels == [1]
    finally:
        console.close()


class Flaky:
    """The relay's socket, with one failing accept: a client that gave up, or no file descriptor free."""

    def __init__(self, sock: socket.socket):
        self.sock, self.fail = sock, 1

    def accept(self):
        if self.fail:
            self.fail -= 1
            raise ConnectionAbortedError(53, "Software caused connection abort")
        return self.sock.accept()

    def close(self) -> None:
        self.sock.close()


def test_a_failed_accept_does_not_end_the_relay(tmp_path):
    console = DuckConsole(tmp_path / "no-identity.txt", page_port=PAGE_PORT)
    console.relay = Flaky(console.relay)   # the accept already waiting takes the next client, then this one fails
    try:
        assert ask(console.relay_port, handshake("https://evil.example")).startswith(b"HTTP/1.1 403")
        assert ask(console.relay_port, handshake("https://evil.example")).startswith(b"HTTP/1.1 403")
    finally:
        console.close()
