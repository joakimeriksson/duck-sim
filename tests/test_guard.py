"""Only the page's own requests reach the sim (ducksim/guard.py): the check, and sim.py's server with it."""
from __future__ import annotations

import http.client

import pytest

from ducksim import sim
from ducksim.guard import get_ok, host_ok, post_ok

HOST = "127.0.0.1:8100"


@pytest.mark.parametrize("host,ok", [
    ("127.0.0.1:8100", True), ("localhost:8100", True), ("duck.localhost", True), ("[::1]:8100", True),
    ("192.168.1.20:8100", True),        # --http 0.0.0.0: the page from another machine on the LAN
    ("evil.example:8100", False),       # a name DNS rebinds to 127.0.0.1
    ("", False), (None, False), ("[::1", False),
])
def test_host_names_an_address_or_localhost(host, ok):
    assert host_ok(host) is ok


def test_a_post_comes_from_the_page_itself_or_from_a_program():
    assert post_ok({"Host": HOST, "Origin": f"http://{HOST}"})
    assert post_ok({"Host": HOST})                                  # curl, a script: no Origin
    assert not post_ok({"Host": HOST, "Origin": "https://evil.example"})
    assert not post_ok({"Host": HOST, "Origin": "http://127.0.0.1:3000"})   # another local server's page
    assert not post_ok({"Host": HOST, "Origin": "null"})
    assert not post_ok({"Host": "evil.example:8100", "Origin": "http://evil.example:8100"})   # rebound


def test_another_sites_subresource_is_refused_but_a_navigation_is_not():
    assert get_ok({"Host": HOST})
    assert get_ok({"Host": HOST, "Sec-Fetch-Site": "same-origin", "Sec-Fetch-Mode": "cors"})
    assert get_ok({"Host": HOST, "Sec-Fetch-Site": "none", "Sec-Fetch-Mode": "navigate"})        # typed in
    assert get_ok({"Host": HOST, "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "navigate"})  # a link
    assert not get_ok({"Host": HOST, "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "no-cors"})  # <img>
    assert not get_ok({"Host": HOST, "Sec-Fetch-Site": "same-site", "Sec-Fetch-Mode": "no-cors"})
    assert not get_ok({"Host": "evil.example:8100"})


class Typed:
    def __init__(self):
        self.keys = b""

    def write(self, b: bytes) -> None:
        self.keys += b


@pytest.fixture
def server(monkeypatch):
    from ducksim.bus import Bus
    from ducksim.world import DEFAULT_SCENE, World
    if not DEFAULT_SCENE.exists():
        pytest.skip("no Pollen scene: scripts/fetch-upstream.sh")
    world = World(world="bare")
    typed = Typed()
    monkeypatch.setattr(sim, "CONSOLE", typed)
    httpd = sim.serve_http(world, Bus(world.devices, world.lock), "127.0.0.1", 0)
    yield httpd.server_address[1], typed
    httpd.shutdown()
    httpd.server_close()


def ask(port: int, method: str, path: str, headers: dict, body: bytes | None = None) -> int:
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    c.putrequest(method, path, skip_host=True, skip_accept_encoding=True)
    for k, v in headers.items():
        c.putheader(k, v)
    if body is not None:
        c.putheader("Content-Length", str(len(body)))
    c.endheaders(body)
    status = c.getresponse().status
    c.close()
    return status


def test_another_sites_page_types_nothing_into_the_duck(server):
    port, typed = server
    me = f"127.0.0.1:{port}"
    # a fetch from another site, no-cors with a text/plain body: no preflight, so it does arrive
    assert ask(port, "POST", "/console", {"Host": me, "Origin": "https://evil.example",
                                          "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "no-cors"}, b"reboot\r") == 403
    assert ask(port, "POST", "/console", {"Host": f"evil.example:{port}"}, b"reboot\r") == 403   # rebound
    assert typed.keys == b""
    # the page's own terminal
    assert ask(port, "POST", "/console", {"Host": me, "Origin": f"http://{me}"}, b"ls\r") == 204
    assert typed.keys == b"ls\r"


def test_another_site_reads_nothing_and_loads_nothing(server):
    port, _ = server
    me = f"127.0.0.1:{port}"
    assert ask(port, "GET", "/state", {"Host": me}) == 200
    assert ask(port, "GET", "/state", {"Host": f"evil.example:{port}"}) == 403   # rebound: it would read the answer
    assert ask(port, "HEAD", "/", {"Host": f"evil.example:{port}"}) == 403
    assert ask(port, "GET", "/", {"Host": me, "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "no-cors"}) == 403
    assert ask(port, "GET", "/", {"Host": me, "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "navigate"}) == 200
