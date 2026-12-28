"""The emulated duck's own console (Pollen's `mediad/webclient` page), with its live camera.

On a real duck, `duckctl open` on the laptop finds the robot over Bluetooth, authenticates to its
`duck-gateway` (port 9443, a Noise handshake keyed by the setup code from the ID EEPROM), serves
Pollen's console page on 127.0.0.1 and tunnels the page's signalling to the robot; the video then
flows straight between the browser and the robot's LAN address over WebRTC.

Here three things differ, and only on this side of the emulator:

- **Finding the duck.** Its Bluetooth is inside the emulator, so the address is given: sbc-emu
  forwards 127.0.0.1:9443 to the duck's gateway over its Wi-Fi (`--wifi-fwd`).
- **The tunnel** is duckctl's own code (`tools/duck-console`, built from Pollen's `console.rs` and
  `setup_code.rs` unchanged), as a program tunnel; duck-sim serves the page and relays its
  signalling socket into it.
- **The media path.** The duck's addresses (192.168.4.15 on the emulated Wi-Fi) are not reachable
  from the Mac, so a few lines of script ahead of the page rewrite ICE candidates: the duck's
  become 127.0.0.1 (same port), the browser's become the emulated gateway, 192.168.4.1. The duck's
  first connectivity check to the gateway makes sbc-emu forward 127.0.0.1:<that port> to it
  (`auto_udp_forwards` in sbc-net's NAT), and the browser's checks then reach it. Nothing on the
  duck changes and the duck still reaches nothing outside the emulator.

The setup code comes from the duck's identity file (`sbc-emu --identity`), which plays the
factory: the same OTP chip id and key the emulated board serves.

The relay takes only the page's own WebSocket (`relay_ok`): it drops the Origin header on the way
in, as duckctl's program tunnel admits none, so it checks it first. Otherwise any web page open in
the browser could find the relay's port and drive the duck's skills, sounds and camera.
"""
from __future__ import annotations

import hashlib
import re
import socket
import subprocess
import threading
import time
import zlib
from pathlib import Path
from urllib.parse import urlsplit

from .guard import loopback as _loopback

ROOT = Path(__file__).resolve().parent.parent
# The page of the daemon release the image ships (scripts/fetch-upstream.sh, DUCK_DAEMON), as a
# duckctl of that release serves it; without it, the checkout's page, which shows Pollen's
# version-skew banner against the older duck.
DUCK_DAEMON = "daemon-v0.24.2"
_RELEASE = ROOT / "upstream" / f"console-{DUCK_DAEMON}"
if (_RELEASE / "index.html").exists() and (_RELEASE / "ipc-lib.rs").exists():
    PAGE, IPC = _RELEASE / "index.html", _RELEASE / "ipc-lib.rs"
else:
    PAGE = ROOT / "upstream" / "microduck" / "mediad" / "webclient" / "index.html"
    IPC = ROOT / "upstream" / "microduck" / "duck-ipc-proto" / "src" / "lib.rs"
BRIDGE = ROOT / "tools" / "duck-console" / "target" / "release" / "duck-console"
DUCK_WIFI_IP = "192.168.4.15"
GATEWAY_IP = "192.168.4.1"

# Ahead of the page's own script: the ICE candidate rewrite described above.
ICE_BRIDGE = """<script>
/* duck-sim: the emulated duck's WebRTC addresses, bridged (ducksim/duck_console.py) */
(() => {
  const DUCK = "%(duck)s", GATEWAY = "%(gw)s";
  const fields = c => c.replace(/^a=/, "").split(" ");
  // the duck's: its Wi-Fi address becomes loopback; its other addresses cannot be reached
  const remote = c => { const f = fields(c); if (f.length < 8 || f[2].toLowerCase() !== "udp" || f[4] !== DUCK) return null; f[4] = "127.0.0.1"; return f.join(" "); };
  // the browser's: any IPv4 or mDNS host candidate becomes the emulated gateway
  const local = c => { const f = fields(c); if (f.length < 8 || f[2].toLowerCase() !== "udp" || f[4].includes(":")) return null; f[4] = GATEWAY; return f.join(" "); };
  const sdp = s => s.split(/\\r\\n/).flatMap(l => {
    if (l.startsWith("a=candidate:")) { const r = remote(l); return r ? ["a=" + r] : []; }
    return [l.replace("c=IN IP4 " + DUCK, "c=IN IP4 127.0.0.1")];
  }).join("\\r\\n");
  const Native = window.RTCPeerConnection;
  class Bridged extends Native {
    addIceCandidate(init, ...rest) {
      if (init && init.candidate) { const c = remote(init.candidate); if (!c) return Promise.resolve(); init = { ...init, candidate: c }; }
      return super.addIceCandidate(init, ...rest);
    }
    setRemoteDescription(d) { return super.setRemoteDescription(d && d.sdp ? { type: d.type, sdp: sdp(d.sdp) } : d); }
    set onicecandidate(fn) {
      super.onicecandidate = fn && (ev => {
        if (!ev.candidate) return fn(ev);
        const c = local(ev.candidate.candidate);
        if (c) fn({ candidate: { candidate: c, sdpMLineIndex: ev.candidate.sdpMLineIndex, sdpMid: ev.candidate.sdpMid } });
      });
    }
    get onicecandidate() { return super.onicecandidate; }
  }
  window.RTCPeerConnection = Bridged;
})();
</script>
"""


def _linux_crc32(seed: int, data: bytes) -> int:
    return (~zlib.crc32(data, ~seed & 0xFFFFFFFF)) & 0xFFFFFFFF


def relay_ok(lines: list[str], page_port: int | None) -> bool:
    """Whether a request to the relay (its request line, then its header lines) is the page's own.

    The page connects to ws://<its own hostname>:<relay port> and the relay listens on loopback,
    so the page's origin is http on a loopback name and the sim's HTTP port (`page_port`; None:
    any port). Another site's page carries its own origin, also when DNS rebinds its name to
    127.0.0.1, and a browser always sends Origin on a WebSocket handshake: a request without one,
    or with two, is refused too.
    """
    if not lines or len(lines[0].split(" ")) != 3:
        return False
    headers: dict[str, str] = {}
    for line in lines[1:]:
        k, sep, v = line.partition(":")
        k = k.strip().lower()
        if not sep or (k in ("origin", "host") and k in headers):
            return False
        headers[k] = v.strip()
    try:
        origin = urlsplit(headers.get("origin", ""))
        host = urlsplit("//" + headers.get("host", ""))
        port = origin.port or 80
        host.port   # a malformed port raises
    except ValueError:
        return False
    return (origin.scheme == "http" and _loopback(origin.hostname) and _loopback(host.hostname)
            and (page_port is None or port == page_port))


def setup_code(identity: Path) -> str:
    """`md1:<first name>:<key>` from sbc-emu's identity file, as the board's EEPROM carries it."""
    kv = {}
    for line in identity.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            k, v = line.split(None, 1)
            kv[k] = v.strip()
    e = bytes.fromhex(kv["otp-id"])
    buf = bytes(e[1 + 2 * i] for i in range(8)) + bytes(e[2 * i] for i in range(8))
    low = _linux_crc32(0, buf[:8])
    high = _linux_crc32(low, buf[8:])
    d = hashlib.sha256(f"{high:08x}{low:08x}".encode()).digest()
    return f"md1:duck-{d[0]:02x}{d[1]:02x}:{kv['key']}"


class DuckConsole:
    """Serves the duck's console page and relays its signalling into duckctl's tunnel."""

    def __init__(self, identity: Path, gateway_host: str = "127.0.0.1", relay_host: str = "127.0.0.1",
                 page_port: int | None = None):
        self.identity = identity
        self.page_port = page_port      # the sim's HTTP port, which serves the page (relay_ok)
        self.gateway_host = gateway_host
        self.lock = threading.Lock()
        self.tunnel: tuple[str, int, str] | None = None     # (host, port, path) of duckctl's ws://
        self.proc: subprocess.Popen | None = None
        self.relay = socket.create_server((relay_host, 0))
        self.relay_port = self.relay.getsockname()[1]
        self.closed = False
        self.status = "not started"
        threading.Thread(target=self._accept, daemon=True, name="duck-console-relay").start()

    # --- duckctl's tunnel ---
    def ensure_tunnel(self, wait: float = 15.0) -> bool:
        with self.lock:
            if self.proc is not None and self.proc.poll() is None and self.tunnel:
                return True
            if not BRIDGE.exists():
                self.status = f"no {BRIDGE.relative_to(ROOT)}: cargo build --release in tools/duck-console"
                return False
            try:
                code = setup_code(self.identity)
            except (OSError, KeyError, ValueError) as e:
                self.status = f"no setup code from {self.identity}: {e}"
                return False
            self.proc = subprocess.Popen([str(BRIDGE), self.gateway_host], stdin=subprocess.PIPE,
                                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            self.proc.stdin.write(code + "\n")
            self.proc.stdin.close()
            line = [None]
            t = threading.Thread(target=lambda: line.__setitem__(0, self.proc.stdout.readline()), daemon=True)
            t.start()
            t.join(wait)
            url = (line[0] or "").strip()
            m = re.match(r"ws://([^:/]+):(\d+)(/\S*)", url)
            if not m:
                err = ""
                if self.proc.poll() is not None:
                    err = self.proc.stderr.read().strip()
                else:
                    self.proc.kill()
                self.status = f"the duck's gateway did not answer: {err or 'no tunnel'}"
                self.proc = None
                return False
            self.tunnel = (m.group(1), int(m.group(2)), m.group(3))
            self.status = f"tunnel to the duck's gateway ({code.split(':')[1]})"
            threading.Thread(target=self._drain, args=(self.proc,), daemon=True).start()
            return True

    def _drain(self, proc: subprocess.Popen) -> None:
        for line in proc.stderr:
            print(f"duck-console: {line.rstrip()}", flush=True)

    # --- the page ---
    def page(self) -> bytes:
        api = re.search(r"pub const API_VERSION: u32 = (\d+);", IPC.read_text()).group(1)
        html = PAGE.read_text().replace("{{SIGNALLING_PORT}}", str(self.relay_port)).replace("{{API_VERSION}}", api)
        bridge = ICE_BRIDGE % {"duck": DUCK_WIFI_IP, "gw": GATEWAY_IP}
        # after the page's own <head> tag, not a mention of it in a comment ahead of it
        m = re.search(r"<head[^>]*>", re.sub(r"<!--.*?-->", lambda c: " " * len(c.group(0)), html, flags=re.S))
        html = html[:m.end()] + bridge + html[m.end():] if m else bridge + html
        return html.encode()

    # --- the signalling relay: the page's WebSocket, into duckctl's tunnel as a program ---
    def _accept(self) -> None:
        while True:
            try:
                conn, _ = self.relay.accept()
            except OSError as e:
                if self.closed:     # close()
                    return
                # a client that gave up, or no file descriptor free: the relay goes on
                print(f"duck-console: the relay's accept: {e}", flush=True)
                time.sleep(0.1)
                continue
            threading.Thread(target=self._relay, args=(conn,), daemon=True).start()

    def _relay(self, conn: socket.socket) -> None:
        try:
            head = b""
            while b"\r\n\r\n" not in head and len(head) < 16384:
                b = conn.recv(4096)
                if not b:
                    conn.close()
                    return
                head += b
            head, sep, rest = head.partition(b"\r\n\r\n")
            lines = head.decode("latin-1").split("\r\n")
            # before the tunnel: another site's page neither reaches the duck nor starts duckctl
            if not sep or not relay_ok(lines, self.page_port):
                conn.sendall(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                conn.close()
                return
            if not self.ensure_tunnel():
                conn.sendall(b"HTTP/1.1 502 Bad Gateway\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                conn.close()
                return
            host, port, path = self.tunnel
            parts = lines[0].split(" ")
            parts[1] = path
            # a program, as far as duckctl's tunnel is concerned: it admits no Origin
            out = [" ".join(parts)] + [l for l in lines[1:] if not l.lower().startswith("origin:")]
            up = socket.create_connection((host, port))
            up.sendall(("\r\n".join(out) + "\r\n\r\n").encode("latin-1") + rest)
        except OSError:
            conn.close()
            return

        def pump(a: socket.socket, b: socket.socket) -> None:
            try:
                while True:
                    d = a.recv(65536)
                    if not d:
                        break
                    b.sendall(d)
            except OSError:
                pass
            for s in (a, b):
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

        threading.Thread(target=pump, args=(conn, up), daemon=True).start()
        pump(up, conn)

    def close(self) -> None:
        self.closed = True
        self.relay.close()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
