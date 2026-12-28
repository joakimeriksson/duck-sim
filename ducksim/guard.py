"""Only the page's own requests reach the sim (sim.py's HTTP server, duck_console's relay).

Both serve on the user's machine, and their requests drive the duck: the page's terminal types into
the board's console (a root shell on Pollen's image), its buttons move the robot. A page of any other
site open in the browser can send requests to 127.0.0.1 too, and so:

- **Host** is an IP address or localhost. A site that DNS rebinds its own name to 127.0.0.1 sends
  that name, and could otherwise read the answers.
- **POST** comes from the page's own origin. A browser always sends Origin on a POST, and a page
  can't forge it; a request without one is not a browser's (curl, a script) and is let through.
- **Another site's subresource** (an `<img>`, a `<script>`, a no-cors fetch: `Sec-Fetch-Site`
  cross-site or same-site, not a navigation) is refused: some GETs have effects, such as starting
  duckctl's tunnel. Following a link to the page, or typing its address, is a navigation and works.
"""
from __future__ import annotations

import ipaddress
from urllib.parse import urlsplit


def loopback(name: str | None) -> bool:
    """localhost, a name under .localhost, or a loopback address (127.0.0.0/8, ::1)."""
    name = name or ""
    if name == "localhost" or name.endswith(".localhost"):
        return True
    try:
        return ipaddress.ip_address(name).is_loopback
    except ValueError:
        return False


def host_ok(host: str | None) -> bool:
    """A Host header that names an IP address or localhost, not a name DNS could rebind."""
    try:
        name = urlsplit("//" + (host or "")).hostname or ""
    except ValueError:
        return False
    if name == "localhost" or name.endswith(".localhost"):
        return True
    try:
        ipaddress.ip_address(name)
    except ValueError:
        return False
    return True


def _foreign_subresource(headers) -> bool:
    site = (headers.get("Sec-Fetch-Site") or "").lower()
    mode = (headers.get("Sec-Fetch-Mode") or "").lower()
    return site in ("cross-site", "same-site") and mode != "navigate"


def get_ok(headers) -> bool:
    """A GET or HEAD the sim answers."""
    return host_ok(headers.get("Host")) and not _foreign_subresource(headers)


def post_ok(headers) -> bool:
    """A POST from the page itself, or from a program that is not a browser (no Origin)."""
    origin = headers.get("Origin")
    if origin is not None:
        try:
            if urlsplit(origin).netloc != headers.get("Host"):
                return False
        except ValueError:
            return False
    return host_ok(headers.get("Host")) and not _foreign_subresource(headers)
