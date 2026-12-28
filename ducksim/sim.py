"""duck-sim: a Microduck at its Dynamixel bus, in a MuJoCo world, with a 3D page.

    uv run duck-sim                         # bus on ./run/ttyDUCK, page on http://127.0.0.1:8100/
    uv run duck-sim --no-pty --tcp 0.0.0.0:7810   # the bus as raw bytes on TCP (containers, SoC emulators)
    uv run duck-sim --tcp 127.0.0.1:7810    # also (or instead, --no-pty) on a TCP socket
    uv run duck-sim --fresh 13              # the right knee replaced by a factory-fresh XL330

Then the real daemon, unmodified, against it:

    robotd --port $PWD/run/ttyDUCK ...      # its DynamixelIo path: rustypot, fast sync read, the lot

The world runs in wall-clock time at 200 Hz (5 ms steps). Until the daemon first turns torque on,
the duck is held where it was placed, as a hand holds a robot that is still booting.
"""
from __future__ import annotations

import argparse
import base64
import sys
import json
import struct
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import mujoco
import numpy as np

from .bus import Bus
from .guard import get_ok, post_ok
from .host import Host
from .transport import PtyLink, TcpLink
from .world import DEFAULT_SCENE, JOINT_IDS, TIMESTEP, World

ROOT = Path(__file__).resolve().parent.parent
VIEWER = ROOT / "viewer"


def physics(world: World, speed: float, stop: threading.Event) -> None:
    start = time.perf_counter()
    sim0 = world.data.time
    while not stop.is_set():
        target = sim0 + (time.perf_counter() - start) * speed
        steps = 0
        while world.data.time < target and steps < 40:
            world.step()
            steps += 1
        if steps == 40:  # fell behind by 0.2 s: drop it rather than spiral
            start, sim0 = time.perf_counter(), world.data.time
        time.sleep(TIMESTEP / 2)


PRIM_TYPES = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
              int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere"}


def model_blob(world: World) -> bytes:
    """Every visual mesh geom as MuJoCo compiled it (its vertices are in the geom's frame), and the
    room's shapes (group 1). Loose objects ride in each frame with the duck's meshes; the rest are
    placed once, here."""
    m, d = world.model, world.data
    meshes, geoms, prims = [], [], []
    q = np.zeros(4)
    for g in range(m.ngeom):
        kind = PRIM_TYPES.get(int(m.geom_type[g]))
        if kind is None or m.geom_group[g] != 1:
            continue
        mujoco.mju_mat2Quat(q, d.geom_xmat[g])
        prims.append({"id": g, "type": kind, "size": m.geom_size[g].round(4).tolist(),
                      "rgba": m.geom_rgba[g].round(3).tolist(), "pos": d.geom_xpos[g].round(4).tolist(),
                      "quat": q.round(5).tolist(), "loose": bool(m.geom_bodyid[g] != 0),
                      "name": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)})
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
        geoms.append({"id": g, "mesh": int(m.geom_dataid[g]), "rgba": [round(float(c), 3) for c in rgba]})
    verts, faces = [], []
    voff = foff = 0
    for k in range(m.nmesh):
        va, nv = m.mesh_vertadr[k], m.mesh_vertnum[k]
        fa, nf = m.mesh_faceadr[k], m.mesh_facenum[k]
        verts.append(m.mesh_vert[va:va + nv].astype("<f4"))
        faces.append(m.mesh_face[fa:fa + nf].astype("<u4"))
        meshes.append({"v": voff, "nv": int(nv), "f": foff, "nf": int(nf)})
        voff += int(nv)
        foff += int(nf)
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
    header = json.dumps({"meshes": meshes, "geoms": geoms, "prims": prims, "nv": voff, "nf": foff,
                         "world": world.world_name, "head_camera": cam >= 0,
                         "emotions": _emotions(), "console": CONSOLE is not None, "nfc": CAMERA is not None, "mic": MIC is not None,
                         "remote": REMOTE is not None or NETPAD is not None, "board": BOARD_LABEL,
                         "speaker": SPEAKER is not None}).encode()
    header += b" " * (-len(header) % 4)
    return (struct.pack("<I", len(header)) + header + np.concatenate(verts).tobytes()
            + np.concatenate(faces).tobytes())


PILOT = None   # the in-process policy runner, when --pilot
BOARD_LABEL = None  # what the page calls the emulated board and its console (--board-label)
SPEAKER = None  # the board's speaker (ducksim.board.Speaker), when --speaker
NETPAD = None  # Pollen's UDP pad to the board's netpadd (ducksim.board.NetPad), when --netpad
REMOTE = None  # the emulated board's UART4 to robotd (ducksim.board.Remote), when --remote
CONSOLE = None # the emulated board's console (ducksim.board.Console), when a board command is given
CAMERA = None  # the head camera's picture for the board's sensor (ducksim.board.HeadCamera), when --camera-feed
MIC = None     # what the board's microphones hear (ducksim.board.Mic), with the camera feed
DUCK_CONSOLE = None  # the duck's own console through its gateway (ducksim.duck_console.DuckConsole), when --duck-console



def _emotions() -> list[str]:
    from .pilot import emotions
    return emotions()


def head_camera(world: World) -> list | None:
    m, d = world.model, world.data
    c = getattr(world, "_head_cam", None)
    if c is None:
        c = world._head_cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
    if c < 0:
        return None
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, d.cam_xmat[c])   # world.face_head_camera_forward turned it to face forward
    return [d.cam_xpos[c].round(4).tolist(), q.round(5).tolist()]


def frame(world: World, geom_ids: list[int], bus: Bus) -> dict:
    d = world.data
    with world.lock:
        pos = d.geom_xpos[geom_ids].round(5).tolist()
        quats = []
        q = np.zeros(4)
        for g in geom_ids:
            mujoco.mju_mat2Quat(q, d.geom_xmat[g])
            quats.append(q.round(5).tolist())
        cam = head_camera(world)
    truth = world.truth()
    truth["servos"] = [{"id": s.id, "joint": s.joint, "baud": s.baud, "torque": s.torque,
                        "kp": s.get("position_p_gain"), "goal_pwm": s.get("goal_pwm"),
                        "err": s.table[70], "ma": s.get("present_current"),
                        "temp": s.get("present_temperature")} for s in world.servos]
    truth["bus"] = {"packets": bus.stats.packets, "timeouts": bus.stats.timeouts,
                    "wire_ms": round(bus.stats.wire_s * 1000, 1), "baud": bus.baud,
                    "by_instruction": {f"0x{k:02x}": v for k, v in bus.stats.by_instruction.items()}}
    if PILOT is not None:
        b = PILOT.brain
        truth["pilot"] = {"mode": b.mode, "ticks": PILOT.ticks, "late": PILOT.overruns,
                          "twist": [round(float(v), 2) for v in b.twist],
                          "emotion": b.emotion.name if b.emotion else None, "emotion_seq": b.emotion_seq,
                          "last_emotion": b.last_emotion}
    if REMOTE is not None:
        truth["remote"] = {"connected": REMOTE.connected, "driving": REMOTE.driving, "last": REMOTE.last}
    if NETPAD is not None:
        truth["remote"] = {"connected": NETPAD.connected, "driving": NETPAD.driving, "last": NETPAD.last, "via": "netpad"}
    if CAMERA is not None:
        truth["leds"] = CAMERA.leds
        truth["button"] = CAMERA.button_held
    if MIC is not None:
        truth["mic"] = {"dbfs": round(MIC.level, 1), "chunks": MIC.sent, "heard": MIC.heard_total}
    return {"pos": pos, "quat": quats, "cam": cam, "truth": truth}


def serve_http(world: World, bus: Bus, host: str, port: int, keyframe: str = "SIT") -> ThreadingHTTPServer:
    blob = model_blob(world)
    head = json.loads(blob[4:4 + struct.unpack("<I", blob[:4])[0]])
    geom_ids = [g["id"] for g in head["geoms"]] + [p["id"] for p in head["prims"] if p["loose"]]

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=str(VIEWER), **k)

        def log_message(self, *_):
            pass

        def refuse(self) -> None:
            """Another site's request (ducksim/guard.py): no answer, and no effect."""
            self.close_connection = True
            self.send_response(403)
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_HEAD(self):
            if not get_ok(self.headers):
                return self.refuse()
            super().do_HEAD()

        def do_GET(self):
            if not get_ok(self.headers):
                return self.refuse()
            if self.path == "/model.bin":
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(blob)))
                self.end_headers()
                self.wfile.write(blob)
            elif self.path == "/state":
                body = json.dumps(frame(world, geom_ids, bus)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    while True:
                        self.wfile.write(b"data: " + json.dumps(frame(world, geom_ids, bus)).encode() + b"\n\n")
                        self.wfile.flush()
                        time.sleep(1 / 30)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path.split("?")[0] in ("/duck-console", "/duck-console/") and DUCK_CONSOLE is not None:
                # the duck's own console page (Pollen's), through its authenticated gateway
                if not DUCK_CONSOLE.ensure_tunnel():
                    body = (f"<!DOCTYPE html><meta charset=utf-8><title>duck console</title><pre>The duck's console is not "
                            f"reachable yet: {DUCK_CONSOLE.status}.\nIt comes up once the duck has booted and joined "
                            f"the Wi-Fi; reload in a moment.</pre>").encode()
                else:
                    body = DUCK_CONSOLE.page()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/console" and CONSOLE is not None:
                # the board's console, base64 chunks: everything kept so far, then as it comes
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                offset = 0
                try:
                    while not CONSOLE.done or offset < CONSOLE.base + len(CONSOLE.buf):
                        data, offset = CONSOLE.since(offset)
                        if data:
                            self.wfile.write(b"data: " + base64.b64encode(data) + b"\n\n")
                        else:
                            self.wfile.write(b": idle\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path == "/speaker" and SPEAKER is not None:
                # what the board's speaker plays: "rate,base64(s16le stereo)" per event
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                seq = SPEAKER.seq
                try:
                    while True:
                        chunks = SPEAKER.after(seq)
                        for seq, rate, data in chunks:
                            self.wfile.write(f"data: {rate},".encode() + base64.b64encode(data) + b"\n\n")
                        if not chunks:
                            self.wfile.write(b": idle\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path.startswith("/sound/") and self.path.endswith(".wav"):
                # The emotion's sound as it ships: the voice of the duck it was designed on.
                # (robotd re-sings it in each duck's own voice at startup; that is the `sounds` crate.)
                from .pilot import EMOTIONS, emotions
                name = self.path[len("/sound/"):-4]
                if name not in emotions():
                    self.send_error(404)
                    return
                data = (EMOTIONS / f"{name}.wav").read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "audio/wav")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                super().do_GET()

        def do_POST(self):
            if not post_ok(self.headers):
                return self.refuse()
            n = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(n)
            if self.path == "/console" and CONSOLE is not None:   # keys typed into the page's terminal
                CONSOLE.write(raw)
                self.send_response(204)
                self.end_headers()
                return
            if self.path.startswith("/mic") and MIC is not None:   # sound at the duck's microphones: s16le mono
                q = dict(kv.split("=", 1) for kv in self.path.partition("?")[2].split("&") if "=" in kv)
                rate = int(q.get("rate", "16000"))
                if 4000 <= rate <= 48000:
                    MIC.hear(rate, np.frombuffer(raw[:len(raw) // 2 * 2], dtype="<i2"))
                self.send_response(204)
                self.end_headers()
                return
            if self.path == "/recording":   # a film of the page (viewer/demo.js), kept under run/
                out = ROOT / "run" / time.strftime("demo-%Y%m%d-%H%M%S.webm")
                out.parent.mkdir(exist_ok=True)
                out.write_bytes(raw)
                print(f"duck-sim: the page's recording, {len(raw) // 1024} KiB, is {out}", flush=True)
                body = json.dumps({"path": str(out)}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path.startswith("/button") and CAMERA is not None:   # the face board's button
                CAMERA.button("down" in self.path)
                self.send_response(204)
                self.end_headers()
                return
            req = json.loads(raw or b"{}")
            if self.path == "/push":   # a shove, N, for 0.1 s, in the world frame
                f = np.array(req.get("force", [0.0, 1.5, 0.0]))
                with world.lock:
                    world.data.xfrc_applied[world.trunk_body, :3] = f
                threading.Timer(0.1, lambda: world.data.xfrc_applied.__setitem__(
                    (world.trunk_body, slice(0, 3)), 0.0)).start()
            elif self.path == "/cmd" and PILOT is not None:
                PILOT.brain.move(float(req.get("vx", 0)), float(req.get("vyaw", 0)))
            elif self.path == "/sit" and PILOT is not None:
                PILOT.brain.sit_toggle()
            elif self.path == "/head" and PILOT is not None:
                # robot.head: neck pitch, head pitch, head yaw, head roll (rad; pitch > 0 is beak down)
                PILOT.brain.head = np.clip(np.array(req.get("head", [0, 0, 0, 0]), float)[:4], -0.6, 0.6)
            elif self.path == "/do" and PILOT is not None:
                PILOT.brain.play(str(req.get("name", "")))
            # the Microduck image: the same keys, as a gamepad on Pollen's UDP pad
            elif self.path == "/cmd" and NETPAD is not None:
                NETPAD.drive(float(req.get("vx", 0)), float(req.get("vyaw", 0)))
            elif self.path == "/sit" and NETPAD is not None:
                NETPAD.sit_or_stand()
            elif self.path == "/head" and NETPAD is not None:
                NETPAD.look(req.get("head", [0, 0, 0, 0]))
            elif self.path == "/do" and NETPAD is not None:
                NETPAD.emotion(str(req.get("name", "")))
            elif self.path == "/start" and NETPAD is not None:
                NETPAD.start()
            # the emulated board: the same keys, as robotd calls over its UART4
            elif self.path == "/cmd" and REMOTE is not None:
                REMOTE.call("robot.move", {"vx": float(req.get("vx", 0)), "vy": 0.0, "vyaw": float(req.get("vyaw", 0))}, notify=True)
            elif self.path == "/sit" and REMOTE is not None:
                REMOTE.sit_or_stand()
            elif self.path == "/head" and REMOTE is not None:
                h = np.clip(np.array(req.get("head", [0, 0, 0, 0]), float)[:4], -0.6, 0.6)
                REMOTE.call("robot.head", dict(zip(("neck_pitch", "head_pitch", "head_yaw", "head_roll"), map(float, h))), notify=True)
            elif self.path == "/do" and REMOTE is not None:
                REMOTE.call("robot.do", {"skill": str(req.get("name", ""))})
            elif self.path == "/start" and REMOTE is not None:   # the gamepad's Start: robot.enable toggle
                REMOTE.call("robot.enable", {"on": True, "toggle": True})
            elif self.path == "/nfc" and CAMERA is not None:   # an NFC tag to the beak (1), the head (2), or away (0)
                CAMERA.hold_tag(int(req.get("antenna", 1)), str(req.get("text", ""))[:200])
            elif self.path == "/reset":
                with world.lock:
                    world.place(req.get("keyframe", keyframe))
                    world.held = True
                if PILOT is not None:
                    PILOT.brain.reset(seated=req.get("keyframe", keyframe).upper() == "SIT")
            self.send_response(204)
            self.end_headers()

    httpd = ThreadingHTTPServer((host, port), Handler)
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True, name="http").start()
    return httpd


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pty", default=str(ROOT / "run/ttyDUCK"), help="symlink to the bus's pty (default %(default)s)")
    ap.add_argument("--no-pty", action="store_true")
    ap.add_argument("--tcp", metavar="HOST:PORT", help="also serve the bus as raw bytes on TCP")
    ap.add_argument("--remote", metavar="HOST:PORT",
                    help="serve the emulated board's UART4 (sbc-emu --uart4): the page's keys go to robotd as "
                         "JSON-RPC, through duck-remote on the card")
    ap.add_argument("--netpad", metavar="HOST:PORT",
                    help="the page's keys as a gamepad on Pollen's UDP pad (netpadd), sent to HOST:PORT "
                         "(sbc-emu --usb-device-fwd udp:HOST:PORT-:4210)")
    ap.add_argument("--console-setup", metavar="FILE",
                    help="with a board command: type FILE's lines into its console once the shell prompt shows")
    ap.add_argument("--speaker", metavar="HOST:PORT",
                    help="listen for the board's speaker (sbc-emu --audio-out tcp:HOST:PORT) and play it in the page")
    ap.add_argument("--camera-feed", metavar="HOST:PORT",
                    help="listen for the board's camera sensor (sbc-emu --camera-feed tcp:HOST:PORT) and send it "
                         "what the head camera sees, rendered by MuJoCo")
    ap.add_argument("--duck-console", metavar="IDENTITY",
                    help="serve the emulated duck's own console (Pollen's page, its camera over WebRTC) at /duck-console/, "
                         "through its gateway on 127.0.0.1:9443, with the setup code from sbc-emu's --identity file")
    ap.add_argument("--board-label", metavar="TEXT",
                    help="what the page calls the board and its console (default: the Radxa Zero 3W's)")
    ap.add_argument("--console-prompt", default="sh-5.3# ", help="the prompt --console-setup waits for")
    ap.add_argument("--console-log", metavar="FILE", help="with a board command: also write its console here")
    ap.add_argument("--sbc", metavar="HOST:PORT",
                    help="serve sbc-emu's clocked bus link (--dynamixel clocked:HOST:PORT): the world then "
                         "runs on the emulated board's clock, not the host's")
    ap.add_argument("--http", default="127.0.0.1:8100", help="the 3D page (default %(default)s); 'off' for none")
    ap.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    ap.add_argument("--world", default="livingroom", help="livingroom (default) or bare: Pollen's floor alone")
    ap.add_argument("--keyframe", default="SIT",
                    help="SIT (default: robot.enable stands it up from here), STAND, FOLD, or HOME (robotd's home pose)")
    ap.add_argument("--imu-mount", default="zero3", choices=["zero3", "beta"])
    ap.add_argument("--fresh", type=int, action="append", default=[], metavar="ID",
                    help="this joint's servo is factory-fresh (ID 1, 57600 baud); repeatable")
    ap.add_argument("--soc", type=float, default=0.9, help="battery state of charge at start, 0..1")
    ap.add_argument("--charger", action="store_true",
                    help="a cable in the charge USB-C: the pack charges at 1 A (else a long run drains it and robotd powers the duck off)")
    ap.add_argument("--no-hold", action="store_true", help="do not hold the duck until torque comes on")
    ap.add_argument("--no-wire-time", action="store_true", help="answer at once instead of at 1 Mbps")
    ap.add_argument("--speed", type=float, default=1.0, help="sim seconds per wall second")
    ap.add_argument("--trace", action="store_true", help="log every bus packet")
    ap.add_argument("--pilot", action="store_true",
                    help="fly the duck with Pollen's ONNX policies over the bus (ducksim.pilot); WASD on the page")
    argv = sys.argv[1:]
    board_cmd = argv[argv.index("--") + 1:] if "--" in argv else []
    args = ap.parse_args(argv[:argv.index("--")] if "--" in argv else argv)

    for i in args.fresh:
        if i not in JOINT_IDS:
            ap.error(f"--fresh {i}: not a joint id ({', '.join(map(str, JOINT_IDS))})")
    world = World(args.scene, args.keyframe, args.imu_mount, tuple(args.fresh), args.soc, not args.no_hold,
                  world=args.world, charger=args.charger)
    bus = Bus(world.devices, world.lock)
    if args.trace:
        bus.trace = lambda line: print("bus:", line, flush=True)

    stop = threading.Event()
    if args.sbc and args.pilot:
        ap.error("--sbc puts the world on the emulated board's clock; --pilot flies it on the host's")
    if not args.sbc:
        threading.Thread(target=physics, args=(world, args.speed, stop), daemon=True, name="physics").start()

    wire = not args.no_wire_time
    if not args.no_pty:
        Path(args.pty).parent.mkdir(parents=True, exist_ok=True)
        link = PtyLink(bus, args.pty, wire)
        print(f"bus: pty {link.slave_name} at {args.pty}", flush=True)
    if args.tcp:
        host, port = args.tcp.rsplit(":", 1)
        link = TcpLink(bus, host, int(port), wire)
        print(f"bus: tcp {host}:{link.port}", flush=True)
    if args.sbc:
        from .transport import ClockedLink
        host, port = args.sbc.rsplit(":", 1)
        link = ClockedLink(bus, world, host, int(port))
        print(f"bus: clocked link for sbc-emu on {host}:{link.port} (the world waits for the board's clock)", flush=True)
    if args.pilot:
        global PILOT
        from .pilot import Pilot
        link = TcpLink(bus, "127.0.0.1", 0, wire)   # its own socket: every byte crosses the bus
        PILOT = Pilot(Host(f"127.0.0.1:{link.port}", timeout=0.05), seated=args.keyframe.upper() == "SIT")
        PILOT.bring_up()
        threading.Thread(target=PILOT.run, daemon=True, name="pilot").start()
        print(f"pilot: velstand + alpha_sitstand on the bus ({'rising from the seat' if PILOT.brain.mode == 'sit' else 'standing'})", flush=True)
    if args.remote:
        global REMOTE
        from .board import Remote
        host, port = args.remote.rsplit(":", 1)
        REMOTE = Remote(host, int(port))
        print(f"remote: robotd's line (the board's UART4) on {host}:{REMOTE.port}", flush=True)
    global BOARD_LABEL, SPEAKER
    BOARD_LABEL = args.board_label
    if args.speaker:
        from .board import Speaker
        host, port = args.speaker.rsplit(":", 1)
        SPEAKER = Speaker(host, int(port))
        print(f"speaker: listening for the board's speaker on {host}:{SPEAKER.port}", flush=True)
    if args.duck_console:
        global DUCK_CONSOLE
        from .duck_console import DuckConsole
        if args.http == "off":
            ap.error("--duck-console: its page is served on --http, which is off")
        # the relay takes only the page's own WebSocket: from the page at this HTTP port
        DUCK_CONSOLE = DuckConsole(Path(args.duck_console), page_port=int(args.http.rsplit(":", 1)[1]))
        print(f"duck console: the duck's own console at /duck-console/ (signalling relay on port {DUCK_CONSOLE.relay_port})", flush=True)
    if args.camera_feed:
        global CAMERA
        from .board import HeadCamera
        host, port = args.camera_feed.rsplit(":", 1)
        CAMERA = HeadCamera(world, host, int(port))
        print(f"camera: the head camera's picture for the board's sensor on {host}:{CAMERA.port}", flush=True)
        global MIC
        from .board import Mic
        MIC = Mic(CAMERA)
        if SPEAKER is not None:
            SPEAKER.on_sound = MIC.speaker   # the duck hears itself
        print("mic: the microphones hear the room's noise floor, the duck's own speaker and the page's microphone (POST /mic)", flush=True)
    if board_cmd:
        # the board last, once every server it connects to is listening; its console is ours
        global CONSOLE
        from .board import Console
        CONSOLE = Console(board_cmd, log=args.console_log)
        if CONSOLE.term:
            sys.stdout = sys.stderr   # the terminal is the board's console now; our own lines go to stderr
        if args.console_setup:
            # ${NAME} in a line is the environment's NAME (the run script passes the Wi-Fi's there)
            import os
            lines = [os.path.expandvars(l) for l in Path(args.console_setup).read_text().splitlines()
                     if l.strip() and not l.lstrip().startswith("#")]
            CONSOLE.type_when(args.console_prompt.encode(), lines)
    if args.netpad:
        global NETPAD
        from .board import NetPad
        host, port = args.netpad.rsplit(":", 1)
        NETPAD = NetPad(host, int(port), CONSOLE)
        print(f"netpad: the page's keys as a gamepad, UDP to {host}:{port} (netpadd on the board)", flush=True)
    if args.http != "off":
        host, port = args.http.rsplit(":", 1)
        serve_http(world, bus, host, int(port), args.keyframe)
        print(f"view: http://{host}:{port}/", flush=True)
    if CONSOLE is not None:
        try:
            code = CONSOLE.wait()
        finally:
            CONSOLE.stop()
            stop.set()
        sys.exit(code)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        stop.set()


if __name__ == "__main__":
    main()
