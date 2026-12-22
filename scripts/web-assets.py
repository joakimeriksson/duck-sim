"""The browser duck's world: duck-sim's compiled model as MuJoCo's binary (MJB), gzipped, for web/,
where MuJoCo's WebAssembly build loads it (web/world.js). The same World the Microduck run uses
(`scripts/microduck-run.sh`: the living room, the beta IMU mount, seated).

    uv run python scripts/web-assets.py              # web/assets/world.mjb.gz and world.json
    uv run python scripts/web-assets.py --reference  # also run/web-ref.json, for web/test/world.test.mjs

The reference is a scripted bus session (ping, torque on, two seconds of a 50 Hz loop of goals
and reads) through Python's world, every answer and the final pose recorded, the IMU's noise off:
the JavaScript world must give the same bytes."""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from ducksim import dxl  # noqa: E402
from ducksim.bus import Bus  # noqa: E402
from ducksim.pilot import EMOTIONS, emotions  # noqa: E402
from ducksim.world import DEFAULT_SCENE, JOINT_IDS, JOINT_NAMES, World  # noqa: E402

OUT = ROOT / "web" / "assets"


def make_world() -> World:
    return World(DEFAULT_SCENE, "SIT", "beta", (), 0.9, True, world="livingroom")


def portable(model: mujoco.MjModel, mjb: bytes) -> bytes:
    """The saved model without this checkout's place on disk. MuJoCo keeps the file each mesh came
    from (mjModel.paths), here absolute paths into upstream/; the published world names them from
    upstream/ instead (microduck_rl/src/.../assets/foot_left.stl). The paths are one buffer in the
    MJB, NUL-separated and found by offset, so each one is shortened in place and padded with NULs:
    the buffer keeps its length and every offset, and MuJoCo reads the same model."""
    old = bytes(model.paths)
    if not old:
        return mjb
    cut = (str(ROOT / "upstream") + "/").encode()
    new = bytearray(old)
    adrs = {int(a) for f in dir(model) if f.endswith("_pathadr") for a in getattr(model, f) if a >= 0}
    for adr in adrs:   # meshes', textures', height fields', skins'
        end = old.index(b"\0", adr)
        path = old[adr:end].removeprefix(cut)
        new[adr:end] = path + b"\0" * (end - adr - len(path))
    assert mjb.count(old) == 1, "web-assets: the model's paths are not one buffer in its MJB"
    out = mjb.replace(old, bytes(new))
    assert str(ROOT).encode() not in out, "web-assets: a path into this checkout is left in the world"
    return out


def session() -> list[tuple[float, bytes]]:
    """The bursts a robotd-like master sends, with the board's time of each (s)."""
    out = [(0.0, dxl.packet(dxl.BROADCAST, dxl.PING)),
           (0.010, dxl.packet(10, dxl.READ, (0).to_bytes(2, "little") + (2).to_bytes(2, "little"))),
           (0.020, dxl.packet(dxl.BROADCAST, dxl.SYNC_WRITE, (84).to_bytes(2, "little") + (2).to_bytes(2, "little")
                              + b"".join(bytes([i]) + (300).to_bytes(2, "little") for i in JOINT_IDS))),
           (0.030, dxl.packet(dxl.BROADCAST, dxl.SYNC_WRITE, (64).to_bytes(2, "little") + (1).to_bytes(2, "little")
                              + b"".join(bytes([i, 1]) for i in JOINT_IDS)))]
    ids = bytes(JOINT_IDS)
    for k in range(100):   # 2 s at 50 Hz: the knees and hips swing, everything read back
        t = 0.040 + k * 0.020
        goals = b""
        for i in JOINT_IDS:
            swing = 120 * math.sin(2 * math.pi * 0.5 * k * 0.02) if i % 10 in (2, 3) else 0
            goals += bytes([i]) + int(2048 + swing + (-512 if i in (13, 23) else 0)).to_bytes(4, "little", signed=True)
        burst = (dxl.packet(dxl.BROADCAST, dxl.SYNC_WRITE, (116).to_bytes(2, "little") + (4).to_bytes(2, "little") + goals)
                 + dxl.packet(dxl.BROADCAST, dxl.FAST_SYNC_READ, (124).to_bytes(2, "little") + (12).to_bytes(2, "little") + ids)
                 + dxl.packet(200, dxl.READ, (124).to_bytes(2, "little") + (20).to_bytes(2, "little")))
        out.append((t, burst))
    out.append((2.1, dxl.packet(dxl.BROADCAST, dxl.SYNC_READ, (144).to_bytes(2, "little") + (3).to_bytes(2, "little") + ids)))
    return out


def reference(path: Path) -> None:
    w = make_world()
    w.imu.gyro_noise = w.imu.quat_noise = 0.0
    bus = Bus(w.devices)
    parser = dxl.Parser()
    rows = []
    for t, burst in session():
        while w.data.time < t:
            w.step()
        out, busy = b"", 0.0
        for ins in parser.feed(burst):
            reply, b = bus.handle(ins)
            out += reply
            busy += b
        rows.append({"t": t, "send": burst.hex(), "busy_ns": int(busy * 1e9), "answer": out.hex()})
    path.write_text(json.dumps({"rows": rows, "qpos": w.data.qpos.tolist(), "time": w.data.time,
                                "volts": w.volts, "soc": w.soc,
                                "temps": [s.temperature for s in w.servos]}))
    print(f"web-assets: the reference session, {len(rows)} bursts, is {path.relative_to(ROOT)}")


def policy_reference(path: Path) -> None:
    """Both of the pilot's networks on one observation (61 values, a seated duck's shape), from
    Python's onnxruntime: web/test/pilot.test.mjs gives them to onnxruntime-web."""
    import numpy as np
    from ducksim.pilot import _load
    rng = np.random.default_rng(7)
    obs = np.concatenate([rng.normal(0, 0.05, 3), [0.0, 0.0, -1.0], rng.normal(0, 0.2, 14), rng.normal(0, 0.5, 14),
                          rng.normal(0, 0.2, 14), [0.3, 0.0, 0.1], np.zeros(10)]).astype(np.float32)
    out = {"obs": obs.tolist()}
    for name in ("velstand", "alpha_sitstand"):
        out[name] = _load(name).run(None, {"obs": obs[None]})[0][0].tolist()
    path.write_text(json.dumps(out))
    print(f"web-assets: the policies' reference is {path.relative_to(ROOT)}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--reference", action="store_true", help="also record run/web-ref.json")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    w = make_world()
    raw = OUT / "world.mjb"
    mujoco.mj_saveModel(w.model, str(raw), None)
    data = portable(w.model, raw.read_bytes())
    raw.unlink()
    (OUT / "world.mjb.gz").write_bytes(gzip.compress(data, 6))
    emo = OUT / "emotions"
    emo.mkdir(exist_ok=True)
    for name in emotions():   # robotd's keyframes and sounds (Pollen's microduck, Apache-2.0)
        for ext in (".json", ".wav"):
            (emo / (name + ext)).write_bytes((EMOTIONS / (name + ext)).read_bytes())
    (OUT / "world.json").write_text(json.dumps({"emotions": emotions(), "joints": JOINT_NAMES, "ids": JOINT_IDS,
                                                "mjb_bytes": len(data), "mujoco": mujoco.__version__}))
    print(f"web-assets: the world, {len(data) / 1e6:.1f} MB ({(OUT / 'world.mjb.gz').stat().st_size / 1e6:.1f} MB gzipped), "
          f"is {(OUT / 'world.mjb.gz').relative_to(ROOT)}")
    if args.reference:
        (ROOT / "run").mkdir(exist_ok=True)
        reference(ROOT / "run" / "web-ref.json")
        policy_reference(ROOT / "run" / "web-ref-policy.json")


if __name__ == "__main__":
    main()
