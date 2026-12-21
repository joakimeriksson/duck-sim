"""Worlds for the duck, built onto Pollen's scene with MjSpec.

The duck is 25 cm tall and its camera sits ~20 cm off the floor, so a living room is a landscape:
the coffee table is a roof it can walk under, the sofa a cliff, the ball almost knee-high.
Everything here collides with the duck (contype/conaffinity 1, as its collision geoms are) unless
it is marked as decoration (`solid=False`). Sizes are MuJoCo's: half-extents for boxes, radius and
half-height for cylinders.

    livingroom   a 5 × 4 m room: sofa, coffee table, bookshelf, plants, a rug, a ball, toy blocks,
                 a ramp up to a low platform, and a doorway to a hall
    bare         Pollen's floor and nothing else
"""
from __future__ import annotations

import colorsys
import math

import mujoco
import numpy as np

WORLDS = ("livingroom", "bare")

WALL = (0.93, 0.90, 0.84, 1)
WOOD = (0.55, 0.38, 0.24, 1)
DARK_WOOD = (0.33, 0.22, 0.14, 1)
FABRIC = (0.30, 0.42, 0.55, 1)
CUSHION = (0.85, 0.55, 0.30, 1)
RUG = (0.62, 0.20, 0.22, 1)
LEAF = (0.25, 0.55, 0.28, 1)
POT = (0.75, 0.42, 0.30, 1)
WHITE = (0.95, 0.95, 0.93, 1)


def _quat_z(deg: float) -> list[float]:
    a = math.radians(deg) / 2
    return [math.cos(a), 0.0, 0.0, math.sin(a)]


def _quat_y(deg: float) -> list[float]:
    a = math.radians(deg) / 2
    return [math.cos(a), 0.0, math.sin(a), 0.0]


class _Builder:
    def __init__(self, spec: mujoco.MjSpec):
        self.spec = spec
        self.world = spec.worldbody
        self.n = 0

    def box(self, pos, half, rgba, quat=(1, 0, 0, 0), solid=True, name=None, body=None):
        return self._geom(mujoco.mjtGeom.mjGEOM_BOX, pos, half, rgba, quat, solid, name, body)

    def cyl(self, pos, r, half_h, rgba, solid=True, name=None, body=None):
        return self._geom(mujoco.mjtGeom.mjGEOM_CYLINDER, pos, [r, half_h, 0], rgba, (1, 0, 0, 0), solid, name, body)

    def sphere(self, pos, r, rgba, solid=True, name=None, body=None):
        return self._geom(mujoco.mjtGeom.mjGEOM_SPHERE, pos, [r, 0, 0], rgba, (1, 0, 0, 0), solid, name, body)

    def _geom(self, kind, pos, size, rgba, quat, solid, name, body):
        self.n += 1
        g = (body or self.world).add_geom()
        g.name = name or f"world_{self.n}"
        g.type = kind
        g.pos = list(pos)
        g.size = list(size) + [0] * (3 - len(size))
        g.quat = list(quat)
        g.rgba = list(rgba)
        g.group = 1
        g.contype = g.conaffinity = 1 if solid else 0
        g.friction = [0.8, 0.02, 0.01]
        return g

    def free(self, name, pos, mass):
        b = self.world.add_body()
        b.name = name
        b.pos = list(pos)
        b.add_freejoint()
        b.mass = mass
        return b


def oak_planks(size: int = 512) -> np.ndarray:
    """The page's oak floor (viewer/index.html, `wood`), drawn the same way with the same random
    numbers: ten planks across a 1.2 m tile, 12 cm wide, staggered seams, faint grain. RGB, uint8."""
    img = np.zeros((size, size, 3))
    w = size / 10
    seed = 7

    def rnd() -> float:
        nonlocal seed
        seed = (seed * 16807) % 2147483647
        return seed / 2147483647

    def blend(region, rgb, a):
        region[...] = region * (1 - a) + np.array(rgb, float) * a

    for i in range(10):
        y = -rnd() * size
        while y < size:
            length, light = 160 + rnd() * 260, 52 + rnd() * 10
            hue, sat = 28 + rnd() * 6, 38 + rnd() * 10
            rgb = np.array(colorsys.hls_to_rgb(hue / 360, light / 100, sat / 100)) * 255
            x0, x1 = int(i * w), int((i + 1) * w)
            y0, y1 = max(0, int(y)), min(size, int(y + length))
            img[y0:y1, x0:x1] = rgb
            seam = (60, 35, 15)
            blend(img[y0:y1, x0 + 1:x0 + 3], seam, 0.35)      # the plank's edges
            blend(img[y0:y1, x1 - 3:x1 - 1], seam, 0.35)
            for row in (int(y), int(y + length) - 1):
                if 0 <= row < size:
                    blend(img[row:row + 2, x0:x1], seam, 0.35)
            for _ in range(6):                                 # grain
                a = 0.05 + rnd() * 0.08
                gx = i * w + 4 + rnd() * (w - 8)
                dx = (rnd() - 0.5) * 6
                if y1 > y0:
                    rows = np.arange(y0, y1)
                    cols = np.clip((gx + dx * (rows - y) / length).astype(int), 0, size - 1)
                    img[rows, cols] = img[rows, cols] * (1 - a) + np.array((90, 55, 25)) * a
            y += length
    return np.clip(img, 0, 255).astype(np.uint8)


def _oak_floor(spec: mujoco.MjSpec) -> None:
    """Pollen's floor is a blue-grey checker with a mirror sheen; in a room it is oak, as the page
    draws it, so the duck's own camera (rendered from this model) sees the floor the page shows."""
    img = oak_planks()
    tex = spec.add_texture()
    tex.name, tex.type = "oak", mujoco.mjtTexture.mjTEXTURE_2D
    tex.width, tex.height, tex.nchannel = img.shape[1], img.shape[0], 3
    tex.data = img.tobytes()
    mat = spec.add_material()
    mat.name = "oak_floor"
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "oak"
    mat.texuniform = True
    mat.texrepeat = [1 / 1.2, 1 / 1.2]                         # a 1.2 m tile, as the page's
    mat.reflectance, mat.specular, mat.shininess = 0.0, 0.15, 0.2
    floor = spec.geom("floor")
    if floor is not None:
        floor.material = "oak_floor"


def build(spec: mujoco.MjSpec, world: str) -> None:
    if world == "bare":
        return
    if world != "livingroom":
        raise SystemExit(f"no world {world!r} (have: {', '.join(WORLDS)})")
    w = _Builder(spec)
    _oak_floor(spec)

    # The room: x from -1.5 to 3.5, y from -2 to 2; walls 0.9 m (tall enough for a 25 cm duck's
    # camera never to see over them), with a doorway in the far wall to a hall.
    h = 0.45
    w.box((1.0, 2.0, h), (2.5, 0.03, h), WALL, name="wall_left")
    w.box((1.0, -2.0, h), (2.5, 0.03, h), WALL, name="wall_right")
    w.box((-1.5, 0.0, h), (0.03, 2.0, h), WALL, name="wall_back")
    # far wall with a 0.7 m doorway at y = -0.9 .. -0.2
    w.box((3.5, 1.1, h), (0.03, 0.9, h), WALL, name="wall_far_a")
    w.box((3.5, -1.45, h), (0.03, 0.55, h), WALL, name="wall_far_b")
    w.box((3.5, -0.55, 0.85), (0.03, 0.35, 0.05), WALL, name="lintel")
    # the hall beyond
    w.box((4.5, -0.05, h), (1.0, 0.03, h), WALL, name="hall_l")
    w.box((4.5, -1.05, h), (1.0, 0.03, h), WALL, name="hall_r")
    w.box((5.5, -0.55, h), (0.03, 0.5, h), WALL, name="hall_end")
    # skirting boards, decoration
    for name, pos, half in (("skirt_l", (1.0, 1.965, 0.03), (2.5, 0.006, 0.03)),
                            ("skirt_r", (1.0, -1.965, 0.03), (2.5, 0.006, 0.03)),
                            ("skirt_b", (-1.465, 0.0, 0.03), (0.006, 2.0, 0.03))):
        w.box(pos, half, WHITE, solid=False, name=name)

    # A rug in the middle: decoration a millimetre up, so the duck walks onto it without a step.
    w.box((0.9, 0.0, 0.001), (0.9, 0.65, 0.001), RUG, solid=False, name="rug")
    w.box((0.9, 0.0, 0.0012), (0.8, 0.55, 0.001), (0.80, 0.62, 0.40, 1), solid=False, name="rug_inner")

    # The sofa against the left wall.
    w.box((1.0, 1.6, 0.12), (0.9, 0.35, 0.12), FABRIC, name="sofa_seat")
    w.box((1.0, 1.88, 0.35), (0.9, 0.08, 0.35), FABRIC, name="sofa_back")
    w.box((0.05, 1.6, 0.2), (0.07, 0.35, 0.2), FABRIC, name="sofa_arm_a")
    w.box((1.95, 1.6, 0.2), (0.07, 0.35, 0.2), FABRIC, name="sofa_arm_b")
    for i, x in enumerate((0.55, 1.45)):
        w.box((x, 1.6, 0.27), (0.4, 0.3, 0.04), CUSHION, name=f"cushion_{i}")

    # The coffee table: 38 cm high, so the duck walks under it and its camera sees the underside.
    w.box((1.0, 0.75, 0.37), (0.45, 0.25, 0.015), WOOD, name="table_top")
    for i, (dx, dy) in enumerate(((-0.4, -0.2), (0.4, -0.2), (-0.4, 0.2), (0.4, 0.2))):
        w.cyl((1.0 + dx, 0.75 + dy, 0.18), 0.018, 0.18, DARK_WOOD, name=f"table_leg_{i}")
    w.cyl((0.85, 0.75, 0.42), 0.05, 0.035, (0.95, 0.85, 0.30, 1), name="mug")

    # An open bookshelf against the back wall: back, sides, four boards, books standing on them.
    w.box((-1.46, -1.0, 0.5), (0.01, 0.45, 0.5), DARK_WOOD, name="shelf_back")
    for i, y in enumerate((-1.44, -0.56)):
        w.box((-1.35, y, 0.5), (0.12, 0.01, 0.5), DARK_WOOD, name=f"shelf_side_{i}")
    boards = (0.01, 0.34, 0.67, 0.99)
    for i, z in enumerate(boards):
        w.box((-1.35, -1.0, z), (0.12, 0.44, 0.01), DARK_WOOD, name=f"shelf_board_{i}")
    colours = [(0.75, 0.2, 0.2, 1), (0.2, 0.4, 0.7, 1), (0.85, 0.7, 0.2, 1), (0.3, 0.6, 0.35, 1),
               (0.55, 0.3, 0.6, 1), (0.9, 0.9, 0.85, 1)]
    for row, z in enumerate(boards[:3]):
        y = -1.41
        for k in range(14 - 3 * row):
            thick = 0.012 + 0.008 * ((k * 7 + row * 3) % 3)
            tall = 0.09 + 0.02 * ((k * 5 + row) % 4)
            w.box((-1.37, y + thick, z + 0.01 + tall), (0.07, thick, tall),
                  colours[(k + 2 * row) % len(colours)], solid=False, name=f"book_{row}_{k}")
            y += 2 * thick + 0.004

    # Plants in the corners.
    for i, (x, y) in enumerate(((3.25, 1.75), (-1.25, 1.75))):
        w.cyl((x, y, 0.12), 0.11, 0.12, POT, name=f"pot_{i}")
        w.sphere((x, y, 0.36), 0.17, LEAF, name=f"leaves_{i}")
        w.sphere((x + 0.06, y - 0.05, 0.5), 0.11, (0.30, 0.62, 0.32, 1), solid=False, name=f"leaves_top_{i}")

    # A ramp up to a low platform by the far wall: 8°, up 5 cm over 36 cm — a slope the gait can try.
    a = math.radians(8)
    half_len, half_t = 0.025 / math.sin(a), 0.01
    w.box((2.85 - half_len * math.cos(a), -1.3, 0.025 - half_t * math.cos(a)), (half_len, 0.3, half_t),
          (0.70, 0.70, 0.72, 1), quat=_quat_y(-8), name="ramp")
    w.box((3.15, -1.3, 0.025), (0.3, 0.3, 0.025), (0.62, 0.62, 0.65, 1), name="platform")

    # A TV bench and a TV on the right wall, for something to look at.
    w.box((1.0, -1.8, 0.15), (0.6, 0.15, 0.15), DARK_WOOD, name="tv_bench")
    w.box((1.0, -1.85, 0.6), (0.5, 0.02, 0.3), (0.08, 0.08, 0.1, 1), name="tv")
    w.box((1.0, -1.83, 0.6), (0.47, 0.002, 0.27), (0.20, 0.35, 0.55, 1), solid=False, name="tv_screen")

    # Things to push around: a ball (light, 7 cm) and a stack of toy blocks. The ball is the duck's
    # own purple one: mediad's ball finder looks for purple (both chromas above grey), so the soccer
    # and fetch skills see this one.
    ball = w.free("ball", (0.7, -0.25, 0.04), 0.03)
    w.sphere((0, 0, 0), 0.035, (0.55, 0.15, 0.85, 1), name="ball", body=ball)
    for i, (x, y, z, rgba) in enumerate(((1.55, -0.6, 0.025, (0.95, 0.80, 0.15, 1)),
                                         (1.62, -0.55, 0.025, (0.20, 0.55, 0.85, 1)),
                                         (1.58, -0.58, 0.075, (0.30, 0.70, 0.35, 1)))):
        b = w.free(f"block_{i}", (x, y, z), 0.02)
        w.box((0, 0, 0), (0.025, 0.025, 0.025), rgba, name=f"block_{i}", body=b)
    # A rubber duck, because of course.
    rd = w.free("rubber_duck", (2.2, 0.4, 0.03), 0.015)
    yellow = (1.0, 0.85, 0.10, 1)
    w.sphere((0, 0, 0), 0.03, yellow, name="rubber_duck_body", body=rd)
    w.sphere((0.025, 0, 0.035), 0.02, yellow, name="rubber_duck_head", body=rd)
    w.box((0.05, 0, 0.032), (0.012, 0.008, 0.004), (1.0, 0.5, 0.1, 1), solid=False, name="rubber_duck_beak", body=rd)
