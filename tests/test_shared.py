"""The duck in someone else's world: `attach` puts Pollen's model into another MjSpec, `World(model=)`
places and holds it there without touching the rest, and `senses` reads its head IMU and depth
zones from that model (asimov-twin's bridge.duck does this with the Asimov 1 beside it)."""
import math

import mujoco
import numpy as np
import pytest

from ducksim.senses import HeadImu, depth_mm, head_camera
from ducksim.world import DEFAULT_SCENE, World, attach

pytestmark = pytest.mark.skipif(not DEFAULT_SCENE.exists(),
                                reason="no Pollen scene: scripts/fetch-upstream.sh")


def host_world():
    """A floor and a free box of someone else's, then the duck at (0.5, 0.2) facing +y."""
    spec = mujoco.MjSpec()
    spec.option.timestep = 0.001
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1])
    box = spec.worldbody.add_body(name="box", pos=[-0.5, 0, 0.1])
    box.add_freejoint()
    box.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.1, 0.1, 0.1])
    attach(spec, pos=(0.5, 0.2), yaw=math.pi / 2)
    m = spec.compile()
    return m, mujoco.MjData(m)


def test_an_attached_duck_is_placed_and_held_without_touching_the_rest():
    m, d = host_world()
    assert m.body("duck/trunk_base").id > m.body("box").id
    assert m.nu > 0 and all(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i).startswith("duck/") for i in range(m.nu))
    mujoco.mj_forward(m, d)
    box_q = d.qpos[:7].copy()
    w = World(model=m, data=d, prefix="duck/", origin=(0.5, 0.2, math.pi / 2))
    w.place("SIT")
    assert np.allclose(d.qpos[:7], box_q), "the host's own joints stay as they were"
    trunk = d.qpos[w.trunk_q:w.trunk_q + 7].copy()
    assert np.allclose(trunk[:2], [0.5, 0.2], atol=1e-3)
    yaw = math.atan2(2 * (trunk[3] * trunk[6] + trunk[4] * trunk[5]), 1 - 2 * (trunk[5] ** 2 + trunk[6] ** 2))
    assert abs(yaw - math.pi / 2) < 0.05
    for _ in range(300):                 # the host steps; the duck, torque off, stays held
        w.pre_step()
        mujoco.mj_step(m, d)
        w.post_step(m.opt.timestep)
    assert np.allclose(d.qpos[w.trunk_q:w.trunk_q + 7], trunk, atol=1e-6)
    assert d.qpos[2] < 0.11, "the box fell onto the floor: the host's physics went on"


def test_the_senses_read_the_attached_duck():
    m, d = host_world()
    w = World(model=m, data=d, prefix="duck/", origin=(0.5, 0.2, math.pi / 2))
    w.place("SIT")
    imu = HeadImu(m, "duck/")
    s = imu.sample(d)
    assert len(s) == 10
    assert abs(np.linalg.norm(s[:4]) - 1) < 1e-6
    assert abs(np.linalg.norm(s[7:]) - 9.81) < 0.05, "held still: the specific force is gravity"
    zones = depth_mm(m, d, head_camera(m, "duck/"), m.body("duck/trunk_base").id)
    assert len(zones) == 64 and all(isinstance(z, int) and 0 <= z <= 4000 for z in zones)
