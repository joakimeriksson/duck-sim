"""The living room, the head camera, and Pollen's emotions played over the bus."""
import mujoco
import numpy as np
import pytest

from ducksim.bus import Bus
from ducksim.host import LoopbackHost
from ducksim.pilot import EMOTIONS, POLICIES, Pilot, emotions
from ducksim.sim import head_camera
from ducksim.world import DEFAULT_SCENE, World

pytestmark = pytest.mark.skipif(not DEFAULT_SCENE.exists(),
                                reason="no Pollen scene: scripts/fetch-upstream.sh")


def test_the_room_leaves_the_duck_alone():
    bare, room = World(world="bare"), World(world="livingroom")
    assert room.model.ngeom > bare.model.ngeom + 50
    assert list(room.qadr) == list(bare.qadr) and room.trunk_q == bare.trunk_q
    for k in ("SIT", "STAND"):
        bare.place(k), room.place(k)
        assert np.allclose(bare.data.qpos, room.data.qpos[:bare.model.nq])


def test_the_ball_is_solid():
    w = World(world="livingroom", hold=False)
    ball = w.model.body("ball").id
    w.data.xfrc_applied[ball, :3] = [0.3, 0, 0]
    for _ in range(100):
        w.step()
    w.data.xfrc_applied[ball] = 0
    for _ in range(200):
        w.step()
    x, _, z = w.data.xpos[ball]
    assert x > 0.75 and 0.02 < z < 0.05       # rolled off along the floor, did not sink or fly


def test_the_head_camera_looks_ahead_of_the_duck():
    w = World(keyframe="STAND")
    mujoco.mj_forward(w.model, w.data)
    pos, q = head_camera(w)
    mat = np.zeros(9)
    mujoco.mju_quat2Mat(mat, np.array(q))
    R = mat.reshape(3, 3)
    view, up = -R[:, 2], R[:, 1]
    assert view[0] > 0.7 and up[2] > 0.7         # forward, and the right way up
    assert 0.2 < pos[2] < 0.3


@pytest.mark.skipif(not (POLICIES / "velstand.onnx").exists() or not EMOTIONS.exists(),
                    reason="no policies or emotions: scripts/fetch-upstream.sh")
def test_an_emotion_moves_the_head_and_beak_and_keeps_the_duck_up():
    assert {"yes", "no", "laugh", "sad"} <= set(emotions())
    w = World(keyframe="STAND", world="livingroom")
    p = Pilot(LoopbackHost(Bus(w.devices, w.lock)), seated=False, log=lambda *a: None)
    p.bring_up()

    def run(seconds):
        beak, yaw = -9.0, 0.0
        for _ in range(int(seconds / 0.02)):
            p.tick()
            for _ in range(4):
                w.step()
            j = w.truth()["joints"]
            beak, yaw = max(beak, np.degrees(j["mouth"])), max(yaw, abs(np.degrees(j["head_yaw"])))
        return beak, yaw

    run(1.0)
    assert p.brain.play("no")
    beak, yaw = run(p.brain.emotion.duration + 0.4)
    assert p.brain.emotion is None and p.brain.mode == "walk"
    assert beak > 15 and yaw > 15                      # it shook its head and opened its beak
    assert w.truth()["trunk"][2] > 0.10


def test_a_level_held_duck_still_sends_a_rotation_vector():
    """robotd skips an all-zero rotation vector as "not written yet": a duck held level on the
    beta board (mounted square) must still jitter like a real SFLP, or robotd never counts the
    IMU converged and stands the duck up without its posture check."""
    from ducksim.imu_board import BLOCK_ADDR, BLOCK_LEN
    w = World(imu_mount="beta", world="bare")
    zero = 0
    for n in range(500):
        w.step()
        block = bytes(w.imu.table[BLOCK_ADDR:BLOCK_ADDR + BLOCK_LEN])
        zero += n > 20 and block[6:12] == bytes(6)
    assert w.held and zero == 0
    # and the jitter stays a jitter: well under a degree
    x, y, z = np.frombuffer(block[6:12], dtype="<f2").astype(float)
    assert 2 * np.degrees(np.sqrt(x * x + y * y + z * z)) < 0.5
