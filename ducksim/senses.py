"""The duck's senses as functions of a MuJoCo model, for a world that runs on someone else's clock
(a lock-step kernel's world node: asimov-twin's `bridge.duck`). `ducksim.board` computes the
same for duck-sim's own `--camera-feed`, on a wall-clock thread.

- `HeadImu`: the face board's LSM6DSV16X, in the chip's own axes: orientation (w, x, y, z: chip ->
  world, z up), angular rate (rad/s) and specific force (m/s²), from the head camera's frame (the
  camera sits in the face; robotd's head frame is x forward, y left, z up with the head level).
- `depth_mm`: the 64 zones the VL53L8CX reports, row-major from the top left as the sensor sees.

Both look the duck's camera up by name, under the prefix the duck was attached with.
"""
from __future__ import annotations

import mujoco
import numpy as np

from .imu_board import qconj, qmul, qrot

#: the LSM6DSV16X's mount on the face board, as robotd undoes it (`head_imu.rs` MOUNT): head
#: vector = MOUNT · sensor vector (`ducksim.board.CameraFeed.HEAD_IMU_MOUNT`)
HEAD_IMU_MOUNT = np.array([0.5, 0.5, -0.5, -0.5])
#: the VL53L8CX's square field of view and its range (`ducksim.board`)
TOF_FOV_DEG = 45.0
TOF_RANGE_M = 4.0


def head_camera(m: mujoco.MjModel, prefix: str = "") -> int:
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, prefix + "head_camera")
    if cam < 0:
        raise ValueError(f"the model has no camera {prefix}head_camera")
    return cam


class HeadImu:
    """The face board's IMU, sampled at the model's time; the acceleration is the difference of
    the head's velocity between two samples."""

    def __init__(self, m: mujoco.MjModel, prefix: str = ""):
        self.m, self.cam = m, head_camera(m, prefix)
        self.last_t: float | None = None
        self.last_v = np.zeros(3)
        self.accel_w = np.zeros(3)

    def sample(self, d: mujoco.MjData) -> list[float]:
        """Ten numbers: the chip's orientation (w, x, y, z), angular rate, specific force."""
        m, cam = self.m, self.cam
        vel, quat = np.zeros(6), np.zeros(4)
        t = float(d.time)
        c = d.cam_xmat[cam].reshape(3, 3)
        head = np.column_stack((-c[:, 2], -c[:, 0], c[:, 1]))   # head axes in the world
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_CAMERA, cam, vel, 0)
        omega_w, v_world = vel[:3].copy(), vel[3:].copy()
        if self.last_t is not None and t > self.last_t + 1e-4:
            self.accel_w = (v_world - self.last_v) / (t - self.last_t)
        if self.last_t is None or t > self.last_t + 1e-4:
            self.last_t, self.last_v = t, v_world
        mujoco.mju_mat2Quat(quat, head.flatten())
        gyro_h = head.T @ omega_w
        force_h = head.T @ (self.accel_w + np.array([0.0, 0.0, 9.81]))
        q_sensor = qmul(quat, HEAD_IMU_MOUNT)          # robotd: q_head = q_sensor ⊗ MOUNT⁻¹
        gyro = qrot(qconj(HEAD_IMU_MOUNT), gyro_h)
        force = qrot(qconj(HEAD_IMU_MOUNT), force_h)
        return [float(x) for x in (*q_sensor, *gyro, *force)]


def depth_mm(m: mujoco.MjModel, d: mujoco.MjData, cam: int, duck_root: int) -> list[int]:
    """The 64 zones the ToF reports (mm; 0: nothing within range), row-major from the top left as
    the sensor sees the scene. The duck's own geoms (its head shell around the sensor) are not in
    what it measures."""
    pos = d.cam_xpos[cam].copy()
    rot = d.cam_xmat[cam].reshape(3, 3).copy()
    # a camera looks down its -z axis, x to the right, y up
    half = np.tan(np.radians(TOF_FOV_DEG / 2))
    out = []
    geomid = np.zeros(1, dtype=np.int32)
    for row in range(8):
        for col in range(8):
            u = (col + 0.5) / 8 * 2 - 1
            v = 1 - (row + 0.5) / 8 * 2
            ray = rot @ np.array([u * half, v * half, -1.0])
            ray /= np.linalg.norm(ray)
            travelled, start, dist = 0.0, pos.copy(), -1.0
            for _ in range(8):
                hit = mujoco.mj_ray(m, d, start, ray, None, 1, -1, geomid)
                if hit < 0:
                    break
                if m.body_rootid[m.geom_bodyid[geomid[0]]] != duck_root:
                    dist = travelled + hit
                    break
                travelled += hit + 1e-4
                start = start + ray * (hit + 1e-4)
            out.append(int(dist * 1000) if 0 < dist <= TOF_RANGE_M else 0)
    return out
