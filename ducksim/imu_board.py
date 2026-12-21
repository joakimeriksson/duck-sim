"""The `imu_to_dxl` v2 board: an LSM6DSV16X behind a microcontroller that answers as Dynamixel ID 200.

What `robotd` reads (`duck_control::imu`), every tick, in the same fast sync read as the servos:

    address 124, 12 bytes:
      0..6   gyro x/y/z, i16 LE raw counts, ±500 dps (17.5 mdps/LSB), sensor frame
      6..12  SFLP game-rotation quaternion x/y/z as IEEE half floats, w = √(1 − x² − y² − z²) ≥ 0

`duck_control` documents the board's full block as 20 bytes (raw accelerometer, a sample counter
and status flags after the quaternion) without giving their layout; this emulation fills them as
accel x/y/z i16 at ±4 g (0.122 mg/LSB), a u8 sample counter and a u8 flags byte (bit 0: SFLP
running). That tail is an assumption, and nothing in `robotd` reads it.

The board is mounted rotated in the trunk. `robotd` undoes the mount with `SflpDecoder::DEFAULT_MOUNT`
(the `zero3` duck: +90° about Y) or `BETA_MOUNT` (identity); this board applies the inverse so that
the daemon recovers the model's trunk orientation. The board's own firmware, model number and
control table outside block 124 are not published; the model number here is a placeholder.
"""
from __future__ import annotations

import math

import numpy as np

from . import dxl

IMU_ID = 200
MODEL_NUMBER = 0xD0C0  # placeholder: the real board's is not published
BLOCK_ADDR = 124
BLOCK_LEN = 20
GYRO_LSB = 0.0175 * math.pi / 180      # rad/s per count at ±500 dps
ACCEL_LSB = 0.000122 * 9.80665         # m/s² per count at ±4 g
SFLP_HZ = 120.0                        # the SFLP output rate assumed; > 50 Hz so no tick reads a stale sample

MOUNTS = {
    "zero3": np.array([math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0]),
    "beta": np.array([1.0, 0.0, 0.0, 0.0]),
}


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qrot(q, v):
    return qmul(qmul(q, np.array([0.0, *v])), qconj(q))[1:]


class ImuBoard:
    def __init__(self, mount: str = "zero3", seed: int = 0):
        self.mount = MOUNTS[mount]
        self.table = bytearray(256)
        self.table[0:2] = MODEL_NUMBER.to_bytes(2, "little")
        self.table[6] = 7               # firmware version (placeholder)
        self.table[7] = IMU_ID
        self.table[8] = 3               # 1 Mbps
        self.counter = 0
        self.rng = np.random.default_rng(seed)
        # LSM6DSV16X gyro noise density 2.8 mdps/√Hz; at ~60 Hz bandwidth that is ~0.02 dps rms.
        self.gyro_noise = 0.02 * math.pi / 180
        # SFLP's rotation vector jitters by a few hundredths of a degree at rest. It must: robotd
        # reads an exactly-zero vector as "SFLP has not written its table yet" and does not count
        # it, and a duck held perfectly level on a board mounted square would send exactly that.
        self.quat_noise = 0.02 * math.pi / 180
        self.boot_samples = 0
        self.next_sample = 0.0
        self.reference_yaw = None       # a game rotation vector starts at the heading it woke up in

    @property
    def id(self) -> int:
        return IMU_ID

    @property
    def baud(self) -> int:
        return 1_000_000

    def sample(self, t: float, trunk_quat: np.ndarray, gyro_trunk: np.ndarray,
               accel_trunk: np.ndarray) -> None:
        """Called by the world every physics step; the board refreshes at `SFLP_HZ`."""
        if t + 1.0 / SFLP_HZ < self.next_sample:
            # the world was reset (its clock went back): sample from now, not from the old schedule
            self.next_sample = t
        if t < self.next_sample:
            return
        self.next_sample = t + 1.0 / SFLP_HZ
        self.counter = (self.counter + 1) & 0xFF
        self.boot_samples += 1

        if self.reference_yaw is None:
            w, x, y, z = trunk_quat
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            self.reference_yaw = np.array([math.cos(-yaw / 2), 0, 0, math.sin(-yaw / 2)])
        q_trunk = qmul(self.reference_yaw, trunk_quat)

        # robotd: q_trunk = q_sensor ⊗ mount⁻¹ and gyro_trunk = mount · gyro_sensor, so invert both.
        q_sensor = qmul(q_trunk, self.mount)
        jitter = np.concatenate(([1.0], self.rng.normal(0, self.quat_noise / 2, 3)))
        q_sensor = qmul(q_sensor, jitter / np.linalg.norm(jitter))
        if q_sensor[0] < 0:
            q_sensor = -q_sensor
        gyro = qrot(qconj(self.mount), gyro_trunk) + self.rng.normal(0, self.gyro_noise, 3)
        accel = qrot(qconj(self.mount), accel_trunk)

        block = bytearray(BLOCK_LEN)
        for i in range(3):
            block[2 * i:2 * i + 2] = _i16(gyro[i] / GYRO_LSB)
        # The first few samples after power-up: SFLP has not written its table yet (all zero),
        # which is what robotd's `ready()` gate is for.
        if self.boot_samples > 3:
            block[6:12] = np.array(q_sensor[1:], dtype="<f2").tobytes()
        for i in range(3):
            block[12 + 2 * i:14 + 2 * i] = _i16(accel[i] / ACCEL_LSB)
        block[18] = self.counter
        block[19] = 1 if self.boot_samples > 3 else 0
        self.table[BLOCK_ADDR:BLOCK_ADDR + BLOCK_LEN] = block

    def read(self, addr: int, length: int) -> tuple[int, bytes]:
        if addr + length > len(self.table):
            return dxl.ERR_LIMIT, bytes(length)
        return 0, bytes(self.table[addr:addr + length])

    def write(self, addr: int, data: bytes) -> int:
        return dxl.ERR_ACCESS

    def reboot(self) -> None:
        self.boot_samples = 0
        self.reference_yaw = None
        self.table[BLOCK_ADDR:BLOCK_ADDR + BLOCK_LEN] = bytes(BLOCK_LEN)

    def error_byte(self, number: int = 0) -> int:
        return number


def _i16(value: float) -> bytes:
    return int(max(-32768, min(32767, round(value)))).to_bytes(2, "little", signed=True)
