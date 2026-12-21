"""The Microduck's body in MuJoCo, moved by what is in its servos' registers.

Pollen's MJCF (`microduck_rl/.../robot/microduck/scene_backlash.xml`, fetched by `scripts/fetch-upstream.sh`,
CC-BY-NC-SA-4.0) supplies the body, the joint friction/armature and the position actuators fitted
to the real XL330s (kp 0.55 at a Dynamixel `position_p_gain` of 200, ±0.96 N·m). The world steps at
5 ms, the step those fits and the policies were made at.

Each step, for each servo:
- torque_enable off → the actuator's gain is 0 (limp, joint friction and damping only);
- torque on → the actuator tracks `goal_position` (clamped to the position limits, through the
  homing offset), with gain = fit × position_p_gain / 200 — the scaling Pollen's own body server
  uses — and a torque limit scaled by the volts the motor actually sees: fit × (goal_pwm/885 × V) / 6 V,
  because `robotd` sets Goal PWM so the motor sees 6 V (MOTOR_MAX_V), the condition the fit holds at;
- the registers get the joint's position, velocity, current and PWM back, and the pack's voltage
  and the servo's temperature.

Assumptions, all marked: current is proportional to torque (the fit's limit draws the stall
current); copper loss heats a first-order thermal mass; the 2S NP-F550 pack is an OCV curve less
I·R, loaded by electrical power. See docs/model.md.

Around the duck, `world=` builds a room onto Pollen's scene (`ducksim.rooms`): furniture to walk
under and around, and a ball, blocks and a rubber duck to push.
"""
from __future__ import annotations

import math
import threading
from pathlib import Path

import mujoco
import numpy as np

from .imu_board import ImuBoard
from .xl330 import HW_OVERHEATING, Xl330, counts_to_rad, RAD_PER_SEC_PER_COUNT

ROOT = Path(__file__).resolve().parent.parent
SCENES = ROOT / "upstream/microduck_rl/src/mjlab_microduck/robot/microduck"
# `scene_backlash.xml`, as Pollen's own duck-sim defaults to: velstand was trained with gear backlash
# and does not take a step without it (microduck docs/design/simulation.md §11). `scene_walk.xml` is
# the RL training model, whose actuator classes do not collide: a duck that falls in it sinks.
DEFAULT_SCENE = SCENES / "scene_backlash.xml"

# duck_ipc_proto::JOINT_NAMES and JOINT_IDS (microduck/duck-ipc-proto/src/lib.rs)
JOINT_NAMES = (
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
)
JOINT_IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
KNEE_HOMING_OFFSET = {13: -512, 23: -512}   # duck_control::model::KNEE_HOMING_OFFSET

# duck_control::model::DEFAULT_POSITION, the home pose a duck is placed in
HOME_POSE = dict(zip(JOINT_NAMES, (
    0.0, -0.0873, -0.4579, -0.0049, 0.4530,
    0.3491, 0.3491, 0.0, 0.0, 0.0,
    0.0, 0.0873, 0.4579, 0.0049, -0.4530,
)))
HOME_TRUNK_Z = 0.125
TIMESTEP = 0.005
FIT_KP_REGISTER = 200.0      # the position_p_gain the MJCF's actuator kp was fitted at
FIT_MOTOR_VOLTS = 6.0        # robotd's MOTOR_MAX_V: Goal PWM caps the motor at this

# XL330-M288-T (ROBOTIS datasheet): stall 1.47 A at 5 V, winding ≈ 5 V / 1.47 A ≈ 3.4 Ω. The fit's
# torque limit (0.96, above the datasheet's 0.52 N·m stall: an effective number) is taken to draw the
# stall current, so KT = fit limit / 1.47 A. Assumptions, as is the thermal path below.
STALL_A = 1.47
R_WINDING = 5.0 / 1.47
THERMAL_R = 25.0             # K/W case to ambient
THERMAL_TAU = 240.0          # s
AMBIENT_C = 25.0
IDLE_MA = 20.0               # each servo's own electronics

# 2S Li-ion (NP-F550, 2600 mAh) open-circuit voltage by state of charge, and its resistance.
OCV = [(0.0, 6.0), (0.05, 6.6), (0.1, 6.9), (0.3, 7.3), (0.5, 7.5), (0.7, 7.8), (0.9, 8.1), (1.0, 8.3)]
PACK_MAH = 2600.0
PACK_R = 0.10                # Ω, cells + wiring + protection
BOARD_W = 3.0                # RK3566 board, camera, ToF, LEDs (assumption)
# The charge USB-C on Pollen's power board (its VBUS feeds the charger; the data USB-C does not
# charge): with a cable in (`charger`), what the charger puts into the pack until it is full.
# An assumption: 1 A, a common rate for a 2S pack this size.
CHARGE_A = 1.0


def ocv(soc: float) -> float:
    soc = min(max(soc, 0.0), 1.0)
    for (s0, v0), (s1, v1) in zip(OCV, OCV[1:]):
        if soc <= s1:
            return v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    return OCV[-1][1]


def gravity_in(quat: np.ndarray) -> np.ndarray:
    mat = np.zeros(9)
    mujoco.mju_quat2Mat(mat, quat)
    return -mat.reshape(3, 3).T[:, 2]


# The head camera faces backwards in Pollen's MJCF: microduck_rl's sim/camera.py turns it 180° about
# its own right axis. We turn it in the model, so MuJoCo's renders (what the emulated sensor sees)
# and the page's view agree. Its lens: ~62° across a 16:9 frame (mediad/src/camera.rs), which is
# 2·atan(tan 31° · 9/16) ≈ 37.3° vertically, MuJoCo's fovy.
HEAD_CAMERA_FOVY = 37.33


def face_head_camera_forward(m: mujoco.MjModel) -> None:
    c = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
    if c < 0:
        return
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, m.cam_quat[c].copy(), np.array([0.0, 1.0, 0.0, 0.0]))
    m.cam_quat[c] = q
    m.cam_fovy[c] = HEAD_CAMERA_FOVY


def load(scene: Path, world: str = "bare") -> mujoco.MjModel:
    """Pollen's scene, with a room built onto it. The room's loose objects are free bodies after the
    duck's, so the duck's qpos addresses do not move; the scene's keyframes are padded with where
    those objects start."""
    if world == "bare":
        return mujoco.MjModel.from_xml_path(str(scene))
    from . import rooms
    spec = mujoco.MjSpec.from_file(str(scene))
    before = len(spec.bodies)
    rooms.build(spec, world)
    extra = []
    for body in spec.bodies[before:]:
        if body.first_joint() is not None:   # a free body: position, then identity orientation
            extra += [*body.pos, 1.0, 0.0, 0.0, 0.0]
    for key in spec.keys:
        if len(key.qpos):
            key.qpos = [*key.qpos, *extra]
    return spec.compile()


class World:
    def __init__(self, scene: Path = DEFAULT_SCENE, keyframe: str = "SIT", imu_mount: str = "zero3",
                 fresh: tuple[int, ...] = (), soc: float = 0.9, hold: bool = True, world: str = "bare",
                 charger: bool = False):
        if not scene.exists():
            raise SystemExit(f"no scene at {scene}: run scripts/fetch-upstream.sh first")
        self.model = load(scene, world)
        self.world_name = world
        face_head_camera_forward(self.model)
        self.model.opt.timestep = TIMESTEP
        self.data = mujoco.MjData(self.model)
        self.lock = threading.RLock()

        m = self.model
        self.servos: list[Xl330] = []
        self.act, self.qadr, self.dadr = [], [], []
        for name, dev_id in zip(JOINT_NAMES, JOINT_IDS):
            a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if a < 0:
                raise SystemExit(f"{scene.name} has no actuator {name!r}")
            j = m.actuator_trnid[a, 0]
            self.act.append(a)
            self.qadr.append(m.jnt_qposadr[j])
            self.dadr.append(m.jnt_dofadr[j])
            self.servos.append(Xl330(dev_id, name, KNEE_HOMING_OFFSET.get(dev_id, 0),
                                     fresh=dev_id in fresh))
        self.act = np.array(self.act)
        self.fit_kp = m.actuator_gainprm[self.act, 0].copy()
        self.fit_force = m.actuator_forcerange[self.act].copy()
        self.imu = ImuBoard(imu_mount)
        self.devices = [self.imu, *self.servos]

        free = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "trunk_base_freejoint")
        self.trunk_q = m.jnt_qposadr[free]
        self.trunk_d = m.jnt_dofadr[free]
        self.trunk_body = m.jnt_bodyid[free]
        self.imu_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.accel_adr = m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "imu_accel")]

        self.soc = soc
        self.volts = ocv(soc)
        self.pack_amps = 0.0
        self.held = hold         # a hand on the duck until the daemon first turns torque on
        self.charger = charger   # a cable in the charge USB-C
        self.place(keyframe)
        self.sync_registers()

    # ── placement ─────────────────────────────────────────────────────────

    def place(self, keyframe: str = "HOME") -> None:
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        if keyframe.upper() == "HOME":
            d.qpos[self.trunk_q:self.trunk_q + 7] = [0, 0, HOME_TRUNK_Z, 1, 0, 0, 0]
            for name, adr in zip(JOINT_NAMES, self.qadr):
                d.qpos[adr] = HOME_POSE[name]
        else:
            k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, keyframe.upper())
            if k < 0:
                raise SystemExit(f"no keyframe {keyframe!r}")
            mujoco.mj_resetDataKeyframe(m, d, k)
        d.ctrl[self.act] = d.qpos[self.qadr]
        mujoco.mj_forward(m, d)
        self._held_qpos = d.qpos.copy()

    # ── one physics step ──────────────────────────────────────────────────

    def step(self) -> None:
        m, d = self.model, self.data
        with self.lock:
            if self.held and any(s.torque for s in self.servos):
                self.held = False
            self.apply_registers()
            mujoco.mj_step(m, d)
            if self.held:
                d.qpos[:] = self._held_qpos
                d.qvel[:] = 0
                mujoco.mj_forward(m, d)
            self.electrics(TIMESTEP)
            self.sync_registers()

    def apply_registers(self) -> None:
        m, d = self.model, self.data
        for i, s in enumerate(self.servos):
            a = self.act[i]
            if not s.torque:
                m.actuator_gainprm[a, 0] = 0.0
                m.actuator_biasprm[a, 1] = 0.0
                d.ctrl[a] = d.qpos[self.qadr[i]]
                continue
            kp = self.fit_kp[i] * s.get("position_p_gain") / FIT_KP_REGISTER
            m.actuator_gainprm[a, 0] = kp
            m.actuator_biasprm[a, 1] = -kp
            pwm = min(s.get("goal_pwm"), s.get("pwm_limit")) / 885.0
            scale = pwm * self.volts / FIT_MOTOR_VOLTS
            m.actuator_forcerange[a] = self.fit_force[i] * scale
            d.ctrl[a] = s.goal_to_angle()

    def electrics(self, dt: float) -> None:
        """Motor current from torque, heat from copper loss, pack current from the power drawn."""
        d = self.data
        watts = BOARD_W
        for i, s in enumerate(self.servos):
            tau = float(d.actuator_force[self.act[i]]) if s.torque else 0.0
            amps = abs(tau) / self.fit_force[i][1] * STALL_A
            s._amps = amps
            copper = amps * amps * R_WINDING
            omega = float(d.qvel[self.dadr[i]])
            watts += copper + max(0.0, tau * omega) + IDLE_MA / 1000 * self.volts
            target = AMBIENT_C + copper * THERMAL_R
            s.temperature += (target - s.temperature) * dt / THERMAL_TAU
            if s.temperature > s.get("temperature_limit") and s.get("shutdown") & HW_OVERHEATING:
                s.table[70] |= HW_OVERHEATING
                s.set("torque_enable", 0)
        v_oc = ocv(self.soc)
        # P = V·I with V = Voc − I·R: the smaller root of R·I² − Voc·I + P = 0.
        disc = max(0.0, v_oc * v_oc - 4 * PACK_R * watts)
        amps = (v_oc - math.sqrt(disc)) / (2 * PACK_R)
        if self.charger and self.soc < 1.0:   # the charger's current in, the load's out
            amps -= CHARGE_A
        self.pack_amps = amps
        self.soc = min(1.0, max(0.0, self.soc - amps * dt / 3600 / (PACK_MAH / 1000)))
        self.volts = max(0.0, v_oc - amps * PACK_R)

    def sync_registers(self) -> None:
        d = self.data
        for i, s in enumerate(self.servos):
            q = float(d.qpos[self.qadr[i]])
            s.set("present_position", s.shaft_to_present(q))
            s.set("present_velocity", int(round(float(d.qvel[self.dadr[i]]) / RAD_PER_SEC_PER_COUNT)))
            amps = getattr(s, "_amps", 0.0)
            tau = float(d.actuator_force[self.act[i]])
            s.set("present_current", int(round(math.copysign(amps * 1000, tau))))
            pwm = 0
            if s.torque and self.volts > 0:
                pwm = int(max(-885, min(885, (tau / max(self.fit_force[i][1], 1e-6)) * 885)))
            s.set("present_pwm", pwm)
            s.set("present_input_voltage", int(round(self.volts * 10)))
            s.set("present_temperature", int(round(s.temperature)))
            s.set("moving", int(abs(float(d.qvel[self.dadr[i]])) > 10 * RAD_PER_SEC_PER_COUNT))
            s.set("realtime_tick", int(d.time * 1000) % 32768)

        quat = d.qpos[self.trunk_q + 3:self.trunk_q + 7].copy()
        gyro = d.qvel[self.trunk_d + 3:self.trunk_d + 6].copy()   # body frame for a free joint
        # The model's own accelerometer on the `imu` site: specific force, 1 g up when still.
        acc = d.sensordata[self.accel_adr:self.accel_adr + 3].copy()
        if self.held:  # held still by hand: 1 g up, not the free fall forward() computed
            acc = -9.81 * gravity_in(quat)
        self.imu.sample(float(d.time), quat, gyro, acc)

    # ── what a viewer or a test wants to know ─────────────────────────────

    def truth(self) -> dict:
        d = self.data
        with self.lock:
            trunk = d.qpos[self.trunk_q:self.trunk_q + 7]
            return {
                "t": float(d.time),
                "trunk": [float(v) for v in trunk[:3]],
                "quat": [float(v) for v in trunk[3:]],
                "gravity": [float(v) for v in gravity_in(trunk[3:].copy())],
                "joints": {n: float(d.qpos[a]) for n, a in zip(JOINT_NAMES, self.qadr)},
                "torque": {n: s.torque for n, s in zip(JOINT_NAMES, self.servos)},
                "volts": self.volts, "soc": self.soc, "amps": self.pack_amps, "charger": self.charger,
                "temps": {n: round(s.temperature, 1) for n, s in zip(JOINT_NAMES, self.servos)},
                "held": self.held,
            }
