"""One ROBOTIS XL330-M288-T on the bus: its control table, and the motor it is attached to.

The control table is ROBOTIS' XL330 e-manual (protocol 2.0). The values that matter to `robotd` are
the ones its `duck_control::bus` reads, asserts and writes:

    0  model_number (u16)       6  firmware_version     7  id          8  baud_rate
    9  return_delay_time        20 homing_offset (i32)  38 current_limit (u16)
    62 pwm_slope                63 shutdown             64 torque_enable
    66,67 impact guard state / enable (ROBOTIS impact-guard firmware V4; 40..43 and 56..59 its settings)
    70 hardware_error_status    80/82/84 position D/I/P gain
    100 goal_pwm (u16)          116 goal_position (i32)
    124 present_pwm (i16) · 126 present_current (i16) · 128 present_velocity (i32) · 132 present_position (i32)
    144 present_input_voltage (u16, 0.1 V) · 146 present_temperature (°C)

A servo straight out of a built Microduck is emulated: ID per joint, 1 Mbps, return delay 0, the
knees' homing offset −512, impact-guard firmware V4. `--fresh ID` puts a factory one in a joint's
place (ID 1, 57 600 baud, return delay 250, offset 0) so `robotd`'s motor-swap adoption can be run.

What is modelled about the motor, and what is assumed, is in `docs/model.md`.
"""
from __future__ import annotations

import math

from . import dxl

MODEL_NUMBER = 1200          # XL330-M288
FIRMWARE_GUARD_V4 = 4        # ROBOTIS impact-guard firmware V4, what a shipping duck runs
BAUD_CODES = {0: 9600, 1: 57600, 2: 115200, 3: 1_000_000, 4: 2_000_000, 5: 3_000_000, 6: 4_000_000}
RAD_PER_SEC_PER_COUNT = 0.229 * 2 * math.pi / 60
COUNTS_PER_REV = 4096

# (address, size, default, eeprom)
FIELDS = {
    "model_number": (0, 2, MODEL_NUMBER, True),
    "model_information": (2, 4, 0, True),
    "firmware_version": (6, 1, FIRMWARE_GUARD_V4, True),
    "id": (7, 1, 1, True),
    "baud_rate": (8, 1, 1, True),
    "return_delay_time": (9, 1, 250, True),
    "drive_mode": (10, 1, 0, True),
    "operating_mode": (11, 1, 3, True),
    "secondary_id": (12, 1, 255, True),
    "protocol_type": (13, 1, 2, True),
    "homing_offset": (20, 4, 0, True),
    "moving_threshold": (24, 4, 10, True),
    "temperature_limit": (31, 1, 70, True),
    "max_voltage_limit": (32, 2, 70, True),
    "min_voltage_limit": (34, 2, 35, True),
    "pwm_limit": (36, 2, 885, True),
    "current_limit": (38, 2, 1750, True),
    "guard_a": (40, 4, 0, True),           # impact guard: v_min, brake_ms, decel (u16)
    "velocity_limit": (44, 4, 445, True),
    "max_position_limit": (48, 4, 4095, True),
    "min_position_limit": (52, 4, 0, True),
    "guard_b": (56, 4, 0, True),           # impact guard: i_hold (u16), v_fast, pwm_fast
    "startup_configuration": (60, 1, 0, True),
    "pwm_slope": (62, 1, 140, True),
    "shutdown": (63, 1, 53, True),
    "torque_enable": (64, 1, 0, False),
    "led": (65, 1, 0, False),
    "impact_guard_state": (66, 1, 0, False),
    "impact_guard_enable": (67, 1, 0, False),
    "status_return_level": (68, 1, 2, False),
    "registered_instruction": (69, 1, 0, False),
    "hardware_error_status": (70, 1, 0, False),
    "velocity_i_gain": (76, 2, 1600, False),
    "velocity_p_gain": (78, 2, 180, False),
    "position_d_gain": (80, 2, 0, False),
    "position_i_gain": (82, 2, 0, False),
    "position_p_gain": (84, 2, 400, False),
    "ff_2nd_gain": (88, 2, 0, False),
    "ff_1st_gain": (90, 2, 0, False),
    "bus_watchdog": (98, 1, 0, False),
    "goal_pwm": (100, 2, 885, False),
    "goal_current": (102, 2, 1750, False),
    "goal_velocity": (104, 4, 0, False),
    "profile_acceleration": (108, 4, 0, False),
    "profile_velocity": (112, 4, 0, False),
    "goal_position": (116, 4, 0, False),
    "realtime_tick": (120, 2, 0, False),
    "moving": (122, 1, 0, False),
    "moving_status": (123, 1, 0, False),
    "present_pwm": (124, 2, 0, False),
    "present_current": (126, 2, 0, False),
    "present_velocity": (128, 4, 0, False),
    "present_position": (132, 4, 0, False),
    "velocity_trajectory": (136, 4, 0, False),
    "position_trajectory": (140, 4, 0, False),
    "present_input_voltage": (144, 2, 0, False),
    "present_temperature": (146, 1, 25, False),
}
READ_ONLY = {0, 2, 6, 66, 69, 70, 120, 122, 123, 124, 126, 128, 132, 136, 140, 144, 146}
TABLE_END = 147
EEPROM_END = 64

# Hardware error bits (register 70 and the `shutdown` mask)
HW_INPUT_VOLTAGE, HW_OVERHEATING, HW_ELECTRICAL_SHOCK, HW_OVERLOAD = 0x01, 0x04, 0x10, 0x20


def counts_to_rad(counts: float) -> float:
    """`robotd`'s reading: `2π·counts/4096 − π`, so 2048 is 0 rad."""
    return 2 * math.pi * counts / COUNTS_PER_REV - math.pi


def rad_to_counts(rad: float) -> float:
    return (rad + math.pi) * COUNTS_PER_REV / (2 * math.pi)


class Xl330:
    """The servo's memory and its electrical/thermal state. Physics lives in `world.py`."""

    def __init__(self, dev_id: int, joint: str, as_built_offset: int = 0, fresh: bool = False):
        self.joint = joint
        # The homing offset this joint was assembled against: the MJCF's zero is the robot's zero
        # *through* this offset, so a knee whose offset is lost reads (and drives) 45° away.
        self.as_built_offset = as_built_offset
        self.table = bytearray(TABLE_END)
        self._defaults()
        if not fresh:
            self.set("id", dev_id)
            self.set("baud_rate", 3)
            self.set("return_delay_time", 0)
            self.set("pwm_slope", 255)
            self.set("shutdown", 52)
            self.set("current_limit", 1000)
            self.set("homing_offset", as_built_offset)
        self.temperature = 30.0
        self.powered_at_boot()

    # ── memory ────────────────────────────────────────────────────────────

    def _defaults(self) -> None:
        for name, (addr, size, value, _) in FIELDS.items():
            self.table[addr:addr + size] = int(value).to_bytes(size, "little", signed=value < 0)

    def get(self, name: str) -> int:
        addr, size, _, _ = FIELDS[name]
        signed = name in ("homing_offset", "present_pwm", "present_current", "present_velocity",
                          "present_position", "goal_position", "goal_velocity")
        return int.from_bytes(self.table[addr:addr + size], "little", signed=signed)

    def set(self, name: str, value: int) -> None:
        addr, size, _, _ = FIELDS[name]
        self.table[addr:addr + size] = int(value).to_bytes(size, "little", signed=value < 0)

    @property
    def id(self) -> int:
        return self.table[7]

    @property
    def baud(self) -> int:
        return BAUD_CODES.get(self.table[8], 57600)

    @property
    def torque(self) -> bool:
        return bool(self.table[64])

    def read(self, addr: int, length: int) -> tuple[int, bytes]:
        if addr + length > TABLE_END or length == 0:
            # ROBOTIS answers a read past the table with zeros on most firmwares; flag it instead.
            data = bytes(self.table[addr:addr + length]).ljust(length, b"\0")
            return dxl.ERR_LIMIT if addr >= TABLE_END else 0, data
        return 0, bytes(self.table[addr:addr + length])

    def write(self, addr: int, data: bytes) -> int:
        """Apply a WRITE; returns the status error number (0 = ok)."""
        end = addr + len(data)
        if end > TABLE_END:
            return dxl.ERR_LIMIT
        if addr < EEPROM_END and self.torque:
            return dxl.ERR_ACCESS  # EEPROM is locked while torque is on
        if any(a in READ_ONLY for a in range(addr, end)):
            return dxl.ERR_ACCESS
        if addr <= 64 < end and data[64 - addr] and self.table[70]:
            return dxl.ERR_ACCESS  # a latched hardware error refuses torque until a reboot
        was_torque = self.torque
        old_offset = self.get("homing_offset")
        self.table[addr:end] = data
        if addr < 24 and end > 20:  # present position moves with the offset at once
            self.set("present_position", self.get("present_position") + self.get("homing_offset") - old_offset)
        if self.torque and not was_torque:
            self.on_torque_enable()
        return 0

    def powered_at_boot(self) -> None:
        """RAM back to defaults, as at power-up or REBOOT; EEPROM kept. Goal PWM from PWM limit."""
        for name, (addr, size, value, eeprom) in FIELDS.items():
            if not eeprom and name not in ("present_temperature",):
                self.table[addr:addr + size] = int(value).to_bytes(size, "little", signed=value < 0)
        self.set("goal_pwm", self.get("pwm_limit"))
        self.set("goal_current", self.get("current_limit"))
        self.hold_requested = False

    def on_torque_enable(self) -> None:
        # The servo latches its present position as goal when torque comes on, so it does not jump.
        self.set("goal_position", self.get("present_position"))
        self.hold_requested = True

    def reboot(self) -> None:
        self.table[70] = 0
        self.powered_at_boot()

    def factory_reset(self, option: int) -> None:
        keep_id = self.id if option in (0x01, 0x02) else 1
        keep_baud = self.table[8] if option == 0x02 else 1
        self.table = bytearray(TABLE_END)
        self._defaults()
        self.set("id", keep_id)
        self.set("baud_rate", keep_baud)
        self.powered_at_boot()

    # ── what the motor feels, set by the world every step ─────────────────

    def shaft_to_present(self, q: float) -> int:
        """The joint angle in the model (robot convention) as `present_position` counts."""
        shaft = rad_to_counts(q) - self.as_built_offset
        return int(round(shaft)) + self.get("homing_offset")

    def goal_to_angle(self) -> float:
        lo, hi = self.get("min_position_limit"), self.get("max_position_limit")
        shaft = min(max(self.get("goal_position"), lo), hi) - self.get("homing_offset")
        return counts_to_rad(shaft + self.as_built_offset)

    def error_byte(self, number: int = 0) -> int:
        return number | (dxl.ALERT if self.table[70] else 0)
