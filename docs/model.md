# What duck-sim models, and what it assumes

## Exact: taken from the robot's own code

These come from Pollen's source, so `robotd` sees what it sees on a robot.

- **Bus:** Dynamixel protocol 2.0, CRC-16 and byte stuffing. The fast sync read status packet is laid out as rustypot parses it (`[ERR ID DATA CRC]` per device, each CRC over the packet so far, not stuffed). `tests/test_dxl.py` reproduces rustypot's test vectors byte for byte.
- **Devices:** joint names, Dynamixel IDs, the IMU board at ID 200 and 1 Mbps (`duck_ipc_proto`, `duck_control::model`).
- **A built duck's EEPROM:** return delay 0, baud code 3, PWM slope 255, shutdown 52, current limit 1000 mA. The knees carry homing offset −512.
- **The IMU block at register 124:** gyro as i16 at 17.5 mdps/LSB, then the SFLP quaternion x/y/z as half floats with w ≥ 0. Behind it is the mount rotation that `SflpDecoder` undoes: +90° about Y on a `zero3`, identity on a `beta`. For the first samples after power-up the quaternion bytes are zero, which is what `robotd`'s readiness gate waits out.
- **Position conversions:** `2π·counts/4096 − π` for position and 0.229 rpm per count for velocity. The homing offset is applied inside the servo, so a knee whose offset is lost reads and drives 45° off.

## The servos: ROBOTIS e-manual behaviour

- **Control table:** the XL330 layout, with factory defaults for RAM at power-up and after REBOOT.
- **EEPROM lock:** writes below address 64 are refused with an access error while torque is on. `robotd` relies on this, and holds an impact-guard change for the next start.
- **Torque enable:** latches present position as goal. A latched hardware error refuses torque until a reboot.
- **Baud gating:** a device whose baud register differs from the line's does not hear the packet. A factory servo (ID 1, 57 600) is therefore invisible at 1 Mbps, and found when the host reopens the port at 57 600. On the pty, duck-sim reads the line speed the host set. TCP is always 1 Mbps.
- **Wire time:** 10 bits per byte, `return_delay_time` × 2 µs per device, and about 30 µs of device latency (assumed). With wire time on, replies arrive when a real line would have finished carrying them.

## Physics: Pollen's fit, scaled by the registers

The MJCF's position actuators (kp 0.55, ±0.96 N·m, armature and friction per joint) are Pollen's fit to real XL330s. They were fitted at `position_p_gain` 200 and a 5 ms step. duck-sim scales them by what is in each servo's registers:

- **Gain:** fit × `position_p_gain` / 200. This is the ratio Pollen's own body server uses. A servo `robotd` never wrote stays at the factory default of 400, twice as stiff.
- **Torque limit:** fit × (`goal_pwm`/885 × pack V) / 6 V. `robotd` sets Goal PWM so the motor sees 6 V (`MOTOR_MAX_V`), so at the daemon's own setting this is the fit exactly. Full PWM on a full pack is 1.3× stronger.
- **Torque off:** the actuator gain goes to zero, leaving the joint's friction and damping. The robot goes limp, not frozen.
- **Ignored:** I and D gains (`robotd` writes them as 0), profile velocity and acceleration, the impact guard's braking, and position limits beyond clamping the goal.

## Assumed: right shape, not calibrated

- **Current:** proportional to torque, scaled so that the fit's limit (±0.96 N·m) draws the XL330-M288's 1.47 A stall current. The 1000 mA current limit is not enforced, because the fit already describes the robot's real torque.
- **Temperature:** copper loss I²·3.4 Ω into 25 K/W with a 240 s time constant, from 25 °C ambient. Crossing `temperature_limit` with the overheating bit in `shutdown` latches error 0x04 and drops torque.
- **Pack:** 2S NP-F550 (2600 mAh) as an open-circuit voltage curve less I × 0.10 Ω. The load is power: each motor's copper loss I²R plus its mechanical output τω, 20 mA per servo for its electronics, and 3 W for the board. The pack current is solved from P = V·I. A standing duck draws about 0.7 A and a walking one 1–1.5 A. `present_input_voltage` reports the voltage, so `robotd`'s Goal PWM follows a sagging pack.
- **IMU board:** the model number (placeholder 0xD0C0), firmware, control table outside block 124, and the layout of the 20-byte block's tail (accel at ±4 g, a sample counter, a flags byte) are not published. Nothing in `robotd` reads them. SFLP is assumed to output at 120 Hz. The gyro carries 0.02 °/s rms noise. The quaternion is a game rotation vector, referenced to the heading the board woke in.
- **The hand:** until the first torque-on, the duck is held at its placement, as someone holds a robot that is booting.

## The pilot (`--pilot`)

These are `robotd`'s numbers, as `ducksim/pilot.py` uses them:

- **Observation:** gyro, gravity, joint positions relative to home and joint velocities (the mouth skipped), the previous raw action, and the 13-value command.
- **Gains:** the walk runs at action scale 0.9 and kp 200, the seat at 1.0 and kp 200.
- **Low-pass filters:** α 0.5 on the head and 0.7 on the legs.
- **IMU filter:** a median of three on the raw gyro and gravity samples.
- **Seated start:** the previous action is seeded from the seat (`Controller::seed_from_pose`). The duck settles for 2 s, rises for 1 s, then hands over to the gait.

Two mistakes look like tuning problems and are not. A median taken over the filtered values instead of the raw samples left the duck able to stand but spinning and falling when it walked. Starting from a zero action in the seat made it fall at the handover.

## Not here yet

- The RK3566 and its Linux. Next: an sbc-emu board booting Pollen's Armbian image, with UART2 (`/dev/ttyS2`) wired to this bus.
- The I²C devices that `tofd`, `robotd` and the face board drive directly: the VL53L8CX ToF on `/dev/i2c-pihat`, the head IMU (LSM6DSV16X on beta boards), the face LEDs and NFC.
- The camera (IMX219 or GC2093 through rkaiq), audio, BLE and Wi-Fi.
