"""The emulated bus, end to end over TCP, driven the way robotd drives it (ducksim.host)."""
import math
import threading
import time

import numpy as np
import pytest

from ducksim import dxl, host
from ducksim.bus import Bus
from ducksim.sim import physics
from ducksim.transport import TcpLink
from ducksim.world import DEFAULT_SCENE, JOINT_IDS, JOINT_NAMES, World

pytestmark = pytest.mark.skipif(not DEFAULT_SCENE.exists(),
                                reason="no Pollen scene: scripts/fetch-upstream.sh")


@pytest.fixture
def duck(request):
    fresh = getattr(request, "param", ())
    world = World(fresh=fresh)
    bus = Bus(world.devices, world.lock)
    link = TcpLink(bus, "127.0.0.1", 0, wire_time=False)
    stop = threading.Event()
    threading.Thread(target=physics, args=(world, 4.0, stop), daemon=True).start()
    h = host.Host(f"127.0.0.1:{link.port}", timeout=0.2)
    yield world, bus, h
    stop.set()
    h.close()


def test_bring_up_and_readback_match_the_world(duck):
    world, bus, h = duck
    report = host.bring_up(h)
    assert report["missing"] == [] and report["fixed"] == 0
    assert all(model == 1200 and fw == 4 for model, fw in report["identity"].values())
    time.sleep(0.1)  # let the IMU publish past its boot samples
    imu, pos = host.tick(h)
    truth = world.truth()
    for name, got in zip(JOINT_NAMES, pos):
        assert abs(got - truth["joints"][name]) < 2 * math.pi / 4096 + 1e-9, name
    assert imu["ready"]
    assert np.allclose(imu["gravity"], truth["gravity"], atol=2e-3)
    assert np.allclose(imu["gravity"], [0, 0, -1], atol=2e-3)  # held upright


def test_gravity_follows_the_trunk_when_it_falls(duck):
    world, bus, h = duck
    host.bring_up(h)
    host.torque(h, True)
    # The hand lets go on the physics thread's next step, not inside the torque write.
    deadline = time.monotonic() + 1.0
    while world.truth()["held"] and time.monotonic() < deadline:
        time.sleep(0.005)
    assert not world.truth()["held"]
    for _ in range(60):
        imu, _ = host.tick(h)
        time.sleep(0.01)
    truth = world.truth()
    assert np.allclose(imu["gravity"], truth["gravity"], atol=0.05), (imu["gravity"], truth["gravity"])


def test_eeprom_is_locked_while_torque_is_on(duck):
    world, bus, h = duck
    host.bring_up(h)
    assert h.write(20, 9, b"\x05") == 0
    host.torque(h, True)
    assert h.write(20, 9, b"\x00") == dxl.ERR_ACCESS
    host.torque(h, False)
    assert h.write(20, 9, b"\x00") == 0


def test_goal_position_moves_the_joint(duck):
    world, bus, h = duck
    host.bring_up(h)
    host.torque(h, True)
    target = list(host.HOME)
    target[7] = 0.6  # head_yaw
    for _ in range(40):
        host.tick(h, target)
        time.sleep(0.01)
    assert abs(world.truth()["joints"]["head_yaw"] - 0.6) < 0.05


def test_knee_homing_offset_matters(duck):
    world, bus, h = duck
    host.bring_up(h)
    before = int.from_bytes(h.read(13, 132, 4), "little", signed=True)
    h.write(13, 20, (0).to_bytes(4, "little"))       # a knee that lost its offset
    after = int.from_bytes(h.read(13, 132, 4), "little", signed=True)
    assert after - before == 512                      # reads 45° away


@pytest.mark.parametrize("duck", [(13,)], indirect=True)
def test_a_fresh_servo_answers_only_at_57600_as_id_1(duck):
    world, bus, h = duck
    assert h.ping(13) is None
    bus.baud = 57600          # what the pty does when the daemon reopens the port at 57600
    assert h.ping(1) == (1200, 4)
    assert h.write(1, 7, bytes([13])) == 0          # ID first, as robotd's adoption does
    h.send(13, dxl.WRITE, (8).to_bytes(2, "little") + b"\x03")  # then 1 Mbps; it answers at the old speed
    h.status()
    bus.baud = 1_000_000
    assert h.ping(13) == (1200, 4)


def test_fast_sync_read_with_a_silent_servo_times_out(duck):
    world, bus, h = duck
    world.servos[3].set("id", 99)    # pull the left knee off the bus
    with pytest.raises(host.BusError):
        h.fast_sync_read([200, *JOINT_IDS], 124, 12)
    assert bus.stats.timeouts == 1


def test_a_fallen_duck_stays_on_the_floor(duck):
    world, bus, h = duck
    host.bring_up(h)
    host.torque(h, False)
    world.held = False          # limp and let go: it falls
    time.sleep(1.0)             # 4 s of sim at speed 4
    assert world.truth()["trunk"][2] > 0.02
