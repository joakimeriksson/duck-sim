"""Pollen's policies over the emulated bus, in lockstep: the duck rises from its seat and walks."""
import numpy as np
import pytest

from ducksim.bus import Bus
from ducksim.host import LoopbackHost
from ducksim.pilot import POLICIES, Pilot
from ducksim.world import World

pytestmark = pytest.mark.skipif(not (POLICIES / "velstand.onnx").exists(),
                                reason="no policies: scripts/fetch-upstream.sh")


def run(world, pilot, seconds, twist=None, after=0.0):
    for k in range(int(seconds / 0.02)):
        if twist is not None and k * 0.02 >= after:
            pilot.brain.twist = np.array(twist)
        pilot.tick()
        for _ in range(4):
            world.step()


def test_rises_from_the_seat_then_walks():
    world = World(keyframe="SIT")
    pilot = Pilot(LoopbackHost(Bus(world.devices, world.lock)), seated=True)
    pilot.bring_up()
    run(world, pilot, 4.0)
    assert pilot.brain.mode == "walk"
    assert world.truth()["trunk"][2] > 0.10          # standing: SIT is 0.06
    x0 = world.truth()["trunk"][0]
    run(world, pilot, 6.0, twist=[0.3, 0.0, 0.0])
    t = world.truth()
    assert t["trunk"][2] > 0.10 and t["gravity"][2] < -0.95
    assert t["trunk"][0] - x0 > 0.4                  # it walked, not just stood


def test_sits_down_and_stands_up_again():
    world = World(keyframe="STAND")
    pilot = Pilot(LoopbackHost(Bus(world.devices, world.lock)), seated=False)
    pilot.bring_up()
    run(world, pilot, 1.0)
    pilot.brain.sit_toggle()
    run(world, pilot, 3.0)
    assert world.truth()["trunk"][2] < 0.08
    pilot.brain.sit_toggle()
    run(world, pilot, 2.0)
    assert world.truth()["trunk"][2] > 0.10
