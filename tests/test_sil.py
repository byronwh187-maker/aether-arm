"""Rung 5, software in the loop: the unchanged Feetech driver and ArmBus against the MuJoCo arm."""
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
MODEL = Path(__file__).resolve().parents[1] / "out" / "sim" / "aether.xml"
pytestmark = pytest.mark.skipif(not MODEL.exists(), reason="run `aether sim-model` first")


@pytest.fixture
def rig():
    from aether.drivers.arm_bus import ArmBus
    from aether.drivers.feetech import FeetechBus
    from aether.drivers.sim_transport import SimTransport

    t = SimTransport(seed=3)
    bus = FeetechBus(t)
    return t, bus, ArmBus(bus)


def _zero_and_hold(t, bus, arm):
    for sid in range(1, 7):
        bus.write(sid, "torque_enable", 128)          # arm starts upright: make that 2048
    arm.move_many({j.name: 0 for j in arm.cfg.joints if j.name != "gripper"})
    t.advance(0.5)


def test_scan_finds_six_servos(rig):
    _, bus, _ = rig
    assert bus.scan(range(1, 10)) == [1, 2, 3, 4, 5, 6]


def test_fresh_servos_need_zeroing(rig):
    _, bus, _ = rig
    raw = [bus.read(sid, "present_position") for sid in range(1, 7)]
    assert any(abs(r - 2048) > 50 for r in raw), "fresh servos should power up at arbitrary positions"
    for sid in range(1, 7):
        bus.write(sid, "torque_enable", 128)
    assert all(abs(bus.read(sid, "present_position") - 2048) <= 1 for sid in range(1, 7))


def test_move_reaches_target_through_the_gear(rig):
    t, bus, arm = rig
    _zero_and_hold(t, bus, arm)
    arm.move("shoulder", -30)
    t.advance(3.0)
    assert arm.read("shoulder") == pytest.approx(-30, abs=1.0)
    assert bus.read(2, "moving") == 0
    # 2:1 gear: the servo turned twice as far as the joint
    assert bus.read(2, "present_position") == pytest.approx(2048 - 60 / 360 * 4096, abs=15)


def test_load_and_current_follow_gravity(rig):
    t, bus, arm = rig
    _zero_and_hold(t, bus, arm)
    level = bus.status(3)            # zero pose: upper arm up, forearm level and forward, so the elbow carries it
    arm.move("elbow", 85)            # fold the forearm upright: almost no gravity torque left
    t.advance(6.0)
    upright = bus.status(3)
    assert abs(level["load"]) > abs(upright["load"]) + 2
    assert level["current_ma"] > upright["current_ma"]


def test_relaxed_joint_drops_under_load(rig):
    t, bus, arm = rig
    _zero_and_hold(t, bus, arm)      # forearm level at the zero pose
    before = arm.read("elbow")
    arm.relax(["elbow"])
    t.advance(1.5)
    assert abs(arm.read("elbow") - before) > 5, "a level forearm should sag when its servo is relaxed"


def test_bring_up_limits_still_refuse_multi_turn(rig):
    _, _, arm = rig
    with pytest.raises(ValueError):
        arm.move("base_pan", 120)    # needs more than one servo turn at 2:1 (ADR-014)
