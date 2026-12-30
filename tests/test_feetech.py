import pytest

from aether.cli import main
from aether.drivers.arm_bus import ArmBus
from aether.drivers.feetech import FeetechBus, MockTransport, decode, encode, packet


def test_ping_packet_matches_protocol():
    assert packet(1, 0x01) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])


def test_sign_magnitude_roundtrip():
    assert encode("goal_position", -100) == (100 | 0x8000).to_bytes(2, "little")
    assert decode("goal_position", encode("goal_position", -100)) == -100
    assert decode("present_voltage", encode("present_voltage", 121)) == 121


def test_scan_read_write_sync():
    bus = FeetechBus(MockTransport(ids=(1, 2, 3)))
    assert bus.scan() == [1, 2, 3]
    bus.write(2, "torque_enable", 1)
    bus.write(2, "goal_position", 3000)
    assert bus.read(2, "present_position") == 3000
    for sid in (1, 3):
        bus.write(sid, "torque_enable", 1)
    bus.sync_write("goal_position", {1: 1000, 3: 1500})
    assert (bus.read(1, "present_position"), bus.read(3, "present_position")) == (1000, 1500)
    assert set(bus.status(1)) >= {"position", "voltage", "temperature", "current_ma"}


def test_set_id_and_zero():
    t = MockTransport(ids=(1,))
    bus = FeetechBus(t)
    bus.write_eeprom(1, "id", 4)
    assert bus.scan() == [4]
    bus.write(4, "torque_enable", 128)
    assert bus.read(4, "present_position") == 2048


def test_arm_bus_gear_ratio_limits_and_single_turn_guard():
    arm = ArmBus(FeetechBus(MockTransport(ids=range(1, 7))))
    t = arm.move("shoulder", 30)
    assert t == round(2048 + 30 * 2 * 4096 / 360)
    assert arm.read("shoulder") == pytest.approx(30, abs=0.1)
    with pytest.raises(ValueError, match="outside limits"):
        arm.move("shoulder", 100)
    with pytest.raises(ValueError, match="more than one servo turn"):
        arm.move("elbow", 100)
    arm.move("wrist_pitch", -60)                         # direct drive: full range fits one turn
    assert arm.read("wrist_pitch") == pytest.approx(-60, abs=0.1)
    arm.move_many({"base_pan": 20, "elbow": -45})
    assert arm.read("elbow") == pytest.approx(-45, abs=0.1)


def test_cli_mock(capsys):
    assert main(["servo", "--mock", "scan"]) == 0
    assert "[1, 2, 3, 4, 5, 6]" in capsys.readouterr().out
    assert main(["servo", "--mock", "move", "elbow", "120"]) == 2
    assert "refused" in capsys.readouterr().out
    assert main(["servo", "--mock", "jog", "shoulder", "10"]) == 0


def test_elbow_floor_follows_the_shoulder():
    """ADR-032: the forearm folds past the shoulder, so the lowest safe elbow angle depends on the shoulder angle."""
    from aether.config import Config
    cfg = Config.load()
    assert cfg.elbow_min(0) == -50 and cfg.elbow_min(-90) == 0
    assert cfg.elbow_min(-80) == 0          # between samples: the stricter end
    cfg.check_pose(0, -45)
    with pytest.raises(ValueError):
        cfg.check_pose(-90, -10)
    # the elbow servo faces the other way: a positive joint angle lowers its ticks
    assert cfg.servo_ticks("elbow", 30) < 2048 < cfg.servo_ticks("shoulder", 30)
