import pytest

from aether.config import Config


def test_geared_joint_doubles_servo_travel():
    c = Config.load()
    assert c.servo_ticks("shoulder", 0) == 2048
    assert c.servo_ticks("shoulder", 45) - 2048 == 1024  # 45 deg joint = 90 deg servo at 2:1


def test_limits_enforced():
    with pytest.raises(ValueError):
        Config.load().servo_ticks("shoulder", 120)
