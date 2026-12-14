"""Pan-tilt "telescope eye" on the Fusion HAT+ (ADR-018).

Angles are in head degrees: pan + turns the camera toward the right of the image, tilt + looks up.
Limits, trims and direction flips come from `head:` in aether.yaml, so code never needs editing
when the head is assembled differently.

The SF006PRO servos have no position feedback, so `pan`/`tilt` are the last commanded angles.
They are small 5 V servos powered from the HAT and are not on the arm's e-stop branch.
"""
from __future__ import annotations

from ..vision.settings import AxisCfg, HeadCfg


class PanTilt:
    """Shared clamping and slew logic. Subclasses implement `_write(pan, tilt)`."""

    def __init__(self, cfg: HeadCfg):
        self.cfg = cfg
        self.pan = 0.0
        self.tilt = 0.0

    def move(self, pan: float, tilt: float) -> tuple[float, float]:
        """Command an absolute head angle. Returns the clamped angle actually sent."""
        self.pan = self.cfg.pan.clamp(pan)
        self.tilt = self.cfg.tilt.clamp(tilt)
        self._write(self.pan, self.tilt)
        return self.pan, self.tilt

    def center(self) -> None:
        self.move(0.0, 0.0)

    def actual(self) -> tuple[float, float]:
        """Where the head really points. Without feedback this is the last command."""
        return self.pan, self.tilt

    def _write(self, pan: float, tilt: float) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def close(self) -> None:
        pass


def _servo_angle(axis: AxisCfg, deg: float) -> float:
    value = (-deg if axis.invert else deg) + axis.offset
    return max(-90.0, min(90.0, value))


class FusionPanTilt(PanTilt):
    """Real servos through SunFounder's fusion_hat library (installed by their install.sh)."""

    def __init__(self, cfg: HeadCfg):
        super().__init__(cfg)
        from fusion_hat.servo import Servo

        self._pan = Servo(cfg.pan.channel)
        self._tilt = Servo(cfg.tilt.channel)
        self.center()

    def _write(self, pan, tilt):
        self._pan.angle(_servo_angle(self.cfg.pan, pan))
        self._tilt.angle(_servo_angle(self.cfg.tilt, tilt))


class MockPanTilt(PanTilt):
    """Simulated servos that take time to arrive, like the real ones (about 0.1 s per 60 deg)."""

    def __init__(self, cfg: HeadCfg, servo_speed_dps: float = 500.0):
        super().__init__(cfg)
        self.servo_speed_dps = servo_speed_dps
        self.real_pan = 0.0
        self.real_tilt = 0.0
        self.log: list[tuple[float, float]] = []

    def _write(self, pan, tilt):
        self.log.append((pan, tilt))

    def advance(self, dt: float) -> None:
        step = self.servo_speed_dps * dt
        self.real_pan += max(-step, min(step, self.pan - self.real_pan))
        self.real_tilt += max(-step, min(step, self.tilt - self.real_tilt))

    def actual(self):
        return self.real_pan, self.real_tilt


def open_head(cfg: HeadCfg, mock: bool = False) -> PanTilt:
    return MockPanTilt(cfg) if mock else FusionPanTilt(cfg)
