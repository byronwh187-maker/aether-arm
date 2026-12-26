"""Joint-level access to the arm's servos with bring-up safety limits (ADR-014).

Works in joint degrees from aether.yaml: applies each joint's gear ratio and limits, and refuses any target that
would need more than one servo turn (geared joints beyond about +-90 deg) until multi-turn mode is verified on the
bench. Bring-up defaults are deliberately gentle: 30% torque, slow speed, soft acceleration.
"""
from __future__ import annotations

from dataclasses import dataclass

from ..config import Config
from .feetech import CENTER, TICKS_PER_TURN, FeetechBus, ServoError


@dataclass
class Gentle:
    torque_limit: int = 300      # 30% of stall: enough to move an unloaded joint, easy to stop by hand
    speed: int = 400             # steps/s at the servo (about 35 deg/s; half that at a 2:1 joint)
    acceleration: int = 10


class ArmBus:
    def __init__(self, bus: FeetechBus, cfg: Config | None = None, limits: Gentle | None = None):
        self.bus = bus
        self.cfg = cfg or Config.load()
        self.limits = limits or Gentle()

    def joint(self, name: str):
        try:
            return next(j for j in self.cfg.joints if j.name == name)
        except StopIteration:
            raise ValueError(f"unknown joint {name!r}; joints: {[j.name for j in self.cfg.joints]}") from None

    def ticks(self, name: str, deg: float) -> int:
        t = self.cfg.servo_ticks(name, deg)               # raises outside the joint limits
        if not 0 <= t < TICKS_PER_TURN:
            j = self.joint(name)
            reach = 180 / j.ratio
            raise ValueError(f"{name} {deg} deg needs more than one servo turn (ratio {j.ratio}): single-turn "
                             f"range is +-{reach:.0f} deg until multi-turn mode is verified (ADR-014)")
        return t

    def degrees(self, name: str, ticks: int) -> float:
        j = self.joint(name)
        return j.direction * (ticks - CENTER) * 360 / TICKS_PER_TURN / j.ratio

    def _prepare(self, sid: int) -> None:
        self.bus.write(sid, "torque_limit", self.limits.torque_limit)
        self.bus.write(sid, "acceleration", self.limits.acceleration)
        self.bus.write(sid, "goal_speed", self.limits.speed)
        self.bus.write(sid, "torque_enable", 1)

    def _check_fold(self, targets: dict[str, float]) -> None:
        """Refuse a shoulder/elbow target that folds the forearm into the shoulder or base (ADR-032). The joint that is
        not being moved is read back; if it isn't on the bus yet (bench work on one servo) there is no arm to hit."""
        if not {"shoulder", "elbow"} & targets.keys():
            return
        try:
            s, e = (targets[n] if n in targets else self.read(n) for n in ("shoulder", "elbow"))
        except ServoError:
            return
        self.cfg.check_pose(s, e)

    def move(self, name: str, deg: float) -> int:
        t = self.ticks(name, deg)                          # validate before touching the servo
        self._check_fold({name: deg})
        sid = self.joint(name).servo_id
        self._prepare(sid)
        self.bus.write(sid, "goal_position", t)
        return t

    def move_many(self, targets: dict[str, float]) -> None:
        ticks = {self.joint(n).servo_id: self.ticks(n, d) for n, d in targets.items()}
        self._check_fold(targets)
        for sid in ticks:
            self._prepare(sid)
        self.bus.sync_write("goal_position", ticks)

    def read(self, name: str) -> float:
        return self.degrees(name, self.bus.read(self.joint(name).servo_id, "present_position"))

    def relax(self, names: list[str] | None = None) -> list[str]:
        """Torque off. With no names, every joint whose servo answers (servos not on the bus are skipped)."""
        done = []
        for j in self.cfg.joints:
            if names is None or j.name in names:
                try:
                    self.bus.write(j.servo_id, "torque_enable", 0)
                    done.append(j.name)
                except ServoError:
                    if names is not None:
                        raise
        return done

    def write_limits(self, name: str) -> tuple[int, int]:
        """Store the joint's limits in the servo's EEPROM, so the servo refuses out-of-range goals by itself."""
        j = self.joint(name)
        a, b = sorted((self.cfg.servo_ticks(name, j.min), self.cfg.servo_ticks(name, j.max)))
        lo, hi = max(0, a), min(TICKS_PER_TURN - 1, b)
        self.bus.write_eeprom(j.servo_id, "min_angle", lo)
        self.bus.write_eeprom(j.servo_id, "max_angle", hi)
        return lo, hi
