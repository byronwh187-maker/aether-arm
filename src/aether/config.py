"""Typed access to aether.yaml for runtime code (CAD uses cad/params.py)."""
from __future__ import annotations

from pathlib import Path

import yaml
from pydantic import BaseModel

ROOT = Path(__file__).resolve().parents[2]


class Joint(BaseModel):
    name: str
    servo_id: int
    ratio: float
    min: float
    max: float
    spring: bool = False
    direction: int = 1             # -1 where the servo faces the other way (elbow, ADR-032)


class Config(BaseModel):
    joints: list[Joint]
    elbow_floor: list[tuple[float, float]] = []      # (shoulder deg, lowest elbow deg), ADR-032

    @classmethod
    def load(cls, path: Path | None = None) -> Config:
        data = yaml.safe_load((path or ROOT / "aether.yaml").read_text())
        return cls(joints=data["joints"], elbow_floor=data.get("elbow_floor", []))

    def elbow_min(self, shoulder_deg: float) -> float:
        """Lowest safe elbow angle at this shoulder angle: below it the forearm or wrist meets the shoulder or base."""
        t = self.elbow_floor
        if not t:
            return next(j for j in self.joints if j.name == "elbow").min
        if shoulder_deg <= t[0][0]:
            return t[0][1]
        for (a, fa), (b, fb) in zip(t, t[1:], strict=False):
            if shoulder_deg <= b:
                return max(fa, fb)                    # the stricter end of the interval: stays safe between samples
        return t[-1][1]

    def check_pose(self, shoulder_deg: float, elbow_deg: float) -> None:
        lo = self.elbow_min(shoulder_deg)
        if elbow_deg < lo:
            raise ValueError(f"elbow {elbow_deg:.0f} deg would hit the shoulder or base with the shoulder at {shoulder_deg:.0f} deg "
                             f"(lowest safe elbow {lo:.0f})")

    def servo_ticks(self, joint: str, angle_deg: float) -> int:
        """Joint angle -> servo position ticks (4096 per servo turn), through the gear ratio."""
        j = next(j for j in self.joints if j.name == joint)
        if not j.min <= angle_deg <= j.max:
            raise ValueError(f"{joint} angle {angle_deg} outside limits [{j.min}, {j.max}]")
        return round(2048 + j.direction * angle_deg * j.ratio * 4096 / 360)
