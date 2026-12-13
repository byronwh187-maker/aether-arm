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


class Config(BaseModel):
    joints: list[Joint]

    @classmethod
    def load(cls, path: Path | None = None) -> Config:
        data = yaml.safe_load((path or ROOT / "aether.yaml").read_text())
        return cls(joints=data["joints"])

    def servo_ticks(self, joint: str, angle_deg: float) -> int:
        """Joint angle -> servo position ticks (4096 per servo turn), through the gear ratio."""
        j = next(j for j in self.joints if j.name == joint)
        if not j.min <= angle_deg <= j.max:
            raise ValueError(f"{joint} angle {angle_deg} outside limits [{j.min}, {j.max}]")
        return round(2048 + angle_deg * j.ratio * 4096 / 360)
