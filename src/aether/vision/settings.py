"""Typed view of the `head:` section of aether.yaml. No numbers live in code."""
from __future__ import annotations

from pathlib import Path

import yaml
from pydantic import BaseModel

from ..config import ROOT


class CameraCfg(BaseModel):
    sensor: str = "OV5647"
    size: tuple[int, int] = (640, 480)
    fps: int = 30
    hfov_deg: float = 53.5
    vfov_deg: float = 41.4
    hflip: bool = False
    vflip: bool = False


class AxisCfg(BaseModel):
    channel: int
    min: float
    max: float
    offset: float = 0.0
    invert: bool = False

    def clamp(self, deg: float) -> float:
        return max(self.min, min(self.max, deg))


class TrackingCfg(BaseModel):
    rate_hz: float = 30
    kp: float = 0.35
    motion_kp: float = 0.8
    ki: float = 0.02
    deadband_deg: float = 1.5
    max_speed_dps: float = 120
    lost_hold_s: float = 1.5
    search_speed_dps: float = 25
    settle_s: float = 0.35


class HeadCfg(BaseModel):
    camera: CameraCfg
    pan: AxisCfg
    tilt: AxisCfg
    tracking: TrackingCfg

    @classmethod
    def load(cls, path: Path | None = None) -> HeadCfg:
        data = yaml.safe_load((path or ROOT / "aether.yaml").read_text())
        return cls(**data["head"])
