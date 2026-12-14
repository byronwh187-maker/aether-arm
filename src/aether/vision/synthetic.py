"""A synthetic room for the telescope eye, so tracking can be built and tested with no hardware.

The room is a panorama in head angles (azimuth, elevation). The simulated camera crops the part
the mock pan-tilt points at, so turning the head really moves the picture, the same way it will
on the Pi. Things in the room move on scripted paths:

  red ball   wanders in a slow figure-eight, hides behind a "curtain" from 20 s to 23 s
  visitor    a grey figure that walks in from the left at 5 s and leaves at 15 s
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import cv2
import numpy as np

from ..drivers.camera import FrameSource
from ..drivers.head import MockPanTilt
from .settings import HeadCfg

AZ_SPAN = 120.0   # panorama covers -120..120 deg azimuth
EL_SPAN = 60.0    # and -60..60 deg elevation

Path = Callable[[float], "tuple[float, float] | None"]


@dataclass
class SimTarget:
    name: str
    shape: str            # ball | person
    color: tuple[int, int, int]
    size_deg: float
    path: Path


def default_targets() -> list[SimTarget]:
    def ball(t):
        if 20.0 <= t < 23.0:
            return None
        return 55 * math.sin(2 * math.pi * t / 16), 15 * math.sin(2 * math.pi * t / 9)

    def visitor(t):
        if not 5.0 <= t < 15.0:
            return None
        return -70 + 14 * (t - 5.0), -5.0

    return [SimTarget("red ball", "ball", (30, 30, 220), 5.0, ball),
            SimTarget("visitor", "person", (140, 140, 140), 9.0, visitor)]


class SyntheticWorld:
    def __init__(self, cfg: HeadCfg, targets: list[SimTarget] | None = None, seed: int = 7):
        self.cfg = cfg
        w, h = cfg.camera.size
        self.ppd_x = w / cfg.camera.hfov_deg
        self.ppd_y = h / cfg.camera.vfov_deg
        self.targets = default_targets() if targets is None else targets
        self.pano = self._room(seed)

    def _room(self, seed: int) -> np.ndarray:
        rng = np.random.default_rng(seed)
        W = int(2 * AZ_SPAN * self.ppd_x) + self.cfg.camera.size[0]
        H = int(2 * EL_SPAN * self.ppd_y) + self.cfg.camera.size[1]
        img = np.zeros((H, W, 3), np.uint8)
        img[:] = (70, 85, 95)                                     # warm workshop wall
        img[H // 2 + int(10 * self.ppd_y):] = (55, 65, 80)        # table top below eye level
        for _ in range(140):                                      # shelves, boxes, gears on the wall
            x, y = int(rng.integers(0, W)), int(rng.integers(0, H))
            base = int(rng.integers(90, 190))                     # muted colours, so only the ball reads as "red"
            c = tuple(base + int(v) for v in rng.integers(-15, 16, 3))
            if rng.random() < 0.5:
                cv2.rectangle(img, (x, y), (x + int(rng.integers(20, 120)), y + int(rng.integers(10, 80))), c, -1)
            else:
                cv2.circle(img, (x, y), int(rng.integers(8, 40)), c, 3, cv2.LINE_AA)
        return img

    def project(self, az, el, pan, tilt) -> tuple[int, int]:
        w, h = self.cfg.camera.size
        return int(w / 2 + (az - pan) * self.ppd_x), int(h / 2 - (el - tilt) * self.ppd_y)

    def render(self, t: float, pan: float, tilt: float) -> np.ndarray:
        w, h = self.cfg.camera.size
        x0 = int((pan + AZ_SPAN) * self.ppd_x)
        y0 = int((EL_SPAN - tilt) * self.ppd_y)
        frame = self.pano[y0:y0 + h, x0:x0 + w].copy()
        for tg in self.targets:
            pos = tg.path(t)
            if pos is None:
                continue
            cx, cy = self.project(*pos, pan, tilt)
            r = int(tg.size_deg / 2 * self.ppd_x)
            if tg.shape == "ball":
                cv2.circle(frame, (cx, cy), r, tg.color, -1, cv2.LINE_AA)
                cv2.circle(frame, (cx - r // 3, cy - r // 3), max(2, r // 4), (200, 200, 255), -1, cv2.LINE_AA)
            else:
                cv2.circle(frame, (cx, cy - 2 * r), int(r * 0.6), tg.color, -1, cv2.LINE_AA)
                cv2.rectangle(frame, (cx - r, cy - int(1.3 * r)), (cx + r, cy + 3 * r), tg.color, -1)
        noise = np.empty_like(frame)
        cv2.randn(noise, 0, 3)
        return cv2.add(frame, noise)


class SyntheticCamera(FrameSource):
    """Frame source for --mock. Its clock is simulation time, so tests are exact and repeatable."""

    def __init__(self, cfg: HeadCfg, head: MockPanTilt, world: SyntheticWorld | None = None,
                 realtime: bool = False):
        self.cfg, self.head, self.realtime = cfg, head, realtime
        self.world = world or SyntheticWorld(cfg)
        self.size = cfg.camera.size
        self.dt = 1.0 / cfg.camera.fps
        self.t = 0.0
        self._wall0: float | None = None

    def now(self) -> float:
        return self.t

    def read(self):
        if self.realtime:                    # pace like a real camera when a person is watching
            import time

            self._wall0 = self._wall0 or time.monotonic()
            delay = self._wall0 + self.t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        self.t += self.dt
        self.head.advance(self.dt)
        pan, tilt = self.head.actual()
        return self.world.render(self.t, pan, tilt)

    def truth(self, name: str) -> tuple[float, float] | None:
        """Ground-truth angle of a target right now, for tests."""
        tg = next(t for t in self.world.targets if t.name == name)
        return tg.path(self.t)
