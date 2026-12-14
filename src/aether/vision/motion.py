"""Motion detection with background subtraction (OpenCV MOG2).

When the head turns, the whole picture moves and everything looks like motion ("ego-motion").
`hold(until_t)` blanks detection while the head is moving and re-learns the background once it
has settled, so the eye only reports things that move in the room.
"""
from __future__ import annotations

import cv2
import numpy as np

from .types import Detection


class MotionDetector:
    def __init__(self, work_width: int = 320, min_area_frac: float = 0.002, sensitivity: float = 25.0):
        self.work_width = work_width
        self.min_area_frac = min_area_frac
        self.sensitivity = sensitivity
        self.energy = 0.0          # fraction of the picture that is moving, 0..1
        self._hold_until = -1.0
        self._relearn = True
        self._reset()

    def _reset(self):
        self.sub = cv2.createBackgroundSubtractorMOG2(history=300, varThreshold=self.sensitivity,
                                                      detectShadows=False)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def hold(self, until_t: float) -> None:
        """Ignore motion until `until_t` (the head is moving), then re-learn the background."""
        self._hold_until = max(self._hold_until, until_t)
        self._relearn = True

    def detect(self, frame: np.ndarray, t: float) -> list[Detection]:
        h, w = frame.shape[:2]
        scale = self.work_width / w
        small = cv2.resize(frame, (self.work_width, int(h * scale)), interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        if t < self._hold_until:
            self.energy = 0.0
            return []
        if self._relearn:                       # first steady frame: it *is* the background
            self.sub.apply(gray, learningRate=1.0)
            self._relearn = False
            self.energy = 0.0
            return []
        mask = self.sub.apply(gray)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.dilate(mask, self.kernel, iterations=2)
        self.energy = float(np.count_nonzero(mask)) / mask.size
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = self.min_area_frac * mask.size
        out = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            out.append(Detection("motion", (int(x / scale), int(y / scale), int(bw / scale), int(bh / scale)),
                                 score=min(1.0, area / (mask.size * 0.05)), label="motion"))
        out.sort(key=lambda d: d.area, reverse=True)
        return out
