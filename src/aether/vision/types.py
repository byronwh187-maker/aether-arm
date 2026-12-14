"""Plain data passed between vision stages. Boxes are in pixels: (x, y, w, h)."""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Detection:
    kind: str                         # motion | face | hand | gesture | pose | object | color | aruco
    box: tuple[int, int, int, int]    # x, y, w, h in pixels
    score: float = 1.0
    label: str = ""                   # e.g. "person", "cup", "Thumb_Up", "red", "7"
    points: list[tuple[int, int]] = field(default_factory=list)  # landmarks, if any
    track_id: int | None = None

    @property
    def center(self) -> tuple[float, float]:
        x, y, w, h = self.box
        return x + w / 2, y + h / 2

    @property
    def area(self) -> int:
        return self.box[2] * self.box[3]

    def matches(self, spec: str) -> bool:
        """'face', 'object:cup', 'gesture:Thumb_Up', 'color:red', 'aruco:7', or 'any'."""
        if spec in ("any", "*"):
            return True
        if spec == "person":                       # a person from the object detector or a pose skeleton
            return self.kind == "pose" or (self.kind == "object" and self.label == "person")
        kind, _, label = spec.partition(":")
        if kind != self.kind:
            return False
        return not label or label.lower() == self.label.lower()


@dataclass
class Event:
    t: float                # seconds since the pipeline started
    name: str               # e.g. "visitor_arrived", or a built-in like "target_locked"
    detail: str = ""
    level: str = "info"     # info | expect_pass | expect_fail | warn

    def __str__(self) -> str:
        return f"[{self.t:7.2f}s] {self.name}" + (f": {self.detail}" if self.detail else "")


def iou(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union else 0.0
