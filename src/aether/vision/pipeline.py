"""The eye's main loop: frame -> detectors -> tracker -> pan-tilt -> rules -> views.

One process, one loop, about 15 to 30 Hz on the Pi 5 CPU. It never talks to the arm servos;
when the runtime grows (aether serve) these events go onto the ZeroMQ bus for the L3 skills.
"""
from __future__ import annotations

import shlex
import subprocess
import time
from dataclasses import dataclass, field

import cv2

from ..drivers.camera import FrameSource
from ..drivers.head import PanTilt
from .detectors import Detector, MotionStage
from .display import Overlay, TerminalView
from .rules import RuleEngine
from .settings import HeadCfg
from .tracker import Tracker
from .types import Detection, Event


@dataclass
class Summary:
    frames: int = 0
    seconds: float = 0.0
    fps: float = 0.0
    events: list[Event] = field(default_factory=list)
    scorecard: dict | None = None
    locked_frames: int = 0


class Eye:
    def __init__(self, cfg: HeadCfg, source: FrameSource, head: PanTilt | None, detectors: list[Detector],
                 tracker: Tracker | None = None, engine: RuleEngine | None = None, views=(), say_cmd: str = "",
                 record: str = "", log=print):
        self.cfg, self.source, self.head = cfg, source, head
        self.detectors, self.tracker, self.engine = detectors, tracker, engine
        self.views, self.say_cmd, self.log = list(views), say_cmd, log
        self.motion = next((d.motion for d in detectors if isinstance(d, MotionStage)), None)
        self.overlay = Overlay()
        self.events: list[Event] = []
        self.dets: list[Detection] = []
        self.summary = Summary()
        self.fps = 0.0
        self._t_start: float | None = None
        self._wall_last = time.monotonic()
        self._writer = None
        self._record = record

    def _emit(self, ev: Event) -> None:
        self.events.append(ev)
        self.summary.events.append(ev)
        if not any(isinstance(v, TerminalView) for v in self.views):   # the terminal view shows its own log
            self.log(str(ev))
        rule = next((r for r in (self.engine.sc.rules if self.engine else []) if r.name == ev.name), None)
        if rule and rule.say and self.say_cmd:   # e.g. --say-cmd 'espeak-ng "{text}"', or Piper later
            subprocess.Popen(shlex.split(self.say_cmd.replace("{text}", rule.say)),
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def status(self) -> str:
        parts = [f"AETHER EYE  {self.fps:4.1f} fps"]
        if self.head:
            p, t = self.head.actual()
            parts.append(f"pan {p:+6.1f}  tilt {t:+6.1f}")
        if self.tracker:
            tgt = self.tracker.target
            label = ""
            if tgt and self.tracker.state != "searching":
                extra = f" {tgt.label}" if tgt.label and tgt.label.lower() not in self.tracker.spec.lower() else ""
                label = f"{extra} #{tgt.track_id}"
            parts.append(f"{self.tracker.state.upper()} {self.tracker.spec}{label}")
        if self.motion is not None:
            parts.append(f"motion {100 * self.motion.energy:4.1f}%")
        if self.engine:
            parts.append(f"expect {self.engine.progress}/{len(self.engine.sc.sequence)}")
        return "  |  ".join(parts)

    def step(self) -> bool:
        frame = self.source.read()
        if frame is None:
            return False
        t = self.source.now()
        if self._t_start is None:
            self._t_start = t
        rel = t - self._t_start
        pose = self.head.actual() if self.head else None
        size = (frame.shape[1], frame.shape[0])

        if self.motion is not None and self.tracker is not None:
            settle = self.cfg.tracking.settle_s
            if t - self.tracker.moved_at < settle:
                self.motion.hold(self.tracker.moved_at + settle)

        dets: list[Detection] = []
        for d in self.detectors:
            dets += d.detect(frame, t)
        self.dets = dets

        if self.tracker:
            for name, detail in self.tracker.update(dets, t, size, pose):
                self._emit(Event(rel, name, detail))
            if self.tracker.state == "locked":
                self.summary.locked_frames += 1
        if self.engine:
            locked = bool(self.tracker and self.tracker.state == "locked")
            energy = self.motion.energy if self.motion is not None else 0.0
            for ev in self.engine.update(dets, t, size, energy, locked):
                ev.t = rel
                self._emit(ev)

        now = time.monotonic()
        inst = 1.0 / max(1e-6, now - self._wall_last)
        self._wall_last = now
        self.fps = inst if self.fps == 0 else 0.9 * self.fps + 0.1 * inst

        if self.views or self._record:
            target = self.tracker.target if self.tracker and self.tracker.state != "searching" else None
            img = self.overlay.draw(frame, dets, target, self.status(), self.events)
            for v in self.views:
                v.show(img, self.status(), self.events)
            if self._record:
                if self._writer is None:
                    self._writer = cv2.VideoWriter(self._record, cv2.VideoWriter_fourcc(*"mp4v"),
                                                   self.cfg.camera.fps, size)
                self._writer.write(img)
        self.summary.frames += 1
        return True

    def run(self, duration: float | None = None, frames: int | None = None) -> Summary:
        t0 = time.monotonic()
        try:
            while True:
                if frames is not None and self.summary.frames >= frames:
                    break
                if duration is not None and self._t_start is not None and \
                        self.source.now() - self._t_start >= duration:
                    break
                if not self.step():
                    break
                if self.engine and self.engine.done and self.engine.sc.within_s and duration is None:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            for v in self.views:
                v.close()
            if self._writer is not None:
                self._writer.release()
        self.summary.seconds = time.monotonic() - t0
        self.summary.fps = self.summary.frames / max(1e-6, self.summary.seconds)
        if self.engine:
            self.summary.scorecard = self.engine.scorecard()
        return self.summary
