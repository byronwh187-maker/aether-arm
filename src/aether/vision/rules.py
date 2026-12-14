"""Scenarios: turn what the camera sees into named events, and check them against expected outcomes.

A scenario is a YAML file (see tasks/vision/). Each rule watches for a condition that must hold
continuously for `for_s` seconds, then fires once (a rising edge), optionally saying something.

  rules:
    - name: visitor_arrived
      when: {see: face, for_s: 1.0}            # see / gone: a detection spec (face, object:cup, gesture:Thumb_Up,
      say: "Hello! I am Aether."               #   color:red, aruco:7, person, hand, motion, any)
      cooldown_s: 10                           # min_count / max_count, zone: [x0, y0, x1, y1] as 0..1 of the frame
    - name: visitor_left                       # motion_above: fraction of the picture moving (0..1)
      when: {gone: face, for_s: 3.0}           # locked: true/false, the tracker has (or has lost) its target
      after: visitor_arrived                   # only armed after another rule has fired
  expect:                                      # expected outcomes, scored like a Task Arena run
    within_s: 60
    sequence: [visitor_arrived, visitor_left]  # must happen in this order
    never: [intruder]                          # must not happen at all

The same scenario runs live on the Pi, on a recorded clip, or against the synthetic room in CI.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .detectors import detectors_for
from .types import Detection, Event


@dataclass
class Rule:
    name: str
    when: dict
    say: str = ""
    cooldown_s: float = 0.0
    after: str = ""
    # runtime
    true_since: float | None = None
    armed: bool = True
    last_fired: float = -1e9
    fired: int = 0

    def spec(self) -> str | None:
        return self.when.get("see") or self.when.get("gone")


@dataclass
class Scenario:
    name: str
    rules: list[Rule]
    description: str = ""
    within_s: float = 0.0
    sequence: list[str] = field(default_factory=list)
    never: list[str] = field(default_factory=list)
    track: str = ""                     # optional: what the head should follow while the scenario runs

    @classmethod
    def load(cls, path: str | Path) -> Scenario:
        data = yaml.safe_load(Path(path).read_text())
        exp = data.get("expect", {}) or {}
        rules = [Rule(**r) for r in data.get("rules", [])]
        names = {r.name for r in rules}
        for ref in [*exp.get("sequence", []), *exp.get("never", []), *[r.after for r in rules if r.after]]:
            if ref not in names:
                raise ValueError(f"{path}: expected outcome or 'after' refers to unknown rule {ref!r}")
        return cls(name=data.get("name", Path(path).stem), description=data.get("description", ""), rules=rules,
                   within_s=float(exp.get("within_s", 0)), sequence=list(exp.get("sequence", [])),
                   never=list(exp.get("never", [])), track=data.get("track", ""))

    def detectors(self) -> list[str]:
        need: list[str] = []
        for r in self.rules:
            if r.spec():
                need += detectors_for(r.spec())
            if "motion_above" in r.when:
                need.append("motion")
        if self.track:
            need += detectors_for(self.track)
        return list(dict.fromkeys(need))


def _in_zone(d: Detection, zone, size) -> bool:
    if not zone:
        return True
    w, h = size
    cx, cy = d.center
    x0, y0, x1, y1 = zone
    return x0 * w <= cx <= x1 * w and y0 * h <= cy <= y1 * h


class RuleEngine:
    def __init__(self, scenario: Scenario):
        self.sc = scenario
        self.progress = 0                  # how many sequence steps have been met
        self.violations: list[str] = []
        self.done = False
        self.t0: float | None = None
        for r in self.sc.rules:
            r.armed = not r.after

    def _condition(self, r: Rule, dets, motion_energy, locked, size) -> bool:
        w = r.when
        ok = True
        if "see" in w or "gone" in w:
            n = sum(1 for d in dets if d.matches(r.spec()) and _in_zone(d, w.get("zone"), size))
            ok = n == 0 if "gone" in w else (n >= int(w.get("min_count", 1)) and n <= int(w.get("max_count", 10**6)))
        if "motion_above" in w:
            ok = ok and motion_energy >= float(w["motion_above"])
        if "locked" in w:
            ok = ok and bool(locked) == bool(w["locked"])
        return ok

    def update(self, dets: list[Detection], t: float, size: tuple[int, int],
               motion_energy: float = 0.0, locked: bool = False) -> list[Event]:
        if self.t0 is None:
            self.t0 = t
        events: list[Event] = []
        for r in self.sc.rules:
            if not r.armed:
                continue
            if self._condition(r, dets, motion_energy, locked, size):
                r.true_since = t if r.true_since is None else r.true_since
                dwell = float(r.when.get("for_s", 0.0))
                # rising edge: fire once per continuous stretch of the condition, after the dwell
                if t - r.true_since >= dwell and r.true_since > r.last_fired and t - r.last_fired >= r.cooldown_s:
                    r.last_fired, r.fired = t, r.fired + 1
                    events.append(Event(t, r.name, r.say))
                    events += self._after_fire(r, t)
            else:
                r.true_since = None
        if self.sc.within_s and not self.done and t - self.t0 > self.sc.within_s:
            self.done = True
            if self.progress < len(self.sc.sequence):
                events.append(Event(t, "EXPECT FAIL", f"timed out waiting for {self.sc.sequence[self.progress]!r}",
                                    "expect_fail"))
        return events

    def _after_fire(self, r: Rule, t: float) -> list[Event]:
        out: list[Event] = []
        for other in self.sc.rules:            # arm anything waiting on this rule
            if other.after == r.name:
                other.armed, other.true_since = True, None
        if r.after:                            # a follow-up fires once, then waits for its parent again
            r.armed = False
        if r.name in self.sc.never:
            self.violations.append(r.name)
            out.append(Event(t, "EXPECT FAIL", f"{r.name!r} must never happen", "expect_fail"))
        seq = self.sc.sequence
        if not self.done and self.progress < len(seq) and seq[self.progress] == r.name:
            self.progress += 1
            out.append(Event(t, "expected", f"{self.progress}/{len(seq)} {r.name}", "expect_pass"))
            if self.progress == len(seq):
                self.done = True
                out.append(Event(t, "EXPECT PASS", f"all {len(seq)} expected outcomes in order", "expect_pass"))
        return out

    @property
    def passed(self) -> bool:
        return self.progress == len(self.sc.sequence) and not self.violations

    def scorecard(self) -> dict:
        return {"scenario": self.sc.name, "passed": self.passed, "progress": f"{self.progress}/{len(self.sc.sequence)}",
                "violations": self.violations, "fired": {r.name: r.fired for r in self.sc.rules}}
