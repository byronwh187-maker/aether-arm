"""Aim the telescope eye at a target: pick it, follow it, and search when it is lost.

Visual servoing in one line: the target's pixel offset from the image centre, times degrees per
pixel, is how far the head must turn. Each frame corrects a fraction (kp) of that error from where
the head pointed when the frame was taken, with a small integral term (ki) for steady drift,
a deadband so it does not hunt, and a slew limit so the little SF006PRO servos stay smooth.

States: searching -> locked -> lost (holding where it was last seen) -> searching (sweep).
"""
from __future__ import annotations

from ..drivers.head import PanTilt
from .settings import HeadCfg
from .types import Detection, iou


class Tracker:
    def __init__(self, cfg: HeadCfg, head: PanTilt | None, spec: str, move: bool = True):
        self.cfg, self.head, self.spec, self.move = cfg, head, spec, move
        self.state = "searching"
        self.target: Detection | None = None
        self.track_id = 0
        self.last_seen = -1e9
        self.last_t: float | None = None
        self.err = (0.0, 0.0)          # angular error to the target, degrees (right, up)
        self._integral = [0.0, 0.0]
        self._sweep_dir = 1.0
        self.moved_at = -1e9           # last time the head was commanded to move

    # -- selection -------------------------------------------------------------------------------
    def _select(self, dets: list[Detection], width: int) -> Detection | None:
        cands = [d for d in dets if d.matches(self.spec)]
        if not cands:
            return None
        if self.target is not None and self.state in ("locked", "lost"):
            gate = 0.3 * width
            tx, ty = self.target.center

            def closeness(d):
                dx, dy = d.center[0] - tx, d.center[1] - ty
                return iou(d.box, self.target.box) - (dx * dx + dy * dy) ** 0.5 / gate

            best = max(cands, key=closeness)
            dx, dy = best.center[0] - tx, best.center[1] - ty
            if iou(best.box, self.target.box) > 0 or (dx * dx + dy * dy) ** 0.5 < gate:
                return best
            if self.state == "locked":
                return None            # something else appeared; keep faith with the old target briefly
        return max(cands, key=lambda d: d.score * d.area)

    # -- control ---------------------------------------------------------------------------------
    def update(self, dets: list[Detection], t: float, frame_size: tuple[int, int],
               frame_pose: tuple[float, float] | None = None) -> list[tuple[str, str]]:
        """Process one frame's detections. `frame_pose` is where the head pointed for this frame."""
        events: list[tuple[str, str]] = []
        dt = 1.0 / self.cfg.tracking.rate_hz if self.last_t is None else max(1e-3, t - self.last_t)
        self.last_t = t
        w, h = frame_size
        cam, trk = self.cfg.camera, self.cfg.tracking
        pose = frame_pose or (self.head.actual() if self.head else (0.0, 0.0))

        found = self._select(dets, w)
        if found is not None:
            if self.state != "locked":
                if self.state == "searching":
                    self.track_id += 1
                    self._integral = [0.0, 0.0]
                events.append(("target_locked", f"{found.kind}:{found.label} #{self.track_id}"))
            found.track_id = self.track_id
            self.target, self.state, self.last_seen = found, "locked", t
            cx, cy = found.center
            self.err = ((cx - w / 2) / w * cam.hfov_deg, (h / 2 - cy) / h * cam.vfov_deg)
            kp = trk.motion_kp if self.spec == "motion" else trk.kp
            cmd = []
            for i, (e, base) in enumerate(zip(self.err, pose)):
                if abs(e) < trk.deadband_deg:
                    cmd.append(None)
                    continue
                self._integral[i] = max(-20.0, min(20.0, self._integral[i] + e * dt))
                cmd.append(base + kp * e + trk.ki * self._integral[i])
            self._command(cmd[0], cmd[1], trk.max_speed_dps * dt, t)
        else:
            since = t - self.last_seen
            if self.state == "locked":
                self.state = "lost"
                events.append(("target_lost", f"holding for {trk.lost_hold_s:.1f} s"))
            if self.state == "lost" and since > trk.lost_hold_s:
                self.state, self.target = "searching", None
                events.append(("searching", "sweeping the room"))
                if self.head:
                    self._sweep_dir = 1.0 if self.head.pan <= 0 else -1.0
            if self.state == "searching":
                self._search(dt, t)
        return events

    def _search(self, dt: float, t: float) -> None:
        if not (self.head and self.move):
            return
        if self.spec == "motion":          # a turning head sees motion everywhere: wait still instead
            return
        p = self.cfg.pan
        lo, hi = 0.8 * p.min, 0.8 * p.max
        pan = self.head.pan + self._sweep_dir * self.cfg.tracking.search_speed_dps * dt
        if pan >= hi or pan <= lo:
            self._sweep_dir = -self._sweep_dir
        tilt = self.head.tilt * 0.95       # drift back to level while sweeping
        self._command(pan, tilt, self.cfg.tracking.max_speed_dps * dt, t)

    def _command(self, pan: float | None, tilt: float | None, max_step: float, t: float) -> None:
        if not (self.head and self.move):
            return
        cur_p, cur_t = self.head.pan, self.head.tilt
        new_p = cur_p if pan is None else cur_p + max(-max_step, min(max_step, pan - cur_p))
        new_t = cur_t if tilt is None else cur_t + max(-max_step, min(max_step, tilt - cur_t))
        sent = self.head.move(new_p, new_t)
        if abs(sent[0] - cur_p) > 0.3 or abs(sent[1] - cur_t) > 0.3:
            self.moved_at = t
