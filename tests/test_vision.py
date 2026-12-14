"""Telescope eye (ADR-018): detectors, tracking loop, rules and views, all without hardware."""
import json
import os
import urllib.request
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")  # the eye needs OpenCV; CI installs the headless wheel

from aether.drivers.head import MockPanTilt, _servo_angle
from aether.vision import detectors
from aether.vision.cli import SCENARIOS, main
from aether.vision.display import TerminalView, WebView, frame_to_ansi
from aether.vision.motion import MotionDetector
from aether.vision.rules import Rule, RuleEngine, Scenario
from aether.vision.settings import HeadCfg
from aether.vision.synthetic import SimTarget, SyntheticCamera, SyntheticWorld
from aether.vision.tracker import Tracker
from aether.vision.types import Detection, Event


@pytest.fixture
def cfg():
    return HeadCfg.load()


def blank(w=640, h=480, color=(90, 100, 110)):
    img = np.zeros((h, w, 3), np.uint8)
    img[:] = color
    return img


# -- config and driver ---------------------------------------------------------------------------
def test_head_config_from_aether_yaml(cfg):
    assert cfg.camera.size == (640, 480)
    assert cfg.pan.channel != cfg.tilt.channel
    assert cfg.tilt.clamp(80) == cfg.tilt.max and cfg.pan.clamp(-500) == cfg.pan.min


def test_servo_mapping_applies_invert_offset_and_hard_limit(cfg):
    axis = cfg.pan.model_copy(update={"invert": True, "offset": 5.0})
    assert _servo_angle(axis, 30) == -25.0
    assert _servo_angle(axis, -200) == 90.0           # never beyond the servo's own range


def test_mock_head_clamps_and_takes_time_to_arrive(cfg):
    head = MockPanTilt(cfg, servo_speed_dps=100)
    assert head.move(500, -500) == (cfg.pan.max, cfg.tilt.min)
    head.advance(0.1)
    assert head.actual()[0] == pytest.approx(10.0)


# -- detectors -----------------------------------------------------------------------------------
def test_detection_specs():
    cup = Detection("object", (0, 0, 10, 10), label="cup")
    assert cup.matches("object") and cup.matches("object:cup") and not cup.matches("object:bottle")
    assert Detection("object", (0, 0, 1, 1), label="person").matches("person")
    assert Detection("pose", (0, 0, 1, 1), label="person").matches("person")
    assert Detection("gesture", (0, 0, 1, 1), label="Thumb_Up").matches("gesture:thumb_up")


def test_color_detector_finds_the_red_ball():
    img = blank()
    cv2.circle(img, (450, 120), 25, (30, 30, 220), -1)
    d = detectors.build("color:red").detect(img, 0)[0]
    assert abs(d.center[0] - 450) < 3 and abs(d.center[1] - 120) < 3
    assert detectors.build("color:blue").detect(img, 0) == []


def test_aruco_detector_reads_marker_ids():
    img = np.full((480, 640, 3), 255, np.uint8)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 160)
    img[100:260, 200:360] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    found = detectors.build("aruco").detect(img, 0)
    assert [d.label for d in found] == ["7"]


def test_face_falls_back_to_opencv_haar(tmp_path, monkeypatch):
    monkeypatch.setenv("AETHER_MODELS", str(tmp_path))
    cv_data = getattr(getattr(cv2, "data", None), "haarcascades", "")
    if not (cv_data and (Path(cv_data) / "haarcascade_frontalface_default.xml").exists()):
        with pytest.raises(RuntimeError, match="aether-eye models"):     # OpenCV 5: nothing bundled yet
            detectors.build("face", log=lambda *_: None)
        src = os.environ.get("AETHER_TEST_HAAR")             # a copy of the xml, if CI has one
        if not src:
            return
        (tmp_path / "haarcascade_frontalface_default.xml").write_bytes(Path(src).read_bytes())
    det = detectors.build("face", log=lambda *_: None)
    assert isinstance(det, detectors.HaarFaceDetector)
    assert det.detect(blank(), 0) == []


def test_mediapipe_only_detectors_explain_missing_models(tmp_path, monkeypatch):
    monkeypatch.setenv("AETHER_MODELS", str(tmp_path))
    with pytest.raises(RuntimeError, match="aether-eye models"):
        detectors.build("objects")


def test_motion_ignores_still_scenes_and_head_moves():
    m = MotionDetector()
    still = blank()
    for i in range(10):
        assert m.detect(still, i / 30) == []
    moved = still.copy()
    cv2.rectangle(moved, (300, 200), (380, 330), (20, 20, 20), -1)
    assert m.detect(moved, 11 / 30) and m.energy > 0
    m.hold(2.0)                                         # head turning: everything "moves", ignore it
    assert m.detect(blank(color=(10, 200, 10)), 1.0) == []
    assert m.detect(blank(color=(10, 200, 10)), 2.1) == []  # first steady frame re-learns the background
    assert m.detect(blank(color=(10, 200, 10)), 2.2) == []


# -- tracking loop -------------------------------------------------------------------------------
def run_tracker(cfg, world, seconds, spec="color:red", start=(0.0, 0.0)):
    head = MockPanTilt(cfg)
    head.move(*start)
    head.real_pan, head.real_tilt = start
    cam = SyntheticCamera(cfg, head, world)
    det, trk = detectors.build(spec), Tracker(cfg, head, spec)
    log = []
    for _ in range(int(seconds * cfg.camera.fps)):
        frame = cam.read()
        pose = head.actual()
        trk.update(det.detect(frame, cam.now()), cam.now(), cam.size, pose)
        log.append((cam.now(), trk.state, head.actual()))
    return log


def still_ball(az, el):
    return SimTarget("red ball", "ball", (30, 30, 220), 5.0, lambda t: (az, el))


def test_head_turns_to_face_a_still_target(cfg):
    world = SyntheticWorld(cfg, [still_ball(18.0, 9.0)])
    log = run_tracker(cfg, world, 2.0)
    _, state, (pan, tilt) = log[-1]
    assert state == "locked"
    assert abs(pan - 18.0) < 2.0 and abs(tilt - 9.0) < 2.0
    settled = next(t for t, s, (p, q) in log if abs(p - 18) < 2 and abs(q - 9) < 2)
    assert settled < 1.0                                 # on target within a second


def test_search_sweep_finds_a_target_out_of_view(cfg):
    world = SyntheticWorld(cfg, [still_ball(-60.0, 0.0)])  # 60 deg left: outside the 53 deg view
    log = run_tracker(cfg, world, 12.0)
    assert log[0][1] == "searching"
    assert log[-1][1] == "locked" and abs(log[-1][2][0] + 60) < 2.5


def test_follows_the_wandering_ball(cfg):
    head = MockPanTilt(cfg)
    cam = SyntheticCamera(cfg, head, SyntheticWorld(cfg, [t for t in SyntheticWorld(cfg).targets
                                                           if t.name == "red ball"]))
    det, trk = detectors.build("color:red"), Tracker(cfg, head, "color:red")
    errs, events = [], []
    for _ in range(int(26 * cfg.camera.fps)):
        frame = cam.read()
        events += [e[0] for e in trk.update(det.detect(frame, cam.now()), cam.now(), cam.size, head.actual())]
        truth = cam.truth("red ball")
        if truth and trk.state == "locked" and cam.now() > 1.0:
            errs.append(max(abs(truth[0] - head.actual()[0]), abs(truth[1] - head.actual()[1])))
    assert np.median(errs) < 3.0 and np.percentile(errs, 95) < 5.0
    assert events.count("target_lost") == 1 and "searching" in events      # it hides 20-23 s ...
    assert events[-1] == "target_locked"                                   # ... and is found again


def test_no_move_mode_never_drives_servos(cfg):
    head = MockPanTilt(cfg)
    trk = Tracker(cfg, head, "color:red", move=False)
    trk.update([Detection("color", (500, 50, 20, 20), label="red")], 0.1, (640, 480))
    assert head.log == [] and trk.err[0] > 10


# -- rules and scenarios -------------------------------------------------------------------------
def face(x=300):
    return Detection("face", (x, 200, 60, 60), label="face")


def engine(rules, sequence=(), never=(), within=0):
    sc = Scenario("t", rules=[Rule(**r) for r in rules],
                  within_s=within, sequence=list(sequence), never=list(never))
    return RuleEngine(sc)


def feed(eng, frames, dt=0.1):
    out = []
    for i, dets in enumerate(frames):
        out += [e.name for e in eng.update(dets, i * dt, (640, 480))]
    return out


def test_rule_waits_for_dwell_and_fires_once_per_appearance():
    eng = engine([{"name": "hi", "when": {"see": "face", "for_s": 0.5}}])
    names = feed(eng, [[face()]] * 20 + [[]] * 3 + [[face()]] * 10)
    assert names.count("hi") == 2


def test_follow_up_rule_needs_its_parent_and_sequence_passes():
    eng = engine([{"name": "arrive", "when": {"see": "face", "for_s": 0.3}},
                  {"name": "leave", "when": {"gone": "face", "for_s": 0.5}, "after": "arrive"}],
                 sequence=["arrive", "leave"])
    names = feed(eng, [[]] * 10 + [[face()]] * 10 + [[]] * 10)
    assert names.index("arrive") < names.index("leave") and "EXPECT PASS" in names
    assert eng.passed and eng.scorecard()["fired"] == {"arrive": 1, "leave": 1}


def test_zone_count_never_and_timeout():
    eng = engine([{"name": "right_side", "when": {"see": "face", "zone": [0.5, 0, 1, 1]}},
                  {"name": "crowd", "when": {"see": "face", "min_count": 2}},
                  {"name": "never_seen", "when": {"see": "aruco"}}],
                 sequence=["right_side", "never_seen"], never=["crowd"], within=1.0)
    names = feed(eng, [[face(100)]] * 3 + [[face(500)]] * 3 + [[face(100), face(500)]] * 2 + [[]] * 10)
    assert "right_side" in names and "crowd" in names
    assert names.count("EXPECT FAIL") == 2 and not eng.passed


@pytest.mark.parametrize("path", sorted(SCENARIOS.glob("*.yaml")), ids=lambda p: p.stem)
def test_every_scenario_loads_and_uses_known_detectors(path):
    sc = Scenario.load(path)
    known = {"motion", "face", "hands", "pose", "objects", "aruco"}
    assert sc.rules and all(d in known or d.startswith("color:") for d in sc.detectors())


def test_mock_room_scenario_passes_end_to_end():
    assert main(["watch", "mock_room", "--mock", "--fast", "--view", "none"]) == 0


def test_calibrate_recovers_field_of_view_and_directions(cfg, capsys):
    assert main(["calibrate", "--mock", "--fast", "--view", "none"]) == 0
    out = capsys.readouterr().out
    hfov = float(out.split("hfov_deg ")[1].split()[0])
    assert abs(hfov - cfg.camera.hfov_deg) / cfg.camera.hfov_deg < 0.05
    assert "pan direction  ok" in out and "tilt direction ok" in out


# -- views ---------------------------------------------------------------------------------------
def test_terminal_render_sizes():
    img = blank()
    assert len(frame_to_ansi(img, 80)) == 30            # 80 x 60 pixels -> 30 half-block rows
    assert len(frame_to_ansi(img, 80, ascii_only=True)) == 30
    TerminalView(max_fps=1000).show(img, "status", [Event(0.0, "hello")])


def test_web_view_serves_page_snapshot_and_events():
    web = WebView(port=0, host="127.0.0.1")
    try:
        web.show(blank(), "status", [Event(1.0, "visitor_arrived", "hi")])
        base = f"http://127.0.0.1:{web.port}"
        assert urllib.request.urlopen(base + "/").read().startswith(b"<!doctype html>")
        assert urllib.request.urlopen(base + "/snapshot.jpg").read()[:2] == b"\xff\xd8"
        assert "visitor_arrived" in json.loads(urllib.request.urlopen(base + "/events.json").read())[0]["text"]
    finally:
        web.close()


def test_motion_tracking_glances_then_waits_still(cfg):
    walker = SimTarget("visitor", "person", (140, 140, 140), 9.0, lambda t: (-40 + 8 * t, -5.0) if t < 6 else None)
    head = MockPanTilt(cfg)
    cam = SyntheticCamera(cfg, head, SyntheticWorld(cfg, [walker]))
    motion = detectors.MotionStage()
    trk = Tracker(cfg, head, "motion")
    events, pans = [], []
    for _ in range(int(12 * cfg.camera.fps)):
        frame = cam.read()
        if cam.now() - trk.moved_at < cfg.tracking.settle_s:
            motion.motion.hold(trk.moved_at + cfg.tracking.settle_s)
        events += [e[0] for e in trk.update(motion.detect(frame, cam.now()), cam.now(), cam.size, head.actual())]
        pans.append(head.pan)
    assert "target_locked" in events and max(pans) - min(pans) > 10   # it glanced along with the walker ...
    assert "searching" in events
    assert len({round(p, 3) for p in pans[-3 * cfg.camera.fps:]}) == 1   # ... then waits, still, once all is quiet
