"""`aether-eye`: the telescope eye from the command line (ADR-018).

  aether-eye check                      is the camera, pan-tilt, OpenCV and MediaPipe ready?
  aether-eye models                     download the MediaPipe models (once, about 20 MB)
  aether-eye view [--detect face,hands] live camera with detections, no head movement
  aether-eye track face                 follow a target with the pan-tilt
                                        targets: face hand person motion object:cup gesture:Open_Palm
                                                 color:red aruco aruco:7
  aether-eye watch greeter              run a scenario from tasks/vision/ and check expected outcomes
  aether-eye head center|sweep|nod|shake|move PAN TILT
  aether-eye calibrate                  measure the camera's field of view and servo directions
  aether-eye demos                      list the scenarios

Every command takes --mock (synthetic camera and pan-tilt, runs anywhere), --source (picam, a
webcam number such as 0, or a video file), and --view (terminal, ascii, web, log, none; combine
with commas, e.g. --view terminal,web).
"""
from __future__ import annotations

import argparse
import os
import platform
import shutil
import sys
import time

from ..config import ROOT
from . import models
from .settings import HeadCfg

SCENARIOS = ROOT / "tasks" / "vision"


# ------------------------------------------------------------------------------------------------
def _common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--mock", action="store_true", help="synthetic camera and pan-tilt; no hardware needed")
    p.add_argument("--source", default="picam", help="picam (default), rpicam, webcam number, or video file")
    p.add_argument("--view", default="terminal", help="terminal, ascii, web, log or none; comma-separated")
    p.add_argument("--port", type=int, default=8080, help="port for --view web")
    p.add_argument("--cols", type=int, default=None, help="terminal width to draw the video at")
    p.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    p.add_argument("--record", default="", help="save the annotated video to this .mp4")
    p.add_argument("--say-cmd", default="", help="command for spoken lines, e.g. 'espeak-ng \"{text}\"'")
    p.add_argument("--no-head", action="store_true", help="camera only; leave the pan-tilt alone")
    p.add_argument("--fast", action="store_true", help="with --mock: run as fast as possible (tests, CI)")


def _setup(args, need_head: bool):
    from ..drivers.camera import open_source
    from ..drivers.head import open_head

    cfg = HeadCfg.load()
    head = None
    if args.mock:
        from .synthetic import SyntheticCamera

        head = open_head(cfg, mock=True)
        source = SyntheticCamera(cfg, head, realtime=not getattr(args, "fast", False))
    else:
        c = cfg.camera
        source = open_source(args.source, c.size, c.fps, c.hflip, c.vflip)
        if need_head and not args.no_head:
            head = open_head(cfg)
    return cfg, source, head


def _views(args):
    from .display import TerminalView, WebView

    out = []
    for v in [s.strip() for s in args.view.split(",") if s.strip()]:
        if v == "terminal":
            out.append(TerminalView(cols=args.cols))
        elif v == "ascii":
            out.append(TerminalView(ascii_only=True, cols=args.cols))
        elif v == "web":
            w = WebView(args.port)
            print(f"web view: http://{platform.node() or 'raspberrypi'}.local:{w.port}  (or the Pi's IP address)")
            out.append(w)
        elif v not in ("log", "none"):
            raise SystemExit(f"unknown view {v!r}")
    return out


def _detectors(names):
    from . import detectors

    return [detectors.build(n) for n in dict.fromkeys(names)]


def _report(summary) -> int:
    print(f"\n{summary.frames} frames in {summary.seconds:.1f} s ({summary.fps:.1f} fps)")
    if summary.scorecard:
        sc = summary.scorecard
        print(f"scenario {sc['scenario']}: {'PASS' if sc['passed'] else 'FAIL'}  expected {sc['progress']}  "
              f"violations {sc['violations'] or 'none'}")
        print("rule counts:", sc["fired"])
        return 0 if sc["passed"] else 1
    return 0


def _resolve_scenario(name: str):
    from pathlib import Path

    p = Path(name)
    if p.suffix in (".yaml", ".yml") and p.exists():
        return p
    q = SCENARIOS / f"{name}.yaml"
    if q.exists():
        return q
    raise SystemExit(f"no scenario {name!r}; try one of: {', '.join(s.stem for s in sorted(SCENARIOS.glob('*.yaml')))}")


# ------------------------------------------------------------------------------------------------
def cmd_view(args) -> int:
    from .pipeline import Eye

    cfg, source, head = _setup(args, need_head=False)
    names = [n.strip() for n in args.detect.split(",") if n.strip()]
    eye = Eye(cfg, source, head, _detectors(names), views=_views(args), record=args.record)
    with source:
        return _report(eye.run(duration=args.duration))


def cmd_track(args) -> int:
    from .detectors import detectors_for
    from .pipeline import Eye
    from .tracker import Tracker

    cfg, source, head = _setup(args, need_head=True)
    names = detectors_for(args.target) + [n for n in args.detect.split(",") if n]
    if not names:
        raise SystemExit(f"don't know how to find {args.target!r}")
    tracker = Tracker(cfg, head, args.target, move=not args.no_move)
    eye = Eye(cfg, source, head, _detectors(names), tracker=tracker, views=_views(args), record=args.record)
    if head:
        head.center()
    with source:
        code = _report(eye.run(duration=args.duration))
    if head and not args.mock:
        head.center()
    return code


def cmd_watch(args) -> int:
    from .pipeline import Eye
    from .rules import RuleEngine, Scenario
    from .tracker import Tracker

    sc = Scenario.load(_resolve_scenario(args.scenario))
    track = args.track or sc.track
    if track:
        sc.track = track
    cfg, source, head = _setup(args, need_head=bool(track))
    print(f"scenario: {sc.name} - {sc.description}".rstrip(" -"))
    if sc.sequence:
        print("expecting, in order:", " -> ".join(sc.sequence), f"(within {sc.within_s:g} s)" if sc.within_s else "")
    tracker = Tracker(cfg, head, track, move=not args.no_move) if track else None
    eye = Eye(cfg, source, head, _detectors(sc.detectors()), tracker=tracker, engine=RuleEngine(sc),
              views=_views(args), say_cmd=args.say_cmd, record=args.record)
    with source:
        return _report(eye.run(duration=args.duration))


def cmd_head(args) -> int:
    from ..drivers.head import open_head

    cfg = HeadCfg.load()
    head = open_head(cfg, mock=args.mock)
    a = args.action
    print(f"pan limits {cfg.pan.min:+g}..{cfg.pan.max:+g}, tilt {cfg.tilt.min:+g}..{cfg.tilt.max:+g} (aether.yaml head:)")

    def go(p, t, wait=0.4):
        sent = head.move(p, t)
        print(f"  pan {sent[0]:+6.1f}  tilt {sent[1]:+6.1f}")
        time.sleep(0 if args.mock else wait)

    if a == "center":
        go(0, 0)
    elif a == "move":
        go(args.pan, args.tilt)
    elif a == "sweep":
        for p in (cfg.pan.min, 0, cfg.pan.max, 0):
            go(p, 0, 0.8)
        for t in (cfg.tilt.min, 0, cfg.tilt.max, 0):
            go(0, t, 0.8)
    elif a == "nod":
        for t in (15, -10, 15, -10, 0):
            go(head.pan, t, 0.25)
    elif a == "shake":
        for p in (-25, 25, -25, 25, 0):
            go(p, head.tilt, 0.25)
    return 0


def cmd_calibrate(args) -> int:
    """Turn the head by known angles and measure how far the picture shifts (phase correlation)."""
    import cv2
    import numpy as np

    cfg, source, head = _setup(args, need_head=True)
    if head is None:
        raise SystemExit("calibrate needs the pan-tilt")
    step = 6.0
    settle = int(cfg.camera.fps * 0.7)

    def grab(p, t):
        head.move(p, t)
        frame = None
        for _ in range(settle):
            frame = source.read()
        return np.float32(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))

    print("Point the eye at a busy, still scene (a bookshelf, not a blank wall). Measuring...")
    with source:
        a, b = grab(-step, 0), grab(step, 0)
        (dx, _), resp_p = cv2.phaseCorrelate(a, b)
        a, b = grab(0, -step), grab(0, step)
        (_, dy), resp_t = cv2.phaseCorrelate(a, b)
        head.center()
    w, h = cfg.camera.size
    hfov = abs(2 * step * w / dx) if dx else float("nan")
    vfov = abs(2 * step * h / dy) if dy else float("nan")
    print(f"pan  +{2 * step:g} deg moved the picture {dx:+.1f} px (confidence {resp_p:.2f})")
    print(f"tilt +{2 * step:g} deg moved the picture {dy:+.1f} px (confidence {resp_t:.2f})")
    print(f"\nmeasured: hfov_deg {hfov:.1f}   vfov_deg {vfov:.1f}   (aether.yaml has {cfg.camera.hfov_deg} / "
          f"{cfg.camera.vfov_deg})")
    # Turning right should slide the scene left (dx < 0); looking up should slide it down (dy > 0).
    pan_inv = dx > 0
    tilt_inv = dy < 0
    print(f"pan direction  {'WRONG: set head.pan.invert to ' + str(not cfg.pan.invert).lower() if pan_inv else 'ok'}")
    print(f"tilt direction {'WRONG: set head.tilt.invert to ' + str(not cfg.tilt.invert).lower() if tilt_inv else 'ok'}")
    if min(resp_p, resp_t) < 0.1:
        print("low confidence: try a more textured scene, or more light")
    return 0


def cmd_models(args) -> int:
    names = args.names or list(models.MODELS)
    unknown = [n for n in names if n not in models.MODELS]
    if unknown:
        raise SystemExit(f"unknown model(s) {unknown}; choose from {', '.join(models.MODELS)}")
    for n in names:
        if models.have(n) and not args.force:
            print(f"  {n:8s} already at {models.path(n)}")
            continue
        try:
            print(f"  {n:8s} downloading ...", end="", flush=True)
            dest = models.download(n)
            print(f" {dest.stat().st_size / 1e6:.1f} MB -> {dest}")
        except Exception as e:  # noqa: BLE001
            print(f" FAILED: {e}")
    return 0


def cmd_check(args) -> int:
    ok_all = True

    def line(ok, what, hint=""):
        nonlocal ok_all
        ok_all &= bool(ok) or ok is None
        mark = {True: "\x1b[32mOK \x1b[0m", False: "\x1b[31mNO \x1b[0m", None: "\x1b[33m-- \x1b[0m"}[ok]
        print(f"  {mark} {what}" + (f"\n        -> {hint}" if hint and not ok else ""))

    print("Aether eye check")
    osname = "unknown"
    if os.path.exists("/etc/os-release"):
        with open("/etc/os-release") as f:
            info = dict(ln.strip().split("=", 1) for ln in f if "=" in ln)
        osname = info.get("PRETTY_NAME", "").strip('"')
    line(True, f"Python {platform.python_version()} on {osname or platform.platform()}")
    try:
        import cv2

        line(True, f"OpenCV {cv2.__version__}")
    except ImportError:
        line(False, "OpenCV", "pip install opencv-contrib-python  (or run tools/pi_setup_vision.sh)")
    try:
        import mediapipe

        line(True, f"MediaPipe {mediapipe.__version__}")
    except Exception as e:  # noqa: BLE001
        line(False, f"MediaPipe ({e})", "pip install mediapipe; face tracking still works through OpenCV")
    for n in models.MODELS:
        line(models.have(n) or None, f"model {n}" + ("" if models.have(n) else " not downloaded"),
             "aether-eye models")
    if args.mock:
        line(None, "hardware checks skipped (--mock)")
    else:
        try:
            import picamera2  # noqa: F401

            line(True, "Picamera2")
        except Exception as e:  # noqa: BLE001
            line(None, f"Picamera2 not importable ({e}); will use rpicam-vid if present",
                 "sudo apt install python3-picamera2, and create the venv with --system-site-packages")
        line(bool(shutil.which("rpicam-vid")) or None, "rpicam-vid")
        try:
            from ..drivers.camera import open_source

            cfg = HeadCfg.load()
            t0 = time.monotonic()
            with open_source(args.source, cfg.camera.size, cfg.camera.fps) as src:
                frame = None
                for _ in range(5):
                    frame = src.read()
                ms = (time.monotonic() - t0) * 1000
            line(frame is not None, f"camera '{args.source}': {None if frame is None else frame.shape[1::-1]} "
                 f"first frames in {ms:.0f} ms", "check the ribbon cable (power off first!) and `rpicam-hello`")
        except Exception as e:  # noqa: BLE001
            line(False, f"camera '{args.source}': {e}",
                 "power off, reseat the ribbon (contacts toward the board), then `rpicam-hello --list-cameras`")
        try:
            import fusion_hat  # noqa: F401

            line(True, "fusion_hat library")
            if args.servos:
                from ..drivers.head import open_head

                open_head(HeadCfg.load()).center()
                line(True, "pan-tilt centred")
        except Exception as e:  # noqa: BLE001
            line(False, f"fusion_hat ({e})",
                 "curl -sSL https://raw.githubusercontent.com/sunfounder/fusion-hat/v1/install.sh | sudo bash")
    print("ready" if ok_all else "some checks need attention (see the hints)")
    return 0 if ok_all else 1


def cmd_demos(args) -> int:
    import yaml

    for p in sorted(SCENARIOS.glob("*.yaml")):
        d = yaml.safe_load(p.read_text())
        print(f"  {p.stem:16s} {d.get('description', '')}")
    print("\nrun one:  aether-eye watch <name>   (add --mock to try it with no hardware)")
    return 0


# ------------------------------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="aether-eye", description=__doc__.split("\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("check", help="environment and hardware check")
    s.add_argument("--mock", action="store_true")
    s.add_argument("--source", default="picam")
    s.add_argument("--servos", action="store_true", help="also centre the pan-tilt")
    s.set_defaults(fn=cmd_check)

    s = sub.add_parser("models", help="download MediaPipe models")
    s.add_argument("names", nargs="*", help=f"any of: {', '.join(models.MODELS)} (default: all)")
    s.add_argument("--force", action="store_true")
    s.set_defaults(fn=cmd_models)

    s = sub.add_parser("view", help="live camera with detections")
    _common(s)
    s.add_argument("--detect", default="motion", help="motion,face,hands,pose,objects,aruco,color:red ...")
    s.set_defaults(fn=cmd_view)

    s = sub.add_parser("track", help="follow a target with the pan-tilt")
    _common(s)
    s.add_argument("target", help="face, hand, person, motion, object:cup, gesture:Open_Palm, color:red, aruco:7")
    s.add_argument("--detect", default="", help="extra detectors to draw, e.g. motion")
    s.add_argument("--no-move", action="store_true", help="show where it would look, but keep the servos still")
    s.set_defaults(fn=cmd_track)

    s = sub.add_parser("watch", help="run a scenario and check expected outcomes")
    _common(s)
    s.add_argument("scenario", help="name in tasks/vision/ or a path to a .yaml")
    s.add_argument("--track", default="", help="also follow this target while watching")
    s.add_argument("--no-move", action="store_true")
    s.set_defaults(fn=cmd_watch)

    s = sub.add_parser("head", help="move the pan-tilt directly")
    s.add_argument("action", choices=["center", "sweep", "nod", "shake", "move"])
    s.add_argument("pan", type=float, nargs="?", default=0.0)
    s.add_argument("tilt", type=float, nargs="?", default=0.0)
    s.add_argument("--mock", action="store_true")
    s.set_defaults(fn=cmd_head)

    s = sub.add_parser("calibrate", help="measure field of view and servo directions")
    _common(s)
    s.set_defaults(fn=cmd_calibrate)

    s = sub.add_parser("demos", help="list scenarios")
    s.set_defaults(fn=cmd_demos)

    args = p.parse_args(argv)
    try:
        return args.fn(args)
    except RuntimeError as e:
        print("error:", e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
