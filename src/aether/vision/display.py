"""Ways to watch the eye: annotated frames in the terminal, in a browser, or as an event log.

  terminal  live colour video drawn with half-block characters, right in the terminal (works over SSH)
  ascii     the same in plain characters, for terminals without 24-bit colour
  web       MJPEG stream at http://<pi>:8080, view it from the laptop's browser
  log       events only, one line each
"""
from __future__ import annotations

import json
import os
import shutil
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from .types import Detection, Event

KIND_COLORS = {  # BGR
    "motion": (0, 200, 255), "face": (80, 220, 80), "hand": (255, 180, 60), "gesture": (255, 90, 200),
    "pose": (200, 200, 60), "object": (60, 160, 255), "color": (255, 255, 255), "aruco": (255, 60, 60),
}
BRASS = (60, 170, 215)


class Overlay:
    """Draws detections, the target reticle and a status line onto a copy of the frame."""

    def __init__(self, vignette: bool = True):
        self.vignette = vignette
        self._mask: np.ndarray | None = None

    def _vignette(self, img: np.ndarray) -> np.ndarray:
        h, w = img.shape[:2]
        if self._mask is None or self._mask.shape[:2] != (h, w):
            m = np.full((h, w), 110, np.uint8)
            cv2.circle(m, (w // 2, h // 2), int(0.62 * w), 255, -1, cv2.LINE_AA)
            m = cv2.GaussianBlur(m, (0, 0), w / 40)
            self._mask = cv2.merge([m, m, m])
        return cv2.multiply(img, self._mask, scale=1 / 255)

    def draw(self, frame: np.ndarray, dets: list[Detection], target: Detection | None = None,
             status: str = "", events: list[Event] | None = None) -> np.ndarray:
        img = self._vignette(frame) if self.vignette else frame.copy()
        h, w = img.shape[:2]
        for d in dets:
            c = KIND_COLORS.get(d.kind, (255, 255, 255))
            x, y, bw, bh = d.box
            cv2.rectangle(img, (x, y), (x + bw, y + bh), c, 1, cv2.LINE_AA)
            tag = d.label if d.label and d.label != d.kind else d.kind
            cv2.putText(img, tag, (x + 2, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
            for p in d.points[:33]:
                cv2.circle(img, p, 2, c, -1, cv2.LINE_AA)
        cx, cy = w // 2, h // 2                         # telescope crosshair
        cv2.line(img, (cx - 14, cy), (cx + 14, cy), BRASS, 1, cv2.LINE_AA)
        cv2.line(img, (cx, cy - 14), (cx, cy + 14), BRASS, 1, cv2.LINE_AA)
        if target is not None:
            tx, ty = (int(v) for v in target.center)
            r = max(14, int(0.6 * max(target.box[2], target.box[3])))
            cv2.circle(img, (tx, ty), r, BRASS, 2, cv2.LINE_AA)
            cv2.line(img, (cx, cy), (tx, ty), BRASS, 1, cv2.LINE_AA)
            cv2.putText(img, f"#{target.track_id}", (tx + r + 4, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.5, BRASS, 1,
                        cv2.LINE_AA)
        if status:
            cv2.rectangle(img, (0, 0), (w, 20), (20, 20, 20), -1)
            cv2.putText(img, status, (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, BRASS, 1, cv2.LINE_AA)
        for i, ev in enumerate((events or [])[-4:]):
            cv2.putText(img, str(ev)[:70], (6, h - 10 - 16 * (min(4, len(events)) - 1 - i)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (230, 230, 230), 1, cv2.LINE_AA)
        return img


def frame_to_ansi(img: np.ndarray, cols: int, ascii_only: bool = False) -> list[str]:
    """Render a BGR image as terminal lines. Truecolor mode packs two pixel rows per character."""
    h, w = img.shape[:2]
    if ascii_only:
        rows = max(1, int(cols * h / w / 2))
        g = cv2.cvtColor(cv2.resize(img, (cols, rows), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        ramp = np.array(list(" .:-=+*#%@"))
        return ["".join(r) for r in ramp[(g.astype(np.uint16) * (len(ramp) - 1) // 255)]]
    rows = max(2, int(cols * h / w) // 2 * 2)
    small = cv2.cvtColor(cv2.resize(img, (cols, rows), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    lines = []
    for y in range(0, rows, 2):
        top, bot = small[y], small[y + 1]
        cells = [f"\x1b[38;2;{a[0]};{a[1]};{a[2]}m\x1b[48;2;{b[0]};{b[1]};{b[2]}m▀"
                 for a, b in zip(top.tolist(), bot.tolist())]
        lines.append("".join(cells) + "\x1b[0m")
    return lines


class TerminalView:
    def __init__(self, ascii_only: bool = False, cols: int | None = None, max_fps: float = 15.0):
        self.ascii_only = ascii_only
        self.cols = cols
        self.min_dt = 1.0 / max_fps
        self._last = 0.0
        if os.name == "nt":
            os.system("")                       # turn on ANSI escapes in the classic Windows console
        sys.stdout.write("\x1b[?25l\x1b[2J")

    def show(self, img: np.ndarray, status: str, events: list[Event]) -> None:
        now = time.monotonic()
        if now - self._last < self.min_dt:
            return
        self._last = now
        term = shutil.get_terminal_size((100, 40))
        h, w = img.shape[:2]
        cols = self.cols or term.columns - 1
        max_rows = max(4, term.lines - 9)       # leave room for the status and event lines
        cols = min(cols, int(max_rows * 2 * w / h))   # both modes use about 2 image rows per text line
        out = ["\x1b[H"] + [ln + "\x1b[K\n" for ln in frame_to_ansi(img, max(20, cols), self.ascii_only)]
        out.append(f"\x1b[1;33m{status}\x1b[0m\x1b[K\n")
        for ev in events[-6:]:
            color = {"expect_pass": "32", "expect_fail": "31", "warn": "33"}.get(ev.level, "37")
            out.append(f"\x1b[{color}m{ev}\x1b[0m\x1b[K\n")
        out.append("\x1b[J")
        sys.stdout.write("".join(out))
        sys.stdout.flush()

    def close(self) -> None:
        sys.stdout.write("\x1b[0m\x1b[?25h\n")
        sys.stdout.flush()


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Aether eye</title>
<style>body{background:#16130f;color:#d7aa3c;font-family:Georgia,serif;margin:0;padding:16px}
h1{font-weight:normal;letter-spacing:.08em;margin:0 0 12px}img{max-width:100%;border:2px solid #8a6a2a;
border-radius:6px}#ev{font-family:ui-monospace,Consolas,monospace;color:#e6dccb;font-size:14px;white-space:pre}
.pass{color:#7ccf7c}.fail{color:#ff6b6b}</style></head><body><h1>&#9881; Aether eye</h1>
<img src="/stream" alt="live camera"><div id="ev"></div><script>
async function poll(){try{const r=await fetch('/events.json');const ev=await r.json();
document.getElementById('ev').innerHTML=ev.map(e=>`<div class="${e.level.replace('expect_','')}">${e.text}</div>`)
.reverse().join('');}catch(e){}setTimeout(poll,1000)}poll();</script></body></html>"""


class WebView:
    """Tiny MJPEG server on the standard library. Open http://<pi-address>:<port> on the laptop."""

    def __init__(self, port: int = 8080, host: str = "0.0.0.0"):
        self._jpeg = b""
        self._events: list[dict] = []
        self._cond = threading.Condition()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/":
                    self._send(200, "text/html; charset=utf-8", PAGE.encode())
                elif self.path == "/events.json":
                    self._send(200, "application/json", json.dumps(view._events[-30:]).encode())
                elif self.path == "/snapshot.jpg":
                    self._send(200, "image/jpeg", view._jpeg)
                elif self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    try:
                        while True:
                            with view._cond:
                                view._cond.wait(timeout=2)
                                jpg = view._jpeg
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self._send(404, "text/plain", b"not found")

            def _send(self, code, ctype, body):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def show(self, img: np.ndarray, status: str, events: list[Event]) -> None:
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok:
            return
        self._events = [{"text": str(e), "level": e.level} for e in events[-30:]]
        with self._cond:
            self._jpeg = buf.tobytes()
            self._cond.notify_all()

    def close(self) -> None:
        self.server.shutdown()
