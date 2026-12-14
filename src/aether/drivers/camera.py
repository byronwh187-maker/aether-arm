"""Camera frame sources. Every source returns BGR uint8 frames (OpenCV's order) from read().

  picam     the kit OV5647 on the Pi 5 CSI port, through Picamera2 (preferred)
  rpicam    the same camera through an `rpicam-vid` pipe; no Python camera bindings needed,
            so it keeps working if a pip-installed numpy upsets the apt-installed Picamera2
  0, 1 ...  a USB webcam, or the laptop's own webcam (great for trying things on Windows)
  file.mp4  a recorded clip, for repeatable tests
  mock      the synthetic world in aether.vision.synthetic (no hardware at all)
"""
from __future__ import annotations

import shutil
import subprocess
import time

import numpy as np


class FrameSource:
    size: tuple[int, int]

    def read(self) -> np.ndarray | None:  # pragma: no cover - interface
        raise NotImplementedError

    def now(self) -> float:
        """Clock used for timing. Real cameras use wall time; the synthetic world uses sim time."""
        return time.monotonic()

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class PiCamera(FrameSource):
    """Picamera2 on Raspberry Pi OS Bookworm (`sudo apt install python3-picamera2`)."""

    def __init__(self, size=(640, 480), fps=30, hflip=False, vflip=False):
        from libcamera import Transform
        from picamera2 import Picamera2

        self.size = tuple(size)
        self.cam = Picamera2()
        # "RGB888" in Picamera2 is stored B, G, R in memory: exactly what OpenCV expects.
        cfg = self.cam.create_video_configuration(
            main={"size": self.size, "format": "RGB888"},
            controls={"FrameRate": float(fps)},
            transform=Transform(hflip=int(hflip), vflip=int(vflip)),
            buffer_count=4,
        )
        self.cam.configure(cfg)
        self.cam.start()

    def read(self):
        return self.cam.capture_array("main")

    def close(self):
        self.cam.stop()
        self.cam.close()


class RpicamPipe(FrameSource):
    """Raw YUV420 frames from `rpicam-vid` on stdout (ships with Raspberry Pi OS).

    Keep the width a multiple of 64 (640 is) so the frames carry no row padding.
    """

    def __init__(self, size=(640, 480), fps=30, hflip=False, vflip=False):
        import cv2

        self._cv2 = cv2
        exe = shutil.which("rpicam-vid") or shutil.which("libcamera-vid")
        if not exe:
            raise RuntimeError("rpicam-vid not found (Raspberry Pi OS only)")
        self.size = tuple(size)
        w, h = self.size
        cmd = [exe, "-t", "0", "-n", "--codec", "yuv420", "--width", str(w), "--height", str(h),
               "--framerate", str(fps), "-o", "-"]
        cmd += ["--hflip"] if hflip else []
        cmd += ["--vflip"] if vflip else []
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
        self.nbytes = w * h * 3 // 2

    def read(self):
        buf = bytearray()
        while len(buf) < self.nbytes:
            chunk = self.proc.stdout.read(self.nbytes - len(buf))
            if not chunk:
                return None
            buf += chunk
        w, h = self.size
        yuv = np.frombuffer(bytes(buf), np.uint8).reshape(h * 3 // 2, w)
        return self._cv2.cvtColor(yuv, self._cv2.COLOR_YUV2BGR_I420)

    def close(self):
        self.proc.terminate()
        self.proc.wait(timeout=2)


class OpenCVSource(FrameSource):
    """USB / laptop webcam by index, or a video file by path."""

    def __init__(self, src: int | str, size=(640, 480), fps=30, loop=False):
        import cv2

        self._cv2 = cv2
        self.src, self.loop = src, loop
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            raise RuntimeError(f"could not open camera or file {src!r}")
        if isinstance(src, int):
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))

    def read(self):
        ok, frame = self.cap.read()
        if not ok and self.loop and isinstance(self.src, str):
            self.cap.set(self._cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()


def open_source(spec: str, size=(640, 480), fps=30, hflip=False, vflip=False) -> FrameSource:
    """'picam' tries Picamera2 then rpicam-vid; digits open a webcam; anything else is a file."""
    if spec == "picam":
        try:
            return PiCamera(size, fps, hflip, vflip)
        except Exception as first:  # noqa: BLE001 - fall back to the pipe, report both if it fails
            try:
                return RpicamPipe(size, fps, hflip, vflip)
            except Exception as second:
                raise RuntimeError(f"Pi camera unavailable. Picamera2: {first}; rpicam-vid: {second}") from second
    if spec == "rpicam":
        return RpicamPipe(size, fps, hflip, vflip)
    if spec.isdigit():
        return OpenCVSource(int(spec), size, fps)
    return OpenCVSource(spec, size, fps, loop=True)
