"""MediaPipe model files: where they come from and where they are cached on the Pi.

Models are downloaded once with `aether-eye models` and never committed to git.
"""
from __future__ import annotations

import os
import urllib.request
from pathlib import Path

BASE = "https://storage.googleapis.com/mediapipe-models"
MODELS = {
    "face":    ("blaze_face_short_range.tflite",
                f"{BASE}/face_detector/blaze_face_short_range/float16/1/blaze_face_short_range.tflite"),
    "gesture": ("gesture_recognizer.task",
                f"{BASE}/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task"),
    "pose":    ("pose_landmarker_lite.task",
                f"{BASE}/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task"),
    "object":  ("efficientdet_lite0.tflite",
                f"{BASE}/object_detector/efficientdet_lite0/int8/1/efficientdet_lite0.tflite"),
    # OpenCV's classic face finder, the no-MediaPipe fallback. OpenCV 5 wheels no longer bundle it.
    "haar":    ("haarcascade_frontalface_default.xml",
                ("https://raw.githubusercontent.com/opencv/opencv/4.x/data/haarcascades/"
                 "haarcascade_frontalface_default.xml")),
}


def cache_dir() -> Path:
    return Path(os.environ.get("AETHER_MODELS", Path.home() / ".cache" / "aether" / "models"))


def path(name: str) -> Path:
    return cache_dir() / MODELS[name][0]


def have(name: str) -> bool:
    return path(name).is_file() and path(name).stat().st_size > 0


def download(name: str) -> Path:
    fname, url = MODELS[name]
    dest = cache_dir() / fname
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    urllib.request.urlretrieve(url, tmp)
    tmp.replace(dest)
    return dest
