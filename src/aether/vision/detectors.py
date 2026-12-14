"""Detectors: each turns a BGR frame into a list of Detections.

  motion       background subtraction (motion.py)                         OpenCV only
  face         MediaPipe BlazeFace; falls back to OpenCV's Haar cascade
  hands        MediaPipe gesture recognizer: hand boxes, landmarks and one of
               Closed_Fist, Open_Palm, Pointing_Up, Thumb_Down, Thumb_Up, Victory, ILoveYou
  pose         MediaPipe pose landmarker (lite): a body skeleton per person
  objects      MediaPipe EfficientDet-Lite0: 80 everyday COCO classes (person, cup, bottle, ...)
  color:NAME   HSV colour blobs: red, orange, yellow, green, blue, purple   OpenCV only
  aruco        ArUco markers (DICT_4X4_50), same family as the Task Arena mat  OpenCV only

MediaPipe models come from `aether-eye models`. Pi 5 CPU guide at 640x480: motion, colour and
ArUco run at full frame rate; face about 30 fps; hands and pose about 10 to 20 fps; objects about 5 to 10.
"""
from __future__ import annotations

import cv2
import numpy as np

from . import models
from .motion import MotionDetector
from .types import Detection

COLORS = {  # OpenCV HSV: hue 0..179
    "red": [((0, 120, 70), (8, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "orange": [((9, 120, 90), (20, 255, 255))],
    "yellow": [((21, 100, 100), (34, 255, 255))],
    "green": [((35, 80, 60), (85, 255, 255))],
    "blue": [((95, 120, 60), (130, 255, 255))],
    "purple": [((131, 80, 60), (165, 255, 255))],
}


class Detector:
    name = "detector"

    def detect(self, frame: np.ndarray, t: float) -> list[Detection]:  # pragma: no cover - interface
        raise NotImplementedError


class MotionStage(Detector):
    name = "motion"

    def __init__(self):
        self.motion = MotionDetector()

    def detect(self, frame, t):
        return self.motion.detect(frame, t)


class ColorDetector(Detector):
    def __init__(self, color: str, min_area_frac: float = 0.0008):
        if color not in COLORS:
            raise ValueError(f"unknown colour {color!r}; choose from {', '.join(COLORS)}")
        self.color, self.name = color, f"color:{color}"
        self.min_area_frac = min_area_frac
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def detect(self, frame, t):
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in COLORS[self.color]:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = self.min_area_frac * mask.size
        out = [Detection("color", cv2.boundingRect(c), score=min(1.0, cv2.contourArea(c) / (mask.size * 0.02)),
                         label=self.color) for c in contours if cv2.contourArea(c) >= min_area]
        out = [Detection(d.kind, tuple(int(v) for v in d.box), d.score, d.label) for d in out]
        return sorted(out, key=lambda d: d.area, reverse=True)


class HaarFaceDetector(Detector):
    name = "face"

    def __init__(self):
        fname = models.MODELS["haar"][0]
        bundled = getattr(getattr(cv2, "data", None), "haarcascades", "") + fname
        for path in (bundled, str(models.path("haar"))):
            self.cascade = cv2.CascadeClassifier(path)
            if not self.cascade.empty():
                return
        raise RuntimeError("no face model: run `aether-eye models` (MediaPipe face, or the OpenCV 'haar' fallback)")

    def detect(self, frame, t):
        h, w = frame.shape[:2]
        s = 320 / w
        gray = cv2.equalizeHist(cv2.cvtColor(cv2.resize(frame, (320, int(h * s))), cv2.COLOR_BGR2GRAY))
        faces = self.cascade.detectMultiScale(gray, scaleFactor=1.15, minNeighbors=5, minSize=(24, 24))
        return [Detection("face", (int(x / s), int(y / s), int(fw / s), int(fh / s)), 0.8, "face")
                for (x, y, fw, fh) in faces]


class ArucoDetector(Detector):
    name = "aruco"

    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())

    def detect(self, frame, t):
        corners, ids, _ = self.det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        out = []
        for c, i in zip(corners, [] if ids is None else ids.flatten()):
            pts = c.reshape(-1, 2).astype(int)
            x, y, w, h = cv2.boundingRect(pts)
            out.append(Detection("aruco", (x, y, w, h), 1.0, str(int(i)), [tuple(p) for p in pts]))
        return out


class _MediaPipe(Detector):
    """Shared plumbing for MediaPipe Tasks in VIDEO mode (timestamps must keep increasing)."""

    model = ""

    def __init__(self):
        import mediapipe as mp

        if not models.have(self.model):
            raise RuntimeError(f"MediaPipe model '{self.model}' missing: run `aether-eye models`")
        self.mp = mp
        self.vision = mp.tasks.vision
        self.base = mp.tasks.BaseOptions(model_asset_path=str(models.path(self.model)))
        self._last_ms = -1
        self.task = self._create()

    def _create(self):  # pragma: no cover - needs model files
        raise NotImplementedError

    def _image(self, frame):
        return self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

    def _ms(self, t):
        ms = max(int(t * 1000), self._last_ms + 1)
        self._last_ms = ms
        return ms


def _landmark_box(lms, w, h) -> tuple[tuple[int, int, int, int], list[tuple[int, int]]]:
    pts = [(int(p.x * w), int(p.y * h)) for p in lms]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return (min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)), pts


class MPFaceDetector(_MediaPipe):
    name, model = "face", "face"

    def _create(self):
        v = self.vision
        return v.FaceDetector.create_from_options(v.FaceDetectorOptions(
            base_options=self.base, running_mode=v.RunningMode.VIDEO, min_detection_confidence=0.5))

    def detect(self, frame, t):
        h, w = frame.shape[:2]
        res = self.task.detect_for_video(self._image(frame), self._ms(t))
        out = []
        for d in res.detections:
            b = d.bounding_box
            pts = [(int(k.x * w), int(k.y * h)) for k in (d.keypoints or [])]
            out.append(Detection("face", (b.origin_x, b.origin_y, b.width, b.height),
                                 d.categories[0].score if d.categories else 1.0, "face", pts))
        return out


class MPHandsDetector(_MediaPipe):
    """One 'hand' detection per hand (label Left/Right) plus a 'gesture' detection when it is confident."""

    name, model = "hands", "gesture"

    def _create(self):
        v = self.vision
        return v.GestureRecognizer.create_from_options(v.GestureRecognizerOptions(
            base_options=self.base, running_mode=v.RunningMode.VIDEO, num_hands=2))

    def detect(self, frame, t):
        h, w = frame.shape[:2]
        res = self.task.recognize_for_video(self._image(frame), self._ms(t))
        out = []
        for i, lms in enumerate(res.hand_landmarks):
            box, pts = _landmark_box(lms, w, h)
            side = res.handedness[i][0].category_name if res.handedness and res.handedness[i] else "hand"
            out.append(Detection("hand", box, 1.0, side, pts))
            if res.gestures and res.gestures[i]:
                g = res.gestures[i][0]
                if g.category_name != "None" and g.score >= 0.5:
                    out.append(Detection("gesture", box, g.score, g.category_name, pts))
        return out


class MPPoseDetector(_MediaPipe):
    name, model = "pose", "pose"

    def _create(self):
        v = self.vision
        return v.PoseLandmarker.create_from_options(v.PoseLandmarkerOptions(
            base_options=self.base, running_mode=v.RunningMode.VIDEO, num_poses=2))

    def detect(self, frame, t):
        h, w = frame.shape[:2]
        res = self.task.detect_for_video(self._image(frame), self._ms(t))
        out = []
        for lms in res.pose_landmarks:
            box, pts = _landmark_box(lms, w, h)
            out.append(Detection("pose", box, 1.0, "person", pts))
        return out


class MPObjectDetector(_MediaPipe):
    name, model = "objects", "object"

    def _create(self):
        v = self.vision
        return v.ObjectDetector.create_from_options(v.ObjectDetectorOptions(
            base_options=self.base, running_mode=v.RunningMode.VIDEO, score_threshold=0.4, max_results=8))

    def detect(self, frame, t):
        res = self.task.detect_for_video(self._image(frame), self._ms(t))
        out = []
        for d in res.detections:
            b, c = d.bounding_box, d.categories[0]
            out.append(Detection("object", (b.origin_x, b.origin_y, b.width, b.height), c.score, c.category_name))
        return out


def detectors_for(spec: str) -> list[str]:
    """Which detector stages a target or rule spec needs, e.g. 'object:cup' -> ['objects']."""
    kind = spec.partition(":")[0]
    return {"motion": ["motion"], "face": ["face"], "hand": ["hands"], "gesture": ["hands"],
            "pose": ["pose"], "object": ["objects"], "person": ["objects"], "aruco": ["aruco"],
            "color": [spec], "any": []}.get(kind, [])


def build(name: str, log=print) -> Detector:
    """Make a detector by name, falling back to OpenCV where MediaPipe or its model is missing."""
    if name == "motion":
        return MotionStage()
    if name.startswith("color:"):
        return ColorDetector(name.split(":", 1)[1])
    if name == "aruco":
        return ArucoDetector()
    mp_cls = {"face": MPFaceDetector, "hands": MPHandsDetector, "pose": MPPoseDetector,
              "objects": MPObjectDetector}.get(name)
    if mp_cls is None:
        raise ValueError(f"unknown detector {name!r}")
    try:
        return mp_cls()
    except Exception as e:  # explain, and fall back where we can
        if name == "face":
            det = HaarFaceDetector()
            log(f"note: MediaPipe face unavailable ({e}); using OpenCV's Haar cascade")
            return det
        raise RuntimeError(f"{name} needs MediaPipe: {e}") from e
