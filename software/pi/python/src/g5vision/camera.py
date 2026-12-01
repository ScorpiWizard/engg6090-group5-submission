"""Frame sources. The only module that touches a camera.

Every source returns BGR uint8 frames (H x W x 3) from read(), or None when no
frame is available right now. All are context managers.

Specs for make_source():
    "pi"              PiCamSource (picamera2, 320x180 YUV420 -> BGR, 5 fps)
    "cv:0"            OpenCVSource on camera index 0
    "cv:/path.mp4"    OpenCVSource on a video file (looped)
    "file:/path"      ImageSource: one still or a folder of stills (looped)
    "synthetic:red"   SyntheticSource: drawn lamp, no camera, no files
                      (also "synthetic:green", "synthetic:none")
    "auto"            "pi" if picamera2 is importable, else "cv:0"
"""

from __future__ import annotations

import importlib.util
import logging
from pathlib import Path
from typing import Protocol, runtime_checkable

import numpy as np

log = logging.getLogger(__name__)

DEFAULT_SIZE = (320, 240)  # (width, height); detectors are tuned at this width
# Pi camera: cheapest path on the Pi 3B+ (power budget, 2026-11-22): the IMX708's 2x2-binned
# 1536x864 sensor mode, one ISP output scaled straight to 320x180 (same 16:9), low fps.
PI_SENSOR_SIZE = (1536, 864)
PI_SIZE = (320, 180)
PI_FPS = 5.0
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp"}


@runtime_checkable
class FrameSource(Protocol):
    def read(self) -> np.ndarray | None: ...
    def close(self) -> None: ...
    def __enter__(self) -> "FrameSource": ...
    def __exit__(self, *exc: object) -> None: ...


class _Source:
    """Shared context-manager plumbing."""

    def read(self) -> np.ndarray | None:  # pragma: no cover - overridden
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class PiCamSource(_Source):
    """Camera Module 3 (IMX708) via picamera2.

    Captures one small YUV420 stream (default 320x180 from the binned 1536x864
    sensor mode at 5 fps: the low-power setting) and converts to BGR. The camera
    is only open while this object lives: close() releases it. Focus and exposure are fixed by default so a lit lamp does
    not blow out and the lens does not hunt while the robot moves.

    lens_position: dioptres (1/m). 0 = infinity, 2.0 = 0.5 m. None = continuous AF.
    exposure_us / gain: fixed exposure; None leaves auto-exposure on.
    """

    def __init__(
        self,
        size: tuple[int, int] = PI_SIZE,
        fps: float = PI_FPS,
        lens_position: float | None = 2.0,
        exposure_us: int | None = None,
        gain: float | None = None,
        sensor_size: tuple[int, int] = PI_SENSOR_SIZE,
    ) -> None:
        import cv2  # apt python3-opencv on the Pi
        from picamera2 import Picamera2  # apt python3-picamera2

        self._cv2 = cv2
        self.size = size
        self._cam = Picamera2()
        # One small YUV420 output (no full-size main stream), binned sensor mode, and the
        # frame rate set at the sensor (FrameDurationLimits) so it really runs slow.
        frame_us = int(1_000_000 / max(fps, 1.0))
        cfg = self._cam.create_video_configuration(
            main={"size": size, "format": "YUV420"},
            sensor={"output_size": sensor_size},
            controls={"FrameDurationLimits": (frame_us, frame_us)},
            buffer_count=2,
        )
        self._cam.configure(cfg)
        self._cam.start()
        controls: dict[str, object] = {}
        if lens_position is not None:
            from libcamera import controls as lc

            controls["AfMode"] = lc.AfModeEnum.Manual
            controls["LensPosition"] = float(lens_position)
        if exposure_us is not None:
            controls["AeEnable"] = False
            controls["ExposureTime"] = int(exposure_us)
            controls["AnalogueGain"] = float(gain if gain is not None else 1.0)
        if controls:
            self._cam.set_controls(controls)
        log.info("picamera2 started: sensor %sx%s -> %sx%s YUV420 @ %s fps, controls %s",
                 *sensor_size, *size, fps, controls)

    def read(self) -> np.ndarray | None:
        try:
            yuv = self._cam.capture_array("main")
        except Exception as e:  # camera hiccup: report no frame, let the loop decide
            log.warning("capture failed: %s", e)
            return None
        bgr = self._cv2.cvtColor(yuv, self._cv2.COLOR_YUV420p2BGR)
        w = self.size[0]
        return bgr[:, :w] if bgr.shape[1] != w else bgr  # drop stride padding

    def close(self) -> None:
        try:
            self._cam.stop()
            self._cam.close()
        except Exception:
            pass


class OpenCVSource(_Source):
    """cv2.VideoCapture on a camera index or a video file (files loop).

    Frames are resized to size (default 320x240) so detectors see what the Pi sees.
    """

    def __init__(self, target: int | str, size: tuple[int, int] | None = DEFAULT_SIZE) -> None:
        import cv2

        self._cv2 = cv2
        self.size = size
        self._is_file = isinstance(target, str)
        self._cap = cv2.VideoCapture(target)
        if not self._cap.isOpened():
            raise RuntimeError(f"cv2.VideoCapture could not open {target!r}")

    def read(self) -> np.ndarray | None:
        ok, frame = self._cap.read()
        if not ok and self._is_file:
            self._cap.set(self._cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        if self.size and (frame.shape[1], frame.shape[0]) != tuple(self.size):
            frame = self._cv2.resize(frame, self.size, interpolation=self._cv2.INTER_AREA)
        return frame

    def close(self) -> None:
        self._cap.release()


class ImageSource(_Source):
    """One still, or every still in a folder (sorted by name), looped forever."""

    def __init__(self, path: str | Path, size: tuple[int, int] | None = None) -> None:
        import cv2

        self._cv2 = cv2
        self.size = size
        p = Path(path)
        if p.is_dir():
            self.files = sorted(f for f in p.iterdir() if f.suffix.lower() in IMAGE_EXTS)
        elif p.is_file():
            self.files = [p]
        else:
            raise FileNotFoundError(path)
        if not self.files:
            raise FileNotFoundError(f"no images in {path}")
        self._i = 0

    def read(self) -> np.ndarray | None:
        f = self.files[self._i % len(self.files)]
        self._i += 1
        img = self._cv2.imread(str(f), self._cv2.IMREAD_COLOR)
        if img is None:
            log.warning("could not read %s", f)
            return None
        if self.size and (img.shape[1], img.shape[0]) != tuple(self.size):
            img = self._cv2.resize(img, self.size, interpolation=self._cv2.INTER_AREA)
        return img


# Lamp colours in BGR (saturated ring) and the bright core a real lit lamp shows.
_LAMP_BGR = {"red": (40, 30, 245), "green": (90, 235, 40)}
_CORE_BGR = {"red": (190, 190, 255), "green": (200, 255, 190)}


def synthetic_frame(
    color: str = "red",
    size: tuple[int, int] = DEFAULT_SIZE,
    center: tuple[int, int] | None = None,
    radius: int = 26,  # the real lamp at the wait is r ~30-45 px; min_area_frac 0.02 needs r >= 22 here
) -> np.ndarray:
    """Dark scene with a black lamp housing and one lit lamp. numpy only.

    color: "red", "green" or "none" (housing, both lamps off).
    """
    w, h = size
    img = np.full((h, w, 3), 25, np.uint8)  # dim grey room
    cx, cy = center if center else (w // 2, h // 2)
    yy, xx = np.ogrid[:h, :w]
    # housing: dark box around both lamp positions
    img[max(0, cy - 3 * radius) : cy + 3 * radius, max(0, cx - 2 * radius) : cx + 2 * radius] = 10
    d2 = (xx - cx) ** 2 + (yy - cy) ** 2
    if color in _LAMP_BGR:
        img[d2 <= radius**2] = _LAMP_BGR[color]
        img[d2 <= (radius * 0.35) ** 2] = _CORE_BGR[color]
    elif color != "none":
        raise ValueError(f"synthetic colour must be red, green or none, got {color!r}")
    return img


class SyntheticSource(_Source):
    """Always returns the same drawn lamp frame. For running with no camera."""

    def __init__(self, color: str = "red", size: tuple[int, int] = DEFAULT_SIZE) -> None:
        self._frame = synthetic_frame(color, size)

    def read(self) -> np.ndarray | None:
        return self._frame.copy()


def picamera2_available() -> bool:
    try:
        return importlib.util.find_spec("picamera2") is not None
    except (ImportError, ValueError):
        return False


def resolve_spec(spec: str) -> str:
    """Turn "auto" into a concrete spec; pass everything else through."""
    if spec == "auto":
        return "pi" if picamera2_available() else "cv:0"
    return spec


def make_source(spec: str = "auto", **pi_kwargs) -> FrameSource:
    """Build a FrameSource from a spec string (see module doc).

    pi_kwargs (lens_position, exposure_us, gain, fps, size) go to PiCamSource only.
    """
    spec = resolve_spec(spec.strip())
    kind, _, arg = spec.partition(":")
    if kind == "pi":
        return PiCamSource(**pi_kwargs)
    if kind == "cv":
        target: int | str = int(arg) if arg.isdigit() else arg
        if target == "":
            target = 0
        return OpenCVSource(target)
    if kind == "file":
        return ImageSource(arg)
    if kind == "synthetic":
        return SyntheticSource(arg or "red")
    raise ValueError(f"unknown source spec {spec!r} (use pi, cv:N, cv:/file, file:/path, synthetic:red|green|none, auto)")
