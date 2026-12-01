"""Bottle detector: HSV fallback for when the AI detector on detector-pc is not
available (see detector_client.py). Pure function on a BGR frame, no I/O.

The target is a standard clear plastic water bottle (the team CAD files
"Target bottle": 500 mL, ~63 mm x ~204 mm, estimate). Clear plastic has no hue
of its own, so the HSV path looks for something coloured on it (cap or label;
default: a blue band, estimate). Every number is set from robot.toml [bottle];
tune on real arena frames (g5-vision --once --save-frame f.png).

Pipeline: blur -> HSV -> inRange(hsv_lower, hsv_upper) -> open/close ->
external contours -> keep blobs with area in bounds and height/width in
[min_aspect, max_aspect] -> the largest wins. conf <= max_conf (0.6): the
fallback never claims to be as sure as the AI.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

HSV = tuple[int, int, int]


@dataclass(frozen=True)
class BottleConfig:
    height_mm: float = 200.0  # estimate (500 mL: 204, 330 mL: 171)
    diameter_mm: float = 63.0  # estimate; robot.toml [bottle] radius_mm sets it. Sets the close-up range (apparent width)
    stand_height_mm: float = 0.0  # what the bottle stands on: 0 = floor, > 0 = top of a raised stand (mm above the floor)
    stand_radius_mm: float = 0.0  # stand's front face to its centre (robot.toml [bottle] stand_radius_mm); 0 = the bottle radius. Used when the box covers the stand too
    hsv_lower: HSV = (95, 80, 50)  # OpenCV HSV (H 0..179); estimate: a blue cap/label
    hsv_upper: HSV = (130, 255, 255)
    min_area_frac: float = 0.002  # of the frame
    max_area_frac: float = 0.5
    min_aspect: float = 1.5  # bbox height / width
    max_aspect: float = 6.0
    blur_ksize: int = 5  # 0 = off
    open_ksize: int = 3
    close_ksize: int = 7
    max_conf: float = 0.6


@dataclass(frozen=True)
class BottleResult:
    found: bool = False
    cx: float = 0.0  # bbox centre x, 0..1 of frame width
    cy: float = 0.0  # bbox centre y, 0..1 of frame height
    w: float = 0.0  # bbox width, 0..1 of frame width
    h: float = 0.0  # bbox height, 0..1 of frame height
    conf: float = 0.0
    source: str = "none"  # "ai" | "hsv" | "none"
    # filled by the caller from geometry.locate_box (see its module doc for the frames):
    bearing_deg: float | None = None  # + = left, off the camera's optical axis, mount yaw NOT included (robotd's bearing_deg)
    dist_mm: float | None = None  # horizontal range camera lens -> bottle centre, estimate (robotd's dist_mm)
    axle_bearing_deg: float | None = None  # + = left, from the axle origin, mount yaw included (logs, panel)
    axle_dist_mm: float | None = None  # axle origin -> bottle centre
    dist_src: str | None = None  # "base" | "height" | "width" | "floor" | "stand_height" | "stand_width" | "none": which estimate gave the range (the stand_* / floor ones: box covers the stand too)
    clipped: str | None = None  # "left" | "right" | "both": the box touches that frame edge (bearing biased inward)


def detect_bottle(bgr: np.ndarray, cfg: BottleConfig = BottleConfig()) -> BottleResult:
    """HSV fallback: the largest tall blob in the configured colour range."""
    import cv2

    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError("detect_bottle expects an H x W x 3 BGR array")
    fh, fw = bgr.shape[:2]
    img = cv2.GaussianBlur(bgr, (cfg.blur_ksize,) * 2, 0) if cfg.blur_ksize > 1 else bgr
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, tuple(int(x) for x in cfg.hsv_lower), tuple(int(x) for x in cfg.hsv_upper))
    if cfg.open_ksize > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.open_ksize,) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    if cfg.close_ksize > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.close_ksize,) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    frame_area = float(fw * fh)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if not (cfg.min_area_frac * frame_area <= area <= cfg.max_area_frac * frame_area):
            continue
        x, y, w, h = cv2.boundingRect(c)
        aspect = h / w if w else 0.0
        if not (cfg.min_aspect <= aspect <= cfg.max_aspect):
            continue
        if best is None or area > best[0]:
            best = (area, x, y, w, h)
    if best is None:
        return BottleResult()
    area, x, y, w, h = best
    fill = min(1.0, area / float(w * h))  # a bottle silhouette fills most of its box
    return BottleResult(
        found=True,
        cx=round((x + w / 2) / fw, 4), cy=round((y + h / 2) / fh, 4),
        w=round(w / fw, 4), h=round(h / fh, 4),
        conf=round(cfg.max_conf * fill, 3), source="hsv",
    )
