"""Camera geometry: frame orientation, intrinsics, and box -> robot-frame bearing
and distance. Pure functions (numpy/cv2 only for orient/crop).

Frames: the robot frame has its origin on the floor under the axle midpoint,
+X right, +Y forward, +Z up (team CAD notes). The camera sits at
(x_mm, y_mm, z_mm) with pitch + = looks UP, yaw + = looks LEFT (CCW seen from
above), roll + = camera turned CCW seen from behind it (robot.toml: "+ = counter-
clockwise"; the image content then turns clockwise).
Bearings are + = left, in degrees, measured at the axle origin.

Box coordinates are normalised 0..1 in the ORIENTED image (after rotate/flip).
fx/fy/cx/cy in robot.toml describe the unrotated image at output_size;
intrinsics() maps them to the oriented frame.

Distance to the bottle centre. Three estimates, first usable one wins:
  * base plane: the ray through the box's bottom-centre pixel hits the plane the
    bottle stands on (z = bottle.stand_height_mm: 0 = floor, > 0 = a raised stand)
    at the bottle's front base; then + radius. Only when that plane is below the
    camera and the ray points at least MIN_PLANE_ANGLE_DEG below the horizon
    (near the horizon a 1 deg pitch error blows up the range; a plane above the
    camera is not used: the stand's own front edge can hide the bottle's base).
    Does not depend on the bottle's height or on how tight the box is at the top.
  * apparent height: depth = fy * height_mm / h_px along the optical axis; then
    + radius. Box must be clear of the top and bottom edges.
  * apparent width: horizontal range to the bottle axis = fx * diameter_mm /
    (w_px * cos^2(theta)), theta = the box centre's angle off the optical axis
    (a cylinder's silhouette). Box must be clear of the left and right edges.
    This is the one that works close up and for a raised bottle, whose top or
    bottom is often out of the 27 deg tall frame.
If none is usable, the range is None and the bearing is the ray direction alone.

Raised bottle, box covers the stand too (stand_height_mm > 0). The detector often
boxes the stand + bottle as one object (2026-11-26 robot: Lysol canister 213 mm +
~100 mm cylinder at ~1 m gave a 112 px box; read as the 100 mm bottle alone the
range came out 352 mm, ~3x short). Which one the box is follows from where its
bottom edge sits (box_has_stand): with top and bottom in the frame, each guess
(bottom = stand top, or bottom = floor) gives a range from the box's angular span,
and only one of them puts the box bottom where it is seen (by more than ~2 deg,
a pitch error: for a stand well below the lens the guesses are too close and the
bottle-alone reading is kept); with the top cut off, a
stand top at or above the lens can never show below the horizon, so a box bottom
below it is the floor. Then the estimates use the whole object: floor plane
(z = 0, "floor"), apparent height stand + bottle ("stand_height"), apparent width
of the stand ("stand_width", diameter 2 x stand_radius_mm), each + stand_radius_mm
(the stand's front face to its centre, where the bottle stands).

Two outputs (locate_box -> BottleFix):
  * camera frame = what robotd (g5-run) wants on the bottle line: bearing_deg =
    horizontal angle off the camera's optical axis (+ = left; mount yaw NOT
    included, robotd adds [camera] yaw_deg and converts to the axle itself, see
    pi/rust/crates/g5-run/src/geom.rs), dist_mm = horizontal range lens -> bottle
    centre. Same as the sim's fake vision (sim/src/vision.rs).
  * axle frame (bearing + dist from the axle origin, mount yaw included): for
    humans, logs and the panel (axle_bearing_deg / axle_dist_mm on the line).
bearing_offset_deg (a trim) turns the camera-to-bottle direction in both.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:  # pragma: no cover
    import numpy as np

    from .bottle import BottleConfig
    from .config import CameraConfig

MIN_PLANE_ANGLE_DEG = 8.0
GROUND_MIN_DEPRESSION_DEG = MIN_PLANE_ANGLE_DEG  # old name
EDGE_MARGIN = 0.01  # box edges this close to the frame border count as cut off
MIN_BOX_PX = 6.0
STAND_FIT_MARGIN = math.tan(math.radians(2.0))  # box_has_stand: the stand guess must put the box bottom this much (tan) closer

Vec3 = tuple[float, float, float]


def orient(frame: "np.ndarray", cam: "CameraConfig") -> "np.ndarray":
    """Rotate (clockwise, cam.rotate) then flip (flip_h, flip_v). No-op fast path."""
    r = cam.rotate % 360
    if not (r or cam.flip_h or cam.flip_v):
        return frame
    import cv2

    if r == 90:
        frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    elif r == 180:
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    elif r == 270:
        frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if cam.flip_h and cam.flip_v:
        frame = cv2.flip(frame, -1)
    elif cam.flip_h:
        frame = cv2.flip(frame, 1)
    elif cam.flip_v:
        frame = cv2.flip(frame, 0)
    return frame


def oriented_size(cam: "CameraConfig") -> tuple[int, int]:
    """(w, h) of the oriented frame at output_size."""
    if cam.rotate % 180 == 90:
        return cam.height, cam.width
    return cam.width, cam.height


def intrinsics(cam: "CameraConfig", w: int | None = None, h: int | None = None) -> tuple[float, float, float, float]:
    """(fx, fy, cx, cy) in pixels of the ORIENTED frame of size w x h
    (default: output_size, oriented)."""
    if w is None or h is None:
        w, h = oriented_size(cam)
    rot = cam.rotate % 360
    raw_w, raw_h = (h, w) if rot % 180 == 90 else (w, h)  # unrotated frame at this size
    W0, H0 = cam.width, cam.height
    fx = cam.fx if cam.fx is not None else (W0 / 2) / math.tan(math.radians(cam.fov_h_deg) / 2)
    fy = cam.fy if cam.fy is not None else (H0 / 2) / math.tan(math.radians(cam.fov_v_deg) / 2)
    cx = cam.cx if cam.cx is not None else W0 / 2
    cy = cam.cy if cam.cy is not None else H0 / 2
    sx, sy = raw_w / W0, raw_h / H0
    fx, cx, fy, cy = fx * sx, cx * sx, fy * sy, cy * sy
    if rot == 90:  # (u, v) -> (raw_h - v, u)
        fx, fy, cx, cy = fy, fx, raw_h - cy, cx
    elif rot == 180:
        cx, cy = raw_w - cx, raw_h - cy
    elif rot == 270:  # (u, v) -> (v, raw_w - u)
        fx, fy, cx, cy = fy, fx, cy, raw_w - cx
    if cam.flip_h:
        cx = w - cx
    if cam.flip_v:
        cy = h - cy
    return fx, fy, cx, cy


def _cam_to_robot(xc: float, yc: float, zc: float, cam: "CameraConfig") -> Vec3:
    """Camera coords (x right, y down, z forward, in the oriented image) -> robot frame direction."""
    # roll: undo the image rotation about the optical axis (camera CCW -> content CW)
    r = math.radians(-cam.roll_deg)
    xr = xc * math.cos(r) - yc * math.sin(r)
    yr = xc * math.sin(r) + yc * math.cos(r)
    # level camera looking along +Y: right = +X, down = -Z, forward = +Y
    x, y, z = xr, zc, -yr
    p = math.radians(cam.pitch_deg)  # + = nose up: rotate about +X by +p
    y, z = y * math.cos(p) - z * math.sin(p), y * math.sin(p) + z * math.cos(p)
    q = math.radians(cam.yaw_deg)  # left = CCW about Z
    x, y = x * math.cos(q) - y * math.sin(q), x * math.sin(q) + y * math.cos(q)
    return x, y, z


def pixel_ray(u: float, v: float, cam: "CameraConfig", w: int, h: int) -> Vec3:
    """Robot-frame direction (not unit) of the ray through oriented pixel (u, v)."""
    fx, fy, cx, cy = intrinsics(cam, w, h)
    return _cam_to_robot((u - cx) / fx, (v - cy) / fy, 1.0, cam)


def _bearing(px: float, py: float) -> float:
    return math.degrees(math.atan2(-px, py))


@dataclass(frozen=True)
class BottleFix:
    """Where a box puts the bottle. See the module doc for the two frames."""
    cam_bearing_deg: float  # + = left, off the camera's optical axis (no mount yaw): robotd's bearing_deg
    cam_dist_mm: float | None  # horizontal, lens -> bottle centre: robotd's dist_mm
    bearing_deg: float  # + = left, from the axle origin (mount yaw included)
    dist_mm: float | None  # axle origin -> bottle centre
    dist_src: str  # "base" | "height" | "width" | "floor" | "stand_height" | "stand_width" | "none"
    clipped: str | None = None  # "left" | "right" | "both": box touches that frame edge (bearing biased inward)


def locate_box(cx_norm: float, cy_norm: float, w_norm: float, h_norm: float,
               cam: "CameraConfig", bottle: "BottleConfig",
               frame_size: tuple[int, int] | None = None) -> BottleFix:
    """Box (normalised, oriented image) -> BottleFix. frame_size = (w, h) px of the
    oriented frame (default: output_size, oriented)."""
    w, h = frame_size if frame_size is not None else oriented_size(cam)
    fx, fy, ccx, ccy = intrinsics(cam, w, h)
    u = cx_norm * w
    top, bottom = (cy_norm - h_norm / 2), (cy_norm + h_norm / 2)
    left, right = (cx_norm - w_norm / 2), (cx_norm + w_norm / 2)
    C = (cam.x_mm, cam.y_mm, cam.z_mm)
    zb = getattr(bottle, "stand_height_mm", 0.0)
    with_stand = box_has_stand(u, top, bottom, cam, bottle, w, h)
    radius = bottle.diameter_mm / 2
    if with_stand:
        radius = max(radius, getattr(bottle, "stand_radius_mm", 0.0) or radius)

    def plus_radius(px: float, py: float) -> tuple[float, float]:
        # front surface point -> bottle centre: one radius further from the camera
        dx, dy = px - C[0], py - C[1]
        n = math.hypot(dx, dy)
        if n > 1e-6:
            px, py = px + radius * dx / n, py + radius * dy / n
        return px, py

    p, src = None, "none"
    if with_stand:
        p, src = _stand_range(u, cy_norm, top, bottom, left, right, w_norm, h_norm, cam, bottle, w, h,
                              plus_radius, 2 * radius)
    # 1. base plane z = zb (floor or stand top), below the camera only
    if p is None and not with_stand and bottom < 1 - EDGE_MARGIN and C[2] - zb > 0:
        d = pixel_ray(u, bottom * h, cam, w, h)
        depression = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
        if depression >= MIN_PLANE_ANGLE_DEG:
            t = (zb - C[2]) / d[2]
            p, src = plus_radius(C[0] + t * d[0], C[1] + t * d[1]), "base"
    # 2. apparent height (whole bottle in the frame)
    h_px = h_norm * h
    if p is None and not with_stand and top > EDGE_MARGIN and bottom < 1 - EDGE_MARGIN and h_px >= MIN_BOX_PX and bottle.height_mm > 0:
        depth = fy * bottle.height_mm / h_px
        xc, yc = (u - ccx) / fx, (cy_norm * h - ccy) / fy
        d = _cam_to_robot(xc * depth, yc * depth, depth, cam)
        p, src = plus_radius(C[0] + d[0], C[1] + d[1]), "height"
    # 3. apparent width (both sides in the frame): range to the bottle's axis
    w_px = w_norm * w
    if p is None and not with_stand and left > EDGE_MARGIN and right < 1 - EDGE_MARGIN and w_px >= MIN_BOX_PX and bottle.diameter_mm > 0:
        xc, yc = (u - ccx) / fx, (cy_norm * h - ccy) / fy
        cos2 = 1.0 / (1.0 + xc * xc)  # cos^2 of the angle off the optical axis
        depth = fx * bottle.diameter_mm / (w_px * cos2) * math.sqrt(cos2)  # along the optical axis
        d = _cam_to_robot(xc * depth, yc * depth, depth, cam)
        p, src = (C[0] + d[0], C[1] + d[1]), "width"

    clip_l, clip_r = left <= EDGE_MARGIN, right >= 1 - EDGE_MARGIN
    clipped = "both" if clip_l and clip_r else "left" if clip_l else "right" if clip_r else None
    yaw = cam.yaw_deg
    if p is None:
        d = pixel_ray(u, cy_norm * h, cam, w, h)
        b_robot = _bearing(d[0], d[1]) + cam.bearing_offset_deg
        return BottleFix(round(b_robot - yaw, 2), None, round(b_robot, 2), None, src, clipped)
    # trim: turn the camera -> bottle vector by bearing_offset_deg about the lens
    vx, vy = p[0] - C[0], p[1] - C[1]
    if cam.bearing_offset_deg:
        q = math.radians(cam.bearing_offset_deg)
        vx, vy = vx * math.cos(q) - vy * math.sin(q), vx * math.sin(q) + vy * math.cos(q)
    px, py = C[0] + vx, C[1] + vy
    return BottleFix(
        cam_bearing_deg=round(_bearing(vx, vy) - yaw, 2),
        cam_dist_mm=round(math.hypot(vx, vy), 1),
        bearing_deg=round(_bearing(px, py), 2),
        dist_mm=round(math.hypot(px, py), 1),
        dist_src=src,
        clipped=clipped,
    )


def _tan_elev(u: float, v: float, cam: "CameraConfig", w: int, h: int) -> float:
    """tan of the elevation (+ = above the horizon) of the ray through pixel (u, v)."""
    d = pixel_ray(u, v, cam, w, h)
    return d[2] / max(math.hypot(d[0], d[1]), 1e-9)


def box_has_stand(u: float, top: float, bottom: float, cam: "CameraConfig", bottle: "BottleConfig",
                  w: int, h: int) -> bool:
    """True when the box (top/bottom normalised, column u px) covers the stand + bottle,
    False when it is the bottle alone or there is no stand (module doc)."""
    zb = getattr(bottle, "stand_height_mm", 0.0)
    if zb <= 0 or bottom >= 1 - EDGE_MARGIN:
        return False
    zc = cam.z_mm
    tb = _tan_elev(u, bottom * h, cam, w, h)
    if top > EDGE_MARGIN and bottle.height_mm > 0:
        span = _tan_elev(u, top * h, cam, w, h) - tb
        if span > 1e-6:
            miss = []
            for z_bot in (zb, 0.0):  # bottle alone, stand + bottle
                d = (zb + bottle.height_mm - z_bot) / span  # range that fits the box's span
                miss.append(abs(tb - (z_bot - zc) / d))  # where that guess puts the box bottom vs seen
            # a low stand (below the lens) shifts the bottom by about a pitch error only: keep the
            # bottle-alone reading unless the stand guess fits clearly better
            return miss[0] - miss[1] > STAND_FIT_MARGIN
    # top cut off: a stand top at or above the lens never shows below the horizon
    return zb >= zc and tb < 0


def _stand_range(u, cy_norm, top, bottom, left, right, w_norm, h_norm, cam, bottle, w, h, plus_radius, stand_d):
    """Box = stand + bottle: (point, src) from the floor plane, the whole height or the
    stand's width, first usable; (None, "none") if none is."""
    fx, fy, ccx, ccy = intrinsics(cam, w, h)
    C = (cam.x_mm, cam.y_mm, cam.z_mm)
    d = pixel_ray(u, bottom * h, cam, w, h)
    depression = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
    if depression >= MIN_PLANE_ANGLE_DEG:
        t = -C[2] / d[2]
        return plus_radius(C[0] + t * d[0], C[1] + t * d[1]), "floor"
    xc, yc = (u - ccx) / fx, (cy_norm * h - ccy) / fy
    h_px, w_px = h_norm * h, w_norm * w
    total = bottle.stand_height_mm + bottle.height_mm
    if top > EDGE_MARGIN and h_px >= MIN_BOX_PX:
        depth = fy * total / h_px
        v = _cam_to_robot(xc * depth, yc * depth, depth, cam)
        return plus_radius(C[0] + v[0], C[1] + v[1]), "stand_height"
    if left > EDGE_MARGIN and right < 1 - EDGE_MARGIN and w_px >= MIN_BOX_PX and stand_d > 0:
        cos2 = 1.0 / (1.0 + xc * xc)
        depth = fx * stand_d / (w_px * cos2) * math.sqrt(cos2)
        v = _cam_to_robot(xc * depth, yc * depth, depth, cam)
        return (C[0] + v[0], C[1] + v[1]), "stand_width"
    return None, "none"


def bearing_from_box(cx_norm: float, cy_norm: float, w_norm: float, h_norm: float,
                     cam: "CameraConfig", bottle: "BottleConfig",
                     frame_size: tuple[int, int] | None = None) -> tuple[float, float | None]:
    """Box -> (bearing_deg + = left, dist_mm or None), both from the AXLE origin
    (locate_box's axle frame; robotd wants the camera frame, see BottleFix)."""
    f = locate_box(cx_norm, cy_norm, w_norm, h_norm, cam, bottle, frame_size)
    return f.bearing_deg, f.dist_mm


def crop_roi(frame: "np.ndarray", roi: tuple[float, float, float, float] | None) -> tuple["np.ndarray", tuple[int, int]]:
    """Crop to roi = (x, y, w, h) fractions of the frame. -> (view, (x0, y0) px offset).
    None or an empty crop gives the whole frame."""
    if roi is None:
        return frame, (0, 0)
    fh, fw = frame.shape[:2]
    x0, y0 = int(round(roi[0] * fw)), int(round(roi[1] * fh))
    x1, y1 = min(fw, int(round((roi[0] + roi[2]) * fw))), min(fh, int(round((roi[1] + roi[3]) * fh)))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return frame, (0, 0)
    return frame[y0:y1, x0:x1], (x0, y0)
