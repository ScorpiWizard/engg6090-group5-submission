import dataclasses
import math

import numpy as np
import pytest

from g5vision.bottle import BottleConfig
from g5vision.config import CameraConfig
from g5vision.geometry import bearing_from_box, crop_roi, intrinsics, orient, pixel_ray

AT_AXLE = CameraConfig(x_mm=0.0, y_mm=0.0, z_mm=120.0)  # camera on the axle origin, level
B = BottleConfig()
HALF_HFOV = 33.0


def test_orient_noop_returns_same_array():
    f = np.zeros((180, 320, 3), np.uint8)
    assert orient(f, CameraConfig()) is f


def test_orient_rotate_and_flip():
    f = np.zeros((180, 320, 3), np.uint8)
    f[0, 0] = 255  # top-left
    r = orient(f, CameraConfig(rotate=90))
    assert r.shape == (320, 180, 3) and r[0, -1, 0] == 255  # clockwise: top-left -> top-right
    r = orient(f, CameraConfig(rotate=180))
    assert r[-1, -1, 0] == 255
    r = orient(f, CameraConfig(rotate=270))
    assert r[-1, 0, 0] == 255
    assert orient(f, CameraConfig(flip_h=True))[0, -1, 0] == 255
    assert orient(f, CameraConfig(flip_v=True))[-1, 0, 0] == 255
    assert orient(f, CameraConfig(flip_h=True, flip_v=True))[-1, -1, 0] == 255
    assert orient(f, CameraConfig(rotate=180, flip_h=True))[-1, 0, 0] == 255  # rotate, then flip


def test_intrinsics_from_fov_and_scaling():
    fx, fy, cx, cy = intrinsics(CameraConfig())
    assert fx == pytest.approx(160 / math.tan(math.radians(33)))
    assert (cx, cy) == (160, 90)
    fx2, _, cx2, _ = intrinsics(CameraConfig(), 640, 360)
    assert fx2 == pytest.approx(2 * fx) and cx2 == 320
    # rotate 90: portrait frame, axes swap
    fxr, fyr, cxr, cyr = intrinsics(CameraConfig(rotate=90, cx=150.0, cy=80.0))
    assert (fxr, fyr) == pytest.approx((fy, fx)) and (cxr, cyr) == pytest.approx((180 - 80, 150))
    _, _, cxf, _ = intrinsics(CameraConfig(cx=150.0, flip_h=True))
    assert cxf == pytest.approx(170)


def test_centred_box_is_straight_ahead():
    b, d = bearing_from_box(0.5, 0.5, 0.1, 0.4, AT_AXLE, B)
    assert b == pytest.approx(0.0, abs=0.01) and d is not None and d > 0


def test_left_edge_is_plus_half_hfov():
    # box cut off at top and bottom: no distance, bearing = camera angle
    b, d = bearing_from_box(0.0, 0.5, 0.05, 1.0, AT_AXLE, B)
    assert d is None and b == pytest.approx(HALF_HFOV, abs=0.1)
    b, _ = bearing_from_box(1.0, 0.5, 0.05, 1.0, AT_AXLE, B)
    assert b == pytest.approx(-HALF_HFOV, abs=0.1)


def test_mount_yaw_and_offset_shift_bearing():
    cam = dataclasses.replace(AT_AXLE, yaw_deg=10.0)
    b, _ = bearing_from_box(0.5, 0.5, 0.05, 1.0, cam, B)
    assert b == pytest.approx(10.0, abs=0.01)
    b, _ = bearing_from_box(0.5, 0.5, 0.05, 1.0, dataclasses.replace(cam, bearing_offset_deg=-2.0), B)
    assert b == pytest.approx(8.0, abs=0.01)


def test_flip_mirrors_bearing():
    """A blob left of centre in the raw frame reads left; flipped, it reads right."""
    raw = np.zeros((180, 320, 3), np.uint8)
    raw[60:120, 60:80] = 255
    for cam, sign in ((AT_AXLE, 1), (dataclasses.replace(AT_AXLE, flip_h=True), -1)):
        f = orient(raw, cam)
        xs = np.nonzero(f[:, :, 0].any(axis=0))[0]
        cxn = (xs.min() + xs.max() + 1) / 2 / f.shape[1]
        b, _ = bearing_from_box(cxn, 0.5, 0.06, 1.0, cam, B)
        assert sign * b > 15


def test_ground_plane_distance():
    # camera 120 mm up, pitched 20 deg down; bottle 400 mm ahead: its base row
    cam = CameraConfig(x_mm=0.0, y_mm=0.0, z_mm=120.0, pitch_deg=-20.0)
    fx, fy, cx, cy = intrinsics(cam)
    depression = math.degrees(math.atan2(120, 400))
    v = cy + fy * math.tan(math.radians(depression - 20))  # pixel row of the bottle's front base
    bottom = v / 180
    b, d = bearing_from_box(0.5, bottom - 0.1, 0.08, 0.2, cam, B)
    assert b == pytest.approx(0.0, abs=0.05)
    assert d == pytest.approx(400 + B.diameter_mm / 2, rel=0.01)


def test_apparent_height_distance_when_level():
    # level camera at mid-bottle height: the box is centred, ground ray too shallow -> height
    cam = CameraConfig(x_mm=0.0, y_mm=0.0, z_mm=100.0)
    fx, fy, cx, cy = intrinsics(cam)
    depth = 800.0
    h_px = fy * B.height_mm / depth
    b, d = bearing_from_box(0.5, 0.5, 0.05, h_px / 180, cam, B)
    assert d == pytest.approx(depth + B.diameter_mm / 2, rel=0.01)


def test_camera_offset_changes_axle_bearing():
    cam = CameraConfig(x_mm=80.0, y_mm=100.0, z_mm=100.0)
    fx, fy, *_ = intrinsics(cam)
    h_norm = fy * B.height_mm / 500.0 / 180  # 500 mm in front of the camera
    b, d = bearing_from_box(0.5, 0.5, 0.05, h_norm, cam, B)
    # bottle straight ahead of a camera 80 mm right of centre: from the axle it is to the right
    assert b < 0 and b == pytest.approx(-math.degrees(math.atan2(80, 100 + 500 + B.diameter_mm / 2)), abs=0.3)


def test_pixel_ray_pitch_up_points_up():
    cam = CameraConfig(pitch_deg=10.0)
    d = pixel_ray(160, 90, cam, 320, 180)
    assert d[2] > 0 and math.degrees(math.atan2(d[2], d[1])) == pytest.approx(10.0)


def test_crop_roi():
    f = np.zeros((180, 320, 3), np.uint8)
    v, off = crop_roi(f, (0.25, 0.5, 0.5, 0.5))
    assert v.shape == (90, 160, 3) and off == (80, 90)
    assert crop_roi(f, None)[0] is f
