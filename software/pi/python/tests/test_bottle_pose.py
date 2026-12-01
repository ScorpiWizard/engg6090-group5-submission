"""Bottle position from a box on the real camera pose (robot.toml [camera]):
raised bottles (stand_height_mm), the close-up width range, and the robotd
contract (camera-frame bearing + range that g5-run converts to the axle)."""

import dataclasses
import math

import pytest

from g5vision.bottle import BottleConfig, BottleResult
from g5vision.config import CameraConfig
from g5vision.geometry import intrinsics, locate_box

# robot.toml [camera] 2026-11-25: lens 80 mm right, 102 ahead, 112 up, level, yaw +2, crop-mode fx 369.6
CAM = CameraConfig(x_mm=80.0, y_mm=102.0, z_mm=112.0, yaw_deg=2.0, fov_h_deg=46.8, fov_v_deg=27.4,
                   fx=369.6, fy=369.6, cx=160.0, cy=90.0, width=320, height=180)
W, H = 320, 180


def project(cam, bx, by, zb, height, r):
    """Exact-ish box (cx, cy, w, h normalised) of an upright cylinder, centre (bx, by) in the
    robot frame, base at z = zb. Pitch/roll 0. None if the box leaves the frame."""
    fx, fy, cx0, cy0 = intrinsics(cam, W, H)
    q = math.radians(cam.yaw_deg)
    dx, dy = bx - cam.x_mm, by - cam.y_mm
    s = dx * math.cos(q) + dy * math.sin(q)  # right of the optical axis
    f = -dx * math.sin(q) + dy * math.cos(q)  # along it
    rho, a = math.hypot(s, f), math.atan2(s, f)
    beta = math.asin(r / rho)
    ul, ur = cx0 + fx * math.tan(a - beta), cx0 + fx * math.tan(a + beta)
    vs = [cy0 + fy * (cam.z_mm - z) / ((rho + k * r) * math.cos(a)) for z in (zb, zb + height) for k in (-1, 1)]
    v0, v1 = min(vs), max(vs)
    v0, v1 = max(v0, 0.0), min(v1, float(H))  # the frame cuts the box
    ul, ur = max(ul, 0.0), min(ur, float(W))
    return ((ul + ur) / 2 / W, (v0 + v1) / 2 / H, (ur - ul) / W, (v1 - v0) / H)


def robotd_axle_bearing(cam, cam_b, dist):
    """pi/rust/crates/g5-run/src/geom.rs camera_to_axle_bearing(.., BottleRange::Camera(dist))."""
    b = math.radians(cam_b + cam.yaw_deg)
    x, y = cam.x_mm - dist * math.sin(b), cam.y_mm + dist * math.cos(b)
    return math.degrees(math.atan2(-x, y))


BOTTLE = BottleConfig(height_mm=204.0, diameter_mm=63.0)


@pytest.mark.parametrize("stand,by", [(0.0, 620.0), (0.0, 750.0), (50.0, 420.0)])
def test_base_plane_uses_the_stand_height(stand, by):
    """Base row visible and >= 8 deg below the horizon: floor up to ~800 mm out,
    a 50 mm stand from ~300 to ~540 (axle y; the floor base enters the frame at ~600) (camera 112 up, level, 27.4 deg tall frame)."""
    bottle = dataclasses.replace(BOTTLE, stand_height_mm=stand)
    bx = 0.0
    box = project(CAM, bx, by, stand, bottle.height_mm, bottle.diameter_mm / 2)
    fx = locate_box(*box, CAM, bottle, (W, H))
    assert fx.dist_src == "base"
    assert fx.dist_mm == pytest.approx(math.hypot(bx, by), abs=6)
    assert fx.bearing_deg == pytest.approx(0.0, abs=0.5)


def test_raised_bottle_with_floor_assumption_reads_far_too_far():
    """The old bug: a bottle on a 50 mm stand, floor plane assumed -> ~1.8x the range."""
    box = project(CAM, 0.0, 420.0, 50.0, BOTTLE.height_mm, BOTTLE.diameter_mm / 2)
    wrong = locate_box(*box, CAM, BOTTLE, (W, H))  # stand_height_mm 0
    right = locate_box(*box, CAM, dataclasses.replace(BOTTLE, stand_height_mm=50.0), (W, H))
    assert wrong.dist_mm > 1.5 * right.dist_mm


@pytest.mark.parametrize("stand", [100.0, 150.0, 200.0])
@pytest.mark.parametrize("by", [350.0, 470.0, 600.0])
def test_stand_near_or_above_the_camera_falls_back_to_width(stand, by):
    bottle = dataclasses.replace(BOTTLE, stand_height_mm=stand)
    bx = 20.0
    box = project(CAM, bx, by, stand, bottle.height_mm, bottle.diameter_mm / 2)
    fx = locate_box(*box, CAM, bottle, (W, H))
    assert fx.dist_src in ("width", "height")
    assert fx.dist_mm == pytest.approx(math.hypot(bx, by), rel=0.03)
    assert fx.bearing_deg == pytest.approx(math.degrees(math.atan2(-bx, by)), abs=0.5)


@pytest.mark.parametrize("bx", [20.0, 80.0, 140.0])
def test_width_range_off_axis(bx):
    """Close up (bottle top and bottom out of the frame): the width gives the range, also
    off the optical axis (cos^2 term)."""
    bottle = dataclasses.replace(BOTTLE, stand_height_mm=0.0)
    by = 400.0
    box = project(CAM, bx, by, 0.0, 400.0, bottle.diameter_mm / 2)  # 400 tall: cut top and bottom
    fx = locate_box(*box, CAM, bottle, (W, H))
    assert fx.dist_src == "width" and fx.clipped is None
    assert fx.dist_mm == pytest.approx(math.hypot(bx, by), rel=0.02)


@pytest.mark.parametrize("bx,by,stand", [(0.0, 470.0, 0.0), (30.0, 420.0, 50.0), (-25.0, 550.0, 150.0),
                                          (40.0, 700.0, 200.0), (60.0, 330.0, 100.0)])
def test_robotd_contract_camera_frame(bx, by, stand):
    """bearing_deg/dist_mm on the line are camera frame: g5-run's own conversion (with
    [camera] x/y/yaw) must land on the true axle bearing. Before this fix vision sent the
    axle bearing and g5-run converted it a second time (~7 deg off at 400 mm)."""
    bottle = dataclasses.replace(BOTTLE, stand_height_mm=stand)
    box = project(CAM, bx, by, stand, bottle.height_mm, bottle.diameter_mm / 2)
    fx = locate_box(*box, CAM, bottle, (W, H))
    truth = math.degrees(math.atan2(-bx, by))
    assert fx.cam_dist_mm is not None
    assert robotd_axle_bearing(CAM, fx.cam_bearing_deg, fx.cam_dist_mm) == pytest.approx(truth, abs=0.5)
    assert fx.bearing_deg == pytest.approx(truth, abs=0.5)
    # the old line (axle bearing fed to g5-run as a camera bearing) is far off
    old = robotd_axle_bearing(CAM, fx.bearing_deg, fx.dist_mm)
    assert abs(old - truth) > 3.0


def test_no_range_gives_ray_bearings_without_yaw_in_camera_frame():
    cam = dataclasses.replace(CAM, yaw_deg=5.0)
    fx = locate_box(0.5, 0.5, 0.0, 1.0, cam, BOTTLE, (W, H))  # zero width, full height: no range
    assert fx.cam_dist_mm is None and fx.dist_src == "none"
    assert fx.cam_bearing_deg == pytest.approx(0.0, abs=0.01) and fx.bearing_deg == pytest.approx(5.0, abs=0.01)


def test_clipped_box_is_flagged():
    fx = locate_box(0.05, 0.5, 0.1, 0.5, CAM, BOTTLE, (W, H))
    assert fx.clipped == "left"


def test_bottle_finder_fills_both_frames():
    import numpy as np

    from g5vision.detector_client import BottleFinder

    class Det:
        found, cx, cy, w, h, conf = True, 0.4, 0.5, 0.2, 1.0, 0.9  # cut top + bottom

    class FakeClient:
        healthy = True

        def start(self):
            return self

        def submit(self, frame):
            pass

        def latest(self):
            return Det(), 0.0

        def close(self):
            pass

    bf = BottleFinder(CAM, BOTTLE, None, FakeClient())
    r = bf.find(np.zeros((H, W, 3), np.uint8))
    assert isinstance(r, BottleResult) and r.found and r.source == "ai"
    assert r.dist_src == "width" and r.dist_mm is not None and r.axle_dist_mm is not None
    assert r.bearing_deg == pytest.approx(r.axle_bearing_deg, abs=30) and r.bearing_deg != r.axle_bearing_deg
    assert robotd_axle_bearing(CAM, r.bearing_deg, r.dist_mm) == pytest.approx(r.axle_bearing_deg, abs=0.3)


def test_send_bottle_adds_info_fields():
    from g5vision.client import StdoutSink

    sent = []
    s = StdoutSink()
    s.send = lambda m: sent.append(m) or True
    s.send_bottle(True, 0.4, 0.5, 0.2, 0.6, 0.9, bearing_deg=8.123, source="ai", dist_mm=300.04,
                  axle_bearing_deg=-1.5, axle_dist_mm=420.0, dist_src="width", clipped=None)
    m = sent[-1]
    assert m["bearing_deg"] == 8.12 and m["dist_mm"] == 300.0 and m["axle_bearing_deg"] == -1.5
    assert m["axle_dist_mm"] == 420.0 and m["dist_src"] == "width" and "clipped" not in m


def test_stand_height_from_robot_toml():
    from g5vision.config import config_from_dict

    cfg = config_from_dict({"bottle": {"stand_height_mm": 120, "radius_mm": 16.25}})
    assert cfg.bottle.stand_height_mm == 120.0 and cfg.bottle.diameter_mm == 32.5
    assert config_from_dict({}).bottle.stand_height_mm == 0.0


def test_stand_mm_flag_overrides_config(capsys, tmp_path):
    import json

    import cv2
    import numpy as np

    from g5vision.__main__ import main

    img = np.full((180, 320, 3), 60, np.uint8)
    img[30:150, 140:170] = (200, 120, 20)  # a 200 mm bottle on a 50 mm stand ~400 mm out (default camera 150 up)
    f = tmp_path / "b.png"
    cv2.imwrite(str(f), img)
    cfg = tmp_path / "c.toml"
    cfg.write_text('[vision]\ndetector_url = ""\n')
    outs = []
    for extra in ([], ["--stand-mm", "50"]):
        assert main(["--source", f"file:{f}", "--once", "--config", str(cfg), *extra]) == 0
        outs.append(json.loads(capsys.readouterr().out)["bottle"])
    assert outs[0]["dist_src"] == outs[1]["dist_src"] == "base"
    assert outs[1]["axle_dist_mm"] < outs[0]["axle_dist_mm"]


# --- raised bottle: the box covers the stand too (2026-11-26 robot, Lysol canister 213 mm + ~100 mm cylinder) ---

STAND = BottleConfig(height_mm=100.0, diameter_mm=40.0, stand_height_mm=213.0, stand_radius_mm=52.0)


def union(a, b):
    """Box (cx, cy, w, h normalised) around two boxes."""
    l0, r0, t0, b0 = a[0] - a[2] / 2, a[0] + a[2] / 2, a[1] - a[3] / 2, a[1] + a[3] / 2
    l1, r1, t1, b1 = b[0] - b[2] / 2, b[0] + b[2] / 2, b[1] - b[3] / 2, b[1] + b[3] / 2
    l, r, t, bt = min(l0, l1), max(r0, r1), min(t0, t1), max(b0, b1)
    return ((l + r) / 2, (t + bt) / 2, r - l, bt - t)


def stand_box(bx, by, cfg=STAND):
    stand = project(CAM, bx, by, 0.0, cfg.stand_height_mm, cfg.stand_radius_mm)
    top = project(CAM, bx, by, cfg.stand_height_mm, cfg.height_mm, cfg.diameter_mm / 2)
    return union(stand, top)


def test_robot_numbers_2026_11_26_box_with_stand_reads_about_one_metre():
    """The live box (h 0.62, bottom below the horizon) read 352 mm as the 100 mm bottle alone;
    as stand + bottle it is ~1 m (the team eyeballed 1 m; the box bottom on the floor plane says
    ~1.0 m from the lens to the canister face too). Bearing stays near straight ahead."""
    fx = locate_box(0.418, 0.42, 0.098, 0.62, CAM, STAND, (W, H))
    assert fx.dist_src == "stand_height"
    assert fx.cam_dist_mm == pytest.approx(1000.0, rel=0.15)
    # robotd's axle bearing from the camera-frame values: ~0 for a target straight ahead
    assert abs(robotd_axle_bearing(CAM, fx.cam_bearing_deg, fx.cam_dist_mm)) < 3.0
    assert fx.bearing_deg == pytest.approx(robotd_axle_bearing(CAM, fx.cam_bearing_deg, fx.cam_dist_mm), abs=0.05)
    # the old read (bottle alone) is ~3x short and swings the axle bearing ~7 deg right
    old = locate_box(0.418, 0.42, 0.098, 0.62, CAM, dataclasses.replace(STAND, stand_height_mm=0.0), (W, H))
    assert old.cam_dist_mm < 0.45 * fx.cam_dist_mm


@pytest.mark.parametrize("bx", [-60.0, 0.0, 60.0])
@pytest.mark.parametrize("by", [650.0, 900.0, 1100.0, 1400.0, 1800.0])
def test_box_with_stand_ranges_right(bx, by):
    fx = locate_box(*stand_box(bx, by), CAM, STAND, (W, H))
    assert fx.dist_src in ("floor", "stand_height", "stand_width")
    assert fx.dist_mm == pytest.approx(math.hypot(bx, by), rel=0.06)
    assert fx.bearing_deg == pytest.approx(math.degrees(math.atan2(-bx, by)), abs=0.6)


@pytest.mark.parametrize("by", [450.0, 700.0, 1000.0, 1500.0])
def test_bottle_alone_on_a_high_stand_is_not_read_as_stand(by):
    box = project(CAM, 0.0, by, STAND.stand_height_mm, STAND.height_mm, STAND.diameter_mm / 2)
    fx = locate_box(*box, CAM, STAND, (W, H))
    assert fx.dist_src in ("height", "width")
    assert fx.dist_mm == pytest.approx(by, rel=0.05)


@pytest.mark.parametrize("by", [500.0, 800.0, 1000.0])
def test_low_stand_bottle_alone_keeps_the_stand_top_plane(by):
    """50 mm stand (well below the lens): the two guesses differ by less than a pitch error, so
    a bottle-alone box keeps the old reading (base plane = stand top)."""
    cfg = BottleConfig(height_mm=204.0, diameter_mm=63.0, stand_height_mm=50.0, stand_radius_mm=60.0)
    box = project(CAM, 0.0, by, 50.0, cfg.height_mm, cfg.diameter_mm / 2)
    fx = locate_box(*box, CAM, cfg, (W, H))
    assert fx.dist_src in ("base", "height", "width")
    assert fx.dist_mm == pytest.approx(by, rel=0.05)


def test_stand_radius_from_robot_toml():
    from g5vision.config import config_from_dict
    assert config_from_dict({"bottle": {"stand_radius_mm": 52}}).bottle.stand_radius_mm == 52.0
