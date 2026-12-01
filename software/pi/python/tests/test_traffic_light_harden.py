"""Hardening of the traffic-light detector (2026-11-27): per-frame conf from blob
quality, edge / box-shape / hue rejections seen in that day's real frames, and the
publisher's raw per-frame fields. Frames are 320x180 like the Pi's."""

import json

import cv2
import numpy as np
import pytest

from g5vision.client import StdoutSink
from g5vision.config import load_config
from g5vision.traffic_light import LightConfig, detect_light

W, H = 320, 180


def hsv_bgr(h, s, v):
    return tuple(int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


def scene(bg=(200, 200, 200)):
    """Light grey room (white foam walls) with a little sensor noise."""
    img = np.full((H, W, 3), bg, np.uint8)
    noise = np.random.default_rng(1).integers(0, 6, img.shape, dtype=np.uint8)
    return cv2.add(img, noise)


def disc(img, hue, center=(160, 70), r=28, s=230, v=250, core=True):
    """r=28: min_area_frac 0.02 needs r >= 19 at 320x180; the real lamp at the wait is r ~30-45."""
    cv2.circle(img, center, r, hsv_bgr(hue, s, v), -1, lineType=cv2.LINE_AA)
    if core:
        cv2.circle(img, center, max(2, r // 3), (235, 235, 255), -1, lineType=cv2.LINE_AA)
    return img


@pytest.mark.parametrize("hue,state", [(2, "red"), (175, "red"), (60, "green"), (75, "green")])
def test_lit_lamp_detected_with_good_conf(hue, state):
    r = detect_light(disc(scene(), hue))
    assert r.state == state and r.conf >= 0.6, r


@pytest.mark.parametrize("hue", [20, 30])  # amber / orange lamp, yellow
def test_amber_and_yellow_are_none(hue):
    assert detect_light(disc(scene(), hue)).state == "none"


def test_lime_lamp_is_green():
    """215715 / 225546 / 230142: the real lamp's green reads lime, hue 35-41, S ~250, V ~205,
    ~70 px wide (first taken for a yellow-green ball)."""
    img = disc(scene(), 37, center=(70, 60), r=34, s=250, v=205, core=False)
    assert detect_light(img).state == "green"


def test_small_yellow_green_ball_is_none():
    """A small yellow-green ball (hue 33-40) is below min_area_frac."""
    assert detect_light(disc(scene(), 36, center=(70, 60), r=12, s=250, v=205, core=False)).state == "none"


def test_violet_lamp_is_red():
    """The real lamp's red reads blue-violet on this camera: H 117-126, S 70-103, V 254, white core."""
    r = detect_light(disc(scene(), 122, center=(80, 80), r=32, s=90, v=254))
    assert r.state == "red" and r.conf > 0.3, r


def test_lamp_merged_with_lit_rim_still_red():
    """225546 ts 324-325: the violet lamp joined a thin violet-lit strip of its hole rim
    (circularity 0.5): the red split recovers the round lamp."""
    img = disc(scene(), 122, center=(80, 80), r=30, s=90, v=254)
    cv2.rectangle(img, (46, 40), (49, 160), hsv_bgr(122, 90, 254), -1)
    assert detect_light(img, LightConfig(split_ksize=0)).state == "none"
    assert detect_light(img).state == "red"


def test_green_lamp_merged_with_lit_rim_is_split():
    """234811-auto (2026-11-27): close up, the lit hole rim merges with the lime lamp (circ 0.23):
    green is split like red now, so the lamp is still found. A lone strip alone stays none."""
    img = disc(scene(), 38, center=(80, 80), r=30, s=250, v=230)
    cv2.rectangle(img, (46, 40), (49, 160), hsv_bgr(38, 250, 230), -1)
    assert detect_light(disc(scene(), 38, center=(80, 80), r=30, s=250, v=230)).state == "green"
    assert detect_light(img).state == "green"
    strip = scene()
    cv2.rectangle(strip, (46, 40), (49, 160), hsv_bgr(38, 250, 230), -1)
    assert detect_light(strip).state == "none"


def test_teal_label_is_none():
    """191345-manual: teal bin label / glare at hue 87-90 was read as green."""
    assert detect_light(disc(scene(), 88, s=185, v=230)).state == "none"


def test_white_blob_is_none():
    assert detect_light(disc(scene((60, 60, 60)), 0, s=20, v=255)).state == "none"


@pytest.mark.parametrize("center", [(15, 70), (304, 70), (160, 15)])  # r=28: cut by left/right/top
def test_round_lamp_cut_by_side_edge_kept(center):
    """230142-auto: the lamp hole is at the left frame edge; a disc cut by a side/top edge
    whose visible part fits a circle is kept. edge_fit_iou=0 restores drop-all."""
    img = disc(scene(), 60, center=center)
    assert detect_light(img).state == "green"
    assert detect_light(img, LightConfig(edge_fit_iou=0)).state == "none"


@pytest.mark.parametrize("center", [(160, 165), (15, 15), (305, 165)])  # bottom, corners
def test_bottom_and_corner_blobs_rejected(center):
    img = disc(scene(), 60, center=center)
    assert detect_light(img).state == "none"
    assert detect_light(img, LightConfig(reject_edge=False)).state == "green"


def test_non_round_edge_blob_rejected():
    """A green field cut by the left edge (glare, tape) does not fit a circle."""
    img = scene()
    pts = np.array([[0, 40], [70, 40], [110, 120], [0, 130]], np.int32)
    cv2.fillPoly(img, [pts], hsv_bgr(60, 230, 250))
    assert detect_light(img).state == "none"


def test_edge_is_the_roi_edge_too():
    """_light() crops to the ROI before detect_light, so a lamp cut by the ROI border is rejected."""
    img = disc(scene(), 2, center=(160, 70))
    assert detect_light(img[:80]).state == "none"  # cut by the ROI bottom
    assert detect_light(img[:120]).state == "red"


def test_too_big_rejected():
    img = disc(scene(), 60, center=(160, 90), r=80)  # ~35 % of the frame
    assert detect_light(img, LightConfig(reject_edge=False)).state == "none"


def test_box_shaped_blob_rejected():
    img = scene()
    cv2.rectangle(img, (120, 40), (170, 90), hsv_bgr(60, 230, 250), -1)
    assert detect_light(img).state == "none"
    assert detect_light(img, LightConfig(max_extent=1.0)).state == "green"


def test_dim_lamp_is_none():
    img = disc(scene((40, 40, 40)), 2, v=140, core=False)
    assert detect_light(img).state == "none"


def test_noise_frame_is_none():
    img = np.random.default_rng(3).integers(0, 256, (H, W, 3), dtype=np.uint8)
    assert detect_light(img).state == "none"


def test_conf_tracks_blob_quality():
    """Same hue: a small, barely-bright, less saturated blob scores lower than a big lit lamp."""
    good = detect_light(disc(scene((40, 40, 40)), 60, r=30, s=230, v=252))
    weak = detect_light(disc(scene((40, 40, 40)), 60, r=22, s=80, v=168, core=False))
    assert good.state == weak.state == "green"
    assert good.conf >= 0.8 and 0.2 <= weak.conf <= 0.6, (good, weak)


def test_stdout_line_has_raw_fields(capsys):
    s = StdoutSink()
    s.send_light("none", 0.0, "red", 0.734, (1, 2, 3, 4))
    s.send_light("red", 0.5)
    a, b = [json.loads(x) for x in capsys.readouterr().out.strip().splitlines()]
    assert (a["state"], a["raw_state"], a["raw_conf"], a["raw_bbox"]) == ("none", "red", 0.734, [1, 2, 3, 4])
    assert "raw_state" not in b


def test_new_keys_from_toml(tmp_path):
    p = tmp_path / "robot.toml"
    p.write_text("[camera.light]\nmax_extent = 0.9\nreject_edge = false\nedge_margin_px = 2\n"
                 "debounce_n = 1\ndebounce_m = 1\ngreen_hues = [45, 85]\n")
    c = load_config(p).light
    assert (c.max_extent, c.reject_edge, c.edge_margin_px, c.debounce_n, c.debounce_m) == (0.9, False, 2, 1, 1)
    assert c.green_hues == ((45, 85),)


def test_repo_config_matches_detector_defaults():
    """config/robot.toml [camera.light] equals the LightConfig defaults (parity), and the
    2026-11-27 real-lamp values are in."""
    from pathlib import Path

    cfg = load_config(Path(__file__).resolve().parents[3] / "config" / "robot.toml")
    assert cfg.light == LightConfig()
    c = cfg.light
    assert c.green_hues == ((20, 85),) and c.green_core_hues == ((33, 85),) and (110, 135) in c.red_hues and c.reject_edge
    assert (c.min_area_frac, c.min_circularity, c.s_min, c.blob_mean_v_min) == (0.02, 0.60, 60, 150.0)
    assert cfg.light_roi is not None  # whole width, y 0-150


def test_close_green_lamp_overexposed_yellow_core():
    """2026-11-27 photo from the red-light stop spot: the green lamp's centre over-exposes
    to yellow (H 25-32) inside a lime ring, the lamp+rim blob touches the left edge (circle
    IoU 0.83). Green, conf >= 0.65; the same spot with the lamp red stays red."""
    from pathlib import Path

    d = Path(__file__).parent / "data"
    g = detect_light(cv2.imread(str(d / "close_green_lamp_20261127.jpg"))[0:150])
    assert g.state == "green" and g.conf >= 0.65
    r = detect_light(cv2.imread(str(d / "close_red_lamp_20261127.jpg"))[0:150])
    assert r.state == "red" and r.conf >= 0.65


def test_yellow_blob_without_lime_ring_is_not_green():
    """green_hues reaches down to 20 for the over-exposed core, but a blob with < 10 % lime
    (H >= 33) pixels (a yellow object) is not a green lamp."""
    img = scene()
    cv2.circle(img, (160, 75), 30, hsv_bgr(26, 240, 230), -1)
    assert detect_light(img).state != "green"
    cv2.circle(img, (160, 75), 30, hsv_bgr(38, 240, 230), 6)  # lime ring
    assert detect_light(img).state == "green"
