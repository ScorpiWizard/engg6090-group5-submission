import numpy as np
import pytest

from g5vision.bottle import BottleConfig, BottleResult, detect_bottle

W, H = 320, 180


def scene(rects=(), color=(200, 120, 20)):  # BGR blue-ish: hue ~ 103
    img = np.full((H, W, 3), (60, 60, 60), np.uint8)
    for x, y, w, h in rects:
        img[y:y + h, x:x + w] = color
    return img


def test_empty_scene_not_found():
    r = detect_bottle(scene())
    assert r == BottleResult(found=False) and r.source == "none"
    assert {"found", "cx", "cy", "w", "h", "conf", "source"} <= set(r.__dataclass_fields__)


def test_tall_blob_found():
    r = detect_bottle(scene([(100, 40, 30, 90)]))
    assert r.found and r.source == "hsv"
    assert r.cx == pytest.approx(115 / W, abs=0.01) and r.cy == pytest.approx(85 / H, abs=0.01)
    assert r.w == pytest.approx(30 / W, abs=0.015) and r.h == pytest.approx(90 / H, abs=0.02)  # blur widens a little
    assert 0 < r.conf <= 0.6


def test_wide_blob_rejected():
    assert not detect_bottle(scene([(60, 80, 120, 30)])).found


def test_tiny_blob_rejected():
    assert not detect_bottle(scene([(100, 40, 3, 8)])).found


def test_biggest_tall_blob_wins():
    r = detect_bottle(scene([(20, 40, 20, 60), (200, 30, 40, 120)]))
    assert r.found and r.cx > 0.6


def test_wrong_colour_ignored_and_configurable():
    red = scene([(100, 40, 30, 90)], color=(30, 30, 220))
    assert not detect_bottle(red).found
    cfg = BottleConfig(hsv_lower=(0, 100, 100), hsv_upper=(10, 255, 255))
    assert detect_bottle(red, cfg).found


def test_aspect_bounds_configurable():
    img = scene([(100, 60, 40, 50)])  # h/w = 1.25
    assert not detect_bottle(img).found
    assert detect_bottle(img, BottleConfig(min_aspect=1.1)).found


def test_bad_input():
    with pytest.raises(ValueError):
        detect_bottle(np.zeros((10, 10), np.uint8))
