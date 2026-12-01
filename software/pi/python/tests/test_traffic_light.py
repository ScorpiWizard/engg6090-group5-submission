from dataclasses import FrozenInstanceError
from pathlib import Path

import cv2
import numpy as np
import pytest

import scenes
from g5vision.camera import synthetic_frame
from g5vision.traffic_light import LightConfig, detect_light


@pytest.mark.parametrize("name", sorted(scenes.SAMPLES))
def test_generated_scenes(name):
    r = detect_light(scenes.SAMPLES[name]())
    assert r.state == scenes.EXPECTED[name], r


@pytest.mark.parametrize("name", sorted(scenes.EXPECTED))
def test_sample_files(name):
    img = cv2.imread(str(Path(__file__).parent / "data" / f"{name}.png"))
    assert img is not None, "missing sample; run: uv run python tests/scenes.py"
    assert detect_light(img).state == scenes.EXPECTED[name]


def test_red_has_bbox_and_conf():
    r = detect_light(scenes.red_lamp())
    assert r.state == "red" and 0.5 < r.conf <= 1.0
    x, y, w, h = r.bbox
    assert abs(x + w / 2 - 160) < 4 and abs(y + h / 2 - 90) < 4 and 52 <= w <= 60


def test_red_hue_wraparound():
    hsv = cv2.cvtColor(scenes.red_lamp_wrap(), cv2.COLOR_BGR2HSV)
    assert hsv[90, 150, 0] >= 170  # really in the upper red range
    assert detect_light(scenes.red_lamp_wrap()).state == "red"
    only_low = LightConfig(red_hues=((0, 10),))
    assert detect_light(scenes.red_lamp_wrap(), only_low).state == "none"


def test_none_has_zero_conf():
    r = detect_light(scenes.no_lamp())
    assert (r.state, r.conf, r.bbox) == ("none", 0.0, None)


def test_good_red_wins_over_bigger_green():
    """Safety (2026-11-27): a good red lamp blob is never out-voted by a bigger green blob."""
    img = scenes.background()
    cv2.circle(img, (160, 70), 24, scenes.hsv_to_bgr(2, 220, 250), -1)
    cv2.circle(img, (160, 170), 34, scenes.hsv_to_bgr(60, 220, 245), -1)
    assert detect_light(img).state == "red"
    assert detect_light(img, LightConfig(red_wins_quality=1.01)).state == "green"  # old rule: bigger blob wins


def test_tiny_speck_ignored():
    img = scenes.background()
    cv2.circle(img, (100, 100), 2, scenes.hsv_to_bgr(2, 220, 250), -1)
    assert detect_light(img).state == "none"


@pytest.mark.parametrize("color", ["red", "green", "none"])
def test_synthetic_frames(color):
    assert detect_light(synthetic_frame(color)).state == color


def test_config_is_frozen_and_input_checked():
    with pytest.raises(FrozenInstanceError):
        LightConfig().s_min = 1
    with pytest.raises(ValueError):
        detect_light(np.zeros((10, 10), np.uint8))
