import logging
import textwrap

import pytest

from g5vision import config as cfgmod
from g5vision.bottle import BottleConfig
from g5vision.config import CameraConfig, RobotConfig, VisionConfig, config_from_dict, load_config
from g5vision.traffic_light import LightConfig


def _write(tmp_path, text):
    p = tmp_path / "robot.toml"
    p.write_text(textwrap.dedent(text))
    return p


def test_defaults_when_nothing_found(monkeypatch, caplog):
    monkeypatch.delenv(cfgmod.ENV_VAR, raising=False)
    monkeypatch.setattr(cfgmod, "SYSTEM_PATH", cfgmod.Path("/nonexistent/a.toml"))
    monkeypatch.setattr(cfgmod, "REPO_PATH", cfgmod.Path("/nonexistent/b.toml"))
    with caplog.at_level(logging.WARNING):
        c = load_config()
    assert c == RobotConfig() and c.path is None
    assert "defaults" in caplog.text
    assert c.vision.detector_url == "http://192.0.2.10:8766" and c.camera.fov_h_deg == 66.0
    assert set(c.sources.values()) == {"default"}


def test_explicit_missing_path_gives_defaults(tmp_path, caplog):
    with caplog.at_level(logging.WARNING):
        c = load_config(tmp_path / "nope.toml")
    assert c == RobotConfig()
    assert "not found" in caplog.text


def test_bad_toml_gives_defaults(tmp_path):
    assert load_config(_write(tmp_path, "[camera\nx=")) == RobotConfig()


def test_env_var(tmp_path, monkeypatch):
    p = _write(tmp_path, "[vision]\ndetector_url = \"http://x:1\"\n")
    monkeypatch.setenv(cfgmod.ENV_VAR, str(p))
    c = load_config()
    assert c.vision.detector_url == "http://x:1" and c.path == str(p)
    assert c.sources["vision.detector_url"] == "file" and c.sources["vision.timeout_s"] == "default"


def test_vector_and_alias_keys(tmp_path):
    c = load_config(_write(tmp_path, """
        [camera]
        position_mm = [10, 120, 90]
        mount_rpy_deg = [1, -12, 5]
        image_rotate = 180
        image_flip_h = true
        fov_deg = [70, 44]
        output_size = [640, 360]
        fx = 400
        unknown_key = 3
    """))
    cam = c.camera
    assert (cam.x_mm, cam.y_mm, cam.z_mm) == (10, 120, 90)
    assert (cam.roll_deg, cam.pitch_deg, cam.yaw_deg) == (1, -12, 5)
    assert cam.rotate == 180 and cam.flip_h and not cam.flip_v
    assert (cam.fov_h_deg, cam.fov_v_deg, cam.width, cam.height) == (70, 44, 640, 360)
    assert cam.fx == 400.0 and cam.fy is None
    assert c.sources["camera.fx"] == "file" and c.sources["camera.fy"] == "default"


def test_robot_toml_style_names():
    data = {
        "camera": {"x_mm": 80.0, "pitch_deg": 0.0, "rotate_deg": 0, "hfov_deg": 66.0, "vfov_deg": 41.0,
                   "fx_px": 246.0, "fy_px": 246.0, "cx_px": 160.0, "cy_px": 90.0, "out_w": 320, "out_h": 180,
                   "light": {"roi_x": 80, "roi_y": 0, "roi_w": 160, "roi_h": 90,
                             "red_hues": [0, 10, 160, 179], "green_hues": [40, 90], "s_min": 90},
                   "bottle": {"hues": [90, 130], "s_min": 60, "v_min": 70, "min_aspect": 1.8}},
        "vision": {"detector_url": "http://detector-pc:8766", "detector_timeout_ms": 400,
                   "detector_prompt": "plastic water bottle"},
        "bottle": {"radius_mm": 35.0, "vision_fresh_ms": 300},
    }
    c = config_from_dict(data)
    assert c.camera.fx == 246.0 and c.camera.cy == 90.0 and c.camera.x_mm == 80.0
    assert c.light.red_hues == ((0, 10), (160, 179)) and c.light.green_hues == ((40, 90),)
    assert c.light.s_min == 90 and c.light.v_min == LightConfig().v_min
    assert c.light_roi == pytest.approx((0.25, 0.0, 0.5, 0.5))
    assert c.vision.timeout_s == pytest.approx(0.4) and c.vision.prompt == ""  # server keeps its own prompt
    assert c.vision.detector_url == "http://192.0.2.10:8766"  # 'detector-pc' alias replaced
    assert c.vision.fresh_s == pytest.approx(0.3)
    assert c.bottle.diameter_mm == 70.0 and c.bottle.min_aspect == 1.8
    assert c.bottle.hsv_lower == (90, 60, 70) and c.bottle.hsv_upper == (130, 255, 255)


def test_zero_px_roi_is_full_frame():
    c = config_from_dict({"camera": {"light": {"roi_x": 0, "roi_y": 0, "roi_w": 0, "roi_h": 0}}})
    assert c.light_roi is None


def test_light_table_and_fraction_roi(tmp_path):
    c = load_config(_write(tmp_path, """
        [light]
        red_hues = [[0, 8], [170, 179]]
        min_circularity = 0.6
        roi = [0.25, 0.0, 0.5, 0.6]
        [bottle]
        height_mm = 171
        hsv_lower = [0, 100, 100]
    """))
    assert c.light.red_hues == ((0, 8), (170, 179)) and c.light.min_circularity == 0.6
    assert c.light_roi == (0.25, 0.0, 0.5, 0.6)
    assert c.bottle.height_mm == 171.0 and c.bottle.hsv_lower == (0, 100, 100)
    assert c.bottle.diameter_mm == BottleConfig().diameter_mm


def test_camera_light_roi_and_bad_values(tmp_path, caplog):
    with caplog.at_level(logging.WARNING):
        c = load_config(_write(tmp_path, """
            [camera]
            light_roi = [0.1, 0.1, 0.5, 0.5]
            rotate = 45
            flip_v = "yes"
            z_mm = "high"
            [vision]
            timeout_s = 1
        """))
    assert c.light_roi == (0.1, 0.1, 0.5, 0.5)
    assert c.camera.rotate == 0 and c.camera.flip_v is False and c.camera.z_mm == CameraConfig().z_mm
    assert c.vision.timeout_s == 1.0 and isinstance(c.vision.timeout_s, float)
    assert "rotate" in caplog.text and "flip_v" in caplog.text


def test_light_config_from_dict():
    lc = LightConfig.from_dict({"s_min": 80, "nope": 1, "green_hues": [[50, 80]]})
    assert lc.s_min == 80 and lc.green_hues == ((50, 80),) and lc.v_min == LightConfig().v_min


def test_repo_robot_toml_loads_if_present():
    if not cfgmod.REPO_PATH.is_file():
        pytest.skip("no repo config/robot.toml")
    c = load_config(cfgmod.REPO_PATH)
    assert c.path == str(cfgmod.REPO_PATH)
    assert isinstance(c.camera, CameraConfig) and isinstance(c.vision, VisionConfig)
    assert c.camera.rotate in (0, 90, 180, 270)
    assert sum(v == "file" for v in c.sources.values()) > 5
