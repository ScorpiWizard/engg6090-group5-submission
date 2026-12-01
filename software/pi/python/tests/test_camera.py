import numpy as np
import pytest

from g5vision import camera
from g5vision.camera import FrameSource, ImageSource, make_source, resolve_spec
from g5vision.traffic_light import detect_light


def test_synthetic_green():
    with make_source("synthetic:green") as src:
        assert isinstance(src, FrameSource)
        f = src.read()
    assert f.shape == (240, 320, 3) and f.dtype == np.uint8
    assert detect_light(f).state == "green"


def test_image_folder_loops(tmp_path):
    import scenes
    import cv2

    cv2.imwrite(str(tmp_path / "a.png"), scenes.red_lamp())
    cv2.imwrite(str(tmp_path / "b.png"), scenes.green_lamp())
    (tmp_path / "notes.txt").write_text("ignored")
    with make_source(f"file:{tmp_path}") as src:
        states = [detect_light(src.read()).state for _ in range(3)]
    assert states == ["red", "green", "red"]


def test_image_source_missing(tmp_path):
    with pytest.raises(FileNotFoundError):
        ImageSource(tmp_path / "nope.png")
    with pytest.raises(FileNotFoundError):
        ImageSource(tmp_path)  # empty folder


def test_auto_resolves_without_opening_a_camera(monkeypatch):
    monkeypatch.setattr(camera, "picamera2_available", lambda: False)
    assert resolve_spec("auto") == "cv:0"
    monkeypatch.setattr(camera, "picamera2_available", lambda: True)
    assert resolve_spec("auto") == "pi"
    assert resolve_spec("file:/x") == "file:/x"


@pytest.mark.parametrize("spec", ["webcam", "synthetic:blue"])
def test_bad_specs(spec):
    with pytest.raises(ValueError):
        make_source(spec)
