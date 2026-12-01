import json
import subprocess
import sys
import threading

import pytest

from conftest import FakeRobotd, wait_for
from g5vision.__main__ import main


@pytest.fixture(autouse=True)
def test_robot_toml(tmp_path, monkeypatch):
    """Never read the repo's real robot.toml here, and never call detector-pc."""
    p = tmp_path / "robot.toml"
    p.write_text('[vision]\ndetector_url = ""\n')
    monkeypatch.setenv("G5_ROBOT_TOML", str(p))
    monkeypatch.setenv("G5_STREAM_PORT", "0")  # never clash with a real g5-vision on 8091
    return p


def test_once_synthetic_red(capsys):
    assert main(["--source", "synthetic:red", "--no-robotd", "--once"]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["light"]["state"] == "red" and out["shape"] == [240, 320, 3]
    assert out["bottle"]["found"] is False


def test_once_subprocess_green(tmp_path):
    png = tmp_path / "f.png"
    p = subprocess.run([sys.executable, "-m", "g5vision", "--source", "synthetic:green",
                        "--once", "--save-frame", str(png)],
                       capture_output=True, text=True, timeout=60, check=True)
    assert json.loads(p.stdout)["light"]["state"] == "green"
    assert png.stat().st_size > 0


def test_once_on_sample_file():
    from pathlib import Path

    f = Path(__file__).parent / "data" / "red_lamp.png"
    assert main(["--source", f"file:{f}", "--once"]) == 0


def test_loop_no_robotd_prints_debounced_light(capsys):
    assert main(["--source", "synthetic:green", "--no-robotd", "--fps", "100", "--max-frames", "4"]) == 0
    msgs = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    lights = [m["state"] for m in msgs if m["t"] == "light"]
    assert lights == ["none", "none", "green", "green"]  # 3-of-5 debounce
    assert msgs[1]["t"] == "hb"


def test_loop_sends_to_robotd(robotd):
    assert main(["--source", "synthetic:red", "--sock", robotd.path, "--on", "--fps", "50", "--max-frames", "5"]) == 0
    assert wait_for(lambda: len(robotd.of_type("light")) == 5)
    assert robotd.lines[0]["t"] == "hello"
    assert robotd.of_type("light")[-1]["state"] == "red"
    assert robotd.of_type("hb")


def test_idle_mode_keeps_hb_only(robotd):
    assert main(["--source", "synthetic:red", "--sock", robotd.path, "--mode", "idle",
                 "--on", "--fps", "20", "--max-frames", "4"]) == 0  # camera stays closed in idle; ~0.8 s: 2 hb
    assert wait_for(lambda: len(robotd.of_type("hb")) >= 2)
    assert robotd.of_type("light") == []


def test_follows_mode_from_robotd(sock_path):
    srv = FakeRobotd(sock_path, greet=[{"t": "mode", "mode": "find_bottle"}, {"t": "vision", "on": True}]).start()
    try:
        assert main(["--source", "synthetic:red", "--sock", sock_path, "--mode", "idle",
                     "--fps", "50", "--max-frames", "15"]) == 0
        assert wait_for(lambda: srv.of_type("bottle"))
        assert srv.of_type("bottle")[-1]["found"] is False
        assert srv.of_type("light") == []
    finally:
        srv.stop()


def test_robotd_down_does_not_crash(sock_path):
    assert main(["--source", "synthetic:red", "--sock", sock_path, "--fps", "50", "--max-frames", "3"]) == 0


def test_camera_off_by_default_with_robotd(robotd):
    # A source that cannot open proves the camera is never touched while vision is off.
    assert main(["--source", "file:/nonexistent/none.png", "--sock", robotd.path,
                 "--max-frames", "4"]) == 0
    assert wait_for(lambda: len(robotd.of_type("hb")) >= 2)
    assert robotd.of_type("light") == []


def test_robotd_turns_camera_on(sock_path):
    srv = FakeRobotd(sock_path, greet=[{"t": "vision", "on": True}]).start()
    try:
        assert main(["--source", "synthetic:green", "--sock", sock_path, "--fps", "50",
                     "--max-frames", "12"]) == 0
        assert wait_for(lambda: srv.of_type("light"))
    finally:
        srv.stop()


def test_off_flag_with_no_robotd_keeps_camera_closed(capsys):
    assert main(["--source", "file:/nonexistent/none.png", "--no-robotd", "--off", "--max-frames", "2"]) == 0
    msgs = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert [m["t"] for m in msgs] == ["hb"]


def test_once_reports_bottle_source_and_bearing(capsys, tmp_path):
    import cv2
    import numpy as np

    img = np.full((180, 320, 3), 60, np.uint8)
    img[40:130, 60:90] = (200, 120, 20)  # blue tall blob left of centre
    f = tmp_path / "bottle.png"
    cv2.imwrite(str(f), img)
    cfg = tmp_path / "cam.toml"
    cfg.write_text('[camera]\nx_mm = 0.0\ny_mm = 0.0\n[vision]\ndetector_url = ""\n')
    assert main(["--source", f"file:{f}", "--once", "--config", str(cfg)]) == 0
    out = json.loads(capsys.readouterr().out)
    b = out["bottle"]
    assert b["found"] and b["source"] == "hsv" and b["bearing_deg"] > 5 and out["config"] == str(cfg)
    assert out["detector"] is None


def test_once_flip_mirrors_bearing(capsys, tmp_path):
    import cv2
    import numpy as np

    img = np.full((180, 320, 3), 60, np.uint8)
    img[40:130, 60:90] = (200, 120, 20)
    f = tmp_path / "bottle.png"
    cv2.imwrite(str(f), img)
    cfg = tmp_path / "flip.toml"
    cfg.write_text('[camera]\nx_mm = 0.0\ny_mm = 0.0\nflip_h = true\n[vision]\ndetector_url = ""\n')
    assert main(["--source", f"file:{f}", "--once", "--config", str(cfg)]) == 0
    assert json.loads(capsys.readouterr().out)["bottle"]["bearing_deg"] < -5


def test_once_with_down_detector_falls_back_fast(capsys, tmp_path):
    import time

    cfg = tmp_path / "down.toml"
    cfg.write_text('[vision]\ndetector_url = "http://127.0.0.1:9"\ntimeout_s = 0.2\n')
    t0 = time.monotonic()
    assert main(["--source", "synthetic:none", "--once", "--config", str(cfg)]) == 0
    assert time.monotonic() - t0 < 3.0
    out = json.loads(capsys.readouterr().out)
    assert out["detector"]["healthy"] is False and out["bottle"]["found"] is False


def test_light_roi_from_config(capsys, tmp_path):
    cfg = tmp_path / "roi.toml"  # synthetic lamp is at the frame centre: an ROI in the corner misses it
    cfg.write_text('[light]\nroi = [0.0, 0.0, 0.2, 0.2]\n[vision]\ndetector_url = ""\n')
    assert main(["--source", "synthetic:red", "--once", "--config", str(cfg)]) == 0
    assert json.loads(capsys.readouterr().out)["light"]["state"] == "none"


def test_loop_bottle_line_has_extra_fields(sock_path, tmp_path):
    import cv2
    import numpy as np

    img = np.full((180, 320, 3), 60, np.uint8)
    img[40:130, 200:230] = (200, 120, 20)
    f = tmp_path / "bottle.png"
    cv2.imwrite(str(f), img)
    srv = FakeRobotd(sock_path, greet=[{"t": "mode", "mode": "find_bottle"}, {"t": "vision", "on": True}]).start()
    try:
        assert main(["--source", f"file:{f}", "--sock", sock_path, "--mode", "idle",
                     "--fps", "50", "--max-frames", "15"]) == 0
        assert wait_for(lambda: srv.of_type("bottle"))
        b = srv.of_type("bottle")[-1]
        assert b["found"] is True and b["source"] == "hsv" and b["bearing_deg"] < 0 and "dist_mm" in b
    finally:
        srv.stop()


def test_frame_callbacks_and_want_camera_seam():
    import argparse

    from g5vision.__main__ import build_parser, run_loop

    args = build_parser().parse_args(["--source", "synthetic:red", "--no-robotd", "--off", "--fps", "50",
                                      "--max-frames", "3"])
    seen = []
    assert run_loop(args, threading.Event(), frame_callbacks=[lambda f, ts: seen.append(f.shape)],
                    want_camera=lambda: True) == 0
    assert len(seen) == 3  # camera open for the hook even though vision is off; no light lines


def test_stream_client_opens_and_releases_camera():
    import time
    import urllib.request

    from g5vision.__main__ import build_parser, run_loop
    from g5vision.stream import MjpegServer

    args = build_parser().parse_args(["--source", "synthetic:red", "--no-robotd", "--off", "--fps", "20"])
    srv = MjpegServer(port=0).start()
    frames = []
    stop = threading.Event()
    t = threading.Thread(target=run_loop, args=(args, stop),
                         kwargs={"stream": srv, "frame_callbacks": [lambda f, ts: frames.append(ts)]})
    t.start()
    try:
        time.sleep(0.4)
        assert frames == []  # nobody wants frames: camera closed
        with urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/snapshot.jpg", timeout=3) as r:
            data = r.read()
        assert data[:2] == b"\xff\xd8" and frames
        time.sleep(0.4)  # the loop sees no viewer and closes the camera
        n = len(frames)
        time.sleep(0.5)
        assert len(frames) == n
    finally:
        stop.set()
        t.join(5)
    assert not t.is_alive()


def test_recording_message_writes_frames(sock_path, tmp_path):
    run_dir = tmp_path / "run1"
    srv = FakeRobotd(sock_path, greet=[{"t": "recording", "dir": str(run_dir), "fps": 5}]).start()
    try:  # vision stays off: the recording alone opens the camera, no detector lines
        assert main(["--source", "synthetic:green", "--sock", sock_path, "--fps", "50", "--max-frames", "30"]) == 0
        jpgs = list((run_dir / "frames").glob("*.jpg"))
        assert jpgs and jpgs[0].read_bytes()[:2] == b"\xff\xd8"
        assert srv.of_type("light") == []
    finally:
        srv.stop()
