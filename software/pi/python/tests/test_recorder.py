import threading
from collections import namedtuple
from pathlib import Path

import numpy as np
import pytest

from g5vision.recorder import Recorder, clamp_fps

Usage = namedtuple("Usage", "total used free")
FRAME = np.full((90, 160, 3), 128, np.uint8)


def _frames(d: Path):
    return sorted(p.name for p in (d / "frames").glob("*.jpg"))


def _feed(rec, t0, seconds, cam_fps):
    """Offer frames like a camera at cam_fps; flush after each so the queue never drops."""
    n = int(round(seconds * cam_fps))
    for i in range(n):
        rec.offer(FRAME, t0 + i / cam_fps)
        rec.flush()


def test_clamp_fps():
    assert clamp_fps(None) == 3 and clamp_fps("x") == 3 and clamp_fps(True) == 3
    assert clamp_fps(0) == 0.2 and clamp_fps(100) == 5 and clamp_fps(1.5) == 1.5


def test_fps_cap_and_names(tmp_path):
    run = tmp_path / "runs" / "42"
    with Recorder() as rec:
        assert rec.handle({"t": "recording", "dir": str(run), "fps": 3})
        assert rec.active
        _feed(rec, 812.0, 10.0, 10)          # 100 frames at 10 fps -> 30 saved
        rec.flush()
        names = _frames(run)
        assert len(names) == 30, names
        assert names[0] == "812.000.jpg"
        assert all(n.count(".") == 2 and len(n.split(".")[1]) == 3 for n in names)
        st = rec.stats()
        assert st["frames"] == 30 and st["bytes"] > 0 and st["dropped"] == 0
        assert st["stopped_reason"] is None
        assert (run / "frames" / names[0]).read_bytes()[:2] == b"\xff\xd8"


def test_fps_average_holds_with_5fps_camera(tmp_path):
    with Recorder() as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "r"), "fps": 3})
        _feed(rec, 100.0, 10.0, 5)           # 50 frames at 5 fps -> ~30 saved
        assert 29 <= rec.stats()["frames"] <= 31


def test_default_and_clamped_fps(tmp_path):
    with Recorder() as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "a")})
        assert rec.stats()["fps"] == 3
        rec.handle({"t": "recording", "dir": str(tmp_path / "b"), "fps": 50})
        assert rec.stats()["fps"] == 5
        _feed(rec, 0.0, 2.0, 20)
        assert rec.stats()["frames"] == 10


def test_byte_cap(tmp_path, caplog):
    with Recorder(max_bytes=10_000) as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "r"), "fps": 5})
        _feed(rec, 0.0, 20.0, 5)
        st = rec.stats()
        assert st["stopped_reason"] == "max_bytes"
        assert 0 < st["bytes"] <= 10_000
        assert st["frames"] == len(_frames(tmp_path / "r")) < 100
        assert not rec.active
        assert rec.offer(FRAME, 999.0) is False
    assert sum("max_bytes" in r.getMessage() for r in caplog.records) == 1


def test_low_disk_stops(tmp_path):
    free = [10**9]
    rec = Recorder(min_free_bytes=500, disk_usage=lambda p: Usage(0, 0, free[0]))
    rec.handle({"t": "recording", "dir": str(tmp_path / "r"), "fps": 5})
    _feed(rec, 0.0, 1.0, 5)
    assert rec.stats()["frames"] == 5
    free[0] = 100
    _feed(rec, 1.0, 1.0, 5)
    rec.close()
    assert rec.stats()["frames"] == 5 and rec.stats()["stopped_reason"] == "disk_low"


@pytest.mark.parametrize("stop", [{"t": "recording", "dir": None}, {"t": "recording", "on": False}])
def test_stop_messages(tmp_path, stop):
    with Recorder() as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "r"), "fps": 5})
        _feed(rec, 0.0, 1.0, 5)
        assert rec.handle(stop)
        assert not rec.active
        assert rec.offer(FRAME, 50.0) is False
        st = rec.stats()
        assert st["frames"] == 5 and st["stopped_reason"] == "stopped"


def test_replace_starts_new_dir(tmp_path):
    with Recorder() as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "a"), "fps": 5})
        _feed(rec, 0.0, 1.0, 5)
        rec.handle({"t": "recording", "dir": str(tmp_path / "b"), "fps": 5})
        _feed(rec, 1.0, 1.0, 5)
        assert len(_frames(tmp_path / "a")) == 5 and len(_frames(tmp_path / "b")) == 5
        assert rec.stats()["dir"] == str(tmp_path / "b")


@pytest.mark.parametrize("bad", ["relative/dir", "", 42, None])
def test_bad_dir_rejected(tmp_path, bad):
    with Recorder() as rec:
        msg = {"t": "recording", "fps": 3}
        if bad is not None:
            msg["dir"] = bad
        assert rec.handle(msg) is False
        assert not rec.active
    with pytest.raises(ValueError):
        Recorder().start("relative")


def test_unwritable_dir_rejected(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    with Recorder() as rec:
        assert rec.handle({"t": "recording", "dir": str(blocker / "run")}) is False


def test_other_messages_ignored():
    with Recorder() as rec:
        assert rec.handle({"t": "mode", "mode": "idle"}) is False
        assert rec.offer(FRAME, 1.0) is False
        assert rec.stats()["frames"] == 0


def test_queue_full_drops_never_blocks(tmp_path, monkeypatch):
    gate = threading.Event()
    rec = Recorder()
    rec.handle({"t": "recording", "dir": str(tmp_path / "r"), "fps": 5})
    import g5vision.recorder as mod
    real = mod.Recorder._cap_reason
    monkeypatch.setattr(mod.Recorder, "_cap_reason", lambda self, s, n: (gate.wait(5), real(self, s, n))[1])
    for i in range(10):                      # writer stuck on frame 0; queue holds 2; rest dropped
        rec.offer(FRAME, i * 0.2)
    gate.set()
    rec.close()
    st = rec.stats()
    assert st["frames"] + st["dropped"] == 10
    assert st["dropped"] >= 7 and st["frames"] >= 1


def test_wall_clock_names(tmp_path):
    with Recorder(name_clock=lambda: 1764000000.5) as rec:
        rec.handle({"t": "recording", "dir": str(tmp_path / "r")})
        rec.offer(FRAME, 1.0)
        rec.flush()
        assert _frames(tmp_path / "r") == ["1764000000.500.jpg"]
