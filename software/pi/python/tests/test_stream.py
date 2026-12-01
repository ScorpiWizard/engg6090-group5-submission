import json
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from g5vision.stream import MjpegServer


def _frame(i: int) -> np.ndarray:
    img = np.zeros((90, 160, 3), np.uint8)
    img[:, : (i * 10) % 160] = (0, 0, 255)
    return img


@pytest.fixture
def server():
    srv = MjpegServer(port=0, max_clients=2).start()
    stop = threading.Event()

    def camera():  # like the service loop: publish only while someone wants frames
        i = 0
        while not stop.is_set():
            if srv.wants_frames():
                srv.publish(_frame(i))
                i += 1
            time.sleep(0.02)

    t = threading.Thread(target=camera, daemon=True)
    t.start()
    yield srv
    stop.set()
    t.join(1)
    srv.close()


def _url(srv, path):
    return f"http://127.0.0.1:{srv.port}{path}"


def _read_parts(resp, n):
    """Read n JPEG parts from a multipart/x-mixed-replace response."""
    parts = []
    while len(parts) < n:
        line = resp.readline()
        assert line, "stream ended"
        if line.strip() != b"--frame":
            continue
        headers = {}
        while True:
            h = resp.readline().strip()
            if not h:
                break
            k, v = h.decode().split(":", 1)
            headers[k.strip().lower()] = v.strip()
        assert headers["content-type"] == "image/jpeg"
        body = resp.read(int(headers["content-length"]))
        parts.append(body)
    return parts


def _wait(pred, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return pred()


def test_port_zero_gives_real_port(server):
    assert server.port > 0


def test_idle_publish_is_cheap(server):
    assert not server.wants_frames()
    assert server.publish(_frame(0)) is False
    h = json.load(urllib.request.urlopen(_url(server, "/health"), timeout=2))
    assert h == {"clients": 0, "has_frame": False, "frame_age_s": None, "wants_frames": False}


def test_stream_gives_jpegs_and_toggles_wants_frames(server):
    resp = urllib.request.urlopen(_url(server, "/stream.mjpg"), timeout=5)
    assert resp.headers["Content-Type"].startswith("multipart/x-mixed-replace")
    assert "boundary=frame" in resp.headers["Content-Type"]
    parts = _read_parts(resp, 3)
    assert all(p[:2] == b"\xff\xd8" and p[-2:] == b"\xff\xd9" for p in parts)
    assert len(set(parts)) >= 2  # newest frames, not one repeated
    assert server.wants_frames() and server.client_count == 1
    h = json.load(urllib.request.urlopen(_url(server, "/health"), timeout=2))
    assert h["clients"] == 1 and h["has_frame"] and h["frame_age_s"] < 1
    resp.close()
    assert _wait(lambda: not server.wants_frames(), 1.5), "client leave not noticed"
    assert server.client_count == 0


def test_max_clients(server):
    a = urllib.request.urlopen(_url(server, "/stream.mjpg"), timeout=5)
    b = urllib.request.urlopen(_url(server, "/stream.mjpg"), timeout=5)
    _read_parts(a, 1)
    _read_parts(b, 1)
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(_url(server, "/stream.mjpg"), timeout=5)
    assert e.value.code == 503
    a.close()
    b.close()
    assert _wait(lambda: server.client_count == 0, 1.5)


def test_snapshot(server):
    t0 = time.monotonic()
    resp = urllib.request.urlopen(_url(server, "/snapshot.jpg"), timeout=5)
    body = resp.read()
    assert resp.headers["Content-Type"] == "image/jpeg"
    assert body[:2] == b"\xff\xd8" and len(body) == int(resp.headers["Content-Length"])
    assert time.monotonic() - t0 < 2
    assert _wait(lambda: not server.wants_frames(), 1.0)


def test_snapshot_503_without_camera():
    with MjpegServer(port=0, snapshot_timeout_s=0.3) as srv:
        seen = []
        t = threading.Thread(target=lambda: _wait(lambda: seen.append(srv.wants_frames()) or seen[-1], 1))
        t.start()
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(_url(srv, "/snapshot.jpg"), timeout=5)
        t.join()
        assert e.value.code == 503
        assert True in seen          # the waiting request asked for the camera
        assert not srv.wants_frames()


def test_404_and_close_ends_stream(server):
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(_url(server, "/nope"), timeout=2)
    assert e.value.code == 404
    resp = urllib.request.urlopen(_url(server, "/stream.mjpg"), timeout=5)
    _read_parts(resp, 1)
    t0 = time.monotonic()
    server.close()
    assert time.monotonic() - t0 < 3
    assert server.client_count == 0 and not server.wants_frames()
    resp.close()
