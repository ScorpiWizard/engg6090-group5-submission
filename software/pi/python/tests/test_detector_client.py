import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import pytest

from conftest import wait_for
from g5vision import detector_client as dc
from g5vision.bottle import BottleConfig
from g5vision.config import CameraConfig, VisionConfig
from g5vision.detector_client import BottleFinder, DetectorClient, parse_reply

FRAME = np.full((180, 320, 3), 60, np.uint8)
REPLY = {"ok": True, "found": True, "box": [100, 40, 140, 130], "cx": 0.375, "cy": 0.472, "w": 0.125,
         "h": 0.5, "conf": 0.9, "model": "fake", "ms": 12}


class Fake:
    def __init__(self):
        self.reply = dict(REPLY)
        self.delay = 0.0
        self.health_status = 200
        self.posts = []  # (path, content-type, n bytes)
        self.healths = 0
        fake = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, obj):
                body = json.dumps(obj).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                fake.healths += 1
                time.sleep(fake.delay)
                self._send(fake.health_status, {"ok": fake.health_status == 200})

            def do_POST(self):
                n = int(self.headers.get("Content-Length", 0))
                data = self.rfile.read(n)
                fake.posts.append((self.path, self.headers.get("Content-Type"), data))
                time.sleep(fake.delay)
                self._send(200, fake.reply)

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.srv.daemon_threads = True
        self.url = f"http://127.0.0.1:{self.srv.server_address[1]}"
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def stop(self):
        self.srv.shutdown()
        self.srv.server_close()


@pytest.fixture
def fake():
    f = Fake()
    yield f
    f.stop()


def _client(url, **kw):
    kw.setdefault("timeout_s", 0.3)
    kw.setdefault("health_period_s", 0.1)
    return DetectorClient(url, **kw).start()


def _until_result(c, timeout=3.0):
    def ready():
        c.submit(FRAME)
        return c.latest()[0] is not None
    return wait_for(ready, timeout)


def test_parse_reply():
    d = parse_reply(REPLY, 320, 180, 0.25, t=1.0)
    assert d.found and d.cx == 0.375 and d.box == (100, 40, 140, 130) and d.model == "fake"
    d = parse_reply({**REPLY, "cx": None}, 320, 180, 0.25)  # normalised values missing: from box
    assert d.cx == pytest.approx(120 / 320) and d.h == pytest.approx(0.5)
    assert not parse_reply({**REPLY, "conf": 0.1}, 320, 180, 0.25).found
    with pytest.raises(ValueError):
        parse_reply({"ok": False, "error": "boom"}, 320, 180, 0.25)


def test_fast_server(fake):
    c = _client(fake.url, model="m1")
    try:
        assert _until_result(c)
        det, age = c.latest()
        assert det.found and det.conf == 0.9 and age < 2.0 and c.healthy
        path, ctype, data = fake.posts[-1]
        assert path == "/bottle?model=m1" and ctype == "image/jpeg" and data[:2] == b"\xff\xd8"
        import cv2
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        assert img.shape == FRAME.shape  # sent at the frame's size
    finally:
        c.close()


def test_submit_never_blocks_and_drops_while_busy(fake):
    fake.delay = 0.2
    c = _client(fake.url, timeout_s=1.0)
    try:
        assert wait_for(lambda: (c.submit(FRAME), c.healthy)[1], 3.0)
        t0 = time.monotonic()
        c.submit(FRAME)
        results = [c.submit(FRAME) for _ in range(20)]
        assert time.monotonic() - t0 < 0.05
        assert not any(results) and c.dropped >= 20
    finally:
        c.close()


def test_slow_server_times_out_and_goes_unhealthy(fake):
    c = _client(fake.url, timeout_s=0.3)
    try:
        assert wait_for(lambda: (c.submit(FRAME), c.healthy)[1], 3.0)
        fake.delay = 0.6  # > timeout
        assert wait_for(lambda: (c.submit(FRAME), not c.healthy)[1], 5.0)
        assert c.fails >= dc.FAIL_LIMIT and c.last_error
        fake.delay = 0.0  # recovers via background health checks
        assert wait_for(lambda: (c.submit(FRAME), c.healthy)[1], 5.0)
    finally:
        c.close()


def test_server_down_is_unhealthy_fast():
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()  # nothing listens: connection refused
    c = _client(f"http://127.0.0.1:{port}")
    try:
        assert c.submit(FRAME) is False  # not healthy yet: dropped
        assert wait_for(lambda: c.fails >= 1, 2.0)
        assert not c.healthy and c.latest() == (None, float("inf"))
    finally:
        t0 = time.monotonic()
        c.close()
        assert time.monotonic() - t0 < 1.5


def test_ok_false_counts_as_failure(fake):
    c = _client(fake.url)
    try:
        assert wait_for(lambda: (c.submit(FRAME), c.healthy)[1], 3.0)
        fake.reply = {"ok": False, "error": "model crashed"}
        assert wait_for(lambda: (c.submit(FRAME), c.errors >= 1)[1], 3.0)
        assert c.latest()[0] is None and "model crashed" in (c.last_error or "")
    finally:
        c.close()


def test_no_health_checks_while_not_in_use(fake):
    c = _client(fake.url)
    try:
        time.sleep(0.3)
        assert fake.healths == 0
    finally:
        c.close()


CAM = CameraConfig(x_mm=0.0, y_mm=0.0, z_mm=100.0)


def test_finder_uses_ai_when_fresh(fake):
    finder = BottleFinder(CAM, BottleConfig(), VisionConfig(detector_url=fake.url, timeout_s=0.3,
                                                            health_period_s=0.1))
    try:
        assert wait_for(lambda: finder.find(FRAME).source == "ai", 3.0)
        r = finder.find(FRAME)
        assert r.found and r.cx == 0.375 and r.bearing_deg is not None and r.bearing_deg > 0
    finally:
        finder.close()


def test_finder_falls_back_to_hsv_when_down():
    img = FRAME.copy()
    img[40:130, 100:130] = (200, 120, 20)  # blue tall blob
    finder = BottleFinder(CAM, BottleConfig(), VisionConfig(detector_url="http://127.0.0.1:9", timeout_s=0.2))
    try:
        t0 = time.monotonic()
        r = finder.find(img)
        assert time.monotonic() - t0 < 0.1  # never waits on the network
        assert r.found and r.source == "hsv" and r.bearing_deg > 0
    finally:
        finder.close()


def test_finder_without_url_is_hsv_only():
    finder = BottleFinder(CAM, BottleConfig(), VisionConfig(detector_url=""))
    assert finder.client is None and finder.find(FRAME).found is False
    finder.close()



@pytest.mark.skipif(__import__("os").environ.get("G5_DETECTOR_LIVE") != "1",
                    reason="live detector-pc detector: set G5_DETECTOR_LIVE=1 (G5_DETECTOR_URL to override)")
def test_live_server():
    import os

    url = os.environ.get("G5_DETECTOR_URL", VisionConfig().detector_url)
    c = DetectorClient(url, timeout_s=3.0, health_period_s=1.0).start()
    try:
        assert _until_result(c, timeout=20.0), c.last_error
        det, age = c.latest()
        print("live:", det, f"age={age:.2f}s")
        assert c.healthy and det.model
    finally:
        c.close()
