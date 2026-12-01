"""Detector server tests. Run on detector-pc: python -m pytest -q tests
Fast tests use fake detectors (no GPU). test_real_* load the real models (needs CUDA + weights\\)."""
import os
import sys

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import server  # noqa: E402


class FakeDet:
    def __init__(self, boxes):
        self.boxes = boxes
        self.calls = 0

    def detect(self, img, thr, imgsz, prompt=None):
        self.calls += 1
        return [b for b in self.boxes if b[0] >= thr]


def jpeg(w=320, h=240):
    img = np.full((h, w, 3), 100, np.uint8)
    ok, buf = cv2.imencode(".jpg", img)
    return buf.tobytes()


def client(yoloe_boxes, coco_boxes=()):
    dets = {"yoloe-26s": FakeDet(list(yoloe_boxes)), "coco": FakeDet(list(coco_boxes))}
    svc = server.Service([], "yoloe-26s", device="cpu", detectors=dets)  # default auto is tested below
    return TestClient(server.make_app(svc)), dets


def test_health():
    c, _ = client([])
    h = c.get("/health").json()
    assert h["ok"] and h["default"] == "yoloe-26s" and "auto" in h["models"]


def test_default_auto():
    dets = {"yoloe-26s": FakeDet([]), "coco": FakeDet([(0.7, [10, 20, 50, 200])])}
    svc = server.Service([], "auto", device="cpu", detectors=dets)
    r = TestClient(server.make_app(svc)).post("/bottle", content=jpeg()).json()
    assert svc.default == "auto" and r["found"] and r["model"] == "coco"


def test_found_best_box_normalised():
    c, _ = client([(0.5, [100, 60, 140, 180]), (0.9, [10, 20, 50, 200])])
    r = c.post("/bottle", content=jpeg(), headers={"Content-Type": "image/jpeg"}).json()
    assert r["ok"] and r["found"] and r["conf"] == 0.9
    assert r["box"] == [10, 20, 50, 200]
    assert r["cx"] == pytest.approx(30 / 320, abs=1e-3) and r["h"] == pytest.approx(180 / 240, abs=1e-3)
    assert r["model"] == "yoloe-26s" and r["width"] == 320 and r["height"] == 240 and "ms" in r


def test_not_found_and_min_h():
    c, _ = client([(0.9, [10, 10, 20, 15])])  # 5 px tall < 5 % of 240
    r = c.post("/bottle", content=jpeg()).json()
    assert r["ok"] and not r["found"] and r["box"] is None and r["n"] == 1


def test_threshold_query():
    c, _ = client([(0.3, [10, 20, 50, 200])])
    assert c.post("/bottle?thr=0.5", content=jpeg()).json()["found"] is False
    assert c.post("/bottle?thr=0.2", content=jpeg()).json()["found"] is True


def test_auto_falls_back_to_coco():
    c, dets = client([], [(0.7, [10, 20, 50, 200])])
    r = c.post("/bottle?model=auto", content=jpeg()).json()
    assert r["found"] and r["model"] == "coco"
    assert dets["yoloe-26s"].calls == 1 and dets["coco"].calls == 1


def test_coco_model_query():
    c, dets = client([(0.9, [0, 0, 10, 100])], [(0.6, [10, 20, 50, 200])])
    r = c.post("/bottle?model=coco", content=jpeg()).json()
    assert r["model"] == "coco" and r["conf"] == 0.6 and dets["yoloe-26s"].calls == 0


def test_errors_are_ok_false():
    c, _ = client([])
    assert c.post("/bottle", content=b"").json()["ok"] is False
    assert c.post("/bottle", content=b"not a jpeg").json()["ok"] is False
    assert "unknown model" in c.post("/bottle?model=nope", content=jpeg()).json()["error"]


@pytest.fixture(scope="module")
def real_svc():
    import torch
    if not torch.cuda.is_available():
        pytest.skip("no CUDA")
    cwd = os.getcwd()
    os.chdir(server.WEIGHTS)
    try:
        yield server.Service(["yoloe-26s", "coco"], "auto", "cuda:0")
    finally:
        os.chdir(cwd)


def test_real_blank_frame_no_bottle(real_svc):
    c = TestClient(server.make_app(real_svc))
    for m in ("yoloe-26s", "coco"):
        r = c.post(f"/bottle?model={m}", content=jpeg()).json()
        assert r["ok"] and r["found"] is False, r


def test_real_bottle_images(real_svc):
    """Any downloaded bottle photo in data/bottle/ is found by auto (accuracy is measured by bench.py)."""
    d = os.path.join(server.ROOT, "data", "bottle")
    files = sorted(os.listdir(d))[:3] if os.path.isdir(d) else []
    if not files:
        pytest.skip("no data/bottle images")
    c = TestClient(server.make_app(real_svc))
    hits = 0
    for f in files:
        with open(os.path.join(d, f), "rb") as fh:
            hits += c.post("/bottle?model=auto", content=fh.read()).json()["found"]
    assert hits >= 2
