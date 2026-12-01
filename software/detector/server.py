"""g5 bottle detector server (detector-pc). Trimmed port of the original AR4 detect_server.py: no SAM, no masks.

The Pi (g5vision, find_bottle mode) posts one camera frame at a time and gets the best bottle box back.
Models load once at startup, are warmed, and stay on the GPU. One lock serialises GPU work.

  GET  /health -> {"ok": true, "models": [...], "default": "<name>", "prompt": "<text>", "gpu": "<name>",
                   "uptime_s": float, "requests": int}
  POST /bottle[?model=yoloe-26s|coco|auto][&thr=0.25][&prompt=<text>][&imgsz=640][&min_h=0.05]
       body: raw JPEG bytes (Content-Type: image/jpeg), any size (the Pi sends 320x180 / 320x240)
    -> {"ok": true, "found": bool, "box": [x1,y1,x2,y2] px | null, "cx","cy","w","h" (0..1 of the image),
        "conf": float, "model": "<name that answered>", "ms": float (server time incl. decode),
        "infer_ms": float, "width": W, "height": H, "n": number of boxes over thr}
  Errors: {"ok": false, "error": "<one line>"} with HTTP 200 (same as the original server).

Models:
  yoloe-26s  YOLOE-26s-seg, open vocabulary, fixed prompt "bottle" (--prompt; set once + warmed;
             another ?prompt= works but costs ~0.3 s per change and changes it for everyone).
  coco       YOLO11n COCO, class 39 "bottle" only. No text encoder.
  auto       yoloe-26s, and coco only when yoloe finds nothing.

Pick rule: highest confidence box over thr whose height is >= min_h of the frame (drops tiny far hits).

usage :  python server.py [--port 8766] [--models yoloe-26s,coco]
"""
import argparse
import logging
import os
import sys
import threading
import time

ROOT = os.environ.get("G5_DET_ROOT", os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("YOLO_CONFIG_DIR", os.path.join(ROOT, "ultra_cfg"))
os.environ.setdefault("HF_HUB_DISABLE_TELEMETRY", "1")
WEIGHTS = os.environ.get("G5_DET_WEIGHTS", os.path.join(ROOT, "weights"))
LOGDIR = os.path.join(ROOT, "logs")
PIDFILE = os.path.join(ROOT, "server.pid")

# "bottle" beat "plastic water bottle" on the test photos (bench 2026-11-24: 21/29 vs 5/29 found at thr 0.25).
DEFAULT_PROMPT = "bottle"
COCO_BOTTLE = 39
# server name -> (kind, weights file)
REGISTRY = {
    "yoloe-26s": ("yoloe", "yoloe-26s-seg.pt"),
    "coco": ("coco", "yolo11n.pt"),
}
DEFAULT_MODELS = "yoloe-26s,coco"
DEFAULT_DEFAULT = "auto"

log = logging.getLogger("g5det")


class YoloeDetector:
    """YOLOE with a fixed text prompt. Embeddings cached per prompt; the predictor rebuild on a
    prompt change (~0.3 s) is why the prompt is fixed and warmed at startup."""

    def __init__(self, weights, device, prompt):
        from ultralytics import YOLOE
        self.m = YOLOE(weights)
        self.m.to(device)
        self.device = device
        self.prompt = None
        self._emb = {}
        self.set_prompt(prompt)

    def set_prompt(self, prompt):
        if prompt == self.prompt:
            return
        emb = self._emb.get(prompt)
        if emb is None:
            emb = self.m.model.get_text_pe([prompt], cache_clip_model=True)
            if len(self._emb) > 32:
                self._emb.clear()
            self._emb[prompt] = emb
        self.m.set_classes([prompt], emb)
        self.prompt = prompt

    def detect(self, img, thr, imgsz, prompt=None):
        if prompt:
            self.set_prompt(prompt)
        r = self.m.predict(img, imgsz=imgsz, conf=thr, max_det=10, device=self.device, verbose=False)[0]
        return _boxes(r)


class CocoDetector:
    def __init__(self, weights, device):
        from ultralytics import YOLO
        self.m = YOLO(weights)
        self.m.to(device)
        self.device = device

    def detect(self, img, thr, imgsz, prompt=None):  # noqa: ARG002 - prompt has no meaning here
        r = self.m.predict(img, imgsz=imgsz, conf=thr, max_det=10, classes=[COCO_BOTTLE],
                           device=self.device, verbose=False)[0]
        return _boxes(r)


def _boxes(r):
    b = r.boxes
    if b is None or len(b) == 0:
        return []
    xyxy = b.xyxy.cpu().numpy()
    sc = b.conf.cpu().numpy()
    return [(float(sc[i]), [float(v) for v in xyxy[i]]) for i in range(len(sc))]


def pick(boxes, w, h, thr, min_h):
    """Best box: highest score over thr with height >= min_h * h. Returns (score, box) or None."""
    best = None
    for s, (x1, y1, x2, y2) in boxes:
        x1, x2 = max(0.0, min(x1, w)), max(0.0, min(x2, w))
        y1, y2 = max(0.0, min(y1, h)), max(0.0, min(y2, h))
        if s < thr or (y2 - y1) < min_h * h or x2 <= x1:
            continue
        if best is None or s > best[0]:
            best = (s, [x1, y1, x2, y2])
    return best


def result_dict(best, w, h, model, n):
    if best is None:
        return {"ok": True, "found": False, "box": None, "cx": 0.0, "cy": 0.0, "w": 0.0, "h": 0.0,
                "conf": 0.0, "model": model, "width": w, "height": h, "n": n}
    s, (x1, y1, x2, y2) = best
    return {"ok": True, "found": True, "box": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
            "cx": round((x1 + x2) / 2 / w, 4), "cy": round((y1 + y2) / 2 / h, 4),
            "w": round((x2 - x1) / w, 4), "h": round((y2 - y1) / h, 4),
            "conf": round(s, 4), "model": model, "width": w, "height": h, "n": n}


class Service:
    def __init__(self, names, default, device="cuda:0", prompt=DEFAULT_PROMPT, detectors=None):
        self.device = device
        self.prompt = prompt
        self.lock = threading.Lock()
        self.t_start = time.time()
        self.requests = 0
        if detectors is not None:  # tests inject fakes
            self.detectors = detectors
            self.gpu = "fake"
        else:
            import torch
            self.gpu = torch.cuda.get_device_name(0) if device.startswith("cuda") else device
            self.detectors = {}
            for n in names:
                kind, wfile = REGISTRY[n]
                t0 = time.perf_counter()
                self.detectors[n] = (YoloeDetector(wfile, device, prompt) if kind == "yoloe"
                                     else CocoDetector(wfile, device))
                log.info("loaded %s in %.1f s", n, time.perf_counter() - t0)
        self.default = default if default in self.models() else next(iter(self.detectors))
        if detectors is None:
            self.warmup()

    def models(self):
        names = list(self.detectors)
        if "yoloe-26s" in names and "coco" in names:
            names.append("auto")
        return names

    def warmup(self):
        import cv2
        import numpy as np
        for size in ((240, 320), (180, 320), (480, 640)):
            img = np.full((*size, 3), 128, np.uint8)
            cv2.rectangle(img, (size[1] // 2 - 15, size[0] // 4), (size[1] // 2 + 15, size[0] * 3 // 4),
                          (200, 180, 160), -1)
            for n in self.detectors:
                t0 = time.perf_counter()
                for _ in range(3):
                    self.infer(img, n, 0.01, 640, None)
                log.info("warm %s %s %.0f ms", n, size, (time.perf_counter() - t0) * 1000)

    def infer(self, img, model, thr, imgsz, prompt):
        """-> (boxes, model that answered). 'auto' = yoloe, then coco if yoloe found nothing."""
        import torch
        order = ["yoloe-26s", "coco"] if model == "auto" else [model]
        boxes, used = [], order[0]
        with self.lock, torch.inference_mode():
            for m in order:
                used = m
                boxes = self.detectors[m].detect(img, thr, imgsz, prompt if m == "yoloe-26s" else None)
                if boxes:
                    break
        return boxes, used


def handle_bottle(svc, body, q):
    import cv2
    import numpy as np
    t0 = time.perf_counter()
    if not body:
        raise ValueError("empty body: send the JPEG bytes as the request body")
    img = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("body is not a decodable image")
    model = q.get("model") or svc.default
    if model not in svc.models():
        raise ValueError(f"unknown model {model!r}; loaded: {', '.join(svc.models())}")
    thr = float(q.get("thr", 0.25))
    min_h = float(q.get("min_h", 0.05))
    imgsz = int(q.get("imgsz", 640))
    if not (32 <= imgsz <= 1280):
        raise ValueError("imgsz must be 32..1280")
    prompt = (q.get("prompt") or "").strip() or None
    h, w = img.shape[:2]
    t1 = time.perf_counter()
    boxes, used = svc.infer(img, model, thr, imgsz, prompt)
    infer_ms = (time.perf_counter() - t1) * 1000
    best = pick(boxes, w, h, thr, min_h)
    out = result_dict(best, w, h, used, len(boxes))
    out["infer_ms"] = round(infer_ms, 1)
    out["ms"] = round((time.perf_counter() - t0) * 1000, 1)
    svc.requests += 1
    log.info("bottle %dx%d model=%s found=%s conf=%.2f n=%d %.1f ms (infer %.1f)",
             w, h, used, out["found"], out["conf"], len(boxes), out["ms"], infer_ms)
    return out


def make_app(svc):
    from fastapi import FastAPI, Request
    from fastapi.responses import JSONResponse
    from starlette.concurrency import run_in_threadpool

    app = FastAPI(title="g5 bottle detector")

    def err(e):
        msg = " ".join(f"{type(e).__name__}: {e}".split())[:300]
        return JSONResponse({"ok": False, "error": msg}, status_code=200)

    @app.exception_handler(Exception)
    async def _any(request, exc):  # noqa: ARG001
        log.exception("unhandled")
        return err(exc)

    @app.get("/health")
    def health():
        return {"ok": True, "models": svc.models(), "default": svc.default, "prompt": svc.prompt,
                "gpu": svc.gpu, "uptime_s": round(time.time() - svc.t_start, 1), "requests": svc.requests}

    @app.post("/bottle")
    async def bottle(request: Request):
        body = await request.body()
        try:
            return await run_in_threadpool(handle_bottle, svc, body, dict(request.query_params))
        except Exception as e:  # noqa: BLE001
            log.warning("bottle failed: %s", e)
            return err(e)

    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--models", default=os.environ.get("G5_DET_MODELS", DEFAULT_MODELS),
                    help="comma list from: " + ", ".join(REGISTRY))
    ap.add_argument("--default", default=os.environ.get("G5_DET_DEFAULT", DEFAULT_DEFAULT),
                    help="model used when the request names none (a loaded model or auto)")
    ap.add_argument("--prompt", default=DEFAULT_PROMPT)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--log", default=os.path.join(LOGDIR, "server.log"))
    ap.add_argument("--console", action="store_true", help="log to the console instead of the log file")
    a = ap.parse_args()

    os.makedirs(LOGDIR, exist_ok=True)
    os.makedirs(WEIGHTS, exist_ok=True)
    if a.console:
        logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    else:
        # Detached (WMI / scheduled task) runs have no console: everything goes to the log.
        fh = open(a.log, "a", encoding="utf-8", buffering=1)
        sys.stdout = sys.stderr = fh
        logging.basicConfig(level=logging.INFO, stream=fh, format="%(asctime)s %(levelname)s %(message)s")
    os.chdir(WEIGHTS)  # ultralytics resolves (and would download) weights in cwd
    with open(PIDFILE, "w") as f:
        f.write(str(os.getpid()))
    log.info("starting pid=%d models=%s default=%s prompt=%r", os.getpid(), a.models, a.default, a.prompt)
    names = [n.strip() for n in a.models.split(",") if n.strip()]
    bad = [n for n in names if n not in REGISTRY]
    if bad:
        raise SystemExit(f"unknown models {bad}; choose from {list(REGISTRY)}")
    svc = Service(names, a.default, a.device, a.prompt)

    import uvicorn
    log.info("listening on %s:%d", a.host, a.port)
    # Keep idle keep-alive connections 2 min: the Pi reuses one connection between frames.
    uvicorn.run(make_app(svc), host=a.host, port=a.port, log_level="warning", access_log=False,
                timeout_keep_alive=120)


if __name__ == "__main__":
    main()
