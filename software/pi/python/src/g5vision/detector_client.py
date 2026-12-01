"""Client for the AI bottle detector on detector-pc, plus BottleFinder (AI with HSV
fallback + geometry). Standard library (http.client keep-alive, threading) + cv2 for JPEG.

Server (detector/ on detector-pc, the team interface spec "Vision additions"):
  POST {url}/bottle   body = JPEG, Content-Type image/jpeg, ?model= / ?prompt= optional
    -> {"ok":true,"found":bool,"box":[x1,y1,x2,y2] px,"cx","cy","w","h" (0..1),"conf","model","ms"}
       {"ok":false,...} = error
  GET  {url}/health   -> 200 = alive

The vision loop must never wait on the network: submit() only hands the frame
to a worker thread (and drops it if a request is still in flight); latest()
returns the last answer and its age. Health: GET /health every health_period_s
while the client is in use (submit() called in the last IDLE_AFTER_S), and a
successful /bottle counts as a health check. Unhealthy after FAIL_LIMIT failures
or timeouts in a row, or at once on a connection error (refused, no route);
health keeps being retried in the background, and frames are only sent while
healthy.
"""

from __future__ import annotations

import http.client
import json
import logging
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any

from .bottle import BottleConfig, BottleResult, detect_bottle

if TYPE_CHECKING:  # pragma: no cover
    import numpy as np

    from .config import CameraConfig, VisionConfig

log = logging.getLogger(__name__)

FAIL_LIMIT = 3
IDLE_AFTER_S = 5.0


@dataclass(frozen=True)
class Detection:
    """One answer from the detector server, for the frame submitted at t (monotonic)."""

    found: bool
    cx: float = 0.0
    cy: float = 0.0
    w: float = 0.0
    h: float = 0.0
    conf: float = 0.0
    box: tuple[float, float, float, float] | None = None  # px x1, y1, x2, y2
    model: str = ""
    ms: float = 0.0  # server inference time
    rtt_ms: float = 0.0  # round trip incl. encode
    t: float = 0.0  # monotonic time of the frame's submit()


def _is_connect_error(e: BaseException) -> bool:
    reason = getattr(e, "reason", e)
    if isinstance(reason, (socket.timeout, TimeoutError)):
        return False
    return isinstance(reason, (ConnectionRefusedError, ConnectionResetError, socket.gaierror, OSError)) and not isinstance(
        e, urllib.error.HTTPError)


def parse_reply(obj: Any, frame_w: int, frame_h: int, min_conf: float, t: float = 0.0,
                rtt_ms: float = 0.0) -> Detection:
    """Server JSON -> Detection. Raises ValueError for ok:false or a malformed reply.
    found with conf < min_conf counts as not found."""
    if not isinstance(obj, dict) or obj.get("ok") is not True:
        msg = obj.get("error") or obj.get("msg") if isinstance(obj, dict) else None
        raise ValueError(f"detector error: {msg or obj!r:.200}")
    found = bool(obj.get("found"))
    conf = float(obj.get("conf") or 0.0)
    model = str(obj.get("model") or "")
    ms = float(obj.get("ms") or 0.0)
    if not found or conf < min_conf:
        return Detection(False, conf=conf, model=model, ms=ms, rtt_ms=rtt_ms, t=t)
    box = obj.get("box")
    box_t = tuple(float(v) for v in box) if isinstance(box, (list, tuple)) and len(box) == 4 else None
    if all(isinstance(obj.get(k), (int, float)) for k in ("cx", "cy", "w", "h")):
        cx, cy, w, h = (float(obj[k]) for k in ("cx", "cy", "w", "h"))
    elif box_t is not None:
        x1, y1, x2, y2 = box_t
        cx, cy = (x1 + x2) / 2 / frame_w, (y1 + y2) / 2 / frame_h
        w, h = (x2 - x1) / frame_w, (y2 - y1) / frame_h
    else:
        raise ValueError(f"detector reply has no box: {obj!r:.200}")
    return Detection(True, cx, cy, w, h, conf, box_t, model, ms, rtt_ms, t)


class DetectorClient:
    """Non-blocking client for the detector-pc bottle detector. Thread-safe.

    c = DetectorClient("http://192.0.2.10:8766"); c.start()
    c.submit(frame)            # never blocks; False if dropped
    det, age = c.latest()      # last Detection (or None) and its age in s
    c.healthy                  # server answering?
    c.close()
    """

    def __init__(self, url: str, timeout_s: float = 0.6, health_period_s: float = 2.0, model: str = "",
                 min_conf: float = 0.25, prompt: str = "", jpeg_quality: int = 80) -> None:
        self.url = url.rstrip("/")
        self.timeout_s = timeout_s
        self.health_period_s = health_period_s
        self.model, self.prompt = model, prompt
        self.min_conf = min_conf
        self.jpeg_quality = int(jpeg_quality)
        self.fails = 0  # failures in a row
        self.sent = self.dropped = self.errors = 0
        self.last_error: str | None = None
        self._healthy = False
        self._latest: Detection | None = None
        self._pending: tuple[Any, float] | None = None
        self._busy = False
        self._last_use = 0.0
        self._next_health = 0.0
        self._cond = threading.Condition()
        self._stop = False
        self._thread: threading.Thread | None = None
        self._conn: http.client.HTTPConnection | None = None  # worker thread only (keep-alive)

    @classmethod
    def from_config(cls, v: "VisionConfig") -> "DetectorClient":
        return cls(v.detector_url, v.timeout_s, v.health_period_s, v.model, v.min_conf, v.prompt, v.jpeg_quality)

    # lifecycle -------------------------------------------------------------
    def start(self) -> "DetectorClient":
        if self._thread is None:
            self._stop = False
            self._thread = threading.Thread(target=self._run, name="detector-client", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        with self._cond:
            self._stop = True
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=self.timeout_s + 1.0)
            self._thread = None

    stop = close

    def __enter__(self) -> "DetectorClient":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()

    # caller side -----------------------------------------------------------
    @property
    def healthy(self) -> bool:
        return self._healthy

    @property
    def busy(self) -> bool:
        return self._busy or self._pending is not None

    def submit(self, bgr: "np.ndarray") -> bool:
        """Queue one frame for the server (copied). Never blocks. Returns False when
        dropped (a request is in flight, or the server is not healthy)."""
        now = time.monotonic()
        with self._cond:
            if self._last_use == 0.0 or now - self._last_use > IDLE_AFTER_S:
                self._next_health = 0.0  # coming back into use: check health now
            self._last_use = now
            if not self._healthy or self._busy or self._pending is not None:
                self.dropped += 1
                self._cond.notify_all()
                return False
            self._pending = (bgr.copy(), now)
            self._cond.notify_all()
        return True

    def latest(self) -> tuple[Detection | None, float]:
        """(last Detection or None, its age in s since its frame was submitted; inf if none)."""
        d = self._latest
        return d, (time.monotonic() - d.t) if d is not None else float("inf")

    # worker ----------------------------------------------------------------
    def _fail(self, what: str, e: BaseException) -> None:
        self.errors += 1
        self.fails += 1
        err = f"{what}: {type(e).__name__}: {getattr(e, 'reason', e)}"
        connect = _is_connect_error(e)
        if self._healthy and (connect or self.fails >= FAIL_LIMIT):
            log.warning("detector %s unhealthy (%s)", self.url, err)
            self._healthy = False
        elif err != self.last_error:
            log.debug("detector %s", err)
        self.last_error = err

    def _ok(self) -> None:
        if not self._healthy:
            log.info("detector %s healthy", self.url)
        self.fails = 0
        self._healthy = True
        self._next_health = time.monotonic() + self.health_period_s

    def _drop_conn(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:  # noqa: BLE001
                pass
            self._conn = None

    def _request(self, method: str, path: str, body: bytes | None = None,
                 headers: dict | None = None, limit: int = 65536) -> bytes:
        """One request on a kept-alive connection (saves a TCP handshake per frame over
        Tailscale). A reused connection the server already closed is retried once on a
        fresh one. Any other error drops the connection and raises."""
        u = urllib.parse.urlsplit(self.url)
        base = u.path.rstrip("/")
        for attempt in (0, 1):
            reused = self._conn is not None
            if self._conn is None:
                self._conn = http.client.HTTPConnection(u.hostname or "", u.port or 80, timeout=self.timeout_s)
            try:
                self._conn.request(method, base + path, body=body, headers=headers or {})
                r = self._conn.getresponse()
                data = r.read(limit)
                if r.status != 200:
                    self._drop_conn()
                    raise urllib.error.HTTPError(self.url + path, r.status, r.reason, r.headers, None)
                if r.will_close:
                    self._drop_conn()
                return data
            except (http.client.RemoteDisconnected, BrokenPipeError, ConnectionResetError):
                self._drop_conn()
                if not reused or attempt:
                    raise
            except Exception:
                self._drop_conn()
                raise
        raise RuntimeError("unreachable")  # pragma: no cover

    def _health(self) -> None:
        try:
            self._request("GET", "/health", limit=4096)
            self._ok()
        except Exception as e:  # noqa: BLE001 - any failure = unhealthy
            self._fail("health", e)
        self._next_health = time.monotonic() + self.health_period_s

    def _post(self, frame: "np.ndarray", t: float) -> None:
        import cv2

        t0 = time.monotonic()
        try:
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if not ok:
                raise ValueError("JPEG encode failed")
            q = {k: v for k, v in (("model", self.model), ("prompt", self.prompt)) if v}
            path = "/bottle" + ("?" + urllib.parse.urlencode(q) if q else "")
            obj = json.loads(self._request("POST", path, jpg.tobytes(), {"Content-Type": "image/jpeg"}))
            det = parse_reply(obj, frame.shape[1], frame.shape[0], self.min_conf, t,
                              round((time.monotonic() - t0) * 1000, 1))
        except Exception as e:  # noqa: BLE001
            self._fail("bottle", e)
            return
        self.sent += 1
        self._latest = det
        self._ok()

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._stop:
                    now = time.monotonic()
                    in_use = self._last_use and now - self._last_use <= IDLE_AFTER_S
                    if self._pending is not None:
                        break
                    if in_use and now >= self._next_health:
                        break
                    wait = (self._next_health - now) if in_use else 0.5
                    self._cond.wait(max(0.01, min(0.5, wait)))
                if self._stop:
                    self._drop_conn()
                    return
                job, self._pending = self._pending, None
                self._busy = True
            try:
                if job is not None:
                    self._post(*job)
                else:
                    self._health()
            finally:
                self._busy = False


class BottleFinder:
    """AI detector when healthy and fresh, else the HSV fallback; adds bearing/dist
    (camera frame for robotd, plus the axle frame; geometry.locate_box).

    find(frame) never blocks on the network. client=None means HSV only (also
    when vision.detector_url is empty)."""

    def __init__(self, camera: "CameraConfig", bottle: BottleConfig = BottleConfig(),
                 vision: "VisionConfig | None" = None, client: DetectorClient | None = None) -> None:
        self.camera, self.bottle_cfg = camera, bottle
        self.fresh_s = vision.fresh_s if vision is not None else 0.5
        if client is None and vision is not None and vision.detector_url:
            client = DetectorClient.from_config(vision)
        self.client = client.start() if client is not None else None

    def find(self, frame: "np.ndarray", submit: bool = True) -> BottleResult:
        from .geometry import locate_box

        res = None
        if self.client is not None:
            if submit:
                self.client.submit(frame)
            det, age = self.client.latest()
            if det is not None and age < self.fresh_s and self.client.healthy:
                res = (BottleResult(True, det.cx, det.cy, det.w, det.h, round(det.conf, 3), "ai")
                       if det.found else BottleResult(source="ai"))
        if res is None:
            res = detect_bottle(frame, self.bottle_cfg)
        if res.found:
            fh, fw = frame.shape[:2]
            f = locate_box(res.cx, res.cy, res.w, res.h, self.camera, self.bottle_cfg, (fw, fh))
            res = replace(res, bearing_deg=f.cam_bearing_deg, dist_mm=f.cam_dist_mm,
                          axle_bearing_deg=f.bearing_deg, axle_dist_mm=f.dist_mm,
                          dist_src=f.dist_src, clipped=f.clipped)
        return res

    def close(self) -> None:
        if self.client is not None:
            self.client.close()
