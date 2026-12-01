"""Frame recorder: JPEGs for robotd's run recorder (<run_dir>/frames/<ts>.jpg).

    rec = Recorder()
    rec.handle({"t": "recording", "dir": "/var/lib/g5/runs/42", "fps": 3})   # start / replace
    rec.offer(bgr_frame, time.monotonic())    # in the camera loop; cheap, never blocks
    rec.handle({"t": "recording", "dir": None})                              # stop
    rec.close()                                                               # flush + join

- At most fps frames/s are kept (fps clamped to 0.2..5, default 3), spaced by the
  frame timestamps, so the average rate holds even when the camera runs at 5 fps.
- File name = the frame's ts with 3 decimals ("812.331.jpg"); robotd's events.jsonl
  uses the same monotonic clock. name_clock=time.time switches to wall-clock names.
- JPEG encode + write happen in one background thread behind a queue of depth 2;
  when the queue is full the frame is dropped (counted in stats()["dropped"]).
- Disk cap: saving stops for this recording (one warning) once its bytes would pass
  max_bytes or free disk drops below min_free_bytes. Files are written to a temp
  name and renamed, so a reader never sees half a JPEG.
"""

from __future__ import annotations

import logging
import os
import queue
import shutil
import threading
from pathlib import Path
from typing import Callable

log = logging.getLogger("g5vision.recorder")

FPS_MIN, FPS_MAX, FPS_DEFAULT = 0.2, 5.0, 3.0
QUEUE_DEPTH = 2
_EPS = 1e-6


def clamp_fps(fps) -> float:
    """Number -> clamped to 0.2..5; missing or not a number -> 3."""
    if isinstance(fps, bool) or not isinstance(fps, (int, float)) or fps != fps:
        return FPS_DEFAULT
    return min(FPS_MAX, max(FPS_MIN, float(fps)))


class _Session:
    def __init__(self, run_dir: Path, fps: float):
        self.run_dir = run_dir
        self.frames_dir = run_dir / "frames"
        self.fps = fps
        self.period = 1.0 / fps
        self.next_ts: float | None = None
        self.frames = 0
        self.bytes = 0
        self.dropped = 0
        self.stopped_reason: str | None = None   # None while saving

    def stats(self) -> dict:
        return {"dir": str(self.run_dir), "fps": self.fps, "frames": self.frames, "bytes": self.bytes,
                "dropped": self.dropped, "stopped_reason": self.stopped_reason,
                "active": self.stopped_reason is None}


class Recorder:
    def __init__(self, max_bytes: int = 300_000_000, min_free_bytes: int = 500_000_000,
                 jpeg_quality: int = 75, name_clock: Callable[[], float] | None = None,
                 disk_usage: Callable[[str], object] = shutil.disk_usage):
        self.max_bytes = int(max_bytes)
        self.min_free_bytes = int(min_free_bytes)
        self.jpeg_quality = int(jpeg_quality)
        self._name_clock = name_clock
        self._disk_usage = disk_usage
        self._lock = threading.Lock()
        self._session: _Session | None = None    # current or last recording
        self._q: queue.Queue = queue.Queue(maxsize=QUEUE_DEPTH)
        self._thread: threading.Thread | None = None
        self._closed = False

    # ---- control ----
    def handle(self, msg: dict) -> bool:
        """Apply a robotd {"t":"recording",...} message. Returns True if it was applied."""
        if not isinstance(msg, dict) or msg.get("t") != "recording":
            return False
        if msg.get("on") is False or ("dir" in msg and msg["dir"] is None):
            self.stop()
            return True
        try:
            self.start(msg.get("dir"), msg.get("fps"))
        except ValueError as e:
            log.warning("recording refused: %s", e)
            return False
        return True

    def start(self, run_dir, fps=None) -> None:
        """Start (or replace) a recording into <run_dir>/frames/. ValueError on a bad dir."""
        if self._closed:
            raise ValueError("recorder closed")
        if not isinstance(run_dir, (str, os.PathLike)) or not str(run_dir):
            raise ValueError(f"dir must be an absolute path, got {run_dir!r}")
        path = Path(run_dir)
        if not path.is_absolute():
            raise ValueError(f"dir must be an absolute path, got {str(run_dir)!r}")
        try:
            (path / "frames").mkdir(parents=True, exist_ok=True)
        except OSError as e:
            raise ValueError(f"cannot create {path / 'frames'}: {e}") from e
        s = _Session(path, clamp_fps(fps))
        with self._lock:
            old = self._session
            if old is not None and old.stopped_reason is None:
                old.stopped_reason = "replaced"
            self._session = s
            if self._thread is None:
                self._thread = threading.Thread(target=self._writer, name="g5-recorder", daemon=True)
                self._thread.start()
        log.info("recording frames to %s at %.2g fps", s.frames_dir, s.fps)

    def stop(self) -> None:
        with self._lock:
            s = self._session
            if s is not None and s.stopped_reason is None:
                s.stopped_reason = "stopped"
                log.info("recording stopped: %d frames, %d bytes in %s", s.frames, s.bytes, s.frames_dir)

    @property
    def active(self) -> bool:
        s = self._session
        return s is not None and s.stopped_reason is None

    def stats(self) -> dict:
        """Counters of the current (or last) recording."""
        with self._lock:
            s = self._session
            if s is None:
                return {"dir": None, "fps": None, "frames": 0, "bytes": 0, "dropped": 0,
                        "stopped_reason": None, "active": False}
            return s.stats()

    # ---- frames in (camera loop) ----
    def offer(self, bgr, ts: float) -> bool:
        """Maybe save this frame (ts = time.monotonic() of the frame). Never blocks. True if queued."""
        s = self._session
        if s is None or s.stopped_reason is not None:
            return False
        if s.next_ts is not None and ts + _EPS < s.next_ts:
            return False                      # fps cap
        # Keep the average rate: next slot = previous slot + period, resync after a gap.
        s.next_ts = ts + s.period if s.next_ts is None or ts - s.next_ts > s.period else s.next_ts + s.period
        name_ts = self._name_clock() if self._name_clock is not None else ts
        try:
            self._q.put_nowait((s, f"{name_ts:.3f}.jpg", bgr.copy()))
        except queue.Full:
            with self._lock:
                s.dropped += 1
            return False
        return True

    def flush(self, timeout: float | None = None) -> None:
        """Wait until every queued frame is written."""
        if self._thread is None:
            return
        if timeout is None:
            self._q.join()
            return
        done = threading.Event()
        threading.Thread(target=lambda: (self._q.join(), done.set()), daemon=True).start()
        done.wait(timeout)

    def close(self) -> None:
        """Stop, write what is queued, end the writer thread."""
        if self._closed:
            return
        self._closed = True
        self.stop()
        if self._thread is not None:
            self._q.put(None)
            self._thread.join(timeout=10)

    def __enter__(self) -> "Recorder":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- writer thread ----
    def _writer(self) -> None:
        import cv2

        while True:
            item = self._q.get()
            try:
                if item is None:
                    return
                s, name, frame = item
                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if not ok:
                    with self._lock:
                        s.dropped += 1
                    continue
                data = buf.tobytes()
                reason = self._cap_reason(s, len(data))
                with self._lock:
                    if s.stopped_reason is not None and s.stopped_reason not in ("stopped", "replaced"):
                        continue                  # already capped
                    if reason is not None:
                        if s.stopped_reason is None:
                            s.stopped_reason = reason
                        log.warning("recording %s stopped: %s (%d frames, %d bytes)",
                                    s.frames_dir, reason, s.frames, s.bytes)
                        continue
                try:
                    tmp = s.frames_dir / f".{name}.tmp"
                    tmp.write_bytes(data)
                    os.replace(tmp, s.frames_dir / name)
                except OSError as e:
                    with self._lock:
                        if s.stopped_reason is None:
                            s.stopped_reason = f"write_error: {e}"
                    log.warning("recording %s stopped: write failed: %s", s.frames_dir, e)
                    continue
                with self._lock:
                    s.frames += 1
                    s.bytes += len(data)
            except Exception:  # never kill the writer thread
                log.exception("recorder writer error")
            finally:
                self._q.task_done()

    def _cap_reason(self, s: _Session, n: int) -> str | None:
        if s.bytes + n > self.max_bytes:
            return "max_bytes"
        try:
            free = self._disk_usage(str(s.frames_dir)).free
        except OSError:
            return None
        if free < self.min_free_bytes:
            return "disk_low"
        return None
