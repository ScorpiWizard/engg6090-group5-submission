"""robotd local API client. Standard library only.

Wire format: Unix domain socket, one UTF-8
JSON object per line, max 4096 bytes per line including the newline. Every
object has "t". Receivers ignore unknown "t" values and unknown fields.

client -> robotd: hello (first line on every connection), light, bottle, hb, status
robotd -> client: hello_ack, status, mode, error

RobotdClient never raises into the caller's loop: while robotd is down, send_*
returns False and a background thread keeps reconnecting with backoff.
"""

from __future__ import annotations

import json
import logging
import os
import queue
import socket
import sys
import threading
import time
from typing import Callable, Iterator, TextIO

log = logging.getLogger(__name__)

PROTO_VERSION = 1
MAX_LINE = 4096  # bytes, including the trailing newline
DEFAULT_SOCK = "/run/robotd/api.sock"
KNOWN_RX = frozenset({"hello_ack", "status", "mode", "vision", "recording", "error"})
MODES = frozenset({"idle", "find_light", "find_bottle"})


def default_sock_path() -> str:
    return os.environ.get("G5_API_SOCK", DEFAULT_SOCK)


def encode_line(obj: dict) -> bytes:
    """One JSON object -> one newline-terminated line. Raises ValueError if too long."""
    line = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode() + b"\n"
    if len(line) > MAX_LINE:
        raise ValueError(f"line is {len(line)} bytes, cap is {MAX_LINE}")
    return line


def decode_line(raw: bytes) -> dict | None:
    """Parse one received line; None for junk (bad JSON, not an object, no "t")."""
    try:
        obj = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return None
    if not isinstance(obj, dict) or not isinstance(obj.get("t"), str):
        return None
    return obj


class _Sender:
    """Builds the client -> robotd messages (seq + ts) and hands lines to _write."""

    def __init__(self) -> None:
        self._seq = 0
        self._seq_lock = threading.Lock()

    def _next_seq(self) -> int:
        with self._seq_lock:
            self._seq = (self._seq + 1) & 0xFFFFFFFF  # u32, wraps
            return self._seq

    def _stamped(self, t: str, **fields) -> dict:
        return {"t": t, "seq": self._next_seq(), "ts": round(time.monotonic(), 3), **fields}

    def send(self, obj: dict) -> bool:
        try:
            line = encode_line(obj)
        except (TypeError, ValueError) as e:
            log.error("not sent (%s): %.200r", e, obj)
            return False
        return self._write(line)

    def _write(self, line: bytes) -> bool:  # pragma: no cover - overridden
        raise NotImplementedError

    def send_light(self, state: str, conf: float, raw_state: str | None = None,
                   raw_conf: float | None = None, raw_bbox=None) -> bool:
        """state/conf: the debounced light. raw_* (only added when given): this frame's
        own detection, undebounced (raw_bbox [x, y, w, h] px or null), for robotd-side fusion."""
        extra: dict = {}
        if raw_state is not None:
            extra["raw_state"] = raw_state
            extra["raw_conf"] = round(float(raw_conf or 0.0), 3)
            extra["raw_bbox"] = list(raw_bbox) if raw_bbox is not None else None
        return self.send(self._stamped("light", state=state, conf=round(float(conf), 3), **extra))

    def send_bottle(self, found: bool, cx=0.0, cy=0.0, w=0.0, h=0.0, conf=0.0,
                    bearing_deg: float | None = None, source: str | None = None,
                    dist_mm: float | None = None, axle_bearing_deg: float | None = None,
                    axle_dist_mm: float | None = None, dist_src: str | None = None,
                    clipped: str | None = None) -> bool:
        """Optional fields, only added to the line when given (not None):
        bearing_deg (+ = left, off the camera's optical axis, no mount yaw) and
        dist_mm (horizontal camera -> bottle centre) are what robotd uses;
        axle_bearing_deg / axle_dist_mm (from the axle origin), dist_src
        ("base"|"height"|"width") and clipped ("left"|"right"|"both") are info."""
        r = lambda x: round(float(x), 3)  # noqa: E731
        extra: dict = {}
        if bearing_deg is not None:
            extra["bearing_deg"] = round(float(bearing_deg), 2)
        if source is not None:
            extra["source"] = str(source)
        if dist_mm is not None:
            extra["dist_mm"] = round(float(dist_mm), 1)
        if axle_bearing_deg is not None:
            extra["axle_bearing_deg"] = round(float(axle_bearing_deg), 2)
        if axle_dist_mm is not None:
            extra["axle_dist_mm"] = round(float(axle_dist_mm), 1)
        if dist_src is not None:
            extra["dist_src"] = str(dist_src)
        if clipped is not None:
            extra["clipped"] = str(clipped)
        return self.send(
            self._stamped("bottle", found=bool(found), cx=r(cx), cy=r(cy), w=r(w), h=r(h), conf=r(conf), **extra)
        )

    def send_hb(self) -> bool:
        return self.send(self._stamped("hb"))

    def request_status(self) -> bool:
        return self.send({"t": "status"})


class StdoutSink(_Sender):
    """Same send_* API, but prints each line (for --no-robotd and debugging)."""

    def __init__(self, stream: TextIO | None = None) -> None:
        super().__init__()
        self._stream = stream

    def _write(self, line: bytes) -> bool:
        stream = self._stream or sys.stdout
        stream.write(line.decode())
        stream.flush()
        return True

    def poll(self) -> list[dict]:
        return []

    def start(self) -> "StdoutSink":
        return self

    def close(self) -> None:
        pass


class RobotdClient(_Sender):
    """Connects to robotd, sends hello first, keeps reconnecting, reads replies.

    on_message(obj) is called from the reader thread for each known robotd
    message; poll() returns queued messages without blocking; iterating the
    client blocks for messages until close(). Latest mode/status are kept in
    .mode and .status.
    """

    def __init__(
        self,
        path: str | None = None,
        name: str = "vision",
        on_message: Callable[[dict], None] | None = None,
        backoff_min: float = 0.2,
        backoff_max: float = 5.0,
        io_timeout: float = 0.5,
    ) -> None:
        super().__init__()
        self.path = path or default_sock_path()
        self.name = name
        self.on_message = on_message
        self.backoff_min, self.backoff_max = backoff_min, backoff_max
        self.io_timeout = io_timeout
        self.mode: str | None = None
        self.status: dict | None = None
        self.hello_ack: dict | None = None
        self.connects = 0  # successful connections so far
        self._sock: socket.socket | None = None
        self._wlock = threading.Lock()
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._rx: queue.Queue[dict] = queue.Queue(maxsize=256)
        self._thread: threading.Thread | None = None

    # lifecycle -------------------------------------------------------------
    def start(self) -> "RobotdClient":
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="robotd-client", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        self._drop_socket()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> "RobotdClient":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()

    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def wait_connected(self, timeout: float | None = None) -> bool:
        return self._connected.wait(timeout)

    # sending ---------------------------------------------------------------
    def _write(self, line: bytes) -> bool:
        with self._wlock:
            sock = self._sock
            if sock is None:
                return False
            try:
                sock.sendall(line)
                return True
            except OSError as e:
                log.warning("send failed, reconnecting: %s", e)
        self._drop_socket()
        return False

    # receiving -------------------------------------------------------------
    def poll(self) -> list[dict]:
        out = []
        while True:
            try:
                out.append(self._rx.get_nowait())
            except queue.Empty:
                return out

    def __iter__(self) -> Iterator[dict]:
        while not self._stop.is_set():
            try:
                yield self._rx.get(timeout=0.2)
            except queue.Empty:
                continue

    def _handle(self, obj: dict) -> None:
        t = obj["t"]
        if t not in KNOWN_RX:
            log.debug("ignoring unknown t=%r", t)
            return
        if t == "mode":
            if obj.get("mode") not in MODES:
                log.warning("ignoring bad mode %r", obj.get("mode"))
                return
            self.mode = obj["mode"]
        elif t == "status":
            self.status = obj
        elif t == "hello_ack":
            self.hello_ack = obj
            if obj.get("v") != PROTO_VERSION:
                log.warning("robotd speaks v=%r, we speak v=%d", obj.get("v"), PROTO_VERSION)
        elif t == "error":
            log.warning("robotd error: %s", obj.get("msg"))
        try:
            self._rx.put_nowait(obj)
        except queue.Full:  # nobody is polling: drop the oldest
            try:
                self._rx.get_nowait()
            except queue.Empty:
                pass
            self._rx.put_nowait(obj)
        if self.on_message is not None:
            try:
                self.on_message(obj)
            except Exception:
                log.exception("on_message callback failed")

    # connection thread -----------------------------------------------------
    def _drop_socket(self) -> None:
        self._connected.clear()
        with self._wlock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def _connect_once(self) -> socket.socket:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.io_timeout)
        try:
            sock.connect(self.path)
            # hello must be the first line: send it before anyone else can write
            sock.sendall(encode_line({"t": "hello", "v": PROTO_VERSION, "name": self.name}))
        except OSError:
            sock.close()
            raise
        return sock

    def _run(self) -> None:
        delay = self.backoff_min
        last_err = None
        while not self._stop.is_set():
            try:
                sock = self._connect_once()
            except OSError as e:
                err = f"{type(e).__name__}: {e}"
                if err != last_err:
                    log.info("robotd not reachable at %s (%s); retrying", self.path, err)
                    last_err = err
                self._stop.wait(delay)
                delay = min(self.backoff_max, delay * 2)
                continue
            with self._wlock:
                self._sock = sock
            self.connects += 1
            self._connected.set()
            log.info("connected to robotd at %s", self.path)
            delay, last_err = self.backoff_min, None
            self._read_loop(sock)
            self._drop_socket()
            if not self._stop.is_set():
                log.info("robotd connection lost; reconnecting")
                self._stop.wait(delay)

    def _read_loop(self, sock: socket.socket) -> None:
        buf = b""
        skipping = False  # inside an over-long line: discard until newline
        while not self._stop.is_set():
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return  # robotd closed
            buf += chunk
            while True:
                nl = buf.find(b"\n")
                if nl < 0:
                    if len(buf) >= MAX_LINE:
                        if not skipping:
                            log.warning("dropping over-long line from robotd")
                        skipping, buf = True, b""
                    break
                raw, buf = buf[:nl], buf[nl + 1 :]
                if skipping:
                    skipping = False
                    continue
                if len(raw) + 1 > MAX_LINE:
                    log.warning("dropping over-long line from robotd")
                    continue
                obj = decode_line(raw)
                if obj is None:
                    log.debug("ignoring junk line %.80r", raw)
                    continue
                self._handle(obj)
