"""MJPEG HTTP server for the panel: live camera view on demand.

    srv = MjpegServer(port=8091).start()
    while running:
        if srv.wants_frames():        # a viewer or a snapshot request is waiting
            srv.publish(bgr_frame)    # encodes once, every client gets the same bytes
    srv.close()

Routes (HTTP/1.0, one connection per request):
  GET /stream.mjpg   multipart/x-mixed-replace; boundary=frame. Newest frame only: no
                     queue, a slow client simply skips frames. 503 past max_clients.
  GET /snapshot.jpg  one JPEG; waits up to snapshot_timeout_s for a fresh frame, else 503.
  GET /health        {"clients", "has_frame", "frame_age_s", "wants_frames"}

Cheap when nobody watches: publish() returns at once without encoding while
wants_frames() is False. A disconnected stream client is noticed within ~0.5 s
(EOF check on its socket), so the service can release the camera. Stdlib + cv2
(imported on first encode) only; cv2 never touches a camera here.
"""

from __future__ import annotations

import json
import logging
import select
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

log = logging.getLogger("g5vision.stream")

BOUNDARY = "frame"
POLL_S = 0.5          # how often an idle stream handler checks for a dead client / shutdown
FRESH_S = 0.5         # a cached frame younger than this answers a snapshot at once
WRITE_TIMEOUT_S = 10  # a client that accepts nothing for this long is dropped


class MjpegServer:
    def __init__(self, host: str = "127.0.0.1", port: int = 8091, jpeg_quality: int = 70,
                 max_clients: int = 3, snapshot_timeout_s: float = 2.0):
        self.host = host
        self._port = port
        self.jpeg_quality = int(jpeg_quality)
        self.max_clients = int(max_clients)
        self.snapshot_timeout_s = float(snapshot_timeout_s)
        self._cond = threading.Condition()
        self._jpeg: bytes | None = None
        self._seq = 0                 # increments per published frame
        self._frame_t = 0.0           # time.monotonic() of the newest frame
        self._clients = 0             # connected /stream.mjpg clients
        self._snap_waiters = 0        # /snapshot.jpg requests waiting for a frame
        self._closed = False
        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    # ---- lifecycle ----
    def start(self) -> "MjpegServer":
        if self._httpd is not None:
            return self
        server = self

        class Handler(_Handler):
            srv = server

        httpd = ThreadingHTTPServer((self.host, self._port), Handler)
        httpd.daemon_threads = True
        self._httpd = httpd
        self._port = httpd.server_address[1]
        self._thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.25},
                                        name="g5-mjpeg", daemon=True)
        self._thread.start()
        log.info("mjpeg server on http://%s:%d/stream.mjpg", self.host, self._port)
        return self

    def close(self) -> None:
        with self._cond:
            if self._closed:
                return
            self._closed = True
            self._jpeg = None
            self._cond.notify_all()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2)
        # Let handler threads see _closed and finish (they wake at least every POLL_S).
        deadline = time.monotonic() + 2 * POLL_S + 0.5
        with self._cond:
            while (self._clients or self._snap_waiters) and time.monotonic() < deadline:
                self._cond.wait(0.05)

    def __enter__(self) -> "MjpegServer":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- state ----
    @property
    def port(self) -> int:
        return self._port

    @property
    def client_count(self) -> int:
        return self._clients

    def wants_frames(self) -> bool:
        """True while a stream client is connected or a snapshot request waits."""
        return not self._closed and (self._clients > 0 or self._snap_waiters > 0)

    def health(self) -> dict:
        with self._cond:
            age = round(time.monotonic() - self._frame_t, 3) if self._jpeg is not None else None
            return {"clients": self._clients, "has_frame": self._jpeg is not None,
                    "frame_age_s": age, "wants_frames": self.wants_frames()}

    # ---- frames in ----
    def publish(self, bgr) -> bool:
        """Offer a BGR uint8 frame. Encodes once, only if someone waits. Returns True if used."""
        if not self.wants_frames():
            return False
        import cv2  # only when a viewer exists

        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            log.warning("jpeg encode failed")
            return False
        return self.publish_jpeg(buf.tobytes())

    def publish_jpeg(self, jpeg: bytes) -> bool:
        """Same as publish() for an already-encoded JPEG."""
        if not self.wants_frames():
            return False
        with self._cond:
            self._jpeg = bytes(jpeg)
            self._seq += 1
            self._frame_t = time.monotonic()
            self._cond.notify_all()
        return True

    # ---- used by the handler ----
    def _drop_frame_if_idle(self) -> None:
        # Called with _cond held: last consumer gone -> forget the frame (it goes stale).
        if self._clients == 0 and self._snap_waiters == 0:
            self._jpeg = None
        self._cond.notify_all()

    def _join_stream(self) -> bool:
        with self._cond:
            if self._closed or self._clients >= self.max_clients:
                return False
            self._clients += 1
            return True

    def _leave_stream(self) -> None:
        with self._cond:
            self._clients -= 1
            self._drop_frame_if_idle()

    def _next_frame(self, last_seq: int, timeout: float) -> tuple[int, bytes | None]:
        """Wait for a frame newer than last_seq. (seq, jpeg) or (last_seq, None) on timeout/close."""
        with self._cond:
            self._cond.wait_for(lambda: self._closed or (self._jpeg is not None and self._seq != last_seq),
                                timeout)
            if self._closed or self._jpeg is None or self._seq == last_seq:
                return last_seq, None
            return self._seq, self._jpeg

    def _snapshot(self) -> bytes | None:
        with self._cond:
            if self._closed:
                return None
            if self._jpeg is not None and time.monotonic() - self._frame_t <= FRESH_S:
                return self._jpeg
            self._snap_waiters += 1
            try:
                seq = self._seq
                self._cond.wait_for(lambda: self._closed or (self._jpeg is not None and self._seq != seq),
                                    self.snapshot_timeout_s)
                if self._closed or self._jpeg is None or self._seq == seq:
                    return None
                return self._jpeg
            finally:
                self._snap_waiters -= 1
                self._drop_frame_if_idle()


def _peer_closed(sock: socket.socket) -> bool:
    """True if the client hung up (EOF or error). Clients never send after the request."""
    try:
        r, _, _ = select.select([sock], [], [], 0)
        if not r:
            return False
        return sock.recv(1, socket.MSG_PEEK) == b""
    except (OSError, ValueError):
        return True


class _Handler(BaseHTTPRequestHandler):
    srv: MjpegServer
    server_version = "g5vision-mjpeg/1"

    def log_message(self, fmt, *args) -> None:  # quiet: journald, debug level only
        log.debug("%s %s", self.address_string(), fmt % args)

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path == "/stream.mjpg":
            self._stream()
        elif path == "/snapshot.jpg":
            jpeg = self.srv._snapshot()
            if jpeg is None:
                self._plain(503, "no frame\n")
            else:
                self._send_jpeg(jpeg)
        elif path == "/health":
            body = json.dumps(self.srv.health()).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        else:
            self._plain(404, "not found\n")

    def _plain(self, code: int, text: str) -> None:
        body = text.encode()
        self.send_response(code)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_jpeg(self, jpeg: bytes) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(jpeg)

    def _stream(self) -> None:
        srv = self.srv
        if not srv._join_stream():
            self._plain(503, "too many clients\n")
            return
        try:
            self.connection.settimeout(WRITE_TIMEOUT_S)
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Pragma", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.flush()
            seq = -1
            while True:
                seq_new, jpeg = srv._next_frame(seq, POLL_S)
                if srv._closed or _peer_closed(self.connection):
                    break
                if jpeg is None:
                    continue
                seq = seq_new
                self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                                 f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (OSError, ValueError):
            pass  # client went away or stalled past WRITE_TIMEOUT_S
        finally:
            self.close_connection = True
            srv._leave_stream()
