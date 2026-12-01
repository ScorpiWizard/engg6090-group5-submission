"""Shared fixtures: a fake robotd on a Unix socket in a short temp dir."""

from __future__ import annotations

import json
import os
import shutil
import socket
import tempfile
import threading
import time

import pytest


class FakeRobotd:
    """Accepts clients, records every line they send, can push lines back."""

    def __init__(self, path: str, greet: list[dict] | None = None) -> None:
        self.path = path
        self.greet = greet or []  # lines sent to each client right after its hello
        self.lines: list[dict] = []  # every line received, all connections
        self.conns: list[socket.socket] = []
        self.accepted = 0
        self._srv: socket.socket | None = None
        self._threads: list[threading.Thread] = []

    def start(self) -> "FakeRobotd":
        if os.path.exists(self.path):
            os.unlink(self.path)
        self._srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._srv.bind(self.path)
        self._srv.listen(4)
        t = threading.Thread(target=self._accept, args=(self._srv,), daemon=True)
        t.start()
        self._threads.append(t)
        return self

    def _accept(self, srv: socket.socket) -> None:
        while True:
            try:
                conn, _ = srv.accept()
            except OSError:
                return
            self.accepted += 1
            self.conns.append(conn)
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn: socket.socket) -> None:
        f = conn.makefile("rb")
        greeted = False
        try:
            for raw in f:
                obj = json.loads(raw)
                obj["_conn"] = self.accepted
                self.lines.append(obj)
                if not greeted:
                    greeted = True
                    for g in self.greet:
                        self.push(conn, g)
        except (OSError, ValueError):
            pass

    @staticmethod
    def push(conn: socket.socket, obj_or_bytes) -> None:
        data = obj_or_bytes if isinstance(obj_or_bytes, bytes) else (json.dumps(obj_or_bytes) + "\n").encode()
        conn.sendall(data)

    def of_type(self, t: str) -> list[dict]:
        return [m for m in self.lines if m.get("t") == t]

    def stop(self) -> None:
        if self._srv is not None:
            self._srv.close()
            self._srv = None
        for c in self.conns:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            c.close()
        self.conns.clear()
        if os.path.exists(self.path):
            os.unlink(self.path)


def wait_for(cond, timeout=3.0, step=0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


@pytest.fixture
def sock_path():
    d = tempfile.mkdtemp(prefix="g5v")  # short: AF_UNIX paths max ~104 bytes on macOS
    yield os.path.join(d, "api.sock")
    shutil.rmtree(d, ignore_errors=True)


@pytest.fixture
def robotd(sock_path):
    srv = FakeRobotd(sock_path).start()
    yield srv
    srv.stop()
