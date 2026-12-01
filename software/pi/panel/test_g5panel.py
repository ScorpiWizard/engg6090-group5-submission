#!/usr/bin/env python3
"""Tests for g5panel.py against a fake robotd Unix socket. Stdlib only.

run: python3 pi/panel/test_g5panel.py   (or: python3 -m pytest pi/panel)
Optional sim check against the real robotd: G5_ROBOTD=/path/to/robotd (no ESP32 needed).
"""
import gzip
import io
import json
import math
import os
import re
import tarfile
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g5panel  # noqa: E402

# Test addresses. Tailscale ones are taken from the panel's own Tailscale ranges (host 7 of each),
# so no real node address sits in the file; the others are RFC 5737 / RFC 3849 documentation addresses.
TS_V4 = str(g5panel.TS_NETS[0][7])
TS_V6 = str(g5panel.TS_NETS[1][7])


class FakeRobotd:
    """Answers like robotd: status -> status line, motors/stop -> nothing (or error when
    refuse_motion), probe/servo/... -> queued. Pushes lines to subscribed clients."""

    def __init__(self, path, refuse_motion=False, api=2):
        self.path, self.refuse_motion, self.api = path, refuse_motion, api
        self.interlocks = {"red_light": True, "too_close": True}
        self.delay = {}  # t -> seconds before answering (slow robotd)
        self.before = []  # lines sent on the request connection before each reply (unrelated pushes)
        self.conns = []
        self.received = []
        self.subs = []
        self.lock = threading.Lock()
        self.srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.srv.bind(path)
        self.srv.listen(8)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=self._client, args=(c,), daemon=True).start()

    def _client(self, c):
        with self.lock:
            self.conns.append(c)
        f = c.makefile("rwb")
        try:
            for line in f:
                v = json.loads(line)
                with self.lock:
                    self.received.append((time.monotonic(), v))
                out = []
                t = v.get("t")
                if t == "hello":
                    out = [{"t": "hello_ack", "v": self.api}, {"t": "mode", "mode": "idle"}, {"t": "vision", "on": False}]
                elif t == "sub":
                    with self.lock:
                        self.subs.append(c)
                elif t == "status":
                    out = [{"t": "status", "link": "down", "proto_ok": False, "esp_fw": None, "esp_features": None,
                            "telemetry": None, "telemetry_age_ms": None}]
                elif t == "motors" and self.refuse_motion:
                    out = [{"t": "error", "msg": "motion refused: ESP32 link not up"}]
                elif t in ("motors", "stop", "drive"):
                    out = []
                elif t == "runs":
                    out = [{"t": "runs", "runs": [{"id": "20261124-001000-auto", "mode": "auto", "bytes": 10}]}]
                elif t == "params":
                    out = [{"t": "params", "values": {"drive.track_width_mm": 245.0}, "source": "/x/robot.toml", "dirty": False}]
                elif t == "interlocks":
                    self.interlocks.update({k: v[k] for k in ("red_light", "too_close") if k in v})
                    out = [{"t": "interlocks", **self.interlocks}]
                elif t == "grab":
                    out = [{"t": "error", "msg": "grab refused: arm unavailable (servo driver not found)"}]
                else:
                    out = [{"t": "queued", "cmd": t}]
                if self.delay.get(t):
                    time.sleep(self.delay[t])
                if t not in ("hello", "sub", "status"):
                    out = list(self.before) + out
                for o in out:
                    f.write((json.dumps(o) + "\n").encode())
                f.flush()
        except (OSError, ValueError):
            pass

    def push(self, obj):
        with self.lock:
            for c in self.subs:
                try:
                    c.sendall((json.dumps(obj) + "\n").encode())
                except OSError:
                    pass

    def drop_clients(self):
        """robotd restarts: every client connection is closed."""
        with self.lock:
            for c in self.conns:
                try:
                    c.shutdown(socket.SHUT_RDWR)
                    c.close()
                except OSError:
                    pass
            self.conns, self.subs = [], []

    def got(self, t):
        with self.lock:
            return [(ts, v) for ts, v in self.received if v.get("t") == t]

    def close(self):
        self.srv.close()


def post(base, obj, client="A", path="/api"):
    req = urllib.request.Request(base + path, data=json.dumps(obj).encode(), method="POST",
                                 headers={"Content-Type": "application/json", "X-G5-Client": client})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


class SSE:
    """Minimal EventSource: collects data lines in a thread."""

    def __init__(self, base, client):
        self.lines = []
        self.r = urllib.request.urlopen(base + "/events?client=" + client, timeout=10)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            for raw in self.r:
                if raw.startswith(b"data: "):
                    self.lines.append(json.loads(raw[6:]))
        except (OSError, ValueError):
            pass

    def wait_for(self, pred, secs=3):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            for v in list(self.lines):
                if pred(v):
                    return v
            time.sleep(0.02)
        return None

    def close(self):
        self.r.close()


def start_panel(sock):
    srv, panel = g5panel.serve(sock, "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, panel, f"http://127.0.0.1:{srv.server_address[1]}"


class PanelBase(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="g5p")
        self.sock = os.path.join(self.dir, "api.sock")
        self.fake = FakeRobotd(self.sock)
        self.srv, self.panel, self.base = start_panel(self.sock)
        end = time.monotonic() + 3
        while not self.panel.robotd_up and time.monotonic() < end:
            time.sleep(0.02)

    def tearDown(self):
        self.panel.stop_evt.set()
        self.srv.shutdown()
        self.srv.server_close()
        self.fake.close()
        shutil.rmtree(self.dir, ignore_errors=True)


class PanelTests(PanelBase):
    def test_page_loads(self):
        with urllib.request.urlopen(self.base + "/", timeout=5) as r:
            html = r.read().decode()
        self.assertEqual(r.status, 200)
        self.assertIn("STOP", html)
        self.assertIn('id="tab-drive"', html)
        js = {}
        for name in ("core.js", "test.js", "run.js", "status.js", "drive.js", "runs.js", "calib.js", "armsim.js", "arm.js", "style.css"):
            with urllib.request.urlopen(self.base + "/" + name, timeout=5) as r:
                js[name] = r.read().decode()
                self.assertEqual(r.status, 200, name)
        self.assertIn("EventSource", js["core.js"])
        for name, text in [("index.html", html)] + list(js.items()):
            self.assertNotRegex(text, r"(src|href)=[\"']?https?://", name)  # no CDN
        for bad in ("/test_drive.mjs", "/../g5panel.py", "/%2e%2e/g5panel.py", "/g5panel.py", "/web/core.js"):
            with self.assertRaises(urllib.error.HTTPError, msg=bad) as e:
                urllib.request.urlopen(self.base + bad, timeout=5)
            self.assertEqual(e.exception.code, 404, bad)

    def test_unrelated_push_is_not_the_reply(self):
        # robotd broadcasts run-recorder events ("recording"); a command's reply must be its own answer
        self.fake.before = [{"t": "recording", "dir": "/x/runs/1", "fps": 3}]
        try:
            code, r = post(self.base, {"t": "grab"})
            self.assertEqual((code, r["t"]), (200, "error"))
            code, r = post(self.base, {"t": "reset_encoders"})
            self.assertEqual((code, r["t"]), (200, "queued"))
        finally:
            self.fake.before = []

    def test_status_passthrough(self):
        code, r = post(self.base, {"t": "status"})
        self.assertEqual((code, r["t"], r["link"]), (200, "status", "down"))

    def test_probe_passthrough_only_known_fields(self):
        code, r = post(self.base, {"t": "probe", "cmd": "motor_pulse", "gpio": 11, "duty_pct": 20, "ms": 200, "evil": 1})
        self.assertEqual((code, r["t"]), (200, "queued"))
        sent = self.fake.got("probe")[-1][1]
        self.assertEqual(sent, {"t": "probe", "cmd": "motor_pulse", "gpio": 11, "duty_pct": 20, "ms": 200})
        code, r = post(self.base, {"t": "probe", "cmd": "motor_pulse", "gpio": 11, "duty_pct": 80})
        self.assertEqual(code, 400)

    def test_servo_and_new_commands(self):
        for obj in ({"t": "servo", "ch": 3, "us": 1500}, {"t": "arm", "us": [1500] * 6, "duration_ms": 800},
                    {"t": "reset_encoders"}, {"t": "request_sensors"}, {"t": "i2c_scan"}, {"t": "config", "telemetry_hz": 10}, {"t": "config", "telemetry_hz": 0}):
            code, r = post(self.base, obj)
            self.assertEqual((code, r["t"]), (200, "queued"), obj)
        self.assertEqual(self.fake.got("servo")[-1][1], {"t": "servo", "ch": 3, "us": 1500})
        for bad in ({"t": "servo", "ch": 16, "us": 1500}, {"t": "servo", "ch": 0, "us": 300},
                    {"t": "arm", "us": [1500] * 5}):
            self.assertEqual(post(self.base, bad)[0], 400, bad)

    def test_allow_list(self):
        for t in ("hello", "sub", "set_mode", "light", "bottle", "hb", "vision", "nope"):
            code, r = post(self.base, {"t": t, "mode": "find_light", "on": True})
            self.assertEqual(code, 400, t)
            self.assertEqual(r["t"], "error")
        self.assertEqual(self.fake.got("set_mode"), [])
        self.assertEqual(self.fake.got("light"), [])
        self.assertEqual(len(self.fake.got("vision")), 0)

    def test_speed_cap_setting(self):
        self.assertEqual(g5panel.MAX_SPEED_PCT, 100)  # default: no cap (the team 2026-11-24)
        post(self.base, {"t": "motors", "left": 12000, "right": -9000})
        self.assertEqual(self.fake.got("motors")[-1][1], {"t": "motors", "left": 10000, "right": -9000})
        post(self.base, {"t": "drive", "v_mm_s": 5000, "w_dps": -999})
        self.assertEqual(self.fake.got("drive")[-1][1], {"t": "drive", "v_mm_s": 1000, "w_dps": -360})
        try:
            self.assertEqual(g5panel.configure_caps(60), 60)
            post(self.base, {"t": "motors", "left": 9000, "right": -9000})
            self.assertEqual(self.fake.got("motors")[-1][1], {"t": "motors", "left": 6000, "right": -6000})
            post(self.base, {"t": "drive", "v_mm_s": 5000, "w_dps": 999})
            self.assertEqual(self.fake.got("drive")[-1][1], {"t": "drive", "v_mm_s": 600, "w_dps": 216})
            self.assertEqual(post(self.base, {"t": "leg", "id": 1, "kind": "turn", "turn_deg": 90, "speed_mm_s": 700})[0], 400)
        finally:
            g5panel.configure_caps(100)
        d = tempfile.mkdtemp(prefix="g5c")
        try:
            p = os.path.join(d, "robot.toml")
            with open(p, "w") as f:
                f.write("[panel]\nmax_speed_pct = 40 # % | The team\n")
            os.environ["G5_ROBOT_TOML"] = p
            self.assertEqual(g5panel.load_max_pct(), (40, p + " [panel] max_speed_pct"))
            os.environ["G5_PANEL_MAX_PCT"] = "75"
            self.assertEqual(g5panel.load_max_pct()[0], 75)
        finally:
            os.environ.pop("G5_ROBOT_TOML", None)
            os.environ.pop("G5_PANEL_MAX_PCT", None)
            shutil.rmtree(d, ignore_errors=True)

    def test_motors_stopped_after_300ms(self):
        code, r = post(self.base, {"t": "motors", "left": 9000, "right": -9000})
        self.assertEqual((code, r["t"]), (200, "sent"))
        t0, m = self.fake.got("motors")[-1]
        self.assertEqual((m["left"], m["right"]), (9000, -9000))
        time.sleep(0.6)
        stops = [ts for ts, v in self.fake.got("motors") if ts > t0 and v["left"] == 0 and v["right"] == 0]
        self.assertTrue(stops, "panel did not send motors 0 after the browser went quiet")
        self.assertGreaterEqual(stops[0] - t0, 0.28)
        self.assertLess(stops[0] - t0, 0.45)

    def test_motor_refresh_keeps_running(self):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.6:
            post(self.base, {"t": "motors", "left": 1000, "right": 1000})
            time.sleep(0.1)
        zero = lambda: [ts for ts, v in self.fake.got("motors") if ts > t0 and v["left"] == 0]
        self.assertEqual(zero(), [])
        time.sleep(0.5)
        self.assertTrue(zero())

    def test_single_driver(self):
        a, b = SSE(self.base, "A"), SSE(self.base, "B")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.assertEqual(post(self.base, {"t": "servo", "ch": 0, "us": 0}, client="A")[0], 200)
            code, r = post(self.base, {"t": "motors", "left": 500, "right": 500}, client="B")
            self.assertEqual(code, 403)
            self.assertIn("view only", r["msg"])
            self.assertEqual(post(self.base, {"t": "stop"}, client="B")[0], 200)  # STOP is for everyone
            self.assertEqual(post(self.base, {"t": "status"}, client="B")[0], 200)
            self.assertTrue(b.wait_for(lambda v: v.get("t") == "panel" and v.get("driver") == self.panel.tag("A")))
            # viewers and /health see only the short tag, never the driver's client ID (the X-G5-Client credential)
            self.assertNotEqual(self.panel.tag("A"), "A")
            with urllib.request.urlopen(self.base + "/health", timeout=5) as h:
                self.assertEqual(json.loads(h.read())["driver"], self.panel.tag("A"))
            # driver moving, then its page closes -> stop + seat free
            post(self.base, {"t": "motors", "left": 500, "right": 500}, client="A")
            t0 = time.monotonic()
            n = len(b.lines)
            a.close()
            self.assertTrue(b.wait_for(lambda v: v.get("t") == "panel" and v.get("driver") is None
                                       and b.lines.index(v) >= n, 5))
            self.assertTrue([ts for ts, _ in self.fake.got("stop") if ts > t0])
            self.assertEqual(post(self.base, {"t": "servo", "ch": 0, "us": 0}, client="B")[0], 200)
        finally:
            b.close()

    def test_sse_pushes_robotd_lines(self):
        s = SSE(self.base, "A")
        try:
            self.assertTrue(s.wait_for(lambda v: v.get("t") == "panel"))
            time.sleep(0.1)
            self.fake.push({"t": "telemetry", "data": {"enc": [1, 2], "motors": [0, 0], "tof_mm": [None, 100, None],
                                                         "colour": None, "battery_mv": None, "status": 1}})
            self.fake.push({"t": "fault", "code": "ServoDriverInit", "detail": 0})
            self.fake.push({"t": "ack", "seq": 4, "cmd": "servo", "result": "Refused"})
            self.fake.push({"t": "i2c_scan", "bus": 0, "mux_ch": None, "addrs": [104, 112], "hex": ["0x68", "0x70"]})
            self.fake.push({"t": "something_new", "x": 1})
            self.assertTrue(s.wait_for(lambda v: v.get("t") == "telemetry" and v["data"]["enc"] == [1, 2]))
            for t in ("fault", "ack", "i2c_scan", "something_new"):
                self.assertTrue(s.wait_for(lambda v, t=t: v.get("t") == t), t)
        finally:
            s.close()

    def test_bad_requests(self):
        req = urllib.request.Request(self.base + "/api", data=b'{"t":"status"}', method="POST",
                                     headers={"Content-Type": "text/plain"})
        with self.assertRaises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(e.exception.code, 415)
        req = urllib.request.Request(self.base + "/api", data=b'{"t":"stop"}', method="POST",
                                     headers={"Content-Type": "application/json", "Origin": "http://evil.example"})
        with self.assertRaises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(e.exception.code, 403)


class V1CommandTests(PanelBase):
    """v1 commands (INTERFACES "v1"): drive, legs, run, interlocks, grab, record, params; GET helpers."""

    def test_drive_clamped_and_zeroed_after_300ms(self):
        code, r = post(self.base, {"t": "drive", "v_mm_s": 5000, "w_dps": -999.6, "evil": 1})
        self.assertEqual((code, r["t"]), (200, "sent"))
        t0, d = self.fake.got("drive")[-1]
        self.assertEqual(d, {"t": "drive", "v_mm_s": 1000, "w_dps": -360})
        time.sleep(0.6)
        zero = [ts for ts, v in self.fake.got("drive") if ts > t0 and v["v_mm_s"] == 0 and v["w_dps"] == 0]
        self.assertTrue(zero, "panel did not send drive 0 after the browser went quiet")
        self.assertGreaterEqual(zero[0] - t0, 0.28)
        self.assertLess(zero[0] - t0, 0.45)
        self.assertEqual(self.fake.got("stop"), [])  # drive 0, not stop (stop limps the arm)
        for bad in ({"t": "drive", "v_mm_s": "fast", "w_dps": 0}, {"t": "drive", "v_mm_s": True, "w_dps": 0}):
            self.assertEqual(post(self.base, bad)[0], 400, bad)

    def test_legs(self):
        wall = {"t": "leg", "id": 50001, "kind": "follow_wall", "side": "auto", "setpoint_mm": 0,
                "stop": {"type": "front_wall", "mm": 250}, "speed_mm_s": 200, "timeout_ms": 15000, "max_dist_mm": 3000}
        self.assertEqual(post(self.base, dict(wall, junk=2))[0], 200)
        self.assertEqual(self.fake.got("leg")[-1][1], wall)
        turn = {"t": "leg", "id": 50002, "kind": "turn", "turn_deg": -90, "speed_mm_s": 150, "timeout_ms": 6000, "max_dist_mm": 0}
        self.assertEqual(post(self.base, dict(turn, stop={"type": "none"}))[0], 200)
        self.assertEqual(self.fake.got("leg")[-1][1], turn)
        side = dict(wall, stop={"type": "side_open", "mm": 300, "side": "left"})
        self.assertEqual(post(self.base, side)[0], 200)
        self.assertEqual(self.fake.got("leg")[-1][1]["stop"], {"type": "side_open", "mm": 300, "side": "left"})
        for bad in (dict(wall, kind="fly"), dict(wall, id=0), dict(wall, side="up"), dict(wall, stop={"type": "x"}),
                    dict(turn, turn_deg=720), dict(wall, speed_mm_s=5000), dict(side, stop={"type": "side_open", "mm": 1})):
            self.assertEqual(post(self.base, bad)[0], 400, bad)
        self.assertEqual(post(self.base, {"t": "leg_abort"}, client="B")[0], 200)  # anyone may abort

    def test_run_commands_and_viewer_rules(self):
        self.assertEqual(post(self.base, {"t": "run", "cmd": "start", "mode": "auto", "route": "default",
                                          "label": "trial <3>"}, client="A")[0], 200)
        self.assertEqual(self.fake.got("run")[-1][1], {"t": "run", "cmd": "start", "mode": "auto",
                                                        "route": "default", "label": "trial 3"})
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.assertEqual(post(self.base, {"t": "run", "cmd": "start", "mode": "auto"}, client="B")[0], 403)
            self.assertEqual(post(self.base, {"t": "run", "cmd": "pause"}, client="B")[0], 403)
            self.assertEqual(post(self.base, {"t": "run", "cmd": "stop"}, client="B")[0], 200)  # stop is for everyone
            self.assertEqual(post(self.base, {"t": "interlocks"}, client="B")[0], 200)  # query is read-only
            self.assertEqual(post(self.base, {"t": "interlocks", "red_light": False}, client="B")[0], 403)
            self.assertEqual(post(self.base, {"t": "runs"}, client="B")[0], 200)
            self.assertEqual(post(self.base, {"t": "params"}, client="B")[0], 200)
            self.assertEqual(post(self.base, {"t": "param", "key": "drive.track_width_mm", "value": 240}, client="B")[0], 403)
        finally:
            a.close()
        for bad in ({"t": "run", "cmd": "go"}, {"t": "run", "cmd": "start", "mode": "turbo"},
                    {"t": "run", "cmd": "start", "route": "../etc"}):
            self.assertEqual(post(self.base, bad)[0], 400, bad)

    def test_interlocks_grab_record_params(self):
        code, r = post(self.base, {"t": "interlocks", "red_light": False, "too_close": True})
        self.assertEqual((code, r), (200, {"t": "interlocks", "red_light": False, "too_close": True}))
        self.assertEqual(post(self.base, {"t": "interlocks", "red_light": "no"})[0], 400)
        code, r = post(self.base, {"t": "grab"})
        self.assertEqual((code, r["t"]), (200, "error"))
        self.assertIn("arm unavailable", r["msg"])
        self.assertEqual(post(self.base, {"t": "record", "on": True, "label": "free drive"})[1]["t"], "queued")
        self.assertEqual(self.fake.got("record")[-1][1], {"t": "record", "on": True, "label": "free drive"})
        self.assertEqual(post(self.base, {"t": "record"})[0], 400)
        code, r = post(self.base, {"t": "runs"})
        self.assertEqual(r["runs"][0]["id"], "20261124-001000-auto")
        code, r = post(self.base, {"t": "params"})
        self.assertEqual(r["values"]["drive.track_width_mm"], 245.0)
        self.assertEqual(post(self.base, {"t": "param", "key": "drive.track_width_mm", "value": 241})[0], 200)
        self.assertEqual(self.fake.got("param")[-1][1], {"t": "param", "key": "drive.track_width_mm", "value": 241.0})
        self.assertEqual(post(self.base, {"t": "param", "key": "safety.too_close_enable", "value": False})[0], 200)
        for bad in ({"t": "param", "key": "Drive Width", "value": 1}, {"t": "param", "key": "a.b", "value": "x"},
                    {"t": "param", "key": "a.b"}):
            self.assertEqual(post(self.base, bad)[0], 400, bad)
        for t in ("params_save", "params_reload", "leg_abort"):
            self.assertEqual(post(self.base, {"t": t})[0], 200, t)
            self.assertEqual(self.fake.got(t)[-1][1], {"t": t})

    def test_api_version_and_ping_power(self):
        with urllib.request.urlopen(self.base + "/health", timeout=5) as r:
            h = json.loads(r.read())
        end = time.monotonic() + 2
        while h.get("robotd_api") is None and time.monotonic() < end:
            time.sleep(0.05)
            with urllib.request.urlopen(self.base + "/health", timeout=5) as r:
                h = json.loads(r.read())
        self.assertEqual(h["robotd_api"], 2)
        with urllib.request.urlopen(self.base + "/ping", timeout=5) as r:
            self.assertEqual(json.loads(r.read())["t"], "pong")
        with urllib.request.urlopen(self.base + "/power", timeout=5) as r:
            p = json.loads(r.read())
        self.assertEqual(p["t"], "power")
        if not p["available"]:
            self.assertIn("vcgencmd", p["why"])
        d = g5panel.decode_throttled(0x50000)
        self.assertEqual((d["under_voltage_now"], d["under_voltage_ever"], d["throttled_ever"]), (False, True, True))
        self.assertEqual(g5panel.decode_throttled(0x50005)["flags"][:2], ["under-voltage now", "throttled now"])


def get_json(url):
    try:
        with urllib.request.urlopen(url, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


class FilesTests(PanelBase):
    """Runs (download, meta, events), params baseline, camera proxy."""

    def setUp(self):
        super().setUp()
        self.runs = os.path.join(self.dir, "runs")
        run = os.path.join(self.runs, "20261124-001000-auto")
        os.makedirs(os.path.join(run, "frames"))
        with open(os.path.join(run, "meta.json"), "w") as f:
            json.dump({"mode": "auto", "result": "done", "red_wait_s": 4.2}, f)
        with open(os.path.join(run, "events.jsonl"), "w") as f:
            for i in range(1000):
                f.write(json.dumps({"t": "telemetry", "ts": i * 0.05, "wall": "x", "data": {"enc": [i, i], "tof_mm": [100, None, 120]}}) + "\n")
                if i % 100 == 0:
                    f.write(json.dumps({"t": "leg_done", "ts": i * 0.05, "id": i, "result": "Done"}) + "\n")
        with open(os.path.join(run, "frames", "1.0.jpg"), "wb") as f:
            f.write(b"\xff\xd8jpeg")
        with open(os.path.join(self.dir, "outside.txt"), "w") as f:
            f.write("secret")
        os.environ["G5_RUN_DIR"] = self.runs

    def tearDown(self):
        os.environ.pop("G5_RUN_DIR", None)
        os.environ.pop("G5_PARAMS_BASELINE", None)
        os.environ.pop("G5_VISION_HTTP", None)
        super().tearDown()

    def test_run_meta_events_download(self):
        code, m = get_json(self.base + "/runs/20261124-001000-auto/meta")
        self.assertEqual((code, m["meta"]["red_wait_s"]), (200, 4.2))
        code, ev = get_json(self.base + "/runs/20261124-001000-auto/events?max=200")
        self.assertEqual(code, 200)
        self.assertEqual((ev["total"], ev["telemetry"]), (1010, 1000))
        legs = [x for x in ev["lines"] if x["t"] == "leg_done"]
        self.assertEqual(len(legs), 10)  # every non-telemetry line kept
        self.assertLessEqual(len(ev["lines"]), 220)
        self.assertGreater(len(ev["lines"]), 100)
        with urllib.request.urlopen(self.base + "/runs/20261124-001000-auto.tar.gz", timeout=5) as r:
            data = r.read()
            self.assertIn("attachment", r.headers["Content-Disposition"])
        names = tarfile.open(fileobj=io.BytesIO(data), mode="r:gz").getnames()
        self.assertIn("20261124-001000-auto/meta.json", names)
        self.assertIn("20261124-001000-auto/frames/1.0.jpg", names)
        for bad in ("/runs/nope/meta", "/runs/..%2foutside.txt/meta", "/runs/.hidden.tar.gz", "/runs/../outside.txt/meta"):
            code, r = get_json(self.base + bad)
            self.assertEqual(code, 404, bad)

    def test_events_gz(self):
        run = os.path.join(self.runs, "r2")
        os.makedirs(run)
        with gzip.open(os.path.join(run, "events.jsonl.gz"), "wt") as f:
            f.write('{"t":"run_state","ts":1,"state":"running"}\n{"t":"telemetry","ts":1.1,"enc":[1,2]}\nnot json\n')
        code, ev = get_json(self.base + "/runs/r2/events")
        self.assertEqual((code, [x["t"] for x in ev["lines"]]), (200, ["run_state", "telemetry"]))

    def test_params_baseline(self):
        p = os.path.join(self.dir, "robot.toml")
        with open(p, "w") as f:
            f.write('[drive]\ntrack_width_mm = 245.0 # mm | CAD\n[tof.front]\noffset_mm = 0\n[vision]\ndetector_url = "http://x:8766"\n')
        os.environ["G5_PARAMS_BASELINE"] = p
        code, b = get_json(self.base + "/params/baseline")
        self.assertEqual(code, 200)
        self.assertEqual(b["source"], p)
        self.assertEqual(b["values"], {"drive.track_width_mm": 245.0, "tof.front.offset_mm": 0, "vision.detector_url": "http://x:8766"})

    def test_camera_proxy(self):
        os.environ["G5_VISION_HTTP"] = "http://127.0.0.1:9"  # nothing listens
        code, r = get_json(self.base + "/camera/snapshot.jpg")
        self.assertEqual(code, 503)
        self.assertIn("camera service not reachable", r["msg"])
        vis = FakeVision()
        try:
            os.environ["G5_VISION_HTTP"] = f"http://127.0.0.1:{vis.port}"
            with urllib.request.urlopen(self.base + "/camera/snapshot.jpg", timeout=5) as r:
                self.assertEqual((r.headers["Content-Type"], r.read()), ("image/jpeg", b"\xff\xd8snap"))
            with urllib.request.urlopen(self.base + "/camera/stream.mjpg", timeout=5) as r:
                self.assertIn("multipart/x-mixed-replace", r.headers["Content-Type"])
                body = r.read()
            self.assertEqual(body.count(b"--frame"), 3)
            self.assertEqual(vis.streams, 1)
        finally:
            vis.close()


class FakeVision:
    """g5-vision's HTTP side: /snapshot.jpg and a 3-frame /stream.mjpg."""

    def __init__(self):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        outer = self
        self.streams = 0

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/snapshot.jpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", "6")
                    self.end_headers()
                    self.wfile.write(b"\xff\xd8snap")
                elif self.path == "/stream.mjpg":
                    outer.streams += 1
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    for i in range(3):
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 4\r\n\r\njpg" + bytes([48 + i]) + b"\r\n")
                        self.wfile.flush()
                        time.sleep(0.05)
                else:
                    self.send_error(404)

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.port = self.srv.server_address[1]
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def close(self):
        self.srv.shutdown()
        self.srv.server_close()


def post_raw(base, body, headers, path="/api"):
    req = urllib.request.Request(base + path, data=body, method="POST", headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


class FixWaveTests(PanelBase):
    """Audit fixes: H5, M1, M2, M3, M5, L1."""

    def test_h5_slow_robotd_no_resend(self):
        self.fake.delay["grab"] = 2.0
        code, r = post(self.base, {"t": "grab"})
        self.assertEqual(code, 504)
        self.assertIn("NOT resent", r["msg"])
        time.sleep(0.8)
        self.assertEqual(len(self.fake.got("grab")), 1)  # sent once, even though it timed out
        for t in ("leg",):
            self.fake.delay[t] = 2.0
        code, r = post(self.base, {"t": "leg", "id": 9, "kind": "turn", "turn_deg": 90})
        self.assertEqual(code, 504)
        time.sleep(0.8)
        self.assertEqual(len(self.fake.got("leg")), 1)

    def test_h5_stale_connection_reconnects_without_double_send(self):
        self.assertEqual(post(self.base, {"t": "status"})[0], 200)
        self.fake.drop_clients()  # robotd restarted
        time.sleep(0.2)
        code, r = post(self.base, {"t": "record", "on": True, "label": "x"})
        self.assertEqual((code, r["t"]), (200, "queued"))
        self.assertEqual(len(self.fake.got("record")), 1)

    def test_m3_stop_not_blocked_by_slow_command(self):
        self.fake.delay["params_save"] = 1.2
        th = threading.Thread(target=post, args=(self.base, {"t": "params_save"}))
        th.start()
        time.sleep(0.15)
        t0 = time.monotonic()
        self.assertEqual(post(self.base, {"t": "stop"}, client="B")[0], 200)
        stops = [ts for ts, _ in self.fake.got("stop") if ts >= t0]
        self.assertTrue(stops)
        self.assertLess(stops[0] - t0, 0.3)
        th.join()

    def test_api_stop_path(self):
        code, r = post_raw(self.base, b"", {"X-G5-Client": "Z"}, path="/api/stop")
        self.assertEqual(code, 200)
        self.assertEqual(self.fake.got("stop")[-1][1], {"t": "stop"})
        self.assertEqual(self.fake.got("run")[-1][1], {"t": "run", "cmd": "stop"})

    def test_m1_host_and_origin(self):
        hj = {"Content-Type": "application/json", "X-G5-Client": "A"}
        body = b'{"t":"drive","v_mm_s":100,"w_dps":0}'
        for host in ("evil.example", "evil.example:8090", "g5-robot.evil.com", "203.0.113.7"):
            self.assertEqual(post_raw(self.base, body, hj | {"Host": host, "Origin": "http://" + host})[0], 403, host)
            req = urllib.request.Request(self.base + "/", headers={"Host": host})
            with self.assertRaises(urllib.error.HTTPError, msg=host) as e:
                urllib.request.urlopen(req, timeout=5)
            self.assertEqual(e.exception.code, 403)
        for host in ("g5-robot:8090", "g5-robot.tail0000.ts.net:8090", TS_V4 + ":8090", "localhost", "[::1]:8090"):  # documentation example
            self.assertEqual(post_raw(self.base, b'{"t":"status"}', hj | {"Host": host, "Origin": "http://" + host})[0], 200, host)
        self.assertEqual(post_raw(self.base, b'{"t":"status"}', hj | {"Host": "g5-robot:8090", "Origin": "http://evil.example"})[0], 403)
        self.assertFalse(g5panel.host_allowed(None))
        self.assertFalse(g5panel.host_allowed("192.0.2.5:8090", g5panel.parse_allow(g5panel.DEFAULT_ALLOW)))

    def test_m2_idle_timeout_and_connection_cap(self):
        self.panel.handler.timeout = 0.5
        s = socket.create_connection(self.srv.server_address)
        s.settimeout(3)
        t0 = time.monotonic()
        self.assertEqual(s.recv(100), b"")  # idle connection dropped by the panel
        self.assertLess(time.monotonic() - t0, 2.5)
        s.close()
        self.panel.handler.timeout = 3
        old = g5panel.MAX_CONNS
        g5panel.MAX_CONNS = 2
        idle = [socket.create_connection(self.srv.server_address) for _ in range(3)]
        try:
            time.sleep(0.2)
            code, r = post(self.base, {"t": "status"})
            self.assertEqual(code, 503)
            self.assertIn("only", r["msg"])
            code, r = post_raw(self.base, b"", {"X-G5-Client": "A"}, path="/api/stop")
            self.assertEqual(code, 200)  # STOP still gets out
        finally:
            g5panel.MAX_CONNS = old
            for c in idle:
                c.close()

    def test_m2_sse_cap(self):
        old = g5panel.MAX_STREAMS
        g5panel.MAX_STREAMS = 1
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            code, r = get_json(self.base + "/events?client=B")
            self.assertEqual(code, 503)
        finally:
            g5panel.MAX_STREAMS = old
            a.close()

    def test_m2_bind_auto_is_loopback(self):
        srv, panel = g5panel.serve(self.sock, "auto", 0)
        try:
            self.assertEqual(srv.server_address[0], "127.0.0.1")
            ip = g5panel.tailscale_ip()
            self.assertTrue(ip is None or ip.startswith("100."), ip)
        finally:
            panel.stop_evt.set()
            srv.server_close()

    def _driver_closes(self, run_state):
        a = SSE(self.base, "A")
        self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
        self.assertEqual(post(self.base, {"t": "run", "cmd": "start", "mode": run_state["mode"]}, client="A")[0], 200)
        self.fake.push(run_state)
        self.assertTrue(a.wait_for(lambda v: v.get("t") == "run_state"))
        t0 = time.monotonic()
        a.close()
        time.sleep(2.5)
        return [ts for ts, _ in self.fake.got("stop") if ts > t0]

    def test_m5_auto_run_survives_page_drop(self):
        self.assertEqual(self._driver_closes({"t": "run_state", "state": "running", "mode": "auto", "leg": "in1"}), [])

    def test_m5_manual_run_stops_on_page_drop(self):
        self.assertTrue(self._driver_closes({"t": "run_state", "state": "running", "mode": "manual", "leg": ""}))

    def test_l1_nan_inf_rejected(self):
        hj = {"Content-Type": "application/json", "X-G5-Client": "A"}
        for body in (b'{"t":"motors","left":Infinity,"right":0}', b'{"t":"motors","left":NaN,"right":0}',
                     b'{"t":"drive","v_mm_s":Infinity,"w_dps":0}', b'{"t":"param","key":"a.b","value":NaN}'):
            self.assertEqual(post_raw(self.base, body, hj)[0], 400, body)

    def test_l3_run_owner_guard(self):
        a, b = SSE(self.base, "A"), SSE(self.base, "B")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.assertTrue(b.wait_for(lambda v: v.get("t") == "panel"))
            self.assertEqual(post(self.base, {"t": "run", "cmd": "start", "mode": "assisted"}, client="A")[0], 200)
            self.fake.push({"t": "run_state", "state": "running", "mode": "assisted", "scored_s": 1.0})
            self.assertTrue(b.wait_for(lambda v: v.get("t") == "run_state"))
            self.panel.driver_last -= 100  # A idle: the seat would be free
            code, r = post(self.base, {"t": "drive", "v_mm_s": 200, "w_dps": 0}, client="B")
            self.assertEqual(code, 409)
            self.assertIn("a run is active (started by browser " + self.panel.tag("A") + ")", r["msg"])
            self.assertEqual(post(self.base, {"t": "drive", "v_mm_s": 200, "w_dps": 0}, client="A")[0], 200)
            self.assertEqual(post(self.base, {"t": "stop"}, client="B")[0], 200)  # STOP always works
            a.close()
            time.sleep(2.5)  # owner's page gone: B may take over (e.g. to Resume)
            self.panel.run_state = {"t": "run_state", "state": "paused", "mode": "assisted"}
            self.assertEqual(post(self.base, {"t": "drive", "v_mm_s": 100, "w_dps": 0}, client="B")[0], 200)
            self.assertEqual(self.panel.run_owner, "B")
        finally:
            a.close()
            b.close()

    def test_reverse_and_scan_aim_legs(self):
        code, r = post(self.base, {"t": "leg", "id": 31, "kind": "reverse", "mm": 150, "speed_mm_s": 100})
        self.assertEqual(code, 200)
        got = self.fake.got("leg")[-1][1]
        self.assertEqual((got["kind"], got["mm"], got["speed_mm_s"]), ("reverse", 150, 100))
        code, r = post(self.base, {"t": "leg", "id": 32, "kind": "scan_aim", "half_width_deg": 12, "max_range_mm": 800})
        self.assertEqual(code, 200)
        got = self.fake.got("leg")[-1][1]
        self.assertEqual((got["kind"], got["half_width_deg"], got["max_range_mm"], got["speed_mm_s"]), ("scan_aim", 12.0, 800, 0))
        for bad in ({"kind": "reverse"}, {"kind": "reverse", "mm": 5000}, {"kind": "scan_aim"},
                    {"kind": "scan_aim", "half_width_deg": 90}, {"kind": "scan_aim", "half_width_deg": True}):
            self.assertEqual(post(self.base, {"t": "leg", "id": 33} | bad)[0], 400, bad)

    def test_cap_source_in_panel_state(self):
        st = self.panel.panel_state()
        self.assertEqual((st["max_speed_pct"], st["cap_source"]), (100, "default"))


class ShutdownTests(PanelBase):
    """Turn off Pi: {"t":"shutdown"} -> stop + run stop, reply, then the power-off request file (mocked path)."""

    def setUp(self):
        super().setUp()
        self.panel.poweroff_file = os.path.join(self.dir, "g5-panel", "poweroff")
        os.mkdir(os.path.dirname(self.panel.poweroff_file))
        self.old_delay, g5panel.POWEROFF_DELAY_S = g5panel.POWEROFF_DELAY_S, 0.2

    def tearDown(self):
        g5panel.POWEROFF_DELAY_S = self.old_delay
        super().tearDown()

    def _wait_file(self, secs=2):
        end = time.monotonic() + secs
        while time.monotonic() < end and not os.path.exists(self.panel.poweroff_file):
            time.sleep(0.02)
        return os.path.exists(self.panel.poweroff_file)

    def test_shutdown_stops_then_requests_poweroff(self):
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            t0 = time.monotonic()
            code, r = post(self.base, {"t": "shutdown"}, client="A")
            self.assertEqual((code, r["t"], r["ok"]), (200, "shutdown", True))
            self.assertIn("20 s", r["msg"])
            self.assertFalse(os.path.exists(self.panel.poweroff_file))  # reply first, power off after
            stops = [v for ts, v in self.fake.got("stop") if ts >= t0]
            runs = [v for ts, v in self.fake.got("run") if ts >= t0]
            self.assertEqual((stops, runs), ([{"t": "stop"}], [{"t": "run", "cmd": "stop"}]))
            self.assertFalse([v for ts, v in self.fake.got("arm") + self.fake.got("servo") if ts >= t0])  # arm not moved
            self.assertTrue(self._wait_file())
            with open(self.panel.poweroff_file) as f:
                self.assertIn("panel client A", f.read())
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "shutting_down"))
            # after that: no more driving, STOP still works, a second shutdown is a no-op
            self.assertEqual(post(self.base, {"t": "drive", "v_mm_s": 100, "w_dps": 0}, client="A")[0], 503)
            self.assertEqual(post(self.base, {"t": "stop"}, client="A")[0], 200)
            self.assertEqual(post(self.base, {"t": "shutdown"}, client="A")[0], 200)
            self.assertEqual(len([1 for ts, _ in self.fake.got("run") if ts >= t0]), 1)
        finally:
            a.close()

    def test_shutdown_refused_during_run_unless_force(self):
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            for mode in ("auto", "manual"):
                self.panel.run_state = {"t": "run_state", "state": "running", "mode": mode}
                t0 = time.monotonic()
                code, r = post(self.base, {"t": "shutdown"}, client="A")
                self.assertEqual((code, r.get("run_active")), (409, True), mode)
                self.assertFalse([1 for ts, _ in self.fake.got("stop") if ts >= t0], mode)  # nothing sent
            time.sleep(0.4)
            self.assertFalse(os.path.exists(self.panel.poweroff_file))
            self.assertFalse(self.panel.shutting_down)
            code, r = post(self.base, {"t": "shutdown", "force": True}, client="A")
            self.assertEqual(code, 200)
            self.assertTrue(self.fake.got("run") and self.fake.got("run")[-1][1] == {"t": "run", "cmd": "stop"})
            self.assertTrue(self._wait_file())
        finally:
            a.close()

    def test_shutdown_viewer_refused_and_not_set_up(self):
        a, b = SSE(self.base, "A"), SSE(self.base, "B")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel") and b.wait_for(lambda v: v.get("t") == "panel"))
            self.assertEqual(post(self.base, {"t": "drive", "v_mm_s": 100, "w_dps": 0}, client="A")[0], 200)
            code, r = post(self.base, {"t": "shutdown"}, client="B")  # A is driving
            self.assertEqual(code, 403)
            code, r = post_raw(self.base, b'{"t":"shutdown"}', {"Content-Type": "application/json"})
            self.assertEqual(code, 400)  # no X-G5-Client
            self.panel.poweroff_file = os.path.join(self.dir, "missing", "poweroff")
            code, r = post(self.base, {"t": "shutdown"}, client="A")
            self.assertEqual(code, 503)
            self.assertIn("not set up", r["msg"])
            self.assertFalse(self.panel.shutting_down)
        finally:
            a.close()
            b.close()


class ArmTabTests(PanelBase):
    """Arm tab: GET /arm_model.json, POST /arm_trial (loopback only, display only, re-broadcast on SSE)."""
    FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web", "test_arm_model.json")
    STEP = {"t": "arm_trial", "step": 2, "name": "reach", "say": "Arm reaches out level.",
            "us_by_joint": {"base": 2100, "shoulder": 2400, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500},
            "duration_ms": 3000}  # what tools/arm/armtrial.py tell_panel() sends

    def raw_post(self, path, data, headers=None, base=None):
        h = {"Content-Type": "application/json"}
        h.update(headers or {})
        req = urllib.request.Request((base or self.base) + path, data=data, method="POST", headers=h)
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_model_served_from_env_then_404_and_bad_json(self):
        os.environ["G5_ARM_MODEL"] = self.FIXTURE
        try:
            with urllib.request.urlopen(self.base + "/arm_model.json", timeout=5) as r:
                body, src = json.loads(r.read()), r.headers.get("X-G5-Arm-Model")
            with open(self.FIXTURE) as f:
                self.assertEqual(body, json.load(f))
            self.assertEqual(src, self.FIXTURE)
            bad = os.path.join(self.dir, "bad.json")
            with open(bad, "w") as f:
                f.write("{not json")
            os.environ["G5_ARM_MODEL"] = bad
            self.assertEqual(get_json(self.base + "/arm_model.json")[0], 500)
        finally:
            os.environ.pop("G5_ARM_MODEL", None)
        old = g5panel.arm_model_paths
        g5panel.arm_model_paths = lambda: [os.path.join(self.dir, "missing.json")]
        try:
            code, r = get_json(self.base + "/arm_model.json")
            self.assertEqual((code, r["t"]), (404, "error"))
            self.assertIn("missing.json", r["msg"])
        finally:
            g5panel.arm_model_paths = old

    def test_model_etag_304_when_unchanged(self):
        """The Arm tab polls the model every 2 s: same file -> 304, changed file -> 200 with a new ETag."""
        path = os.path.join(self.dir, "m.json")
        with open(path, "w") as f:
            json.dump({"joints": [], "v": 1}, f)
        os.environ["G5_ARM_MODEL"] = path
        try:
            with urllib.request.urlopen(self.base + "/arm_model.json", timeout=5) as r:
                etag = r.headers.get("ETag")
            self.assertTrue(etag)
            req = urllib.request.Request(self.base + "/arm_model.json", headers={"If-None-Match": etag})
            with self.assertRaises(urllib.error.HTTPError) as cm:
                urllib.request.urlopen(req, timeout=5)
            self.assertEqual(cm.exception.code, 304)
            with open(path, "w") as f:
                json.dump({"joints": [], "v": 2}, f)
            with urllib.request.urlopen(req, timeout=5) as r:
                self.assertEqual((r.status, json.loads(r.read())["v"]), (200, 2))
                self.assertNotEqual(r.headers.get("ETag"), etag)
        finally:
            os.environ.pop("G5_ARM_MODEL", None)

    def test_model_default_paths(self):
        here = os.path.dirname(os.path.abspath(g5panel.__file__))
        paths = g5panel.arm_model_paths()
        self.assertEqual(paths[0], os.path.join(os.path.dirname(here), "config", "arm_model.json"))  # Pi: /opt/g5/config
        self.assertEqual(paths[1], os.path.join(os.path.dirname(os.path.dirname(here)), "config", "arm_model.json"))  # repo

    def test_trial_step_rebroadcast_and_never_sent_to_robotd(self):
        sse = SSE(self.base, "V")
        try:
            self.assertTrue(sse.wait_for(lambda v: v.get("t") == "panel"))
            before = len(self.fake.received)
            code, r = self.raw_post("/arm_trial", json.dumps(self.STEP).encode())
            self.assertEqual((code, r["t"]), (200, "ok"))
            ev = sse.wait_for(lambda v: v.get("t") == "arm_trial")
            self.assertIsNotNone(ev)
            for k in ("step", "name", "say", "us_by_joint", "duration_ms"):
                self.assertEqual(ev[k], self.STEP[k], k)
            code, r = self.raw_post("/arm_trial", json.dumps(
                {"t": "arm_trial", "step": None, "name": "limp", "us_by_joint": None, "duration_ms": 0}).encode())
            self.assertEqual(code, 200)
            self.assertIsNotNone(sse.wait_for(lambda v: v.get("t") == "arm_trial" and v["name"] == "limp" and v["us_by_joint"] is None))
            time.sleep(0.2)
            sent = [v for _, v in self.fake.received[before:] if v.get("t") != "status"]
            self.assertEqual(sent, [])  # nothing but the panel's own status polls reached robotd
        finally:
            sse.close()
        sse2 = SSE(self.base, "W")  # a page opened later still sees the last step (backlog)
        try:
            self.assertIsNotNone(sse2.wait_for(lambda v: v.get("t") == "arm_trial" and v["name"] == "reach"))
        finally:
            sse2.close()
        self.assertIsNone(self.panel.driver)  # a trial step does not take the driver seat

    def test_trial_bad_requests(self):
        def p(body, **kw):
            return self.raw_post("/arm_trial", body if isinstance(body, bytes) else json.dumps(body).encode(), **kw)
        self.assertEqual(p(b"{bad json")[0], 400)
        self.assertEqual(p([1, 2])[0], 400)
        self.assertEqual(p({**self.STEP, "t": "arm"})[0], 400)
        self.assertEqual(p({**self.STEP, "us_by_joint": {"base": 300}})[0], 400)
        self.assertEqual(p({**self.STEP, "us_by_joint": {"base": 2100.5}})[0], 400)
        self.assertEqual(p({**self.STEP, "us_by_joint": {"hand": 1500}})[0], 400)
        self.assertEqual(p({**self.STEP, "us_by_joint": [1500] * 6})[0], 400)
        self.assertEqual(p({**self.STEP, "step": "2"})[0], 400)
        self.assertEqual(p({**self.STEP, "duration_ms": 70000})[0], 400)
        self.assertEqual(p({**self.STEP, "name": 5})[0], 400)
        self.assertEqual(p(self.STEP, headers={"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(p(self.STEP, headers={"Origin": self.base})[0], 403)  # a web page (even ours) may not post steps
        self.assertEqual(p(b"x" * 5000)[0], 413)
        self.assertEqual(p({**self.STEP, "us_by_joint": {"gripper": 0}})[0], 200)  # 0 = that joint limp

    def test_loopback_only(self):
        for a, ok in (("127.0.0.1", True), ("127.5.0.1", True), ("::1", True), ("::ffff:127.0.0.1", True),
                      (TS_V4, False), (TS_V6, False), ("198.51.100.20", False), ("2001:db8::7", False), ("nope", False)):
            self.assertEqual(g5panel.loopback_client(a), ok, a)
        # a real non-loopback client (this host's LAN address, all clients allowed) is refused
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.0.2.1", 1))  # UDP connect sends nothing: it only picks the outgoing interface
            ip = s.getsockname()[0]
        except OSError:
            ip = None
        finally:
            s.close()
        if not ip or ip.startswith("127."):
            self.skipTest("no non-loopback address on this host")
        try:
            srv, panel = g5panel.serve(self.sock, ip, 0, "any")
        except OSError as e:
            self.skipTest(f"cannot bind {ip}: {e}")
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            code, r = self.raw_post("/arm_trial", json.dumps(self.STEP).encode(), base=f"http://{ip}:{srv.server_address[1]}")
            self.assertEqual(code, 403)
            self.assertIn("loopback", r["msg"])
        finally:
            panel.stop_evt.set()
            srv.shutdown()
            srv.server_close()

    def test_grab_dry_passthrough(self):
        for body, sent in (({"t": "grab", "dry": True, "evil": 1}, {"t": "grab", "dry": True}),
                           ({"t": "grab", "dry": False}, {"t": "grab", "dry": False}),
                           ({"t": "grab"}, {"t": "grab"})):
            post(self.base, body)
            self.assertEqual(self.fake.got("grab")[-1][1], sent)
        n = len(self.fake.got("grab"))
        for bad in ("yes", 1, None, [True]):
            code, r = post(self.base, {"t": "grab", "dry": bad})
            self.assertEqual(code, 400, bad)
            self.assertIn("dry", r["msg"])
        self.assertEqual(len(self.fake.got("grab")), n)  # refused ones never reach robotd

    def test_arm_sequences_from_robot_toml(self):
        p = os.path.join(self.dir, "robot.toml")
        with open(p, "w") as f:
            f.write('[arm]\ngrab_sequence = ["a", "b"] # c\nrelease_sequence = ["c"]\nstow_pose = "b"\n'
                    'wake_order = ["gripper", "base"]\n[arm.poses]\nx = 1\n')
        os.environ["G5_ROBOT_TOML"] = p
        try:
            code, r = get_json(self.base + "/arm_sequences")
        finally:
            os.environ.pop("G5_ROBOT_TOML", None)
        self.assertEqual(code, 200)
        self.assertEqual((r["grab_sequence"], r["release_sequence"], r["stow_pose"], r["wake_order"], r["source"]),
                         (["a", "b"], ["c"], "b", ["gripper", "base"], p))
        code, r = get_json(self.base + "/arm_sequences")  # repo config/robot.toml
        self.assertEqual(code, 200)
        self.assertIsInstance(r["grab_sequence"], list)

    def test_arm_tab_files_never_send_commands(self):
        """armsim.js (maths) sends nothing. Since the Teach view, arm.js/armteach.js may send only teach_joint /
        teach_pose (the panel checks and ramps them) and POST /arm_teach(/delete): never a raw arm/servo command."""
        texts = {}
        for name in ("arm.js", "armsim.js", "armteach.js"):
            with urllib.request.urlopen(self.base + "/" + name, timeout=5) as r:
                texts[name] = r.read().decode()
            self.assertEqual(r.status, 200)
        self.assertNotRegex(texts["armsim.js"], r"G5\.api|\bapi\(|[\"'\x60]/api|/api/|method:\s*[\"']POST|fetch\(", "armsim.js")
        for name in ("arm.js", "armteach.js"):
            sent = set(re.findall(r"\bt:\s*[\"']([a-z_]+)[\"']", texts[name])) | set(
                re.findall(r"[\"']t[\"']\s*:\s*[\"']([a-z_]+)[\"']", re.sub(r"//.*", "", texts[name])))
            self.assertLessEqual(sent, {"teach_joint", "teach_pose", "error"}, name)
            self.assertNotRegex(texts[name], r"[\"'\x60]/api/(?!stop)", name)
        with self.assertRaises(urllib.error.HTTPError):  # the fixture is not served as a page file
            urllib.request.urlopen(self.base + "/test_arm_model.json", timeout=5)


class ArmParityTest(unittest.TestCase):
    """web/armsim.js (the Arm tab) and tools/arm/armgeo.py (armtrial's safety check) must give the
    same FK points and clearance items. Runs on the fixture and, when present, on config/arm_model.json."""

    def test_js_matches_armgeo(self):
        here = os.path.dirname(os.path.abspath(__file__))
        board = os.path.join(here, "..", "..", "tools", "arm")
        node = shutil.which("node")
        if not node or not os.path.isfile(os.path.join(board, "armgeo.py")):
            self.skipTest("needs node and tools/arm/armgeo.py")
        sys.path.insert(0, board)
        try:
            import armgeo
        finally:
            sys.path.pop(0)
        import random
        models = [os.path.join(here, "web", "test_arm_model.json")]
        real = os.path.join(here, "..", "..", "config", "arm_model.json")
        if os.path.isfile(real):
            models.append(real)
        js = ("const A=require(process.argv[1]);let s='';process.stdin.on('data',d=>s+=d).on('end',()=>{"
              "const {model,cases}=JSON.parse(s);console.log(JSON.stringify(cases.map(c=>{"
              "const k=A.fk(model,c.us),r=A.clearance(model,c.us,{pose:c.pose,heldFloor:c.held_floor});"
              "return {tip:k.points.tip,points:k.points,items:Object.fromEntries(r.items.map(i=>[i.label,i.d]))};})));});")
        for path in models:
            with open(path) as f:
                model = json.load(f)
            rnd = random.Random(5)
            cases = [{"us": p["us"], "pose": p, "held_floor": True} for p in model.get("poses", [])]
            cases += [{"us": p["us"], "pose": dict(p, held=True), "held_floor": False} for p in model.get("poses", []) if p.get("bottle")]
            for _ in range(60):
                us = {}
                for j in model["joints"]:
                    lo = max(j.get("min_us", 400), 400)
                    hi = min(j.get("max_us", 2700), 2700)
                    us[j["name"]] = rnd.randint(lo, hi)
                cases.append({"us": us, "pose": None, "held_floor": True})
            out = subprocess.run([node, "-e", js, os.path.join(here, "web", "armsim.js")],
                                 input=json.dumps({"model": model, "cases": cases}), capture_output=True, text=True, timeout=60)
            self.assertEqual(out.returncode, 0, out.stderr)
            for c, got in zip(cases, json.loads(out.stdout)):
                ref = armgeo.check(model, c["us"], c["pose"], held_floor=c["held_floor"])
                for a, b in zip(got["tip"], ref["tip"]):
                    self.assertAlmostEqual(a, b, delta=0.06, msg=path)
                # every joint point, tip and grip point (what the Arm tab draws) within 0.5 mm of armgeo.fk()
                pts = armgeo.fk(model, c["us"])["points"]
                self.assertEqual(set(got["points"]), set(pts), path)
                for n, p in pts.items():
                    self.assertLess(math.dist(got["points"][n], p), 0.5, (path, n, c["us"]))
                want = {it[1]: it[2] for it in ref["items"]}
                self.assertEqual(set(got["items"]), set(want), (path, c["us"]))
                for label, d in want.items():
                    self.assertAlmostEqual(got["items"][label], d, delta=0.01, msg=(path, label, c["us"]))


class ArmStateUnitTests(unittest.TestCase):
    """g5panel.ArmState without sockets: ramps, speed rule, pushes."""

    def test_ramp_estimate_and_speed_rule(self):
        a = g5panel.ArmState()
        self.assertEqual(a.state, ["unknown"] * 6)
        a.set_all("limp", "stop")
        a.set_channels({2: 1930}, 0, 100.0, "wake elbow")  # was limp: jumps
        self.assertEqual(a.est_now(2, 100.0), 1930)
        rate = 30 * 11.111
        self.assertEqual(a.min_duration_ms([0, 0, 2230, 0, 0, 0], rate, 100.0), 900)  # 300 us at 30 deg/s
        a.set_channels({2: 2230}, 900, 100.0, "move")
        self.assertAlmostEqual(a.est_now(2, 100.45), 2080, delta=0.01)  # half way
        self.assertAlmostEqual(a.est_now(2, 100.225), 1930 + 300 * 0.15625, delta=0.01)  # 1/4 time: eased (smoothstep)
        self.assertEqual(a.min_duration_ms([0, 0, 1930, 0, 0, 0], rate, 100.45), 450)  # from where it is, not the target
        self.assertEqual(a.min_duration_ms([1500, 0, 2080, 0, 0, 0], rate, 100.45), 200)  # waking ch0 does not count; floor 200
        self.assertEqual(a.min_duration_ms([0, 0, 0, 0, 0, 0], rate, 100.45), 200)
        a.set_channels({2: 0}, 0, 101.0, "limp")
        self.assertEqual((a.state[2], a.us[2], a.last_us[2]), ("limp", 0, 2230))
        ev = a.event(102.0, 1000.0)
        self.assertEqual((ev["t"], ev["moving_until"], ev["why"]), ("arm_state", None, "limp"))
        a.set_channels({0: 2100}, 0, 102.0, "x")
        a.set_channels({0: 2300}, 2000, 102.0, "y")
        self.assertAlmostEqual(a.event(102.5, 1000.0)["moving_until"], 1001.5, places=3)

    def test_apply_cmd_and_grab(self):
        a = g5panel.ArmState()
        self.assertTrue(a.apply_cmd({"t": "servo", "ch": 3, "us": 900}, 1.0))
        self.assertEqual(a.state, ["unknown"] * 3 + ["on"] + ["unknown"] * 2)
        self.assertFalse(a.apply_cmd({"t": "servo", "ch": 9, "us": 900}, 1.0))  # not an arm channel
        self.assertTrue(a.apply_cmd({"t": "arm", "us": [2100, 0, 1930, 850, 1500, 500], "duration_ms": 800}, 2.0))
        self.assertEqual(a.state, ["on", "limp", "on", "on", "on", "on"])
        self.assertTrue(a.apply_grab({"t": "grab", "state": "started"}, 3.0))
        self.assertEqual(a.state, ["unknown"] * 6)
        self.assertTrue(a.apply_grab({"t": "grab", "state": "step", "us": [2100, 1350, 1930, 850, 1500, 0], "duration_ms": 500}, 4.0))
        self.assertEqual(a.state, ["on"] * 5 + ["limp"])
        self.assertFalse(a.apply_grab({"t": "grab", "state": "done"}, 5.0))
        self.assertTrue(a.apply_cmd({"t": "stop"}, 6.0))
        self.assertEqual((a.state, a.last_us[5]), (["limp"] * 6, 500))  # last_us survives limp


class ArmTeachTests(PanelBase):
    """Teach: /api teach_joint / teach_pose, arm state tracking, /arm_teach saved positions."""
    FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web", "test_arm_model.json")
    ZERO = [2100, 1350, 1930, 850, 1500, 500]  # fixture zero_us by channel (ch3 wrist_roll, ch4 wrist)

    def setUp(self):
        super().setUp()
        self.model = os.path.join(self.dir, "arm_model.json")
        shutil.copy(self.FIXTURE, self.model)
        os.makedirs(os.path.join(self.dir, "g5"))
        self.teach_file = os.path.join(self.dir, "g5", "arm-teach.jsonl")
        os.environ["G5_ARM_MODEL"] = self.model
        os.environ["G5_TEACH_FILE"] = self.teach_file

    def tearDown(self):
        os.environ.pop("G5_ARM_MODEL", None)
        os.environ.pop("G5_TEACH_FILE", None)
        super().tearDown()

    def arms(self):
        return [v for _, v in self.fake.got("arm")]

    def wake(self, ch, us, client="A"):
        code, r = post(self.base, {"t": "teach_joint", "ch": ch, "us": us, "wake": True}, client=client)
        self.assertEqual(code, 200, r)
        return r

    def limp(self):
        self.assertEqual(post(self.base, {"t": "stop"})[0], 200)
        self.assertEqual(self.panel.arm.state, ["limp"] * 6)

    def wait_state(self, pred, secs=3):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            if pred(self.panel.arm.state):
                return True
            time.sleep(0.02)
        return False

    def test_unknown_at_start_until_stop(self):
        code, r = post(self.base, {"t": "teach_joint", "ch": 0, "us": 2100, "wake": True})
        self.assertEqual(code, 409)
        self.assertIn("arm state unknown", r["msg"])
        self.assertIn("press STOP (limp) first", r["msg"])
        self.assertEqual(post(self.base, {"t": "teach_joint", "ch": 0, "us": 0})[0], 409)  # even limp
        self.assertEqual(post(self.base, {"t": "teach_pose", "us": self.ZERO})[0], 409)
        self.assertEqual(self.arms(), [])
        code, r = get_json(self.base + "/arm_teach")
        self.assertEqual(r["state"]["state"], ["unknown"] * 6)
        self.limp()
        self.wake(0, 2100)
        # telemetry servos-off also resolves unknown (after the 700 ms grace)
        self.fake.push({"t": "ack", "seq": 9, "cmd": "arm", "result": "Refused"})
        self.assertTrue(self.wait_state(lambda s: s == ["unknown"] * 6))
        code, r = post(self.base, {"t": "teach_joint", "ch": 0, "us": 2000})
        self.assertEqual(code, 409)
        self.assertIn("ESP32 answered Refused", r["msg"])
        time.sleep(0.75)
        self.fake.push({"t": "telemetry", "data": {"status": 1}})
        self.assertTrue(self.wait_state(lambda s: s == ["limp"] * 6))

    def test_wake_guard(self):
        self.limp()
        code, r = post(self.base, {"t": "teach_joint", "ch": 1, "us": 1350})
        self.assertEqual(code, 409)
        self.assertEqual(r["msg"], "shoulder is limp: press Wake (it jumps to 1350 at full speed)")
        self.assertEqual(self.arms(), [])  # nothing sent
        r = self.wake(1, 1350)
        self.assertEqual(self.arms(), [{"t": "arm", "us": [0, 1350, 0, 0, 0, 0], "duration_ms": 200}])
        self.assertEqual(r["sent"], self.arms()[-1])
        self.assertEqual((r["t"], r["arm_state"]["state"][1], r["arm_state"]["us"][1]), ("queued", "on", 1350))
        self.wake(2, 1930)  # second joint: the first keeps its pulse, the others stay 0
        self.assertEqual(self.arms()[-1]["us"], [0, 1350, 1930, 0, 0, 0])
        code, r = post(self.base, {"t": "teach_joint", "ch": 1, "us": 0})  # limp only the shoulder
        self.assertEqual(code, 200)
        self.assertEqual(self.arms()[-1]["us"], [0, 0, 1930, 0, 0, 0])
        st = r["arm_state"]
        self.assertEqual((st["state"][1], st["us"][1], st["last_us"][1], st["state"][2]), ("limp", 0, 1350, "on"))
        self.assertEqual(len(self.arms()), 3)
        for cmd in self.arms():  # never a pulse on a joint that was limp and not being woken
            self.assertTrue(all(x == 0 or ch in (1, 2) for ch, x in enumerate(cmd["us"])), cmd)

    def test_limits_and_bad_requests(self):
        self.limp()
        for body in ({"ch": 1, "us": 1700}, {"ch": 1, "us": 1000}, {"ch": 0, "us": 1800}, {"ch": 6, "us": 1500},
                     {"ch": 0, "us": "2100"}, {"ch": 0, "us": 2100, "wake": "yes"}, {"ch": 0, "us": 2100, "duration_ms": 70000}):
            code, r = post(self.base, {"t": "teach_joint", "wake": True} | body)
            self.assertEqual(code, 400, body)
        code, r = post(self.base, {"t": "teach_joint", "ch": 1, "us": 1700, "wake": True})
        self.assertIn("1050..1600", r["msg"])
        for us in (self.ZERO[:5], [0] + self.ZERO[1:], [2400] + self.ZERO[1:], [True] + self.ZERO[1:]):
            self.assertEqual(post(self.base, {"t": "teach_pose", "us": us})[0], 400, us)
        self.assertEqual(self.arms(), [])
        req = urllib.request.Request(self.base + "/api", method="POST", headers={"Content-Type": "application/json"},
                                     data=json.dumps({"t": "teach_joint", "ch": 0, "us": 0}).encode())
        with self.assertRaises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(e.exception.code, 400)  # no X-G5-Client
        old = g5panel.arm_model_paths
        g5panel.arm_model_paths = lambda: [os.path.join(self.dir, "missing.json")]
        try:
            code, r = post(self.base, {"t": "teach_joint", "ch": 0, "us": 2100, "wake": True})
            self.assertEqual(code, 503)
            self.assertIn("arm model", r["msg"])
        finally:
            g5panel.arm_model_paths = old

    def test_ramp_speed_rule_and_no_snap(self):
        self.limp()
        self.wake(2, 1930)
        code, r = post(self.base, {"t": "teach_joint", "ch": 2, "us": 2230, "duration_ms": 100})
        self.assertEqual(code, 200)
        self.assertEqual(self.arms()[-1], {"t": "arm", "us": [0, 0, 2230, 0, 0, 0], "duration_ms": 900})
        self.assertIsNotNone(r["arm_state"]["moving_until"])
        time.sleep(0.45)  # half way: about 2080
        post(self.base, {"t": "teach_joint", "ch": 2, "us": 1930})
        d = self.arms()[-1]["duration_ms"]
        self.assertGreater(d, 330)  # from the interpolated position ...
        self.assertLess(d, 560)  # ... not from the 2230 target (900 ms)
        code, r = post(self.base, {"t": "teach_joint", "ch": 2, "us": 1940, "duration_ms": 3000})
        self.assertEqual(self.arms()[-1]["duration_ms"], 3000)  # a slower request is kept

    def test_teach_pose(self):
        self.limp()
        for ch in (0, 1, 2):
            self.wake(ch, self.ZERO[ch])
        n = len(self.arms())
        code, r = post(self.base, {"t": "teach_pose", "us": self.ZERO})
        self.assertEqual(code, 409)
        self.assertEqual(r["msg"], "refused: wrist_roll, wrist, gripper limp: wake them first")
        self.assertEqual(len(self.arms()), n)
        for ch in (3, 4, 5):
            self.wake(ch, self.ZERO[ch])
        pose = [2000, 1400, 2000, 900, 1600, 600]
        code, r = post(self.base, {"t": "teach_pose", "us": pose})
        self.assertEqual(code, 200)
        self.assertEqual(self.arms()[-1], {"t": "arm", "us": pose, "duration_ms": 300})  # 100 us at 333 us/s
        self.assertEqual(r["arm_state"]["us"], pose)

    def test_stop_paths_make_limp(self):
        for how in ("api_stop", "api", "send_stop", "driver_page_closed"):
            self.limp()
            self.wake(0, 2100)
            self.assertEqual(self.panel.arm.state[0], "on")
            if how == "api_stop":
                self.assertEqual(post_raw(self.base, b"", {"X-G5-Client": "Z"}, path="/api/stop")[0], 200)
            elif how == "api":
                self.assertEqual(post(self.base, {"t": "stop"}, client="B")[0], 200)
            elif how == "send_stop":
                self.panel.send_stop("test")
            else:
                a = SSE(self.base, "D")
                self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
                self.wake(1, 1350, client="D")
                a.close()
            self.assertTrue(self.wait_state(lambda s: s == ["limp"] * 6), how)

    def test_telemetry_servos_off(self):
        self.limp()
        self.wake(5, 500)
        self.fake.push({"t": "telemetry", "data": {"status": 1}})  # within 700 ms of the command: stale, ignored
        time.sleep(0.2)
        self.assertEqual(self.panel.arm.state[5], "on")
        self.fake.push({"t": "telemetry", "data": {"status": 9}})  # servos on: nothing to do
        time.sleep(0.6)
        self.assertEqual(self.panel.arm.state[5], "on")
        s = SSE(self.base, "V")
        try:
            self.assertTrue(s.wait_for(lambda v: v.get("t") == "arm_state"))
            self.fake.push({"t": "telemetry", "data": {"status": 1}})
            self.assertTrue(self.wait_state(lambda st: st == ["limp"] * 6))
            ev = s.wait_for(lambda v: v.get("t") == "arm_state" and "servos off" in v["why"])
            self.assertEqual(ev["state"], ["limp"] * 6)
            self.assertEqual(ev["last_us"][5], 500)
        finally:
            s.close()

    def test_servos_on_from_elsewhere_is_unknown(self):
        self.limp()
        self.fake.push({"t": "telemetry", "data": {"status": 9}})  # right after the stop: stale, ignored
        time.sleep(0.2)
        self.assertEqual(self.panel.arm.state, ["limp"] * 6)
        time.sleep(0.7)
        self.fake.push({"t": "telemetry", "data": {"status": 9}})  # servos on, but this panel powered none
        self.assertTrue(self.wait_state(lambda st: st == ["unknown"] * 6))
        self.assertIn("another program", self.panel.arm.why)
        n = len(self.fake.got("arm"))
        code, r = post(self.base, {"t": "teach_joint", "ch": 1, "us": 1350, "wake": True}, client="A")
        self.assertEqual(code, 409, r)
        self.assertEqual(len(self.fake.got("arm")), n)

    def test_ack_refused_and_connection_lost_make_unknown(self):
        self.limp()
        self.fake.push({"t": "ack", "seq": 4, "cmd": "servo", "result": "Ok"})
        self.fake.push({"t": "ack", "seq": 5, "cmd": "motors", "result": "Refused"})
        time.sleep(0.2)
        self.assertEqual(self.panel.arm.state, ["limp"] * 6)
        self.fake.push({"t": "ack", "seq": 6, "cmd": "servo", "result": "Refused"})
        self.assertTrue(self.wait_state(lambda s: s == ["unknown"] * 6))
        self.limp()
        self.fake.drop_clients()
        self.assertTrue(self.wait_state(lambda s: s == ["unknown"] * 6))

    def test_test_tab_paths_update_state(self):
        self.limp()
        self.assertEqual(post(self.base, {"t": "arm", "us": self.ZERO, "duration_ms": 800})[0], 200)
        self.assertEqual((self.panel.arm.state, self.panel.arm.us), (["on"] * 6, self.ZERO))
        self.assertEqual(post(self.base, {"t": "servo", "ch": 5, "us": 0})[0], 200)
        self.assertEqual(post(self.base, {"t": "servo", "ch": 9, "us": 1500})[0], 200)  # not an arm channel
        self.assertEqual(self.panel.arm.state, ["on"] * 5 + ["limp"])
        self.assertEqual(post(self.base, {"t": "servo", "ch": 0, "us": 2000})[0], 200)
        self.assertEqual(self.panel.arm.us[0], 2000)
        post(self.base, {"t": "teach_joint", "ch": 0, "us": 2200})
        self.assertEqual(self.arms()[-1]["us"], [2200, 1350, 1930, 850, 1500, 0])

    def test_grab_and_armtrial_pushes(self):
        self.limp()
        self.fake.push({"t": "grab", "state": "started", "dry": True})
        self.assertTrue(self.wait_state(lambda s: s == ["unknown"] * 6))
        self.fake.push({"t": "grab", "state": "step", "step": 0, "of": 3, "pose": "open",
                        "us": [2100, 1350, 1930, 850, 1500, 0], "duration_ms": 500, "dry": True})
        self.assertTrue(self.wait_state(lambda s: s == ["on"] * 5 + ["limp"]))
        self.fake.push({"t": "grab", "state": "done", "dry": True})
        time.sleep(0.2)
        self.assertEqual(self.panel.arm.state, ["on"] * 5 + ["limp"])
        self.limp()
        step = {"t": "arm_trial", "step": 1, "name": "reach", "say": "",
                "us_by_joint": {"base": 2000, "wrist": 1600, "gripper": 0}, "duration_ms": 1000}
        code, _ = post_raw(self.base, json.dumps(step).encode(), {"Content-Type": "application/json"}, path="/arm_trial")
        self.assertEqual(code, 200)
        self.assertEqual(self.panel.arm.state, ["on", "limp", "limp", "limp", "on", "limp"])
        self.assertEqual(self.panel.arm.us[4], 1600)
        code, _ = post_raw(self.base, json.dumps(step | {"us_by_joint": None}).encode(),
                           {"Content-Type": "application/json"}, path="/arm_trial")
        self.assertEqual(self.panel.arm.state, ["limp"] * 6)

    def test_sse_panel_cmd_and_arm_state(self):
        a = SSE(self.base, "A")
        try:
            first = a.wait_for(lambda v: v.get("t") == "arm_state")  # sent to a new stream after its backlog
            self.assertEqual(first["state"], ["unknown"] * 6)
            self.limp()
            self.wake(2, 1930)
            pc = a.wait_for(lambda v: v.get("t") == "panel_cmd" and v["cmd"].get("t") == "arm")
            self.assertEqual(pc["cmd"], {"t": "arm", "us": [0, 0, 1930, 0, 0, 0], "duration_ms": 200})
            self.assertEqual((pc["by"], pc["reply"]["t"]), (self.panel.tag("A"), "queued"))
            ev = a.wait_for(lambda v: v.get("t") == "arm_state" and v["state"][2] == "on")
            self.assertIn("teach_joint", ev["why"])
            self.assertGreater(a.lines.index(ev), a.lines.index(pc))  # panel_cmd first, then arm_state
        finally:
            a.close()
        b = SSE(self.base, "B")
        try:
            ev = b.wait_for(lambda v: v.get("t") == "arm_state")  # a fresh page knows the state at once
            self.assertEqual(ev["last_us"][2], 1930)
            ev = b.wait_for(lambda v: v.get("t") == "arm_state" and v["state"] == ["limp"] * 6, 5)
            self.assertIsNotNone(ev)  # A (the driver) closed its page: stop -> limp
            self.assertIn("driver's page closed", ev["why"])
        finally:
            b.close()

    def test_seat_and_run_guard(self):
        self.limp()
        a, b = SSE(self.base, "A"), SSE(self.base, "B")
        try:
            self.assertTrue(b.wait_for(lambda v: v.get("t") == "panel"))
            self.wake(0, 2100, client="A")
            code, r = post(self.base, {"t": "teach_joint", "ch": 0, "us": 2000}, client="B")
            self.assertEqual(code, 403)
            self.panel.run_state = {"t": "run_state", "state": "running", "mode": "auto"}
            self.panel.run_owner = "B"
            code, r = post(self.base, {"t": "teach_joint", "ch": 0, "us": 2000}, client="A")
            self.assertEqual(code, 409)
            self.assertIn("a run is active", r["msg"])
            self.assertEqual(len(self.arms()), 1)
        finally:
            self.panel.run_state = None
            a.close()
            b.close()

    def save(self, name="reach", note="", client="A", extra=None):
        body = {"name": name, "note": note} | (extra or {})
        return post(self.base, body, client=client, path="/arm_teach")

    def test_save_list_delete(self):
        code, r = get_json(self.base + "/arm_teach")
        self.assertEqual(code, 200)
        self.assertEqual((r["t"], r["file"], r["positions"], r["skipped"], r["rate_deg_s"], r["us_per_deg"]),
                         ("arm_teach", self.teach_file, [], 0, 30, 11.111))
        self.limp()
        for ch in (0, 1, 2):
            self.wake(ch, self.ZERO[ch])
        code, r = self.save()
        self.assertEqual(code, 409)
        self.assertEqual(r["msg"], "wake all six joints first: wrist_roll (limp), wrist (limp), gripper (limp)")
        self.assertFalse(os.path.exists(self.teach_file))
        for ch in (3, 4, 5):
            self.wake(ch, self.ZERO[ch])
        post(self.base, {"t": "teach_joint", "ch": 5, "us": 1200})
        want = self.ZERO[:5] + [1200]
        s = SSE(self.base, "V")
        try:
            self.assertTrue(s.wait_for(lambda v: v.get("t") == "panel"))
            code, r = self.save("reach (1)", "bottle 5 cm", extra={"us": [1500] * 6})  # page values are ignored
            self.assertEqual(code, 200)
            p = r["position"]
            self.assertEqual((p["name"], p["note"], p["us"], p["saved_by"]), ("reach (1)", "bottle 5 cm", want, self.panel.tag("A")))
            self.assertEqual(p["us_by_joint"], {"base": 2100, "shoulder": 1350, "elbow": 1930, "wrist_roll": 850,
                                                "wrist": 1500, "gripper": 1200})
            self.assertRegex(p["ts"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d[+-]\d\d:\d\d$")
            self.assertTrue(s.wait_for(lambda v: v.get("t") == "arm_teach_changed"))
        finally:
            s.close()
        code, r2 = self.save("lift", client="B")  # save moves nothing: no driver seat needed
        self.assertEqual(code, 200)
        self.assertNotEqual(r2["position"]["id"], p["id"])
        with open(self.teach_file) as f:
            lines = f.read().splitlines()
        self.assertEqual([json.loads(x)["name"] for x in lines], ["reach (1)", "lift"])
        with open(self.teach_file, "a") as f:
            f.write("not json\n")
        code, r = get_json(self.base + "/arm_teach")
        self.assertEqual(([x["name"] for x in r["positions"]], r["skipped"]), (["reach (1)", "lift"], 1))
        self.assertEqual(r["state"]["state"], ["on"] * 6)
        code, r = post(self.base, {"id": p["id"]}, path="/arm_teach/delete", client="B")
        self.assertEqual((code, r["deleted"]), (200, p["id"]))
        code, r = get_json(self.base + "/arm_teach")
        self.assertEqual(([x["name"] for x in r["positions"]], r["skipped"]), (["lift"], 1))
        self.assertEqual(post(self.base, {"id": p["id"]}, path="/arm_teach/delete")[0], 404)
        self.assertEqual(post(self.base, {"id": None}, path="/arm_teach/delete")[0], 400)
        self.assertEqual([x for x in os.listdir(os.path.dirname(self.teach_file)) if x.endswith(".tmp")], [])
        self.save("x")  # a torn last line does not swallow the next save
        with open(self.teach_file, "a") as f:
            f.write('{"id": "torn')
        self.assertEqual(self.save("after torn")[0], 200)
        code, r = get_json(self.base + "/arm_teach")
        self.assertEqual([x["name"] for x in r["positions"]], ["lift", "x", "after torn"])

    def test_save_bad_requests(self):
        self.limp()
        for ch in range(6):
            self.wake(ch, self.ZERO[ch])
        for name in ("", "x" * 41, "a/b", "a\nb", 5, None, "<b>"):
            self.assertEqual(self.save(name)[0], 400, name)
        self.assertEqual(self.save("ok", note="n" * 201)[0], 400)
        self.assertEqual(self.save("ok", note=3)[0], 400)
        hj = {"Content-Type": "application/json"}
        body = b'{"name":"ok"}'
        self.assertEqual(post_raw(self.base, body, hj, path="/arm_teach")[0], 400)  # no X-G5-Client
        self.assertEqual(post_raw(self.base, body, {"X-G5-Client": "A", "Content-Type": "text/plain"}, path="/arm_teach")[0], 415)
        self.assertEqual(post_raw(self.base, body, hj | {"X-G5-Client": "A", "Origin": "http://evil.example"},
                                  path="/arm_teach")[0], 403)
        self.assertEqual(post_raw(self.base, b'{"id":"1"}', hj | {"Origin": "http://evil.example"},
                                  path="/arm_teach/delete")[0], 403)
        self.assertFalse(os.path.exists(self.teach_file))

    def test_unwritable_503(self):
        self.limp()
        for ch in range(6):
            self.wake(ch, self.ZERO[ch])
        os.environ["G5_TEACH_FILE"] = os.path.join(self.dir, "missing-dir", "t.jsonl")
        code, r = self.save()
        self.assertEqual(code, 503)
        self.assertIn("cannot write", r["msg"])
        self.assertIn("(set G5_TEACH_FILE)", r["msg"])
        self.assertEqual(get_json(self.base + "/arm_teach")[1]["positions"], [])  # missing = empty
        if hasattr(os, "geteuid") and os.geteuid() == 0:
            return  # root writes anywhere
        ro = os.path.join(self.dir, "ro")
        os.makedirs(ro)
        os.environ["G5_TEACH_FILE"] = os.path.join(ro, "t.jsonl")
        os.chmod(ro, 0o500)
        try:
            self.assertEqual(self.save()[0], 503)
        finally:
            os.chmod(ro, 0o700)


class ReconnectTest(unittest.TestCase):
    def test_robotd_comes_later(self):
        d = tempfile.mkdtemp(prefix="g5p")
        sock = os.path.join(d, "api.sock")
        srv, panel, base = start_panel(sock)
        try:
            code, r = post(base, {"t": "status"})
            self.assertEqual((code, r["t"]), (503, "error"))
            fake = FakeRobotd(sock)
            end = time.monotonic() + 5
            while not panel.robotd_up and time.monotonic() < end:
                time.sleep(0.05)
            self.assertTrue(panel.robotd_up)
            self.assertEqual(post(base, {"t": "status"})[0], 200)
            fake.close()
        finally:
            panel.stop_evt.set()
            srv.shutdown()
            srv.server_close()
            shutil.rmtree(d, ignore_errors=True)


@unittest.skipUnless(os.environ.get("G5_ROBOTD"), "set G5_ROBOTD=path/to/robotd for the sim check")
class RealRobotdSim(unittest.TestCase):
    """robotd with a missing serial port: API up, link down."""

    def test_sim(self):
        d = tempfile.mkdtemp(prefix="g5p")
        sock = os.path.join(d, "api.sock")
        p = subprocess.Popen([os.environ["G5_ROBOTD"], "--port", os.path.join(d, "no-esp32"), "--api-sock", sock],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            for _ in range(50):
                if os.path.exists(sock):
                    break
                time.sleep(0.1)
            srv, panel, base = start_panel(sock)
            code, st = post(base, {"t": "status"})
            print("\nsim status:", st)
            self.assertEqual((code, st["t"], st["link"]), (200, "status", "down"))
            code, r = post(base, {"t": "motors", "left": 1000, "right": 1000})
            print("sim motors:", r)
            self.assertEqual(r["t"], "error")
            code, r = post(base, {"t": "probe", "cmd": "levels"})
            print("sim probe:", r)
            self.assertEqual(r["t"], "error")
            for obj in ({"t": "servo", "ch": 0, "us": 1500}, {"t": "arm", "us": [1500] * 6, "duration_ms": 500},
                        {"t": "i2c_scan"}, {"t": "config", "telemetry_hz": 10}, {"t": "reset_encoders"},
                        {"t": "request_sensors"}, {"t": "stop"}):
                code, r = post(base, obj)
                print("sim", obj["t"], "->", code, r)
                self.assertEqual(code, 200, obj)
                self.assertIn(r["t"], ("error", "queued", "sent"), obj)
            self.assertEqual(post(base, {"t": "servo", "ch": 0, "us": 1500})[1]["t"], "error")  # link down
            # v1 commands against the real robotd (ESP32 link down): each answered, nothing crashes
            v1 = [{"t": "interlocks"}, {"t": "runs"}, {"t": "params"},
                  {"t": "drive", "v_mm_s": 100, "w_dps": 0},
                  {"t": "leg", "id": 50001, "kind": "turn", "turn_deg": 90, "speed_mm_s": 150, "timeout_ms": 6000, "max_dist_mm": 0},
                  {"t": "leg_abort"}, {"t": "grab"}, {"t": "record", "on": False, "label": ""},
                  {"t": "run", "cmd": "stop"}, {"t": "zero_heading"}]
            for obj in v1:
                code, r = post(base, obj)
                print("sim v1", obj["t"], "->", code, json.dumps(r)[:200])
                self.assertEqual(code, 200, obj)
            self.assertEqual(post(base, {"t": "interlocks"})[1].get("t"), "interlocks")
            # teach against the real robotd: robotd never sees teach_*; a refused arm command leaves the state
            code, r = post(base, {"t": "stop"})
            code2, r2 = post(base, {"t": "teach_joint", "ch": 0, "us": 2100, "wake": True})
            print("sim stop ->", r, "| teach_joint ->", code2, json.dumps(r2)[:300])
            if r.get("t") == "error":
                self.assertEqual(code2, 409)  # stop not confirmed: state unknown
            else:
                self.assertEqual(code2, 200)
                self.assertEqual(r2["sent"]["us"], [2100, 0, 0, 0, 0, 0])
                if r2["t"] == "error":
                    self.assertEqual(r2["arm_state"]["state"], ["limp"] * 6)
            with urllib.request.urlopen(base + "/health", timeout=5) as r:
                self.assertGreaterEqual(json.loads(r.read())["robotd_api"] or 0, 2)
            panel.stop_evt.set()
            srv.shutdown()
            srv.server_close()
        finally:
            p.terminate()
            p.wait(5)
            shutil.rmtree(d, ignore_errors=True)


class ReleaseTests(PanelBase):
    """Let go bottle: /api {"t":"release"} runs robot.toml release_sequence (real config files) from the carry pose."""
    HERE = os.path.dirname(os.path.abspath(__file__))
    MODEL = os.path.join(HERE, "..", "..", "config", "arm_model.json")
    TOML = os.path.join(HERE, "..", "..", "config", "robot.toml")

    def setUp(self):
        super().setUp()
        os.environ["G5_ARM_MODEL"], os.environ["G5_ROBOT_TOML"] = self.MODEL, self.TOML
        self.scale = g5panel.RELEASE_WAIT_SCALE
        g5panel.RELEASE_WAIT_SCALE = 0.01  # 14 s of ramps + settle -> ~0.15 s
        with open(self.MODEL) as f:
            m = json.load(f)
        self.ch = {j["name"]: j["ch"] for j in m["joints"]}
        self.poses = g5panel._poses_by_name(m)
        self.seqs = g5panel.arm_sequences()

    def tearDown(self):
        g5panel.RELEASE_WAIT_SCALE = self.scale
        os.environ.pop("G5_ARM_MODEL", None)
        os.environ.pop("G5_ROBOT_TOML", None)
        super().tearDown()

    def by_ch(self, name):
        us = [0] * 6
        for j, x in self.poses[name]["us"].items():
            us[self.ch[j]] = x
        return us

    def hold(self, pose, dry=False, duration_ms=0):
        """robotd grab step push: the panel's arm state becomes that pose (all on)."""
        self.assertEqual(post(self.base, {"t": "stop"})[0], 200)
        self.fake.push({"t": "grab", "state": "step", "step": 6, "of": 6, "pose": pose, "us": self.by_ch(pose),
                        "duration_ms": duration_ms, "dry": dry})
        end = time.monotonic() + 3
        while self.panel.arm.us != self.by_ch(pose) and time.monotonic() < end:
            time.sleep(0.02)
        self.assertEqual(self.panel.arm.state, ["on"] * 6)

    def arms(self):
        return [v for _, v in self.fake.got("arm")]

    def test_release_refused_when_not_holding(self):
        code, r = post(self.base, {"t": "release"})  # panel start: unknown
        self.assertEqual(code, 409)
        self.assertIn("unknown", r["msg"])
        self.assertEqual(post(self.base, {"t": "stop"})[0], 200)
        code, r = post(self.base, {"t": "release"})  # limp
        self.assertEqual(code, 409)
        self.assertIn("not holding a bottle", r["msg"])
        self.hold("ready")
        code, r = post(self.base, {"t": "release"})
        self.assertEqual((code, r["msg"]), (409, g5panel.RELEASE_NOT_HOLDING))
        self.hold(self.seqs["grab_sequence"][-1], duration_ms=5000)  # carry pose, still ramping
        code, r = post(self.base, {"t": "release"})
        self.assertEqual(code, 409)
        self.assertIn("still moving", r["msg"])
        self.assertEqual(self.arms(), [])

    def test_release_refused_run_viewer_shutdown_header(self):
        self.hold(self.seqs["grab_sequence"][-1])
        self.panel.run_state = {"t": "run_state", "state": "running", "mode": "auto"}
        try:
            code, r = post(self.base, {"t": "release"})
            self.assertEqual(code, 409)
            self.assertIn("a run is active", r["msg"])
        finally:
            self.panel.run_state = None
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.assertEqual(post(self.base, {"t": "status"})[0], 200)
            self.assertTrue(self.panel.claim("A"))
            code, r = post(self.base, {"t": "release"}, client="B")
            self.assertEqual(code, 403)
        finally:
            a.close()
        code, r = post_raw(self.base, b'{"t":"release"}', {"Content-Type": "application/json"})
        self.assertEqual(code, 400)
        self.panel.shutting_down = True
        try:
            self.assertEqual(post(self.base, {"t": "release"})[0], 503)
        finally:
            self.panel.shutting_down = False
        self.assertEqual(self.arms(), [])

    def test_release_config_problems_503(self):
        self.hold(self.seqs["grab_sequence"][-1])
        with open(self.MODEL) as f:
            m = json.load(f)
        bad = os.path.join(self.dir, "arm_model.json")
        for change, word in ((lambda m: m.pop("plan"), "plan"),
                             (lambda m: m.__setitem__("poses", [p for p in m["poses"] if p["name"] != "bottle_open"]), "bottle_open")):
            mm = json.loads(json.dumps(m))
            change(mm)
            with open(bad, "w") as f:
                json.dump(mm, f)
            os.environ["G5_ARM_MODEL"] = bad
            code, r = post(self.base, {"t": "release"})
            self.assertEqual(code, 503, r)
            self.assertIn(word, r["msg"])
        self.assertEqual(self.arms(), [])

    def run_release(self, dry, where=None):
        grab = self.seqs["dry_grab_sequence" if dry else "grab_sequence"]
        key = "floor_release_sequence" if where == "floor" else "release_sequence"
        names = [n.replace("bottle_", "dry_", 1) if dry else n for n in self.seqs[key]]
        self.assertEqual(len(names), 4 if where == "floor" else 6)
        body = {"t": "release"} if where is None else {"t": "release", "where": where}
        w = where or "stand"
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.hold(grab[-1], dry=dry)
            code, r = post(self.base, body)
            self.assertEqual(code, 200, r)
            self.assertEqual(r, {"t": "queued", "cmd": "release", "dry": dry, "where": w, "steps": names})
            done = a.wait_for(lambda v: v.get("t") == "release" and v["state"] in ("done", "failed"), 5)
            self.assertEqual(done, {"t": "release", "state": "done", "dry": dry, "where": w})
            rel = [v for v in a.lines if v.get("t") == "release"]
            self.assertEqual(rel[0], {"t": "release", "state": "started", "dry": dry, "where": w, "of": len(names)})
            self.assertTrue(all(v["where"] == w for v in rel))
            self.assertEqual([(v["step"], v["pose"]) for v in rel if v["state"] == "step"], list(enumerate(names, 1)))
            self.assertTrue(any(v.get("t") == "panel_cmd" and v["cmd"].get("t") == "arm" for v in a.lines))
        finally:
            a.close()
        sent = self.arms()
        self.assertEqual([c["us"] for c in sent], [self.by_ch(n) for n in names])
        for c, n in zip(sent, names):
            self.assertGreaterEqual(c["duration_ms"], self.poses[n]["duration_ms"], n)
        self.assertEqual(self.panel.arm.us, self.by_ch(names[-1]))
        self.assertIn(f"release step {len(names)}/{len(names)} {names[-1]}", self.panel.arm.why)
        self.assertFalse(self.panel.panel_state()["release_active"])

    def test_release_runs_sequence_from_carry(self):
        self.run_release(False)

    def test_release_dry_twins_from_dry_carry(self):
        self.run_release(True)

    def test_release_where_stand_is_the_default(self):
        self.run_release(False, where="stand")

    def test_floor_runs_floor_sequence_from_carry(self):
        self.assertEqual(self.seqs["floor_release_sequence"], ["bottle_floor_lower", "bottle_floor_drop_open", "bottle_floor_drop_rise", "bottle_floor_drop_ready_end"])
        self.run_release(False, where="floor")

    def test_floor_dry_twins_from_dry_carry(self):
        self.run_release(True, where="floor")

    def test_floor_refused_when_not_holding(self):
        code, r = post(self.base, {"t": "release", "where": "floor"})  # panel start: unknown
        self.assertEqual(code, 409)
        self.assertIn("unknown", r["msg"])
        self.hold("ready")
        code, r = post(self.base, {"t": "release", "where": "floor"})
        self.assertEqual((code, r["msg"]), (409, g5panel.release_not_holding("floor")))
        self.assertIn("Drop on floor works after Pick up bottle", r["msg"])
        self.hold(self.seqs["grab_sequence"][-1], duration_ms=5000)  # carry pose, still ramping
        code, r = post(self.base, {"t": "release", "where": "floor"})
        self.assertEqual(code, 409)
        self.assertIn("still moving", r["msg"])
        self.assertEqual(self.arms(), [])

    def test_release_unknown_where_refused(self):
        self.hold(self.seqs["grab_sequence"][-1])
        for where in ("table", "", "FLOOR", 1, None, ["floor"]):
            code, r = post(self.base, {"t": "release", "where": where})
            self.assertEqual(code, 400, (where, r))
            self.assertIn("where must be", r["msg"])
        self.assertFalse(self.panel.release_active)
        self.assertEqual(self.arms(), [])

    def test_floor_missing_or_empty_sequence_refused(self):
        self.hold(self.seqs["grab_sequence"][-1])
        with open(self.TOML) as f:
            text = f.read()
        line = next(ln for ln in text.splitlines() if ln.startswith("floor_release_sequence"))
        bad = os.path.join(self.dir, "robot.toml")
        for new in ("floor_release_sequence = []", ""):
            with open(bad, "w") as f:
                f.write(text.replace(line, new))
            os.environ["G5_ROBOT_TOML"] = bad
            self.assertEqual(g5panel.arm_sequences()["source"], bad)
            code, r = post(self.base, {"t": "release", "where": "floor"})
            self.assertEqual(code, 503, r)
            self.assertIn("floor_release_sequence is missing or empty", r["msg"])
            self.assertTrue(r["msg"].startswith("Drop on floor not available"), r["msg"])
        self.assertEqual(self.arms(), [])  # never a fallback to release_sequence
        self.assertFalse(self.panel.release_active)

    def test_floor_stop_aborts_and_any_second_release_refused(self):
        g5panel.RELEASE_WAIT_SCALE = 1.0  # first step waits its full ramp: time to STOP
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.hold(self.seqs["grab_sequence"][-1])
            self.assertEqual(post(self.base, {"t": "release", "where": "floor"})[0], 200)
            end = time.monotonic() + 3
            while not self.arms() and time.monotonic() < end:
                time.sleep(0.02)
            self.assertTrue(self.panel.panel_state()["release_active"])
            for body in ({"t": "release"}, {"t": "release", "where": "floor"}):  # one release at a time, either kind
                code, r = post(self.base, body)
                self.assertEqual(code, 409)
                self.assertIn("already running", r["msg"])
            self.assertEqual(post(self.base, {"t": "stop"})[0], 200)
            failed = a.wait_for(lambda v: v.get("t") == "release" and v["state"] in ("done", "failed"), 3)
            self.assertEqual((failed["state"], failed["where"]), ("failed", "floor"))
            self.assertIn("STOP", failed["reason"])
            time.sleep(0.2)
            self.assertEqual(len(self.arms()), 1)
            self.assertEqual(self.arms()[0]["us"], self.by_ch("bottle_floor_lower"))
            self.assertEqual(self.panel.arm.state, ["limp"] * 6)
            self.assertFalse(self.panel.release_active)
        finally:
            a.close()

    def test_floor_refused_during_run_and_shutdown(self):
        self.hold(self.seqs["grab_sequence"][-1])
        self.panel.run_state = {"t": "run_state", "state": "running", "mode": "auto"}
        try:
            code, r = post(self.base, {"t": "release", "where": "floor"})
            self.assertEqual(code, 409)
            self.assertIn("a run is active", r["msg"])
        finally:
            self.panel.run_state = None
        self.panel.shutting_down = True
        try:
            self.assertEqual(post(self.base, {"t": "release", "where": "floor"})[0], 503)
        finally:
            self.panel.shutting_down = False
        self.assertEqual(self.arms(), [])

    def test_release_stop_aborts_and_second_refused(self):
        g5panel.RELEASE_WAIT_SCALE = 1.0  # first step waits its full ramp: time to STOP
        a = SSE(self.base, "A")
        try:
            self.assertTrue(a.wait_for(lambda v: v.get("t") == "panel"))
            self.hold(self.seqs["grab_sequence"][-1])
            self.assertEqual(post(self.base, {"t": "release"})[0], 200)
            end = time.monotonic() + 3
            while not self.arms() and time.monotonic() < end:
                time.sleep(0.02)
            self.assertTrue(self.panel.panel_state()["release_active"])
            code, r = post(self.base, {"t": "release"})
            self.assertEqual(code, 409)
            self.assertIn("already running", r["msg"])
            self.assertEqual(post(self.base, {"t": "stop"})[0], 200)
            failed = a.wait_for(lambda v: v.get("t") == "release" and v["state"] in ("done", "failed"), 3)
            self.assertEqual(failed["state"], "failed")
            self.assertIn("STOP", failed["reason"])
            time.sleep(0.2)
            self.assertEqual(len(self.arms()), 1)
            self.assertEqual(self.panel.arm.state, ["limp"] * 6)
            self.assertFalse(self.panel.release_active)
        finally:
            a.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
