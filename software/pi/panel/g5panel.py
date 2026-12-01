#!/usr/bin/env python3
"""g5-panel: web control panel for the G5 robot. Python 3 stdlib only.

Serves a self-contained page (no CDN; files in web/ next to this script) on 127.0.0.1:8090
plus the Tailscale address by default (bind "auto"); G5_PANEL_BIND/G5_PANEL_ALLOW change it. It
pushes robotd lines to the browser with Server-Sent Events (GET /events) and passes an
allow-list of commands to robotd (POST /api, JSON). robotd socket: $G5_API_SOCK or
/run/robotd/api.sock. Also: GET /ping (link RTT), /power (Pi under-voltage, temp),
/camera/stream.mjpg + /camera/snapshot.jpg (proxy to g5-vision, camera runs only while
viewed), /runs/<id>.tar.gz, /runs/<id>/meta, /runs/<id>/events, /params/baseline,
/arm_model.json (config/arm_model.json for the Arm tab) and POST /arm_trial (loopback only: an
armtrial.py step, re-broadcast to the pages as {"t":"arm_trial",...}; display only, never sent to robotd).

Safety (server side, on top of robotd's 500 ms motor deadman and the ESP32 watchdog):
  - motors/drive are clamped to max_speed_pct (default 100 %: +-10000, +-1000 mm/s, +-360 deg/s); both need a refresh
    every 300 ms, else the panel sends motors 0 / drive 0;
  - one driver browser at a time; other browsers may only send status and stop;
  - the driver's event stream closing sends stop; nothing is sent on page load or reconnect.

usage: g5panel.py [--sock PATH] [--bind auto|ADDR] [--port 8090] [--max-speed-pct N]
env:   G5_API_SOCK, G5_PANEL_BIND, G5_PANEL_PORT,
       G5_PANEL_ALLOW = comma list of client CIDRs, or "any"
       (default: loopback + Tailscale 100.64.0.0/10, fd7a:115c:a1e0::/48)
       G5_RUN_DIR (default /var/lib/g5/runs), G5_VISION_HTTP (default http://127.0.0.1:8091),
       G5_PARAMS_BASELINE (git copy of config/robot.toml for "changed since git"),
       G5_ARM_MODEL (arm model JSON; default ../config/arm_model.json next to the panel, then the repo's),
       G5_TEACH_FILE (saved arm positions, JSON lines; default /var/lib/g5/arm-teach.jsonl)
       G5_POWEROFF_FILE (Turn off Pi request file; default /run/g5-panel/poweroff, watched by g5-poweroff.path)

Turn off Pi: /api {"t":"shutdown"} (driver seat; refused with 409 while a run is active unless "force": true)
sends stop + run stop (motors off, servos limp, the arm is never moved), replies, then ~1 s later writes
G5_POWEROFF_FILE. g5-poweroff.path (root) sees it and runs systemctl poweroff: the panel itself has no
root and NoNewPrivileges=yes, so no sudo/polkit is needed.

Arm teach: the panel tracks each arm channel (on / limp / unknown, commanded pulse, ramp) from what it
forwards, stops, robotd grab pushes and telemetry SERVOS_ON, broadcasts {"t":"arm_state",...}, and turns
/api teach_joint / teach_pose into ONE robotd arm command at <= 30 deg/s that never powers a limp joint
unless that joint is being woken. GET/POST /arm_teach and POST /arm_teach/delete keep saved positions.

Let go bottle: /api {"t":"release"} (driver seat; arm ON in the carry pose of grab_sequence or dry_grab_sequence)
sends robot.toml [arm] release_sequence (or its dry_* twins) one arm command per pose through the teach path,
waiting ramp + settle_ms; SSE {"t":"release","state":"started|step|done|failed","where":...}. STOP / shutdown / a run
stop it. Drop on floor: {"t":"release","where":"floor"} = the same with [arm] floor_release_sequence (where absent or
"stand" = release_sequence; any other where, or a missing/empty floor_release_sequence, is refused).
"""
import argparse
import collections
import gzip
import hashlib
import http.client
import ipaddress
import json
import math
import os
import queue
import re
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    import tomllib
except ImportError:  # Python < 3.11
    tomllib = None

MOTOR_FULL = 10000
# Speed cap: ONE setting, max_speed_pct (default 100 = no cap; 2026-11-24). Read at start from
# $G5_PANEL_MAX_PCT, else robot.toml [panel] max_speed_pct, else 100. It scales all three caps below.
DRIVE_V_FULL = 1000  # mm/s at 100 %
DRIVE_W_FULL = 360  # deg/s at 100 %
MAX_SPEED_PCT = 100
MOTOR_CAP = MOTOR_FULL
MOTOR_REFRESH_S = 0.300  # no motors/drive refresh for this long -> panel sends motors 0 / drive 0
DRIVE_V_CAP = DRIVE_V_FULL
DRIVE_W_CAP = DRIVE_W_FULL


def configure_caps(pct):
    """Set the motor and drive caps from one percentage (1..100)."""
    global MAX_SPEED_PCT, MOTOR_CAP, DRIVE_V_CAP, DRIVE_W_CAP
    pct = max(1, min(100, int(pct)))
    MAX_SPEED_PCT = pct
    MOTOR_CAP = MOTOR_FULL * pct // 100
    DRIVE_V_CAP = DRIVE_V_FULL * pct // 100
    DRIVE_W_CAP = DRIVE_W_FULL * pct // 100
    return pct


def robot_toml_paths():
    here = os.path.dirname(os.path.abspath(__file__))
    env = os.environ.get("G5_ROBOT_TOML")
    return ([env] if env else []) + [os.path.join(os.path.dirname(here), "config", "robot.toml"),
                                     os.path.join(os.path.dirname(os.path.dirname(here)), "config", "robot.toml")]


def load_max_pct():
    """(pct, where it came from)."""
    env = os.environ.get("G5_PANEL_MAX_PCT")
    if env:
        try:
            return int(float(env)), "G5_PANEL_MAX_PCT"
        except ValueError:
            pass
    if tomllib:
        for p in robot_toml_paths():
            try:
                with open(p, "rb") as f:
                    panel_cfg = tomllib.load(f).get("panel", {})
            except (OSError, ValueError):
                continue
            v = panel_cfg.get("max_speed_pct")
            if isinstance(v, dict):  # value + comment table style
                v = v.get("value")
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                return int(v), p + " [panel] max_speed_pct"
            break
    return 100, "default"
DRIVER_IDLE_S = 15.0  # an idle driver (no command, motors off) can be taken over after this
REPLY_TIMEOUT_S = 1.5
CONN_TIMEOUT_S = 10.0  # idle/slow HTTP connection is dropped after this (audit M2)
MAX_CONNS = 32  # above this, a new connection may only send STOP (audit M2)
MAX_STREAMS = 8  # SSE streams (one per browser, see web/core.js)
MAX_CAMERA = 2  # camera proxy streams
# Commands safe to send twice: only these are retried on a fresh robotd connection (audit H5).
RETRY_OK = {"status", "stop", "runs", "params", "get_params"}
TS_NETS = [ipaddress.ip_network("100.64.0.0/10"), ipaddress.ip_network("fd7a:115c:a1e0::/48")]
CAP_SOURCE = "default"
BACKLOG = 300
DEFAULT_ALLOW = "127.0.0.0/8,::1/128,100.64.0.0/10,fd7a:115c:a1e0::/48"
# Lines robotd pushes on its own (never a reply to a command, unless the command has the same t).
PUSH_TYPES = {"hello_ack", "mode", "vision", "link", "telemetry", "log", "ack", "fault", "i2c_scan",
              "run_state", "leg_done", "interlock", "interlocks", "params", "record", "run_log", "run_leg",
              "run_finished", "cmd", "param", "recording"}
WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
WEB_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
             ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png"}
RUN_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
PARAM_KEY_RE = re.compile(r"^[a-z0-9_]+(\.[a-z0-9_]+){0,4}$")
LABEL_RE = re.compile(r"[^\w .,:;()+-]")

# Commands a browser may send ("t" values of the robotd local API, the team interface spec).
# Viewers (not the driver seat) may only read state and stop things.
VIEWER_OK = {"status", "stop", "leg_abort", "runs", "params", "get_params"}
PROBE_CMDS = {"levels", "lowtest", "i2c_pairs", "mux", "watch", "motor_pulse"}
LEG_KINDS = {"follow_wall", "straight", "turn", "reverse", "scan_aim"}
LEG_SIDES = {"left", "right", "both", "auto"}
STOP_TYPES = {"distance", "front_wall", "side_open", "none"}
RUN_CMDS = {"start", "stop", "pause", "resume", "next"}  # next = assisted mode's "press Next"
RUN_MODES = {"auto", "assisted", "manual"}


class Rejected(ValueError):
    pass


def _int(v, key, lo, hi, default=None):
    x = v.get(key, default)
    if isinstance(x, bool) or not isinstance(x, int):
        if isinstance(x, float) and x.is_integer():
            x = int(x)
        else:
            raise Rejected(f"{key} must be an integer {lo}..{hi}")
    if not lo <= x <= hi:
        raise Rejected(f"{key} must be {lo}..{hi}, got {x}")
    return x


def _pulse(x, key):
    if isinstance(x, bool) or not isinstance(x, int) or not (x == 0 or 400 <= x <= 2700):
        raise Rejected(f"{key} must be 0 (off) or 400..2700 us, got {x!r}")
    return x


def sanitize(v):
    """Rebuild a browser command from known fields only. Raises Rejected."""
    if not isinstance(v, dict):
        raise Rejected("body must be a JSON object")
    t = v.get("t")
    if t in ("status", "stop", "reset_encoders", "request_sensors", "i2c_scan"):
        return {"t": t}
    if t == "motors":
        def m(k):
            x = v.get(k, 0)
            if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
                raise Rejected(f"{k} must be a finite number")
            return max(-MOTOR_CAP, min(MOTOR_CAP, int(x)))
        return {"t": "motors", "left": m("left"), "right": m("right")}
    if t == "servo":
        return {"t": "servo", "ch": _int(v, "ch", 0, 15), "us": _pulse(v.get("us"), "us")}
    if t == "arm":
        us = v.get("us")
        if not isinstance(us, list) or len(us) != 6:
            raise Rejected("arm us must be a list of 6 pulses")
        return {"t": "arm", "us": [_pulse(x, f"us[{i}]") for i, x in enumerate(us)],
                "duration_ms": _int(v, "duration_ms", 0, 65535, 1000)}
    if t == "config":
        return {"t": "config", "telemetry_hz": _int(v, "telemetry_hz", 0, 100)}
    if t == "probe":
        cmd = v.get("cmd")
        if cmd not in PROBE_CMDS:
            raise Rejected(f"probe cmd must be one of {sorted(PROBE_CMDS)}")
        out = {"t": "probe", "cmd": cmd}
        if cmd == "i2c_pairs":
            out["all"] = bool(v.get("all", False))
        elif cmd == "mux":
            out["sda"] = _int(v, "sda", 0, 48)
            out["scl"] = _int(v, "scl", 0, 48)
        elif cmd == "watch":
            out["ms"] = _int(v, "ms", 1, 60000, 2000)
            out["pull_up"] = bool(v.get("pull_up", False))
        elif cmd == "motor_pulse":
            out["gpio"] = _int(v, "gpio", 0, 48)
            out["duty_pct"] = _int(v, "duty_pct", 1, 40, 20)
            out["ms"] = _int(v, "ms", 1, 500, 200)
        return out
    if t == "grab":
        out = {"t": "grab"}
        if "dry" in v:  # {"t":"grab","dry":true}: robotd runs the arm sequence in place (no search, no wheels)
            if not isinstance(v["dry"], bool):
                raise Rejected("grab dry must be true or false")
            out["dry"] = v["dry"]
        return out
    if t in ("leg_abort", "runs", "params", "params_save", "params_reload", "zero_heading", "get_params"):
        return {"t": t}
    if t == "gyro_calibrate":
        return {"t": t, "ms": _int(v, "ms", 100, 10000, 2000)}
    if t == "drive":
        return {"t": "drive", "v_mm_s": _clamp_num(v, "v_mm_s", DRIVE_V_CAP),
                "w_dps": _clamp_num(v, "w_dps", DRIVE_W_CAP)}
    if t == "leg":
        return _leg(v)
    if t == "run":
        cmd = v.get("cmd")
        if cmd not in RUN_CMDS:
            raise Rejected(f"run cmd must be one of {sorted(RUN_CMDS)}")
        out = {"t": "run", "cmd": cmd}
        if cmd == "start":
            mode = v.get("mode", "auto")
            if mode not in RUN_MODES:
                raise Rejected(f"run mode must be one of {sorted(RUN_MODES)}")
            route = v.get("route", "default")
            if not isinstance(route, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", route):
                raise Rejected("route must be 1-32 letters, digits, _ or -")
            out.update(mode=mode, route=route, label=_label(v))
        return out
    if t == "interlocks":
        out = {"t": "interlocks"}
        for k in ("red_light", "too_close"):
            if k in v:
                if not isinstance(v[k], bool):
                    raise Rejected(f"{k} must be true or false")
                out[k] = v[k]
        return out
    if t == "record":
        if not isinstance(v.get("on"), bool):
            raise Rejected("record needs on: true or false")
        return {"t": "record", "on": v["on"], "label": _label(v)}
    if t == "param":
        key, val = v.get("key"), v.get("value")
        if not isinstance(key, str) or not PARAM_KEY_RE.match(key):
            raise Rejected("param key must be a dotted robot.toml name like drive.track_width_mm")
        if isinstance(val, bool):
            pass
        elif isinstance(val, (int, float)) and math.isfinite(val):
            val = float(val)
        else:
            raise Rejected("param value must be a finite number or true/false")
        return {"t": "param", "key": key, "value": val}
    raise Rejected(f"command t={t!r} not allowed by the panel")


def _clamp_num(v, key, cap):
    x = v.get(key, 0)
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise Rejected(f"{key} must be a number")
    return max(-cap, min(cap, int(round(x))))


def _label(v):
    x = v.get("label", "")
    if not isinstance(x, str):
        raise Rejected("label must be text")
    return LABEL_RE.sub("", x)[:64]


def _leg(v):
    kind = v.get("kind")
    if kind not in LEG_KINDS:
        raise Rejected(f"leg kind must be one of {sorted(LEG_KINDS)}")
    out = {"t": "leg", "id": _int(v, "id", 1, 65535), "kind": kind,
           "speed_mm_s": _int(v, "speed_mm_s", 0, DRIVE_V_CAP, 200),
           "timeout_ms": _int(v, "timeout_ms", 100, 60000, 8000),
           "max_dist_mm": _int(v, "max_dist_mm", 0, 10000, 2000)}
    if kind == "turn":
        out["turn_deg"] = _int(v, "turn_deg", -360, 360)
        return out
    if kind == "reverse":  # back up mm (ESP32 caps at limits.reverse_max_mm / reverse_speed_mm_s)
        out["mm"] = _int(v, "mm", 1, 1000)
        out["speed_mm_s"] = _int(v, "speed_mm_s", 0, min(DRIVE_V_CAP, 300), 100)
        return out
    if kind == "scan_aim":  # sweep +-half_width_deg on the front ToF, aim at the closest object
        hw = v.get("half_width_deg")
        if isinstance(hw, bool) or not isinstance(hw, (int, float)) or not math.isfinite(hw) or not 0.01 <= hw <= 45:
            raise Rejected("half_width_deg must be a number 0.01..45")
        out["half_width_deg"] = float(hw)
        out["max_range_mm"] = _int(v, "max_range_mm", 0, 3000, 0)
        out["speed_mm_s"] = _int(v, "speed_mm_s", 0, 360, 0)  # sweep deg/s here; 0 = turn.scan_rate_dps
        return out
    if kind == "follow_wall":
        side = v.get("side", "auto")
        if side not in LEG_SIDES:
            raise Rejected(f"leg side must be one of {sorted(LEG_SIDES)}")
        out["side"] = side
        out["setpoint_mm"] = _int(v, "setpoint_mm", 0, 1000, 0)
    stop = v.get("stop") or {"type": "none"}
    if not isinstance(stop, dict) or stop.get("type") not in STOP_TYPES:
        raise Rejected(f"leg stop.type must be one of {sorted(STOP_TYPES)}")
    st = {"type": stop["type"]}
    if st["type"] != "none":
        st["mm"] = _int(stop, "mm", 0, 10000)
    if st["type"] == "side_open":
        side = stop.get("side")
        if side not in ("left", "right"):
            raise Rejected("stop.side must be left or right")
        st["side"] = side
    out["stop"] = st
    return out


class RobotdDown(OSError):
    pass


class RobotdSlow(RobotdDown):
    """The command was written but robotd did not answer in time (it may have run)."""


class CmdLink:
    """One persistent robotd connection for commands. A command is followed by a status
    request on the same connection; every non-push line before the status reply is the
    command's reply (robotd answers lines in order and says nothing for an accepted
    motors/stop)."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.sock = None
        self.buf = b""
        self.api_version = None  # robotd's hello_ack "v"

    def _close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock, self.buf = None, b""

    def _connect(self):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(REPLY_TIMEOUT_S)
        try:
            s.connect(self.path)
        except OSError as e:
            s.close()
            raise RobotdDown(f"robotd not reachable at {self.path}: {e}") from None
        self.sock, self.buf = s, b""
        # hello -> hello_ack, mode, vision; the status sentinel marks the end of them.
        self._send({"t": "hello", "v": 1, "name": "panel-cmd"})
        self._send({"t": "status"})
        got, _ = self._read_until_status()
        for g in got:
            if g.get("t") == "hello_ack" and isinstance(g.get("v"), int):
                self.api_version = g["v"]

    def _send(self, obj):
        self.sock.sendall((json.dumps(obj) + "\n").encode())

    def _readline(self):
        while b"\n" not in self.buf:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise RobotdDown("robotd closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line

    def _read_until_status(self):
        got = []
        deadline = time.monotonic() + REPLY_TIMEOUT_S
        while time.monotonic() < deadline:
            line = self._readline()
            try:
                v = json.loads(line)
            except ValueError:
                v = {"t": "raw", "text": line.decode("utf-8", "replace")}
            if v.get("t") == "status":
                return got, v
            got.append(v)
        raise RobotdDown("robotd did not answer in time")

    def _stale(self):
        """True if robotd closed our idle connection (EOF waiting): reconnect before sending."""
        try:
            self.sock.setblocking(False)
            try:
                data = self.sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                return False
            finally:
                self.sock.setblocking(True)
                self.sock.settimeout(REPLY_TIMEOUT_S)
            if not data:
                return True
            self.buf += data  # unread pushes: keep them
            return False
        except OSError:
            return True

    def request(self, obj):
        """Send one command; return robotd's reply object ({"t":"sent"} if it said nothing).
        Only RETRY_OK commands are ever sent twice. Anything else that fails is reported as
        RobotdDown("not sent: ...") (never written) or RobotdSlow (written, no answer: it may
        have run, so it is NOT resent; the page says check status)."""
        retry_ok = obj["t"] in RETRY_OK or obj in ({"t": "interlocks"}, {"t": "run", "cmd": "stop"})
        with self.lock:
            for attempt in (0, 1):
                written = False
                try:
                    if self.sock is not None and self._stale():
                        self._close()
                    if self.sock is None:
                        self._connect()
                    self._send(obj)
                    written = True
                    if obj["t"] == "status":
                        _, st = self._read_until_status()
                        return st
                    self._send({"t": "status"})
                    got, _ = self._read_until_status()
                    break
                except (OSError, ValueError) as e:
                    self._close()
                    if isinstance(e, RobotdDown) and "not reachable" in str(e):
                        raise
                    if attempt == 0 and retry_ok:
                        continue
                    if written:
                        raise RobotdSlow(f"robotd did not answer {obj['t']!r} in time ({e}). It was sent once "
                                         f"and NOT resent: it may have run. Check the status.") from None
                    raise RobotdDown(f"not sent: robotd connection failed ({e})") from None
            replies = [g for g in got if g.get("t") not in PUSH_TYPES or g.get("t") == obj["t"]]
            if not replies:
                return {"t": "sent", "cmd": obj["t"]}
            r = dict(replies[0])
            if len(replies) > 1:
                r["more"] = replies[1:]
            return r


class Panel:
    def __init__(self, sock_path):
        self.sock_path = sock_path
        self.cmd = CmdLink(sock_path)
        self.stop_link = CmdLink(sock_path)  # own connection + lock: STOP never waits behind a slow command (M3)
        self.run_state = None  # last run_state push (M5)
        self.run_owner = None  # client that started the current auto/assisted run (L3)
        # Client IDs are the X-G5-Client credential: only short salted tags go out to pages and /health
        # (a view-only page must not learn the driver's ID and send it as its own).
        self._tag_salt = os.urandom(8).hex()
        self.camera_streams = 0
        self.lock = threading.Lock()
        self.clients = {}  # stream id -> (client id, queue)
        self.backlog = collections.deque(maxlen=BACKLOG)
        self.robotd_up = False
        self.driver = None
        self.driver_last = 0.0
        self.motors_active = False
        self.last_motors = 0.0
        self.drive_active = False
        self.last_drive = 0.0
        self.api_version = None  # robotd local API version (hello_ack v); 2+ = v1 commands
        self.stop_evt = threading.Event()
        self._stream_seq = 0
        self._power = (0.0, None)
        self.arm = ArmState()  # arm teach: what each channel does (arm_lock)
        self.arm_lock = threading.Lock()
        self.arm_cmd_lock = threading.Lock()  # one arm/servo command at a time (check, send, update)
        self.arm_cmd_at = float("-inf")  # monotonic time of the last arm/servo command the panel sent
        self.arm_stop_seq = 0  # +1 per stop sent: an arm command that crossed a stop leaves the state unknown
        self.teach_lock = threading.Lock()  # G5_TEACH_FILE
        self.poweroff_file = POWEROFF_FILE
        self.shutting_down = False  # Turn off Pi accepted: only stop / read-only commands from now on
        self._teach_last_id = 0
        self.release_active = False  # Let go bottle thread running
        self.release_lock = threading.Lock()
        self.grab_dry = None  # dry flag of the last robotd grab push (bottle_carry = dry_carry pulses)

    # ---- push to browsers
    def broadcast(self, obj, keep=True):
        data = json.dumps(obj, separators=(",", ":"))
        with self.lock:
            if keep and obj.get("t") not in ("telemetry", "status"):
                self.backlog.append(data)
            qs = [q for _, q in self.clients.values()]
        for q in qs:
            try:
                q.put_nowait(data)
            except queue.Full:
                pass

    def tag(self, client):
        """Short public tag for a client ID (never the ID itself)."""
        if not client:
            return None if client is None else "?"
        return hashlib.sha256((self._tag_salt + client).encode()).hexdigest()[:8]

    def panel_state(self, you=None):
        return {"t": "panel", "robotd": "up" if self.robotd_up else "down", "driver": self.tag(self.driver),
                "you": self.tag(you), "motor_cap": MOTOR_CAP, "drive_cap": [DRIVE_V_CAP, DRIVE_W_CAP],
                "max_speed_pct": MAX_SPEED_PCT, "cap_source": CAP_SOURCE,
                "run_owner": self.tag(self.run_owner),
                "robotd_api": self.api_version, "shutting_down": self.shutting_down,
                "release_active": self.release_active}

    def add_stream(self, client):
        q = queue.Queue(maxsize=1000)
        with self.lock:
            self._stream_seq += 1
            sid = self._stream_seq
            self.clients[sid] = (client, q)
            backlog = list(self.backlog)
        return sid, q, backlog

    def remove_stream(self, sid):
        with self.lock:
            client, _ = self.clients.pop(sid, (None, None))
            gone = client is not None and client == self.driver and not any(
                c == client for c, _ in self.clients.values())
            if gone:
                self.driver = None
        if gone:
            if self.auto_run_active():
                # Design decision: an AUTO run keeps going on its own safety when the
                # page that started it goes away. Nothing is sent (a drive 0 would cut into the leg).
                self.broadcast({"t": "panel_note", "msg": "driver's page closed: auto run continues (STOP still works)"})
            else:
                self.send_stop("driver's page closed")  # manual/assisted/idle: full stop (motors, leg, run, servos limp)
            self.broadcast(self.panel_state(), keep=False)

    def _has_stream(self, client):
        return any(c == client for c, _ in self.clients.values())

    # ---- driver lock
    def claim(self, client):
        """Make client the driver if the seat is free. Returns True if client drives."""
        changed = False
        with self.lock:
            now = time.monotonic()
            free = (self.driver is None or not self._has_stream(self.driver)
                    or (now - self.driver_last > DRIVER_IDLE_S and not self.motors_active
                        and not self.drive_active))
            if self.driver != client and free and client:
                self.driver, changed = client, True
            ok = self.driver == client
            if ok:
                self.driver_last = now
        if changed:
            self.broadcast(self.panel_state(), keep=False)
        return ok

    # ---- commands
    def link_for(self, obj):
        return self.stop_link if obj["t"] == "stop" or (obj["t"] in ("drive", "motors") and not any(
            obj.get(k) for k in ("v_mm_s", "w_dps", "left", "right"))) else self.cmd

    def guided_run_active(self):
        """An auto or assisted run is going (robotd refuses other drivers then; manual runs are free)."""
        r = self.run_state or {}
        return r.get("mode") in ("auto", "assisted") and r.get("state") not in (None, "idle", "done", "failed", "stopped")

    def run_guard(self, client):
        """L3: while an auto/assisted run is active only the browser that started it may drive.
        If that page is gone, whoever takes the seat becomes the owner (so someone can Resume)."""
        if not self.guided_run_active() or not self.run_owner or client == self.run_owner:
            return None
        if not self._has_stream(self.run_owner):
            self.run_owner = client
            return None
        return (f"a run is active (started by browser {self.tag(self.run_owner)}): drive/motors/leg refused; "
                f"STOP always works")

    def auto_run_active(self):
        r = self.run_state or {}
        return r.get("mode") == "auto" and r.get("state") not in (None, "idle", "done", "failed", "stopped")

    def send_stop(self, why, full=True, drive=False):
        """full: {"t":"stop"} (motors off + servos limp). Else motors 0 (or drive 0) only, so an
        arm pose holds."""
        if full or not drive:
            self.motors_active = False
        if full or drive:
            self.drive_active = False
        if full:
            cmd = {"t": "stop"}
        elif drive:
            cmd = {"t": "drive", "v_mm_s": 0, "w_dps": 0}
        else:
            cmd = {"t": "motors", "left": 0, "right": 0}
        if full:
            self.arm_stop_seq += 1
        try:
            r = self.link_for(cmd).request(cmd)
        except RobotdDown as e:
            r = {"t": "error", "msg": str(e)}
        if full:
            self.arm_after_stop(r, why)
        what = "stop" if full else "drive 0" if drive else "motors 0"
        self.broadcast({"t": "panel_note", "msg": f"{what} sent: {why}", "reply": r})

    def handle_stop(self, client):
        """POST /api/stop: stop, then run stop, both on the STOP connection. Served even when the
        panel is at its connection limit."""
        self.motors_active = self.drive_active = False
        self.arm_stop_seq += 1
        out = {}
        for cmd in ({"t": "stop"}, {"t": "run", "cmd": "stop"}):
            try:
                out[cmd["t"]] = self.stop_link.request(cmd)
            except RobotdDown as e:
                out[cmd["t"]] = {"t": "error", "msg": str(e)}
        ok = out["stop"].get("t") != "error"
        self.broadcast({"t": "panel_cmd", "by": self.tag(client or "?"), "cmd": {"t": "stop"}, "reply": out["stop"]})
        self.arm_after_stop(out["stop"], "STOP button")
        return (200 if ok else 503), out["stop"] | {"run": out["run"]}

    def run_active(self):
        """Any run (auto, assisted or manual) that has not ended."""
        return (self.run_state or {}).get("state") not in RUN_OVER

    def poweroff_problem(self):
        """None if the power-off request file can be written, else why not."""
        d = os.path.dirname(self.poweroff_file) or "."
        if not os.path.isdir(d):
            return (f"Turn off Pi is not set up here: {d} is missing (on the Pi it is g5-panel.service's "
                    f"RuntimeDirectory, watched by g5-poweroff.path; run pi-deploy)")
        if not os.access(d, os.W_OK):
            return f"Turn off Pi is not set up here: cannot write {d}"
        return None

    def handle_shutdown(self, body, client):
        """/api {"t":"shutdown"[, "force": true]}: stop everything, reply, then ask root to power off."""
        if not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        if self.shutting_down:
            return 200, {"t": "shutdown", "ok": True, "msg": "Pi is already shutting down"}
        if self.run_active() and body.get("force") is not True:
            r = self.run_state or {}
            return 409, {"t": "error", "run_active": True,
                         "msg": f"a run is active ({r.get('mode') or '?'}, {r.get('state')}): stop it first, or turn off anyway"}
        if not self.claim(client):
            return 403, {"t": "error", "msg": "view only: another browser is driving"}
        why = self.poweroff_problem()
        if why:
            return 503, {"t": "error", "msg": why}
        self.shutting_down = True
        _, stop = self.handle_stop(client)  # motors off, leg aborted, run stopped, servos limp (no arm motion)
        msg = "Pi shutting down, wait ~20 s before unplugging"
        self.broadcast({"t": "shutting_down", "by": self.tag(client), "msg": msg})
        self.broadcast(self.panel_state(), keep=False)
        threading.Timer(POWEROFF_DELAY_S, self.request_poweroff, args=(client,)).start()
        return 200, {"t": "shutdown", "ok": True, "msg": msg, "stop": stop}

    def request_poweroff(self, client=""):
        """Write the request file; g5-poweroff.path (root) runs systemctl poweroff."""
        try:
            tmp = self.poweroff_file + ".tmp"
            with open(tmp, "w") as f:
                f.write(f"{datetime.now().isoformat(timespec='seconds')} panel client {client[:6]}\n")
            os.replace(tmp, self.poweroff_file)
            print(f"g5-panel: power-off requested by {client[:6]} ({self.poweroff_file})", flush=True)
        except OSError as e:
            self.shutting_down = False
            self.broadcast({"t": "panel_note", "msg": f"Turn off Pi FAILED: cannot write {self.poweroff_file}: {e}"})
            self.broadcast(self.panel_state(), keep=False)

    def handle_api(self, body, client):
        """Returns (http status, reply object)."""
        if isinstance(body, dict) and body.get("t") == "shutdown":
            return self.handle_shutdown(body, client)
        if self.shutting_down and not (isinstance(body, dict) and (body.get("t") in VIEWER_OK or body == {"t": "run", "cmd": "stop"})):
            return 503, {"t": "error", "msg": "the Pi is shutting down: only stop and status are served"}
        if isinstance(body, dict) and body.get("t") == "release":
            return self.handle_release(body, client)
        if isinstance(body, dict) and body.get("t") in TEACH_TYPES:
            return self.handle_teach(body, client)
        try:
            obj = sanitize(body)
        except Rejected as e:
            return 400, {"t": "error", "msg": str(e)}
        t = obj["t"]
        viewer_ok = (t in VIEWER_OK or (t == "run" and obj["cmd"] == "stop")
                     or obj == {"t": "interlocks"})
        if not viewer_ok and not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        if t in ("drive", "motors", "leg", "grab") and not (t in ("drive", "motors") and not any(
                obj.get(k) for k in ("v_mm_s", "w_dps", "left", "right"))):
            why = self.run_guard(client)
            if why:
                return 409, {"t": "error", "msg": why}
        if not viewer_ok and not self.claim(client):
            return 403, {"t": "error", "msg": "view only: another browser is driving"}
        if t == "motors":
            moving = obj["left"] != 0 or obj["right"] != 0
            self.last_motors = time.monotonic()
            self.motors_active = moving
        elif t == "drive":
            self.last_drive = time.monotonic()
            self.drive_active = obj["v_mm_s"] != 0 or obj["w_dps"] != 0
        elif t == "stop":
            self.motors_active = False
            self.drive_active = False
            self.arm_stop_seq += 1
        arm_cmd = t == "arm" or (t == "servo" and obj["ch"] < ARM_CH)
        if arm_cmd:
            self.arm_cmd_lock.acquire()
        try:
            if arm_cmd:
                self.arm_cmd_at = time.monotonic()
                seq0 = self.arm_stop_seq
            try:
                reply = self.link_for(obj).request(obj)
            except RobotdSlow as e:
                if arm_cmd or t == "stop":
                    self.arm_change(lambda a, now: a.set_all("unknown", f"robotd did not answer {t} (it may have run)"))
                return 504, {"t": "error", "msg": str(e), "unsure": True}
            except RobotdDown as e:
                if t == "stop":
                    self.arm_after_stop({"t": "error"}, "not sent")
                return 503, {"t": "error", "msg": str(e)}
            if t == "run" and obj.get("cmd") == "start" and reply.get("t") != "error":
                self.run_owner = client
            if not viewer_ok or t in ("stop", "leg_abort", "run"):  # read-only queries are not news
                self.broadcast({"t": "panel_cmd", "by": self.tag(client or "?"), "cmd": obj, "reply": reply})
            if arm_cmd:
                self.arm_after_cmd(obj, reply, seq0)
            elif t == "stop":
                self.arm_after_stop(reply, "/api stop")
            return 200, reply
        finally:
            if arm_cmd:
                self.arm_cmd_lock.release()

    # ---- arm state (teach)
    def arm_event(self):
        with self.arm_lock:
            return self.arm.event(time.monotonic(), time.time())

    def arm_change(self, fn):
        """fn(ArmState, now) -> True if it changed something; then broadcast arm_state."""
        with self.arm_lock:
            now = time.monotonic()
            ev = self.arm.event(now, time.time()) if fn(self.arm, now) else None
        if ev:
            self.broadcast(ev, keep=False)
        return ev

    def arm_after_stop(self, reply, how):
        self.arm_cmd_at = time.monotonic()  # telemetry from before the stop is stale for SERVOS_OFF_GRACE_S
        ok = isinstance(reply, dict) and reply.get("t") != "error"
        self.arm_change(lambda a, now: a.set_all("limp", f"stop ({how})") if ok else
                        a.set_all("unknown", f"stop ({how}) may not have reached robotd"))

    def arm_after_cmd(self, cmd, reply, seq0, why=None):
        """An arm/servo command came back from robotd. Error: unchanged. A stop meanwhile: unknown."""
        if reply.get("t") == "error":
            return self.arm_event()
        if self.arm_stop_seq != seq0:
            return self.arm_change(lambda a, now: a.set_all("unknown", "a stop crossed an arm command"))
        return self.arm_change(lambda a, now: a.apply_cmd(cmd, now, why))

    def arm_line(self, v):
        """robotd push lines that tell about the arm (events_loop; telemetry arrives at ~20 Hz)."""
        t = v.get("t")
        if t == "telemetry":
            d = v.get("data")
            st = d.get("status") if isinstance(d, dict) else None
            if (isinstance(st, int) and not st & SERVOS_ON_BIT and any(s != "limp" for s in self.arm.state)
                    and time.monotonic() - self.arm_cmd_at > SERVOS_OFF_GRACE_S):
                self.arm_change(lambda a, now: any(s != "limp" for s in a.state) and a.set_all(
                    "limp", "ESP32 reports servos off (stop, watchdog or reset)"))
            elif (isinstance(st, int) and st & SERVOS_ON_BIT and all(s == "limp" for s in self.arm.state)
                    and time.monotonic() - self.arm_cmd_at > SERVOS_OFF_GRACE_S):
                # servos powered but the panel powered none: another program (joint.py, armtrial) moved the arm
                self.arm_change(lambda a, now: all(s == "limp" for s in a.state) and a.set_all(
                    "unknown", "servos are on but not from this panel (another program moved the arm)"))
        elif t == "ack" and v.get("cmd") in ("arm", "servo") and v.get("result") != "Ok":
            self.arm_change(lambda a, now: a.set_all("unknown", f"ESP32 answered {v.get('result')} to an {v.get('cmd')} command"))
        elif t == "grab":
            if v.get("state") == "step":
                self.arm_cmd_at = time.monotonic()
            if v.get("state") in ("started", "step") and isinstance(v.get("dry"), bool):
                self.grab_dry = v["dry"]
            self.arm_change(lambda a, now: a.apply_grab(v, now))

    def arm_trial_update(self, ev):
        """armtrial.py step (POST /arm_trial): it sent that to robotd itself."""
        us = ev.get("us_by_joint")
        if us is None:
            return self.arm_change(lambda a, now: a.set_all("limp", f"armtrial: limp {ev.get('name') or ''}".strip()))
        model, _ = arm_joints()
        ch_of = {model["names"][ch]: ch for ch in range(ARM_CH)} if model else DEFAULT_JOINT_CH
        targets = {ch_of[k]: x for k, x in us.items() if k in ch_of}
        self.arm_cmd_at = time.monotonic()
        return self.arm_change(lambda a, now: a.set_channels(
            targets, ev.get("duration_ms", 0), now, f"armtrial step {ev.get('step')} {ev.get('name') or ''}".strip()))

    def handle_teach(self, body, client):
        """POST /api teach_joint / teach_pose -> ONE robotd arm command. Returns (http status, reply)."""
        t = body.get("t")
        if not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        try:
            dur_given = _int(body, "duration_ms", 0, 65535, 0)
            if t == "teach_joint":
                ch = _int(body, "ch", 0, ARM_CH - 1)
                us = _int(body, "us", 0, 2700)
                wake = body.get("wake", False)
                if not isinstance(wake, bool):
                    raise Rejected("wake must be true or false")
            else:
                pose = body.get("us")
                if not isinstance(pose, list) or len(pose) != ARM_CH:
                    raise Rejected("teach_pose us must be a list of 6 pulses (by channel)")
                if any(isinstance(x, bool) or not isinstance(x, int) or x <= 0 for x in pose):
                    raise Rejected("teach_pose us: every pulse must be a non-zero integer (a saved position)")
        except Rejected as e:
            return 400, {"t": "error", "msg": str(e)}
        model, why = arm_joints()
        if not model:
            return 503, {"t": "error", "msg": f"arm model not available: {why}"}
        names = model["names"]

        def check(c, x):
            j = model["by_ch"][c]
            if x and not j["min_us"] <= x <= j["max_us"]:
                raise Rejected(f"{names[c]} us must be {'0 (limp) or ' if t == 'teach_joint' else ''}"
                               f"{j['min_us']}..{j['max_us']}, got {x}")
        try:
            if t == "teach_joint":
                check(ch, us)
            else:
                for c, x in enumerate(pose):
                    check(c, x)
        except Rejected as e:
            return 400, {"t": "error", "msg": str(e)}
        why = self.run_guard(client)
        if why:
            return 409, {"t": "error", "msg": why}
        if not self.claim(client):
            return 403, {"t": "error", "msg": "view only: another browser is driving"}
        rate = TEACH_DEG_PER_S * model["us_per_deg"]
        with self.arm_cmd_lock:
            with self.arm_lock:
                a, now = self.arm, time.monotonic()
                if "unknown" in a.state:
                    return 409, {"t": "error", "msg": f"arm state unknown ({a.why}): press STOP (limp) first, "
                                                      f"then wake joints one by one", "arm_state": a.event(now, time.time())}
                target = [a.us[c] if a.state[c] == "on" else 0 for c in range(ARM_CH)]
                if t == "teach_joint":
                    if us and a.state[ch] != "on" and not wake:
                        return 409, {"t": "error", "msg": f"{names[ch]} is limp: press Wake (it jumps to {us} at full speed)",
                                     "arm_state": a.event(now, time.time())}
                    target[ch] = us
                    what = f"{names[ch]} {'limp' if not us else ('wake ' if a.state[ch] != 'on' else '') + str(us)}"
                else:
                    limp = [names[c] for c in range(ARM_CH) if a.state[c] != "on"]
                    if limp:
                        return 409, {"t": "error", "msg": f"refused: {', '.join(limp)} limp: wake them first",
                                     "arm_state": a.event(now, time.time())}
                    target = pose
                    what = "go to position"
                dur = max(dur_given, a.min_duration_ms(target, rate, now))
            cmd = {"t": "arm", "us": target, "duration_ms": dur}
            self.arm_cmd_at = time.monotonic()
            seq0 = self.arm_stop_seq
            try:
                reply = self.cmd.request(cmd)
            except RobotdSlow as e:
                self.arm_change(lambda a, now: a.set_all("unknown", "robotd did not answer an arm command (it may have run)"))
                return 504, {"t": "error", "msg": str(e), "unsure": True}
            except RobotdDown as e:
                return 503, {"t": "error", "msg": str(e)}
            self.broadcast({"t": "panel_cmd", "by": self.tag(client), "cmd": cmd, "reply": reply})
            ev = self.arm_after_cmd(cmd, reply, seq0, f"{t}: {what} ({dur} ms)") or self.arm_event()
        return 200, dict(reply) | {"arm_state": ev, "sent": cmd}

    # ---- Let go bottle (/api {"t":"release"}): robot.toml release_sequence, one arm command per pose
    def release_abort(self, seq0):
        """Why a running release must stop now, or None."""
        if self.arm_stop_seq != seq0:
            return "STOP was pressed (the arm went limp)"
        if self.shutting_down:
            return "the Pi is shutting down"
        if self.guided_run_active():
            return "a run started"
        if self.stop_evt.is_set():
            return "the panel is stopping"
        return None

    def handle_release(self, body, client):
        """/api {"t":"release"[, "where": "stand"|"floor"]}: check everything, reply at once, run the poses in a thread."""
        if not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        where = body.get("where", "stand")
        if not isinstance(where, str) or where not in RELEASE_WHERE:
            return 400, {"t": "error", "msg": f"release: where must be \"stand\" (Let go) or \"floor\" (Drop on floor), "
                                              f"got {where!r}"}
        label = RELEASE_LABEL[where]
        if self.release_active:
            return 409, {"t": "error", "msg": "Let go is already running"}
        if self.guided_run_active():
            r = self.run_state or {}
            return 409, {"t": "error", "msg": f"a run is active ({r.get('mode')}, {r.get('state')}): {label} works "
                                              f"only with no auto/assisted run; STOP always works"}
        if not self.claim(client):
            return 403, {"t": "error", "msg": "view only: another browser is driving"}
        plans, settle_ms, why = release_plans(where)
        if why:
            return 503, {"t": "error", "msg": f"{label} not available: {why}"}
        names = joint_names()
        with self.arm_lock:
            a, now = self.arm, time.monotonic()
            st, us, ev = list(a.state), list(a.us), a.event(now, time.time())
        not_holding = release_not_holding(where)
        if "unknown" in st:
            return 409, {"t": "error", "msg": f"arm state unknown ({ev['why']}): {not_holding}", "arm_state": ev}
        limp = [names[c] for c in range(ARM_CH) if st[c] != "on"]
        if limp:
            return 409, {"t": "error", "msg": f"{', '.join(limp)} limp: {not_holding}", "arm_state": ev}
        if ev["moving_until"] is not None:
            return 409, {"t": "error", "msg": f"the arm is still moving: wait until it stops, then {label}", "arm_state": ev}
        held = [dry for dry in (False, True) if plans[dry]["carry"] and all(
            abs(us[c] - plans[dry]["carry"][c]) <= RELEASE_MATCH_US for c in range(ARM_CH))]
        if not held:
            if not plans[False]["carry"] and not plans[True]["carry"]:
                return 503, {"t": "error", "msg": f"{label} not available: {plans[False]['why']}"}
            return 409, {"t": "error", "msg": not_holding, "arm_state": ev}
        dry = self.grab_dry if self.grab_dry in held else held[0]  # bottle_carry = dry_carry pulses: last grab decides
        if plans[dry]["why"]:
            return 503, {"t": "error", "msg": f"{label} not available: {plans[dry]['why']}"}
        steps = plans[dry]["steps"]
        with self.release_lock:
            if self.release_active:
                return 409, {"t": "error", "msg": "Let go is already running"}
            self.release_active = True
        seq0 = self.arm_stop_seq
        self.broadcast({"t": "release", "state": "started", "dry": dry, "where": where, "of": len(steps)}, keep=False)
        self.broadcast(self.panel_state(), keep=False)
        threading.Thread(target=self.release_run, args=(client, dry, steps, settle_ms, seq0, where), daemon=True).start()
        return 200, {"t": "queued", "cmd": "release", "dry": dry, "where": where, "steps": [s[0] for s in steps]}

    def release_run(self, client, dry, steps, settle_ms, seq0, where="stand"):
        """The release thread: each pose through the teach path (lock, speed rule, tracking), then its ramp +
        settle_ms. Stops sending at STOP, shutdown, a run start, a robotd error or another arm command."""
        n, reason, last = len(steps), None, None
        try:
            model, _ = arm_joints()
            rate = TEACH_DEG_PER_S * (model["us_per_deg"] if model else US_PER_DEG)
            for i, (name, target, pose_ms) in enumerate(steps, 1):
                with self.arm_cmd_lock:
                    reason = self.release_abort(seq0)
                    if reason:
                        break
                    with self.arm_lock:
                        a, now = self.arm, time.monotonic()
                        if last is not None and (a.state != ["on"] * ARM_CH or a.us != last):
                            reason = f"the arm was moved by something else ({a.why})"
                        dur = max(pose_ms, a.min_duration_ms(target, rate, now))
                    if reason:
                        break
                    cmd = {"t": "arm", "us": list(target), "duration_ms": dur}
                    self.arm_cmd_at = time.monotonic()
                    s0 = self.arm_stop_seq
                    try:
                        reply = self.cmd.request(cmd)
                    except RobotdSlow as e:
                        self.arm_change(lambda a, now: a.set_all("unknown", "robotd did not answer a Let go step (it may have run)"))
                        reason = f"robotd did not answer step {i}/{n} {name}: {e}"
                        break
                    except RobotdDown as e:
                        reason = f"robotd not reachable at step {i}/{n} {name}: {e}"
                        break
                    self.broadcast({"t": "panel_cmd", "by": self.tag(client), "cmd": cmd, "reply": reply})
                    self.arm_after_cmd(cmd, reply, s0, f"release step {i}/{n} {name} ({dur} ms)")
                    if reply.get("t") == "error":
                        reason = f"robotd refused step {i}/{n} {name}: {reply.get('msg')}"
                        break
                    last = list(target)
                self.broadcast({"t": "release", "state": "step", "step": i, "of": n, "pose": name, "dry": dry, "where": where},
                               keep=False)
                end = time.monotonic() + (dur + settle_ms) / 1000 * RELEASE_WAIT_SCALE
                while not reason and time.monotonic() < end:
                    time.sleep(min(RELEASE_SLICE_S, max(0.0, end - time.monotonic())))
                    reason = self.release_abort(seq0)
                if reason:
                    break
        except Exception as e:  # never leave release_active stuck
            reason = f"panel error: {e}"
        finally:
            self.release_active = False
            if reason:
                self.broadcast({"t": "release", "state": "failed", "reason": reason, "dry": dry, "where": where}, keep=False)
            else:
                self.broadcast({"t": "release", "state": "done", "dry": dry, "where": where}, keep=False)
            self.broadcast(self.panel_state(), keep=False)

    # ---- saved arm positions (G5_TEACH_FILE)
    def teach_save(self, body, client):
        if not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        if not isinstance(body, dict):
            return 400, {"t": "error", "msg": "body must be a JSON object"}
        try:
            name = _teach_text(body, "name", 1, 40, TEACH_NAME_RE)
            note = _teach_text(body, "note", 0, 200)
        except Rejected as e:
            return 400, {"t": "error", "msg": str(e)}
        names = joint_names()
        with self.arm_lock:
            st, us = list(self.arm.state), list(self.arm.us)
        off = [f"{names[c]} ({st[c]})" for c in range(ARM_CH) if st[c] != "on"]
        if off:
            return 409, {"t": "error", "msg": f"wake all six joints first: {', '.join(off)}"}
        path = teach_path()
        with self.teach_lock:
            try:
                old, _ = teach_read(path)
                ids = {p["id"] for p in old}
                n = max(int(time.time() * 1000), self._teach_last_id + 1)
                while str(n) in ids:
                    n += 1
                self._teach_last_id = n
                pos = {"id": str(n), "name": name, "note": note,
                       "ts": datetime.now().astimezone().isoformat(timespec="seconds"), "us": us,
                       "us_by_joint": {names[c]: us[c] for c in range(ARM_CH)}, "saved_by": self.tag(client)}
                line = json.dumps(pos, separators=(",", ":")) + "\n"
                fd = os.open(path, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
                try:
                    if os.fstat(fd).st_size:  # a torn last line must not swallow this one
                        with open(path, "rb") as f:
                            f.seek(-1, os.SEEK_END)
                            if f.read(1) != b"\n":
                                line = "\n" + line
                    os.write(fd, line.encode())
                    os.fsync(fd)
                finally:
                    os.close(fd)
            except OSError as e:
                return 503, {"t": "error", "msg": f"cannot write {path}: {e.strerror or e} (set G5_TEACH_FILE)"}
        self.broadcast({"t": "arm_teach_changed", "by": self.tag(client), "saved": pos["id"]}, keep=False)
        return 200, {"t": "ok", "position": pos}

    def teach_delete(self, body, client):
        if not client:
            return 400, {"t": "error", "msg": "missing X-G5-Client header (use the panel page)"}
        pid = body.get("id") if isinstance(body, dict) else None
        if isinstance(pid, int) and not isinstance(pid, bool):
            pid = str(pid)
        if not isinstance(pid, str) or not 1 <= len(pid) <= 32:
            return 400, {"t": "error", "msg": "id must be the position's id (text)"}
        path = teach_path()
        with self.teach_lock:
            tmp = None
            try:
                try:
                    with open(path, encoding="utf-8", errors="replace") as f:
                        lines = f.readlines()
                except FileNotFoundError:
                    lines = []
                keep, found = [], False
                for line in lines:
                    try:
                        v = json.loads(line)
                    except ValueError:
                        v = None
                    if isinstance(v, dict) and v.get("id") == pid:
                        found = True
                    elif line.strip():
                        keep.append(line if line.endswith("\n") else line + "\n")
                if not found:
                    return 404, {"t": "error", "msg": f"no saved position with id {pid}"}
                fd, tmp = tempfile.mkstemp(dir=os.path.dirname(os.path.abspath(path)), prefix=".arm-teach.", suffix=".tmp")
                with os.fdopen(fd, "w", encoding="utf-8") as f:
                    f.writelines(keep)
                    f.flush()
                    os.fsync(f.fileno())
                os.chmod(tmp, 0o644)
                os.replace(tmp, path)
                tmp = None
            except OSError as e:
                return 503, {"t": "error", "msg": f"cannot write {path}: {e.strerror or e} (set G5_TEACH_FILE)"}
            finally:
                if tmp:
                    try:
                        os.unlink(tmp)
                    except OSError:
                        pass
        self.broadcast({"t": "arm_teach_changed", "by": self.tag(client), "deleted": pid}, keep=False)
        return 200, {"t": "ok", "deleted": pid}

    def teach_list(self):
        path = teach_path()
        model, _ = arm_joints()
        try:
            with self.teach_lock:
                pos, skipped = teach_read(path)
        except OSError as e:
            return 503, {"t": "error", "msg": f"cannot read {path}: {e.strerror or e} (set G5_TEACH_FILE)"}
        return 200, {"t": "arm_teach", "file": path, "positions": pos, "skipped": skipped, "state": self.arm_event(),
                     "rate_deg_s": TEACH_DEG_PER_S, "us_per_deg": model["us_per_deg"] if model else US_PER_DEG}

    # ---- background threads
    def watchdog_loop(self):
        while not self.stop_evt.wait(0.05):
            now = time.monotonic()
            if self.motors_active and now - self.last_motors > MOTOR_REFRESH_S:
                self.send_stop(f"no motors refresh for {int(MOTOR_REFRESH_S * 1000)} ms", full=False)
            if self.drive_active and now - self.last_drive > MOTOR_REFRESH_S:
                self.send_stop(f"no drive refresh for {int(MOTOR_REFRESH_S * 1000)} ms", full=False, drive=True)

    def status_loop(self):
        while not self.stop_evt.wait(1.0):
            if not self.clients:
                continue
            try:
                st = self.cmd.request({"t": "status"})
            except RobotdDown:
                continue
            if isinstance(st.get("run_state"), dict):
                self.run_state = st["run_state"]
            self.broadcast(st, keep=False)

    def events_loop(self):
        backoff = 0.2
        while not self.stop_evt.is_set():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.settimeout(3)
                s.connect(self.sock_path)
                s.sendall(b'{"t":"hello","v":1,"name":"panel"}\n{"t":"sub","telemetry":true,"logs":true}\n')
                s.settimeout(None)
                self.robotd_up = True
                backoff = 0.2
                self.broadcast(self.panel_state(), keep=False)
                self.broadcast({"t": "panel_note", "msg": "connected to robotd"})
                buf = b""
                while not self.stop_evt.is_set():
                    chunk = s.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        if not line.strip():
                            continue
                        try:
                            v = json.loads(line)
                            if not isinstance(v, dict):
                                v = {"t": "raw", "value": v}
                        except ValueError:
                            v = {"t": "raw", "text": line.decode("utf-8", "replace")}
                        if v.get("t") == "run_state":
                            self.run_state = v
                        if v.get("t") == "hello_ack" and isinstance(v.get("v"), int):
                            self.api_version = v["v"]
                            self.broadcast(self.panel_state(), keep=False)
                        if v.get("t") in ("telemetry", "ack", "grab"):
                            self.arm_line(v)
                        self.broadcast(v)
            except OSError:
                pass
            finally:
                s.close()
            if self.robotd_up:
                self.robotd_up = False
                self.arm_change(lambda a, now: a.set_all("unknown", "robotd connection lost"))
                self.broadcast(self.panel_state(), keep=False)
                self.broadcast({"t": "panel_note", "msg": "robotd connection lost, retrying"})
            self.stop_evt.wait(backoff)
            backoff = min(backoff * 2, 3.0)

    # ---- Pi power (vcgencmd + hwmon), cached 2 s
    def power(self):
        at, val = self._power
        if val is not None and time.monotonic() - at < 2.0:
            return val
        val = read_power()
        self._power = (time.monotonic(), val)
        return val

    def start(self):
        for fn in (self.events_loop, self.watchdog_loop, self.status_loop):
            threading.Thread(target=fn, daemon=True, name=fn.__name__).start()


# ---- Pi power -------------------------------------------------------------------------------
THROTTLE_BITS = [(0x1, "under-voltage now"), (0x2, "freq capped now"), (0x4, "throttled now"),
                 (0x8, "soft temp limit now"), (0x10000, "under-voltage since boot"),
                 (0x20000, "freq capped since boot"), (0x40000, "throttled since boot"),
                 (0x80000, "soft temp limit since boot")]


def _vcgencmd(exe, *args):
    out = subprocess.run([exe, *args], capture_output=True, text=True, timeout=2).stdout.strip()
    return out.split("=", 1)[1] if "=" in out else out


def decode_throttled(v):
    return {"throttled": f"0x{v:x}", "flags": [name for bit, name in THROTTLE_BITS if v & bit],
            "under_voltage_now": bool(v & 0x1), "under_voltage_ever": bool(v & 0x10000),
            "throttled_now": bool(v & 0x6), "throttled_ever": bool(v & 0x60000)}


def read_power():
    """Pi power snapshot (same facts as tools/pi/g5-power). available=False off the Pi."""
    exe = shutil.which("vcgencmd") or ("/usr/bin/vcgencmd" if os.path.exists("/usr/bin/vcgencmd") else None)
    if not exe:
        return {"t": "power", "available": False, "why": "vcgencmd not found (not on the Raspberry Pi)"}
    out = {"t": "power", "available": True}
    try:
        out.update(decode_throttled(int(_vcgencmd(exe, "get_throttled"), 16)))
        temp = _vcgencmd(exe, "measure_temp")
        out["temp_c"] = float(temp.split("'")[0])
        out["arm_mhz"] = int(_vcgencmd(exe, "measure_clock", "arm")) // 1_000_000
        out["core_v"] = float(_vcgencmd(exe, "measure_volts", "core").rstrip("V"))
    except (OSError, ValueError, subprocess.SubprocessError) as e:
        out["error"] = f"vcgencmd failed: {e}"
    try:
        for h in os.listdir("/sys/class/hwmon"):
            base = os.path.join("/sys/class/hwmon", h)
            with open(os.path.join(base, "name")) as f:
                if f.read().strip() == "rpi_volt":
                    with open(os.path.join(base, "in0_lcrit_alarm")) as f2:
                        out["lcrit_alarm"] = f2.read().strip() == "1"
    except OSError:
        pass
    return out


# ---- recorded runs (robotd recorder writes <run_dir>/<id>/meta.json + events.jsonl[.gz]) --------
def run_dir():
    return os.environ.get("G5_RUN_DIR", "/var/lib/g5/runs")


def run_path(run_id):
    """Folder of one run, or None (bad id, missing, or outside run_dir)."""
    if not RUN_ID_RE.match(run_id or ""):
        return None
    root = os.path.realpath(run_dir())
    p = os.path.realpath(os.path.join(root, run_id))
    if os.path.dirname(p) != root or not os.path.isdir(p):
        return None
    return p


def _open_text(path):
    return gzip.open(path, "rt", encoding="utf-8", errors="replace") if path.endswith(".gz") \
        else open(path, encoding="utf-8", errors="replace")


def event_files(p):
    names = sorted(n for n in os.listdir(p) if n.startswith("events") and (n.endswith(".jsonl") or n.endswith(".jsonl.gz")))
    return [os.path.join(p, n) for n in names]


def _is_telemetry(line):
    return '"telemetry"' in line[:200] or '"t":"tel"' in line[:40] or '"t": "tel"' in line[:40]


def run_events(p, max_lines=4000):
    """All non-telemetry lines + every Nth telemetry line so the total stays near max_lines."""
    files = event_files(p)
    n_tel = n_other = 0
    for fp in files:
        with _open_text(fp) as f:
            for line in f:
                if line.strip():
                    if _is_telemetry(line):
                        n_tel += 1
                    else:
                        n_other += 1
    every = max(1, math.ceil(n_tel / max(1, max_lines - min(n_other, max_lines // 2))))
    lines, i_tel = [], 0
    for fp in files:
        with _open_text(fp) as f:
            for line in f:
                if not line.strip():
                    continue
                if _is_telemetry(line):
                    i_tel += 1
                    if (i_tel - 1) % every:
                        continue
                elif len(lines) >= 2 * max_lines:
                    continue
                try:
                    v = json.loads(line)
                except ValueError:
                    continue
                if isinstance(v, dict):
                    lines.append(v)
    return {"t": "run_events", "total": n_tel + n_other, "telemetry": n_tel, "every": every,
            "kept": len(lines), "files": [os.path.basename(f) for f in files], "lines": lines}


# ---- calibration baseline ("changed since git") ------------------------------------------------
ARM_JOINTS = ("base", "shoulder", "elbow", "wrist", "wrist_roll", "gripper")  # robot.toml arm.joint_names
ARM_MODEL_MAX = 512 * 1024


def arm_model_paths():
    """$G5_ARM_MODEL, then config/ next to the panel (Pi: /opt/g5/config), then the repo's config/."""
    here = os.path.dirname(os.path.abspath(__file__))
    env = os.environ.get("G5_ARM_MODEL")
    return ([env] if env else []) + [os.path.join(os.path.dirname(here), "config", "arm_model.json"),
                                     os.path.join(os.path.dirname(os.path.dirname(here)), "config", "arm_model.json")]


def arm_model():
    """(http status, body bytes or error dict, path). The file is checked to be a JSON object."""
    tried = arm_model_paths()
    for p in tried:
        if not os.path.isfile(p):
            continue
        try:
            if os.path.getsize(p) > ARM_MODEL_MAX:
                return 500, {"t": "error", "msg": f"{p} is over {ARM_MODEL_MAX} bytes"}, p
            with open(p, "rb") as f:
                body = f.read()
            if not isinstance(json.loads(body), dict):
                return 500, {"t": "error", "msg": f"{p} is not a JSON object"}, p
            return 200, body, p
        except (OSError, ValueError) as e:
            return 500, {"t": "error", "msg": f"could not read {p}: {e}"}, p
    return 404, {"t": "error", "msg": "no arm_model.json (looked in " + ", ".join(tried) + ")"}, None


def loopback_client(addr):
    """True for 127.0.0.0/8, ::1 and ::ffff:127.x (the Pi itself). Tailscale/LAN clients are not."""
    try:
        ip = ipaddress.ip_address(addr)
    except ValueError:
        return False
    ip = getattr(ip, "ipv4_mapped", None) or ip
    return ip.is_loopback


def arm_sequences():
    """robot.toml [arm] grab_sequence / release_sequence / floor_release_sequence / stow_pose / wake_order for the
    Arm tab's grab preview and the Drive tab: the Pi's live copy (../config/robot.toml), else the repo's (robot_toml_paths)."""
    out = {"t": "arm_sequences", "grab_sequence": [], "release_sequence": [], "floor_release_sequence": [], "stow_pose": None,
           "wake_order": [], "dry_grab_sequence": [], "settle_ms": RELEASE_SETTLE_MS, "source": None}
    if tomllib is None:
        return out | {"why": "Python has no tomllib"}
    for p in robot_toml_paths():
        try:
            with open(p, "rb") as f:
                arm = tomllib.load(f).get("arm", {})
        except (OSError, ValueError):
            continue
        def val(k):
            x = arm.get(k)
            return x.get("value") if isinstance(x, dict) else x
        for k in ("grab_sequence", "release_sequence", "floor_release_sequence", "wake_order", "dry_grab_sequence"):
            x = val(k)
            out[k] = [str(n) for n in x] if isinstance(x, list) else []
        x = val("stow_pose")
        out["stow_pose"] = x if isinstance(x, str) else None
        x = val("settle_ms")
        if isinstance(x, int) and not isinstance(x, bool) and 0 <= x <= 10000:
            out["settle_ms"] = x
        out["source"] = p
        return out
    return out | {"why": "no robot.toml found"}


def arm_trial_event(v):
    """POST /arm_trial body (armtrial.py) -> the SSE event. Raises Rejected. Display only."""
    if not isinstance(v, dict):
        raise Rejected("body must be a JSON object")
    if v.get("t", "arm_trial") != "arm_trial":
        raise Rejected('t must be "arm_trial"')
    step = v.get("step")
    if step is not None and (isinstance(step, bool) or not isinstance(step, int) or not 0 <= step <= 999):
        raise Rejected("step must be an integer 0..999 or null")
    name = v.get("name", "")
    if not isinstance(name, str):
        raise Rejected("name must be text")
    say = v.get("say", "")
    if not isinstance(say, str):
        raise Rejected("say must be text")
    us = v.get("us_by_joint")
    if us is not None:
        if not isinstance(us, dict) or not us:
            raise Rejected("us_by_joint must be an object {joint: pulse} or null (limp)")
        for k in us:
            if k not in ARM_JOINTS:
                raise Rejected(f"unknown joint {k!r} (joints: {', '.join(ARM_JOINTS)})")
        us = {k: _pulse(x, f"us_by_joint.{k}") for k, x in us.items()}
    return {"t": "arm_trial", "step": step, "name": LABEL_RE.sub("", name)[:40], "say": say[:300],
            "us_by_joint": us, "duration_ms": _int(v, "duration_ms", 0, 65535, 0), "ts": round(time.time(), 3)}


# ---- arm teach (pose the arm by hand from the Arm tab, save positions) ------------------------
ARM_CH = 6  # PCA9685 channels 0..5: base, shoulder, elbow, wrist_roll, wrist, gripper
TEACH_DEG_PER_S = 30  # AVERAGE over the ramp; the firmware's eased ramp peaks at 1.5 x = 45 (max_deg_per_s 60)
US_PER_DEG = 11.111  # fallback when the model has no us_per_deg
TEACH_MIN_MS = 200
SERVOS_ON_BIT = 8  # telemetry status SERVOS_ON (protocol msg.rs status::SERVOS_ON = 1 << 3)
SERVOS_OFF_GRACE_S = 0.7  # servos-off telemetry this soon after an arm command is stale: ignored
DEFAULT_JOINT_CH = {"base": 0, "shoulder": 1, "elbow": 2, "wrist_roll": 3, "wrist": 4, "gripper": 5}
TEACH_NAME_RE = re.compile(r"^[A-Za-z0-9 _.,:;()+-]{1,40}$")
TEACH_TYPES = ("teach_joint", "teach_pose")
POWEROFF_FILE = os.environ.get("G5_POWEROFF_FILE", "/run/g5-panel/poweroff")
POWEROFF_DELAY_S = 1.0  # reply to the browser (and let STOP land) before the Pi starts going down
RUN_OVER = (None, "idle", "done", "failed", "stopped")
RELEASE_MATCH_US = 15  # Let go: the arm holds a bottle when every channel is within this of the carry pose
RELEASE_SETTLE_MS = 300  # robot.toml [arm] settle_ms default (wait after each pose's ramp)
RELEASE_WAIT_SCALE = 1.0  # tests shrink the waits between Let go steps
RELEASE_SLICE_S = 0.05  # Let go waits in slices this short so STOP / shutdown / a run start cut in fast
RELEASE_NOT_HOLDING = "Let go works after Pick up bottle (arm in the carry pose); the arm is not holding a bottle"
# /api {"t":"release","where":...}: where -> robot.toml [arm] key and the button's name in messages. Absent = "stand".
RELEASE_WHERE = {"stand": "release_sequence", "floor": "floor_release_sequence"}
RELEASE_LABEL = {"stand": "Let go", "floor": "Drop on floor"}


def release_not_holding(where="stand"):
    return RELEASE_NOT_HOLDING.replace("Let go", RELEASE_LABEL[where], 1)


class ArmState:
    """What the panel believes each arm channel is doing. Pure (no locks, no I/O): the Panel locks it.
    state[ch] "on" (powered, us = commanded target) | "limp" | "unknown"; last_us = last non-zero target;
    ramp[ch] = (from_us, to_us, t0 monotonic s, duration s) of the last command (the firmware eases in and out:
    smoothstep of the time fraction along the straight pulse line, esp32 config ARM_RAMP)."""

    def __init__(self, why="panel started: not known yet"):
        self.state = ["unknown"] * ARM_CH
        self.us = [0] * ARM_CH
        self.last_us = [None] * ARM_CH
        self.ramp = [None] * ARM_CH
        self.why = why

    def est_now(self, ch, now):
        """Estimated pulse of ch now (0 when not on)."""
        if self.state[ch] != "on":
            return 0
        r = self.ramp[ch]
        if not r:
            return self.us[ch]
        a, b, t0, dur = r
        if a == 0 or dur <= 0 or now >= t0 + dur:
            return b
        f = max(0.0, now - t0) / dur
        return a + (b - a) * f * f * (3.0 - 2.0 * f)

    def set_channels(self, targets, duration_ms, now, why):
        """targets {ch: us}: 0 -> limp; else on, ramping from where it is now (a channel that was not
        on jumps there: the firmware does that for a channel that was off)."""
        dur = max(0, duration_ms or 0) / 1000
        for ch, us in targets.items():
            if us:
                a = self.est_now(ch, now)
                self.state[ch], self.us[ch], self.last_us[ch] = "on", us, us
                self.ramp[ch] = (a, us, now, dur)
            else:
                self.state[ch], self.us[ch], self.ramp[ch] = "limp", 0, None
        self.why = why
        return True

    def set_all(self, state, why):
        self.state = [state] * ARM_CH
        self.us = [0] * ARM_CH
        self.ramp = [None] * ARM_CH
        self.why = why
        return True

    def apply_cmd(self, cmd, now, why=None):
        """A command robotd accepted (arm, servo ch 0..5, stop). Returns True if it touched the arm."""
        t = cmd.get("t")
        if t == "arm":
            return self.set_channels(dict(enumerate(cmd["us"][:ARM_CH])), cmd.get("duration_ms", 0), now,
                                     why or f"arm command ({cmd.get('duration_ms', 0)} ms)")
        if t == "servo" and 0 <= cmd.get("ch", -1) < ARM_CH:
            return self.set_channels({cmd["ch"]: cmd["us"]}, 0, now, why or f"servo ch {cmd['ch']} = {cmd['us']}")
        if t == "stop":
            return self.set_all("limp", why or "stop")
        return False

    def apply_grab(self, v, now):
        """robotd grab push: started -> unknown until the first step; step -> its pulses."""
        st = v.get("state")
        if st == "started":
            return self.set_all("unknown", "grab started")
        us = v.get("us")
        if st == "step" and isinstance(us, list) and len(us) >= ARM_CH and all(
                isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in us[:ARM_CH]):
            dur = v.get("duration_ms") if isinstance(v.get("duration_ms"), int) else 0
            return self.set_channels(dict(enumerate(us[:ARM_CH])), dur, now, f"grab step {v.get('pose') or ''}".strip())
        return False

    def min_duration_ms(self, target, rate_us_s, now):
        """Shortest move to target at rate_us_s for every powered channel, TEACH_MIN_MS..65535.
        Channels being woken (jump) or going limp do not count."""
        worst = 0.0
        for ch, us in enumerate(target):
            a = self.est_now(ch, now)
            if us and a:
                worst = max(worst, abs(us - a))
        return min(65535, max(TEACH_MIN_MS, int(round(worst / rate_us_s * 1000))))

    def event(self, now, wall):
        ends = [r[2] + r[3] for ch, r in enumerate(self.ramp) if r and self.state[ch] == "on"]
        end = max(ends, default=0.0)
        return {"t": "arm_state", "state": list(self.state), "us": list(self.us), "last_us": list(self.last_us),
                "moving_until": round(wall + end - now, 3) if end > now else None, "why": self.why,
                "ts": round(wall, 3)}


def arm_joints():
    """Joint facts by channel from the arm model: ({"by_ch": {ch: joint}, "names": [6], "us_per_deg": x,
    "path": p}, None) or (None, why)."""
    code, body, path = arm_model()
    if code != 200:
        return None, body.get("msg", "no arm model")
    m = json.loads(body)
    by_ch = {}
    for j in m.get("joints") or []:
        if isinstance(j, dict) and isinstance(j.get("ch"), int) and 0 <= j["ch"] < ARM_CH:
            by_ch[j["ch"]] = j
    bad = [ch for ch in range(ARM_CH) if ch not in by_ch or not all(
        isinstance(by_ch[ch].get(k), int) and not isinstance(by_ch[ch].get(k), bool) for k in ("min_us", "max_us"))]
    if bad:
        return None, f"{path}: no joint with integer min_us/max_us for ch {bad}"
    upd = m.get("us_per_deg")
    if isinstance(upd, bool) or not isinstance(upd, (int, float)) or not upd > 0:
        upd = US_PER_DEG
    return {"by_ch": by_ch, "names": [str(by_ch[ch].get("name", f"ch{ch}")) for ch in range(ARM_CH)],
            "us_per_deg": upd, "path": path}, None


def joint_names():
    """Joint name per channel (model, else the fixed wiring)."""
    model, _ = arm_joints()
    if model:
        return model["names"]
    inv = {ch: n for n, ch in DEFAULT_JOINT_CH.items()}
    return [inv[ch] for ch in range(ARM_CH)]


def _poses_by_name(m):
    """arm_model.json "poses" (a list of {name, us, duration_ms}, or an object) -> {name: pose}."""
    raw = m.get("poses")
    if isinstance(raw, dict):
        return raw
    return {p["name"]: p for p in raw or [] if isinstance(p, dict) and isinstance(p.get("name"), str)}


def _release_pose(poses, name, model):
    """(us by channel, duration_ms) of a model pose, every pulse inside the joint's min_us..max_us. Raises Rejected."""
    p = poses.get(name)
    if not isinstance(p, dict) or not isinstance(p.get("us"), dict):
        raise Rejected(f"arm_model.json has no pose {name!r}")
    out = []
    for ch in range(ARM_CH):
        j, jn = model["by_ch"][ch], model["names"][ch]
        x = p["us"].get(jn)
        if isinstance(x, bool) or not isinstance(x, int) or not j["min_us"] <= x <= j["max_us"]:
            raise Rejected(f"pose {name}: {jn} = {x!r} is outside {j['min_us']}..{j['max_us']}")
        out.append(x)
    d = p.get("duration_ms")
    if isinstance(d, bool) or not isinstance(d, int) or not 0 <= d <= 65535:
        raise Rejected(f"pose {name}: duration_ms must be 0..65535, got {d!r}")
    return out, d


def release_plans(where="stand"):
    """Let go steps for both grab kinds: ({False: plan, True: plan}, settle_ms, None) or (None, None, why).
    plan = {"carry": us by channel or None, "steps": [(name, us by channel, duration_ms)] or None, "why": text or None}.
    Real: grab_sequence[-1] + the sequence. Dry: dry_grab_sequence[-1] + the sequence with bottle_ -> dry_.
    where "stand" = [arm] release_sequence, "floor" = [arm] floor_release_sequence (never a fallback to the other)."""
    key = RELEASE_WHERE[where]
    model, why = arm_joints()
    if not model:
        return None, None, f"arm model not available: {why}"
    code, body, path = arm_model()
    m = json.loads(body)
    if not isinstance(m.get("plan"), dict):  # robotd refuses the grab too (g5-run config.rs plan_problem)
        return None, None, f"{path} has no armplan.py plan (no \"plan\"): run tools/arm/armplan.py --write"
    seqs = arm_sequences()
    rel = seqs[key]
    if not rel:
        return None, None, f"robot.toml [arm] {key} is missing or empty ({seqs.get('source') or seqs.get('why')})"
    poses, out = _poses_by_name(m), {}
    for dry, grab in ((False, seqs["grab_sequence"]), (True, seqs["dry_grab_sequence"])):
        plan = out[dry] = {"carry": None, "steps": None, "why": None}
        key = "dry_grab_sequence" if dry else "grab_sequence"
        try:
            if not grab:
                raise Rejected(f"robot.toml [arm] {key} is missing or empty")
            plan["carry"] = _release_pose(poses, grab[-1], model)[0]
            names = [n.replace("bottle_", "dry_", 1) if dry else n for n in rel]
            plan["steps"] = [(n, *_release_pose(poses, n, model)) for n in names]
        except Rejected as e:
            plan["why"] = str(e)
    return out, seqs["settle_ms"], None


def teach_path():
    return os.environ.get("G5_TEACH_FILE", "/var/lib/g5/arm-teach.jsonl")


def _teach_ok(v):
    us = v.get("us") if isinstance(v, dict) else None
    return (isinstance(v.get("id") if isinstance(v, dict) else None, str) and isinstance(us, list)
            and len(us) == ARM_CH and all(isinstance(x, int) and not isinstance(x, bool) for x in us))


def teach_read(path):
    """(positions oldest first, bad lines skipped). A missing file is empty. Raises OSError."""
    try:
        f = open(path, encoding="utf-8", errors="replace")
    except FileNotFoundError:
        return [], 0
    out, skipped = [], 0
    with f:
        for line in f:
            if not line.strip():
                continue
            try:
                v = json.loads(line)
            except ValueError:
                skipped += 1
                continue
            if _teach_ok(v):
                out.append(v)
            else:
                skipped += 1
    return out, skipped


def _teach_text(v, key, lo, hi, pattern=None):
    x = v.get(key, "")
    if not isinstance(x, str) or not lo <= len(x) <= hi or (pattern and not pattern.match(x)):
        extra = " of letters, digits, space and _.,:;()+-" if pattern else ""
        raise Rejected(f"{key} must be {lo}-{hi} characters{extra}")
    return x


def flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def params_baseline():
    """robot.toml as in git: $G5_PARAMS_BASELINE, the deployed git copy next to the panel
    (/opt/g5/config/robot.git.toml), git HEAD (repo checkout), or the repo working copy."""
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))
    texts = []
    env = os.environ.get("G5_PARAMS_BASELINE")
    if env:
        texts.append((env, None))
    texts.append((os.path.join(os.path.dirname(here), "config", "robot.git.toml"), None))
    if os.path.isdir(os.path.join(repo, ".git")):
        texts.append(("git HEAD:config/robot.toml", ["git", "-C", repo, "show", "HEAD:config/robot.toml"]))
    texts.append((os.path.join(repo, "config", "robot.toml"), None))
    if tomllib is None:
        return {"t": "params_baseline", "source": None, "values": {}, "why": "Python has no tomllib"}
    for src, cmd in texts:
        try:
            if cmd:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=3)
                if r.returncode:
                    continue
                text = r.stdout
            elif os.path.isfile(src):
                with open(src, encoding="utf-8") as f:
                    text = f.read()
            else:
                continue
            return {"t": "params_baseline", "source": src, "values": flatten(tomllib.loads(text))}
        except (OSError, ValueError, subprocess.SubprocessError) as e:
            return {"t": "params_baseline", "source": src, "values": {}, "why": f"could not read: {e}"}
    return {"t": "params_baseline", "source": None, "values": {}, "why": "no robot.toml baseline found"}


FALLBACK_PAGE = """<!doctype html><meta charset="utf-8"><title>G5 panel</title>
<body style="font:16px system-ui;background:#14171c;color:#e4e8ee;padding:20px">
<h1>G5 panel: page files missing</h1><p>web/ was not deployed next to g5panel.py.
Redeploy (<code>just pi-deploy</code>). STOP still works:</p>
<button style="font-size:28px;background:#d12b24;color:#fff;border:0;padding:12px 30px"
 onclick="fetch('/api',{method:'POST',headers:{'Content-Type':'application/json'},body:'{&quot;t&quot;:&quot;stop&quot;}'})">STOP</button>"""


def host_allowed(host, allow=None):
    """DNS-rebinding guard (audit M1): the Host (or Origin) name must be ours."""
    if not host:
        return False
    host = host.strip().lower()
    if host.startswith("["):
        name = host[1:host.find("]")] if "]" in host else host
    else:
        name = host.rsplit(":", 1)[0] if host.count(":") == 1 else host
    extra = [h.strip().lower() for h in os.environ.get("G5_PANEL_HOSTS", "").split(",") if h.strip()]
    if name in ("localhost", "g5-robot", *extra) or (name.startswith("g5-robot.") and name.endswith(".ts.net")):
        return True
    try:
        ip = ipaddress.ip_address(name)
    except ValueError:
        return False
    if ip.is_loopback or any(ip in n for n in TS_NETS):
        return True
    return allow is None or any(ip in n for n in allow)


class PanelServer(ThreadingHTTPServer):
    """Counts live connections so a flood can't starve STOP (audit M2)."""
    daemon_threads = True

    def __init__(self, *a, **kw):
        self.active = 0
        self._alock = threading.Lock()
        super().__init__(*a, **kw)

    def process_request(self, request, client_address):
        with self._alock:
            self.active += 1
        try:
            super().process_request(request, client_address)
        except Exception:
            with self._alock:
                self.active -= 1
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            with self._alock:
                self.active -= 1


def tailscale_ip():
    """This host's Tailscale IPv4 (route to 100.100.100.100 goes out tailscale0), or None."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("100.100.100.100", 53))  # UDP connect: no packet is sent
        ip = s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()
    return ip if ipaddress.ip_address(ip) in TS_NETS[0] else None


def parse_allow(spec):
    if spec.strip().lower() == "any":
        return None
    return [ipaddress.ip_network(x.strip(), strict=False) for x in spec.split(",") if x.strip()]


def make_handler(panel, allow):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "g5-panel"

        timeout = CONN_TIMEOUT_S  # idle or slow connections are dropped (M2)

        def log_message(self, fmt, *args):  # quiet: motors arrive at 10 Hz
            pass

        def setup(self):
            super().setup()
            self.limited = getattr(self.server, "active", 0) > MAX_CONNS

        def _host_ok(self):
            return host_allowed(self.headers.get("Host"), allow)

        def _allowed(self):
            if allow is None:
                return True
            try:
                ip = ipaddress.ip_address(self.client_address[0])
            except ValueError:
                return False
            if getattr(ip, "ipv4_mapped", None):
                ip = ip.ipv4_mapped
            return any(ip in n for n in allow)

        def _send(self, code, body, ctype="application/json", extra=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            elif isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self._allowed():
                return self._send(403, {"t": "error", "msg": "client address not allowed (G5_PANEL_ALLOW)"})
            if not self._host_ok():
                return self._send(403, {"t": "error", "msg": "Host header not allowed (use http://g5-robot:8090)"})
            if self.limited:
                return self._send(503, {"t": "error", "msg": "panel busy (too many connections): only STOP is served"})
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in ("/", "/index.html"):
                return self._static("index.html")
            if u.path == "/events":
                return self._events(q.get("client", [""])[0][:64])
            if u.path == "/health":
                return self._send(200, {"ok": True, "robotd": panel.robotd_up, "driver": panel.tag(panel.driver),
                                        "robotd_api": panel.api_version})
            if u.path == "/ping":
                return self._send(200, {"t": "pong", "ts": time.time()})
            if u.path == "/power":
                return self._send(200, panel.power())
            if u.path == "/params/baseline":
                return self._send(200, params_baseline())
            if u.path == "/arm_sequences":
                return self._send(200, arm_sequences())
            if u.path == "/arm_teach":
                return self._send(*panel.teach_list())
            if u.path == "/arm_model.json":
                code, body, path = arm_model()
                if code != 200:
                    return self._send(code, body)
                # the Arm tab polls this every few s (the model is re-solved often): 304 when unchanged
                etag = '"' + hashlib.sha1(body).hexdigest()[:16] + '"'
                extra = {"X-G5-Arm-Model": path, "ETag": etag}
                if self.headers.get("If-None-Match") == etag:
                    return self._send(304, b"", extra=extra)
                return self._send(200, body, extra=extra)
            if u.path in ("/camera/stream.mjpg", "/camera/snapshot.jpg"):
                return self._camera(u.path.split("/")[-1])
            m = re.fullmatch(r"/runs/([^/]+)\.tar\.gz", u.path)
            if m:
                return self._run_tar(m.group(1))
            m = re.fullmatch(r"/runs/([^/]+)/(meta|events)", u.path)
            if m:
                return self._run_json(m.group(1), m.group(2), q)
            name = u.path.lstrip("/")
            if "/" not in name and os.path.splitext(name)[1] in WEB_TYPES and not name.startswith("test_"):
                return self._static(name)
            self._send(404, {"t": "error", "msg": "not found"})

        def _static(self, name):
            path = os.path.join(WEB_DIR, name)
            try:
                with open(path, "rb") as f:
                    body = f.read()
            except OSError:
                if name == "index.html":
                    return self._send(200, FALLBACK_PAGE, "text/html; charset=utf-8")
                return self._send(404, {"t": "error", "msg": "not found"})
            self._send(200, body, WEB_TYPES[os.path.splitext(name)[1]])

        def _run_json(self, run_id, what, q):
            p = run_path(run_id)
            if not p:
                return self._send(404, {"t": "error", "msg": f"no run {run_id!r} in {run_dir()}"})
            try:
                if what == "meta":
                    with open(os.path.join(p, "meta.json"), encoding="utf-8") as f:
                        return self._send(200, {"t": "run_meta", "id": run_id, "meta": json.load(f)})
                try:
                    mx = max(100, min(20000, int(q.get("max", ["4000"])[0])))
                except ValueError:
                    mx = 4000
                return self._send(200, run_events(p, mx) | {"id": run_id})
            except (OSError, ValueError) as e:
                return self._send(500, {"t": "error", "msg": f"could not read run {run_id}: {e}"})

        def _run_tar(self, run_id):
            p = run_path(run_id)
            if not p:
                return self._send(404, {"t": "error", "msg": f"no run {run_id!r} in {run_dir()}"})
            self.send_response(200)
            self.send_header("Content-Type", "application/gzip")
            self.send_header("Content-Disposition", f'attachment; filename="g5-run-{run_id}.tar.gz"')
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            try:
                with tarfile.open(fileobj=self.wfile, mode="w|gz") as tf:
                    tf.add(p, arcname=run_id)
            except OSError:
                pass

        def _camera(self, what):
            """Proxy g5-vision's MJPEG/snapshot. The camera runs only while this stream is open."""
            if what == "stream.mjpg" and panel.camera_streams >= MAX_CAMERA:
                return self._send(503, {"t": "error", "msg": f"camera already open in {MAX_CAMERA} views: close one"})
            base = urlparse(os.environ.get("G5_VISION_HTTP", "http://127.0.0.1:8091"))
            conn = http.client.HTTPConnection(base.hostname, base.port or 80, timeout=10)
            try:
                conn.request("GET", "/" + what)
                r = conn.getresponse()
            except OSError as e:
                conn.close()
                return self._send(503, {"t": "error", "msg": f"camera service not reachable at {base.geturl()} "
                                        f"({e}). Start it: just pi-vision on"})
            if r.status != 200:
                body = r.read(4096)
                conn.close()
                return self._send(502, {"t": "error", "msg": f"camera service said {r.status}: "
                                        f"{body.decode('utf-8', 'replace')[:200]}"})
            self.send_response(200)
            self.send_header("Content-Type", r.getheader("Content-Type", "application/octet-stream"))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            panel.camera_streams += what == "stream.mjpg"
            try:
                while not panel.stop_evt.is_set():
                    chunk = r.read1(65536)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    self.wfile.flush()
            except OSError:
                pass  # browser closed the view (or vision stopped): drop upstream so the camera turns off
            finally:
                panel.camera_streams -= what == "stream.mjpg"
                conn.close()

        def do_POST(self):
            if not self._allowed():
                return self._send(403, {"t": "error", "msg": "client address not allowed (G5_PANEL_ALLOW)"})
            if not self._host_ok():
                return self._send(403, {"t": "error", "msg": "Host header not allowed (use http://g5-robot:8090)"})
            origin = self.headers.get("Origin")
            if origin and (urlparse(origin).netloc != self.headers.get("Host", "")
                           or not host_allowed(urlparse(origin).netloc, allow)):
                return self._send(403, {"t": "error", "msg": "cross-origin request refused"})
            u = urlparse(self.path)
            client = (self.headers.get("X-G5-Client") or "")[:64]
            if u.path == "/api/stop":  # no body needed: the cheapest possible STOP
                self.rfile.read(min(4096, int(self.headers.get("Content-Length") or 0)))
                code, reply = panel.handle_stop(client)
                return self._send(code, reply)
            if self.limited:
                return self._send(503, {"t": "error", "msg": "panel busy (too many connections): only POST /api/stop is served"})
            if "application/json" not in self.headers.get("Content-Type", ""):
                return self._send(415, {"t": "error", "msg": "Content-Type must be application/json"})
            n = int(self.headers.get("Content-Length") or 0)
            if n > 4096:
                return self._send(413, {"t": "error", "msg": "body too large"})
            try:
                body = json.loads(self.rfile.read(n) or b"null")
            except ValueError:
                return self._send(400, {"t": "error", "msg": "bad JSON"})
            if u.path == "/api":
                code, reply = panel.handle_api(body, client)
                return self._send(code, reply)
            if u.path == "/arm_trial":
                return self._arm_trial(body)
            if u.path == "/arm_teach":
                return self._send(*panel.teach_save(body, client))
            if u.path == "/arm_teach/delete":
                return self._send(*panel.teach_delete(body, client))
            if u.path == "/api/claim":
                ok = panel.claim(client)
                return self._send(200 if ok else 409, panel.panel_state(client) | {"driving": ok})
            self._send(404, {"t": "error", "msg": "not found"})

        def _arm_trial(self, body):
            """armtrial.py on the Pi says which step it just sent. Loopback only, never from a page
            (no Origin header), never forwarded to robotd: the pages only draw it."""
            if not loopback_client(self.client_address[0]):
                return self._send(403, {"t": "error", "msg": "arm_trial is loopback only (run armtrial.py on the Pi)"})
            if self.headers.get("Origin"):
                return self._send(403, {"t": "error", "msg": "arm_trial is for scripts, not web pages"})
            try:
                ev = arm_trial_event(body)
            except Rejected as e:
                return self._send(400, {"t": "error", "msg": str(e)})
            panel.broadcast(ev)
            panel.arm_trial_update(ev)
            return self._send(200, {"t": "ok", "pages": len(panel.clients)})

        def _events(self, client):
            if len(panel.clients) >= MAX_STREAMS:
                return self._send(503, {"t": "error", "msg": f"too many panel pages open (max {MAX_STREAMS} browsers)"})
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.close_connection = True
            sid, q, backlog = panel.add_stream(client)
            try:
                self.wfile.write(b"retry: 1000\n\n")
                for data in [json.dumps(panel.panel_state(client))] + backlog + [json.dumps(panel.arm_event())]:
                    self.wfile.write(b"data: " + data.encode() + b"\n\n")
                self.wfile.flush()
                while not panel.stop_evt.is_set():
                    try:
                        data = q.get(timeout=1)  # keepalive: a closed page is noticed within ~1 s
                        self.wfile.write(b"data: " + data.encode() + b"\n\n")
                    except queue.Empty:
                        self.wfile.write(b": ka\n\n")
                    self.wfile.flush()
            except OSError:
                pass
            finally:
                panel.remove_stream(sid)

    return H


def serve(sock_path, bind="127.0.0.1", port=8090, allow=DEFAULT_ALLOW):
    """Start the panel; returns (http server, panel). Caller runs server.serve_forever().
    bind "auto" = 127.0.0.1 now + the Tailscale address as soon as it exists (see bind_tailscale)."""
    panel = Panel(sock_path)
    panel.handler = make_handler(panel, parse_allow(allow))
    srv = PanelServer(("127.0.0.1" if bind == "auto" else bind, port), panel.handler)
    panel.start()
    return srv, panel


def bind_tailscale(panel, port):
    """Background: wait for the Tailscale IP (tailscaled may start after us), then serve there too."""
    while not panel.stop_evt.is_set():
        ip = tailscale_ip()
        if ip:
            try:
                srv = PanelServer((ip, port), panel.handler)
            except OSError as e:
                print(f"g5-panel: cannot bind {ip}:{port}: {e}", flush=True)
            else:
                print(f"g5-panel also on http://{ip}:{port} (Tailscale)", flush=True)
                threading.Thread(target=srv.serve_forever, daemon=True, name="tailscale-http").start()
                return
        panel.stop_evt.wait(5)


def main(argv=None):
    p = argparse.ArgumentParser(prog="g5panel", description=__doc__.split("\n\n")[0])
    p.add_argument("--sock", default=os.environ.get("G5_API_SOCK", "/run/robotd/api.sock"))
    p.add_argument("--bind", default=os.environ.get("G5_PANEL_BIND", "auto"),
                   help="auto (default) = 127.0.0.1 + this host's Tailscale IP only (never campus Wi-Fi); or one address")
    p.add_argument("--port", type=int, default=int(os.environ.get("G5_PANEL_PORT", "8090")))
    p.add_argument("--allow", default=os.environ.get("G5_PANEL_ALLOW", DEFAULT_ALLOW))
    p.add_argument("--max-speed-pct", type=int, default=None, help="speed cap in %% (default: robot.toml [panel] max_speed_pct, else 100)")
    a = p.parse_args(argv)
    pct, src = (a.max_speed_pct, "--max-speed-pct") if a.max_speed_pct else load_max_pct()
    pct = configure_caps(pct)
    global CAP_SOURCE
    CAP_SOURCE = src
    print(f"g5-panel speed cap {pct} % ({src})", flush=True)
    srv, panel = serve(a.sock, a.bind, a.port, a.allow)
    if a.bind == "auto":
        threading.Thread(target=bind_tailscale, args=(panel, srv.server_address[1]), daemon=True).start()
    print(f"g5-panel on http://{a.bind}:{srv.server_address[1]}  robotd={a.sock}  allow={a.allow}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if panel.motors_active:
            panel.send_stop("panel exiting")
        panel.stop_evt.set()
    return 0


if __name__ == "__main__":
    sys.exit(main())
