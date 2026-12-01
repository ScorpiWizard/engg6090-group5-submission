"""Panel on a fake robotd for browser smoke tests and screenshots (never the real robot).

usage: python3 pi/panel/smoke/serve_fake.py <pi/panel dir> <port> <stat.json> [telemetry]
  telemetry (or env G5_FAKE_TELEMETRY=1): the fake robotd pushes telemetry at 5 Hz whose status has
  SERVOS_ON (8) set after an arm/servo command with any non-zero pulse and cleared by stop, like the ESP32.
  Saved arm positions go to $G5_TEACH_FILE (default $TMPDIR/g5fw-arm-teach.jsonl).
"""
import sys, os, time, threading, json
sys.path.insert(0, sys.argv[1])
os.environ.setdefault("G5_TEACH_FILE", os.path.join(os.environ.get("TMPDIR", "/tmp"), "g5fw-arm-teach.jsonl"))
import test_g5panel as T, g5panel
sock = os.path.join(os.environ.get("TMPDIR", "/tmp"), "g5fw-%d.sock" % os.getpid())
if os.path.exists(sock):
    os.unlink(sock)
fake = T.FakeRobotd(sock)
srv, panel = g5panel.serve(sock, "127.0.0.1", int(sys.argv[2]))
def rep():
    while True:
        with open(sys.argv[3], "w") as f:
            json.dump({"streams": len(panel.clients), "driver": panel.driver, "stops": len(fake.got("stop")), "runstops": len([1 for _, o in fake.got("run") if o.get("cmd") == "stop"])}, f)
        time.sleep(0.2)
threading.Thread(target=rep, daemon=True).start()

def servos_on():
    """ESP32 SERVOS_ON as the last arm/servo/stop command left it."""
    with fake.lock:
        cmds = list(fake.received)
    for _, v in reversed(cmds):
        if v.get("t") == "stop":
            return False
        if v.get("t") == "arm" and any(v.get("us") or []):
            return True
        if v.get("t") == "servo" and v.get("us"):
            return True
    return False

def telemetry():
    while True:
        fake.push({"t": "telemetry", "data": {"enc": [0, 0], "motors": [0, 0], "tof_mm": [None, None, None],
                                              "colour": None, "battery_mv": None, "status": 1 | (8 if servos_on() else 0)}})
        time.sleep(0.2)
if sys.argv[4:5] == ["telemetry"] or os.environ.get("G5_FAKE_TELEMETRY") == "1":
    threading.Thread(target=telemetry, daemon=True).start()
print("up", "teach file:", os.environ["G5_TEACH_FILE"], flush=True)
srv.serve_forever()
