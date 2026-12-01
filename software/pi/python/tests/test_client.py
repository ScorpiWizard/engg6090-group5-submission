import json
import subprocess
import sys

import pytest

from conftest import FakeRobotd, wait_for
from g5vision.client import MAX_LINE, RobotdClient, StdoutSink, decode_line, encode_line


@pytest.fixture
def client(sock_path):
    c = RobotdClient(sock_path, backoff_min=0.02, backoff_max=0.1)
    yield c
    c.close()


def test_hello_first_then_light_fields(robotd, client):
    client.start()
    assert client.wait_connected(2)
    assert client.send_light("red", 0.93)
    assert client.send_bottle(True, 0.41, 0.62, 0.18, 0.35, 0.88)
    assert client.send_hb()
    assert wait_for(lambda: len(robotd.lines) >= 4)
    hello, light, bottle, hb = robotd.lines[:4]
    assert {k: hello[k] for k in ("t", "v", "name")} == {"t": "hello", "v": 1, "name": "vision"}
    assert light["t"] == "light" and light["state"] == "red" and light["conf"] == 0.93
    assert isinstance(light["seq"], int) and isinstance(light["ts"], float)
    assert bottle["t"] == "bottle" and bottle["found"] is True and bottle["cx"] == 0.41
    assert hb["t"] == "hb" and light["seq"] < bottle["seq"] < hb["seq"]


def test_no_server_never_raises(client):
    client.start()
    assert not client.wait_connected(0.2)
    assert client.send_light("green", 0.5) is False
    assert client.send_hb() is False


def test_reconnect_after_server_restart(sock_path, client):
    srv = FakeRobotd(sock_path).start()
    client.start()
    assert client.wait_connected(2)
    srv.stop()
    assert wait_for(lambda: not client.connected)
    client.send_light("red", 0.9)  # dropped, must not raise
    srv2 = FakeRobotd(sock_path).start()
    try:
        assert wait_for(lambda: client.connected and srv2.of_type("hello"))
        assert srv2.lines[0]["t"] == "hello"  # hello is first on the new link too
        assert client.send_light("green", 0.8)
        assert wait_for(lambda: srv2.of_type("light"))
        assert client.connects == 2
    finally:
        srv2.stop()


def test_rx_mode_status_unknown_and_junk(sock_path, client):
    got = []
    srv = FakeRobotd(sock_path, greet=[
        {"t": "hello_ack", "v": 1, "robotd": "0.1.0"},
        {"t": "future_thing", "x": 1},
        {"t": "mode", "mode": "warp_speed"},
    ]).start()
    client.on_message = got.append
    try:
        client.start()
        assert wait_for(lambda: len(got) >= 1)
        conn = srv.conns[0]
        srv.push(conn, b"not json\n[1,2]\n")
        srv.push(conn, b'{"t":"error","msg":"' + b"x" * (MAX_LINE + 10) + b'"}\n')  # over the cap
        srv.push(conn, {"t": "status", "link": "up", "proto_ok": True, "esp_fw": None,
                        "rx_frames": 1, "tx_frames": 2, "bad_frames": 0, "clients": 1, "extra": 5})
        srv.push(conn, {"t": "mode", "mode": "idle"})
        assert wait_for(lambda: client.mode == "idle")
        assert [m["t"] for m in got] == ["hello_ack", "status", "mode"]
        assert client.status["link"] == "up" and client.hello_ack["robotd"] == "0.1.0"
        assert [m["t"] for m in client.poll()] == ["hello_ack", "status", "mode"]
        assert client.request_status()
        assert wait_for(lambda: srv.of_type("status"))
    finally:
        srv.stop()


def test_line_cap_and_codec():
    assert encode_line({"t": "hb"}) == b'{"t":"hb"}\n'
    with pytest.raises(ValueError):
        encode_line({"t": "x", "pad": "y" * MAX_LINE})
    assert decode_line(b'{"t":"mode","mode":"idle"}') == {"t": "mode", "mode": "idle"}
    assert decode_line(b'{"mode":"idle"}') is None
    assert decode_line(b"\xff") is None


def test_stdout_sink_seq(capsys):
    s = StdoutSink()
    s.send_light("none", 0.0)
    s.send_hb()
    a, b = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert (a["t"], b["t"], b["seq"] - a["seq"]) == ("light", "hb", 1)


def test_client_module_is_stdlib_only():
    code = ("import sys; import g5vision.client; "
            "bad = {'numpy', 'cv2'} & set(sys.modules); assert not bad, bad")
    subprocess.run([sys.executable, "-c", code], check=True)
