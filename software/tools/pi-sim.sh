#!/usr/bin/env bash
# Run robotd + vision together on the Mac (no Pi, no ESP32, no camera) and check they talk.
# robotd waits for a serial port that does not exist; vision sends a synthetic red lamp.
# usage: tools/pi-sim.sh [SECONDS]   (default 4). Exit 0 = robotd saw a fresh red light from vision.
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
secs="${1:-4}"
dir="${TMPDIR:-/tmp}/g5-sim"
mkdir -p "$dir"
sock="$dir/api.sock"
(cd "$G5_RUST" && cargo build -q -p robotd)
[ -x "$G5_PYTHON/.venv/bin/python" ] || (cd "$G5_PYTHON" && uv sync -q)
py="$G5_PYTHON/.venv/bin/python"

G5_RUN_DIR="$dir/runs" "$G5_RUST/target/debug/robotd" --port "$dir/no-esp32" --api-sock "$sock" >"$dir/robotd.log" 2>&1 &
rpid=$!
trap 'kill "$rpid" "${vpid:-}" 2>/dev/null || true; wait 2>/dev/null || true' EXIT
for _ in $(seq 50); do [ -S "$sock" ] && break; sleep 0.1; done
[ -S "$sock" ] || { cat "$dir/robotd.log"; g5_die "robotd did not create $sock"; }
# Vision is off until someone asks robotd (as just pi-vision on does on the Pi).
"$py" -c 'import socket,sys; s=socket.socket(socket.AF_UNIX); s.connect(sys.argv[1]); s.sendall(b"{\"t\":\"vision\",\"on\":true}\n"); s.recv(256)' "$sock"
"$py" -m g5vision --source synthetic:red --sock "$sock" --fps 10 >"$dir/vision.log" 2>&1 &
vpid=$!
sleep "$secs"
status="$("$py" - "$sock" <<'PY'
import json, socket, sys
s = socket.socket(socket.AF_UNIX); s.connect(sys.argv[1]); s.settimeout(2)
s.sendall(b'{"t":"status"}\n')
buf = b""
while b"\n" not in buf:
    buf += s.recv(4096)
print(buf.split(b"\n")[0].decode())
PY
)"
echo "status: $status"
probe_out="$(G5_API_SOCK="$sock" python3 "$G5_ROOT/tools/pi/g5-probe" levels 2>&1 || true)"
echo "probe (no ESP32): $probe_out"
grep -q "link down" <<<"$probe_out" || g5_die "g5-probe should report link down: $probe_out"
echo "--- robotd log (last 5)"; tail -5 "$dir/robotd.log"
echo "--- vision log (last 5)"; tail -5 "$dir/vision.log"
"$py" -c 'import json,sys; s=json.loads(sys.argv[1]); l=s["light"] or {}; ok=l.get("state")=="red" and not l.get("stale") and not s["vision_lost"] and s["link"]=="down" and s.get("vision_on") is True; print("SIM OK" if ok else "SIM FAIL"); sys.exit(0 if ok else 1)' "$status"
