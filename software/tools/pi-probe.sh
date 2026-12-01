#!/usr/bin/env bash
# Run a pin probe on the robot (probe firmware, (design notes) and print the result lines.
# usage: tools/pi-probe.sh levels | lowtest | i2c [--all] | mux --sda N --scl N | watch [--ms N] [--pull-up] | motor GPIO [--duty P] [--ms N] | listen
# Uses the deployed /opt/g5/bin/g5-probe if present, else copies tools/pi/g5-probe over first.
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
[ $# -gt 0 ] || { sed -n '3p' "$0"; exit 2; }
remote="$G5_PREFIX/bin/g5-probe"
if ! g5_ssh test -x "$remote"; then
  scp -q "${G5_SSH_OPTS[@]}" "$G5_ROOT/tools/pi/g5-probe" "$G5_HOST:/tmp/g5-probe"
  remote=/tmp/g5-probe
fi
exec ssh "${G5_SSH_OPTS[@]}" "$G5_HOST" "$(printf '%q ' python3 "$remote" "$@")"
