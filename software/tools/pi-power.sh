#!/usr/bin/env bash
# Power snapshot of the Pi: in0_lcrit_alarm, get_throttled (decoded), ARM clock, temp, top CPU.
# usage: tools/pi-power.sh [--watch N]
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
tool="$(g5_remote_tool g5-power)"
exec ssh "${G5_SSH_OPTS[@]}" "$G5_HOST" "$(printf '%q ' bash "$tool" "$@")"
