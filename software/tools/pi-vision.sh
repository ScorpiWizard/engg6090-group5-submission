#!/usr/bin/env bash
# Camera / vision service on demand (power budget). usage: tools/pi-vision.sh on | off | status
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
case "${1:-status}" in on|off|status) ;; *) echo "usage: pi-vision.sh on | off | status" >&2; exit 2 ;; esac
tool="$(g5_remote_tool g5-vision-ctl)"
exec ssh "${G5_SSH_OPTS[@]}" "$G5_HOST" "$(printf '%q ' bash "$tool" "${1:-status}")"
