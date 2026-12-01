#!/usr/bin/env bash
# power-cuts.sh (Mac): apply/revert/show the free Pi power cuts (HDMI off, Ethernet off when no
# cable at boot). Copies pi/g5-power-cuts + files/power-cuts/ to the Pi's /tmp and runs it with
# sudo -n. Never reboots the Pi; prints "reboot needed" when one is.
#   pi/bringup/power-cuts.sh apply|revert|status [--dry-run]
#   pi/bringup/power-cuts.sh status --local DIR   (run against a fake root DIR on this Mac; tests)
# Pi address: G5_HOST / G5_SSH_OPTS from tools/g5-env.sh.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
usage() { echo "usage: $(basename "$0") apply|revert|status [--dry-run] [--local DIR]"; }
CMD="" LOCAL="" ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    apply|revert|status) CMD="$1" ;;
    --dry-run) ARGS+=(--dry-run) ;;
    --local) [ $# -ge 2 ] || { usage >&2; exit 2; }; LOCAL="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done
[ -n "$CMD" ] || { usage >&2; exit 2; }

if [ -n "$LOCAL" ]; then
  exec bash "$HERE/pi/g5-power-cuts" "$CMD" --root "$LOCAL" "${ARGS[@]+"${ARGS[@]}"}"
fi

# shellcheck source=SCRIPTDIR/../../tools/g5-env.sh
. "$HERE/../../tools/g5-env.sh"
D=/tmp/g5-power-cuts
g5_say "copy power-cuts kit to $G5_HOST:$D"
g5_ssh "rm -rf $D && mkdir -p $D/pi $D/files"
scp -q "${G5_SSH_OPTS[@]}" "$HERE/pi/g5-power-cuts" "$G5_HOST:$D/pi/"
scp -q -r "${G5_SSH_OPTS[@]}" "$HERE/files/power-cuts" "$G5_HOST:$D/files/"
g5_say "g5-power-cuts $CMD ${ARGS[*]-}"
# shellcheck disable=SC2029  # the remote command is built here on purpose
g5_ssh "sudo -n bash $D/pi/g5-power-cuts $CMD ${ARGS[*]-}"
