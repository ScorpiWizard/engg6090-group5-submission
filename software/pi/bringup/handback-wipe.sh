#!/usr/bin/env bash
# handback-wipe.sh: run the hand-back privacy wipe on the robot's Pi from the Mac.
# Usage: handback-wipe.sh [--host robot@<robot-ip>] [wipe options...]
#   Wipe options go to pi/g5-handback-wipe: --apply --keep-data --handover-key FILE
#   --kit-tested --detach. Without --apply it is a dry run (prints the plan, changes nothing).
#   Default host: G5_HOST from tools/g5-env.sh.
# Copies pi/g5-handback-wipe, pi/g5-ta-kit, pi/g5-ts-join, files/systemd/g5-*.service and
# ta-kit/ to a temp dir on the Pi (same layout), then runs: sudo bash <dir>/pi/g5-handback-wipe ...
# A --handover-key FILE on the Mac is copied too and its path rewritten.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SW="$(cd "$HERE/../.." && pwd)"
# shellcheck source=/dev/null
. "$SW/tools/g5-env.sh"
HOST="${G5_HOST}"
OPTS=(); APPLY=0; DETACH=0; HKEY=""
while [ $# -gt 0 ]; do
  case "$1" in
    --host) [ $# -ge 2 ] || { echo "--host needs a value" >&2; exit 2; }; HOST="$2"; shift ;;
    --handover-key) [ $# -ge 2 ] || { echo "--handover-key needs a file" >&2; exit 2; }
      [ -f "$2" ] || { echo "no such file: $2" >&2; exit 2; }; HKEY="$2"; shift ;;
    --apply) APPLY=1; OPTS+=("$1") ;;
    --detach) DETACH=1; OPTS+=("$1") ;;
    -h|--help) sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) OPTS+=("$1") ;;
  esac
  shift
done

if [ "$APPLY" = 1 ]; then
  echo "Reminder: --apply deletes the run recordings on the Pi (unless --keep-data)."
  echo "Pull them first:  scp -r robot@<robot-ip>:/var/lib/g5/runs ./runs"
  [ "$DETACH" = 1 ] || echo "Note: over SSH the wipe refuses without --detach (it cuts the network)."
  read -r -p "Type yes to continue: " ok
  [ "$ok" = yes ] || { echo "stopped"; exit 1; }
fi

STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/pi" "$STAGE/files/systemd"
cp "$HERE/pi/g5-handback-wipe" "$HERE/pi/g5-ta-kit" "$HERE/pi/g5-ts-join" "$STAGE/pi/"
cp "$HERE"/files/systemd/g5-*.service "$STAGE/files/systemd/"
cp -R "$HERE/ta-kit" "$STAGE/ta-kit"
if [ -n "$HKEY" ]; then cp "$HKEY" "$STAGE/handover.pub"; fi

RDIR="$(ssh "$HOST" 'mktemp -d /tmp/g5-handback.XXXXXX')"
[ -n "$RDIR" ] || { echo "could not make a temp dir on $HOST" >&2; exit 1; }
scp -q -r "$STAGE/pi" "$STAGE/files" "$STAGE/ta-kit" "$HOST:$RDIR/"
if [ -n "$HKEY" ]; then
  scp -q "$STAGE/handover.pub" "$HOST:$RDIR/handover.pub"
  OPTS+=(--handover-key "$RDIR/handover.pub")
fi
CMD="sudo bash $(printf '%q' "$RDIR/pi/g5-handback-wipe")"
for a in "${OPTS[@]+"${OPTS[@]}"}"; do CMD+=" $(printf '%q' "$a")"; done
rc=0; ssh -t "$HOST" "$CMD" || rc=$?
echo "wipe exit $rc (0 clean, 1 leftovers or failures, 2 bad usage, 3 refused)"
exit "$rc"
