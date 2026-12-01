#!/usr/bin/env bash
# Follow robotd + vision logs on the Pi. usage: tools/pi-logs.sh [journalctl args]
#   tools/pi-logs.sh                 both services, follow
#   tools/pi-logs.sh -u robotd       add a unit filter (replaces the default pair)
#   tools/pi-logs.sh --since -10min --no-pager   one-off look back
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
units=(-u robotd -u g5-vision)
for a in "$@"; do case "$a" in -u|--unit|-u*|--unit=*) units=() ;; esac; done
follow=(-f)
for a in "$@"; do case "$a" in --since*|--until*|--no-pager|-b*) follow=() ;; esac; done
exec ssh -t "${G5_SSH_OPTS[@]}" "$G5_HOST" journalctl -n 100 -o short-precise "${follow[@]}" "${units[@]}" "$@"
