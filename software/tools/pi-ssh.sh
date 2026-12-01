#!/usr/bin/env bash
# ssh into the Pi (shared connection). usage: tools/pi-ssh.sh [command...]
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
exec ssh "${G5_SSH_OPTS[@]}" "$G5_HOST" "$@"
