# shellcheck shell=bash
# shellcheck disable=SC2034  # variables are used by the scripts that source this file
# Sourced by the tools/*.sh scripts. One place for the Pi's address and install prefix.
#   G5_HOST    ssh target            (default robot@g5-robot, Tailscale MagicDNS)
#   G5_PREFIX  install dir on the Pi (default /opt/g5)
#   G5_MAX_GLIBC  newest glibc symbol the Pi binary may need (default 2.36 = Bookworm; Trixie has 2.41)
G5_HOST="${G5_HOST:-robot@g5-robot}"
G5_PREFIX="${G5_PREFIX:-/opt/g5}"
G5_MAX_GLIBC="${G5_MAX_GLIBC:-2.36}"
G5_TARGET=aarch64-unknown-linux-gnu
G5_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
G5_RUST="$G5_ROOT/pi/rust"
G5_PYTHON="$G5_ROOT/pi/python"
G5_BIN="$G5_RUST/target/$G5_TARGET/release"
# Reuse one ssh connection for a whole deploy (ControlMaster): much faster over Tailscale.
G5_SSH_OPTS=(-o ControlMaster=auto -o "ControlPath=/tmp/g5-ssh-%C" -o ControlPersist=60 -o ConnectTimeout=10)
export PATH="$HOME/.cargo/bin:$PATH"

# shellcheck disable=SC2029  # callers pass remote command strings on purpose
g5_ssh() { ssh "${G5_SSH_OPTS[@]}" "$G5_HOST" "$@"; }
# Path of a Pi-side tool from tools/pi/: the deployed copy, else copy it to /tmp first.
g5_remote_tool() {
  local name="$1" remote="$G5_PREFIX/bin/$1"
  if ! g5_ssh test -x "$remote"; then
    scp -q "${G5_SSH_OPTS[@]}" "$G5_ROOT/tools/pi/$name" "$G5_HOST:/tmp/$name"
    remote="/tmp/$name"
  fi
  printf '%s\n' "$remote"
}
g5_say() { printf '\033[1m==> %s\033[0m\n' "$*" >&2; }
g5_die() { printf 'error: %s\n' "$*" >&2; exit 1; }
