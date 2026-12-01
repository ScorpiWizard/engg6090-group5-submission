#!/usr/bin/env bash
# Check that a binary is an aarch64 Linux ELF whose glibc needs are met by the Pi OS.
# usage: tools/check-elf.sh BINARY [MAX_GLIBC]
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
bin="${1:?usage: check-elf.sh BINARY [MAX_GLIBC]}"
max="${2:-$G5_MAX_GLIBC}"
[ -f "$bin" ] || g5_die "no such file: $bin"
desc="$(file -b "$bin")"
echo "file: $desc"
case "$desc" in
  *ELF*64-bit*ARM\ aarch64*) ;;
  *) g5_die "not an aarch64 ELF" ;;
esac
need="$(strings -a "$bin" | grep -o 'GLIBC_[0-9][0-9.]*' | sed 's/GLIBC_//' | sort -uV | tail -1 || true)"
if [ -z "$need" ]; then
  echo "glibc: none (static binary)"
  exit 0
fi
newest="$(printf '%s\n%s\n' "$need" "$max" | sort -V | tail -1)"
echo "glibc: needs $need, Pi OS allows <= $max"
[ "$newest" = "$max" ] || g5_die "binary needs glibc $need > $max: build with --target $G5_TARGET.$max"
echo "ok: $(basename "$bin") runs on the Pi"
