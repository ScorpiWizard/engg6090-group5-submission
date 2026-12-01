#!/usr/bin/env bash
# Flash ESP32 firmware through the Pi: copy the ELF (and the flash script) to the Pi,
# then g5-flash-esp32 stops robotd, runs espflash on /dev/esp32, and starts robotd again.
# usage: tools/flash-esp32.sh FIRMWARE.elf [--monitor] [--dry-run] [-- extra espflash args]
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
elf="${1:?usage: flash-esp32.sh FIRMWARE.elf [--monitor] [--dry-run] [-- espflash args]}"
shift
dry=0
pass=()
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) dry=1 ;;
    *) pass+=("$1") ;;
  esac
  shift
done
[ -f "$elf" ] || g5_die "no such file: $elf"
[ "$(head -c 4 "$elf" | od -An -tx1 | tr -d ' \n')" = 7f454c46 ] || g5_die "$elf is not an ELF file"
case "$(file -b "$elf")" in
  *Tensilica*|*Xtensa*|*0x5e*) ;;
  *) echo "warning: $(file -b "$elf") — expected an Xtensa (ESP32-S3) ELF" >&2 ;;
esac
remote_elf="/tmp/g5-fw-$(basename "$elf")"
remote_tool="/tmp/g5-flash-esp32"
cmd=(bash "$remote_tool" ${pass[@]+"${pass[@]}"} "$remote_elf")  # bash 3.2 (macOS): empty array + set -u
if [ "$dry" = 1 ]; then
  g5_say "dry run: would copy $elf -> $G5_HOST:$remote_elf and run: ${cmd[*]}"
  exit 0
fi
g5_say "copy $(basename "$elf") -> $G5_HOST"
scp -q "${G5_SSH_OPTS[@]}" "$elf" "$G5_HOST:$remote_elf"
scp -q "${G5_SSH_OPTS[@]}" "$G5_ROOT/tools/pi/g5-flash-esp32" "$G5_HOST:$remote_tool"
g5_say "flash on $G5_HOST"
exec ssh -t "${G5_SSH_OPTS[@]}" "$G5_HOST" "$(printf '%q ' "${cmd[@]}")"
