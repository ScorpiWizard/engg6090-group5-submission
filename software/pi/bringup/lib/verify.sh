# shellcheck shell=bash
# lib/verify.sh: read-back check of a freshly written SD card, sourced by flash-sd.sh.
# Compares the card with the image EXCEPT partition 1 (the FAT boot partition): macOS
# auto-mounts "bootfs" right after dd and writes to it (.fseventsd, Spotlight), which made
# a whole-disk compare fail falsely ("differ: char 8389609", 2026-11-22). Checked: MBR +
# gap before partition 1, and everything after it (rootfs). The boot files themselves are
# checked when the config is written (cmdline.txt, meta-data must be there).
# Needs: CAT (array: command that streams the raw image), IMG_BYTES, RAWDEV (e.g. /dev/rdisk5),
# UNMOUNT (command run before each read; may be ":"), SUDO (e.g. sudo; empty in tests).

# mbr_part1 -> prints "START_BYTES END_BYTES" of partition 1 from the image's MBR
mbr_part1() {
  local start count
  read -r start count < <( { "${CAT[@]}" | head -c 512 | od -An -t u4 -j 454 -N 8; } 2>/dev/null || true)
  [ -n "${start:-}" ] && [ -n "${count:-}" ] && [ "$count" -gt 0 ] || return 1
  echo "$((start * 512)) $(((start + count) * 512))"
}

# verify_region START LEN: image bytes [START, START+LEN) == card bytes at the same place
verify_region() {
  local start=$1 len=$2 align delta rc=0
  [ "$len" -gt 0 ] || return 0
  align=$(( start / 1048576 * 1048576 ))
  delta=$(( start - align ))
  $UNMOUNT
  set +o pipefail
  "${CAT[@]}" | tail -c +$((start + 1)) | cmp -n "$len" - \
    <($SUDO dd if="$RAWDEV" bs=1048576 skip=$((align / 1048576)) count=$(( (delta + len + 1048575) / 1048576 )) 2>/dev/null) \
    0 "$delta" || rc=$?
  set -o pipefail
  return "$rc"
}

# verify_card: 0 = match (outside partition 1), 1 = differs, 2 = could not read the MBR
verify_card() {
  local p1 p1s p1e
  p1=$(mbr_part1) || return 2
  read -r p1s p1e <<<"$p1"
  verify_region 0 "$p1s" || return 1
  verify_region "$p1e" $((IMG_BYTES - p1e)) || return 1
  return 0
}
