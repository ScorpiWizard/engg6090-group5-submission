#!/usr/bin/env bash
# Tests lib/verify.sh on a small synthetic image (no hardware, no sudo):
# MBR with partition 1 at 4 MiB (4 MiB long), partition 2 after it.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=SCRIPTDIR/../lib/verify.sh
. "$HERE/../lib/verify.sh"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
"${PYTHON:-python3}" -I - "$T/img" <<'PY'
import sys, os, struct, random
random.seed(1)
n = 20 * 1024 * 1024
b = bytearray(random.getrandbits(8) for _ in range(n))
mbr = bytearray(512)
mbr[446:462] = struct.pack('<BBBBBBBBII', 0, 0, 0, 0, 0x0c, 0, 0, 0, 8192, 8192)      # p1: 4 MiB @ 4 MiB
mbr[462:478] = struct.pack('<BBBBBBBBII', 0, 0, 0, 0, 0x83, 0, 0, 0, 16384, 24576)    # p2
mbr[510:512] = b'\x55\xaa'
b[0:512] = mbr
open(sys.argv[1], 'wb').write(b)
PY
xz -T1 -0 -k "$T/img"
IMG_BYTES=$(wc -c <"$T/img" | tr -d ' '); CAT=(xz -dc "$T/img.xz"); SUDO=""; UNMOUNT=":"
poke() { printf 'X' | dd of="$1" bs=1 seek="$2" conv=notrunc 2>/dev/null; }
check() { # check NAME OFFSET EXPECT_RC
  cp "$T/img" "$T/disk"; [ "$2" -ge 0 ] && poke "$T/disk" "$2"
  RAWDEV="$T/disk"; local rc=0; verify_card >/dev/null 2>&1 || rc=$?
  if [ "$rc" = "$3" ]; then echo "ok   verify: $1 (rc $rc)"; else echo "FAIL verify: $1 rc $rc, want $3"; exit 1; fi
}
check "identical" -1 0
check "change inside boot partition (macOS mount) ignored" $((4 * 1048576 + 1001)) 0
check "change in MBR caught" 300 1
check "change in rootfs caught" $((15 * 1048576 + 7)) 1
check "change in last byte caught" $((IMG_BYTES - 1)) 1
