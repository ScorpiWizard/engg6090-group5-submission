#!/usr/bin/env bash
# Test of the Pi power cuts (pi/g5-power-cuts, files/power-cuts/, power-cuts.sh) on a fake root.
# No hardware, no ssh. Runs on the Mac (bash 3.2) or Linux.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BU="$(dirname "$HERE")"
PC="$BU/pi/g5-power-cuts"
HELPER="$BU/files/power-cuts/g5-eth-off"
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
fail() { echo "FAIL power-cuts: $*"; exit 1; }

# Trixie Lite default config.txt (2026-10-06 image) + what provision.sh adds.
write_config() {
  cat >"$1" <<'EOF'
# For more options and information see
# http://rptl.io/configtxt
# Some settings may impact device functionality. See link above for details

# Uncomment some or all of these to enable the optional hardware interfaces
#dtparam=i2c_arm=on
#dtparam=i2s=on
#dtparam=spi=on

# Enable audio (loads snd_bcm2835)
dtparam=audio=on

# Additional overlays and parameters are documented
# /boot/firmware/overlays/README

# Automatically load overlays for detected cameras
camera_auto_detect=1

# Automatically load overlays for detected DSI displays
display_auto_detect=1

# Automatically load initramfs files, if found
auto_initramfs=1

# Enable DRM VC4 V3D driver
dtoverlay=vc4-kms-v3d
max_framebuffers=2

# Don't have the firmware create an initial video= setting in cmdline.txt.
# Use the kernel's default instead.
disable_fw_kms_setup=1

# Run in 64-bit mode
arm_64bit=1

# Disable compensation for lens shading
disable_overscan=1

# Run as fast as firmware / board allows
arm_boost=1

[cm4]
# Enable host mode on the 2711 built-in XHCI USB controller.
# This line should be removed if you are using the controller in a peripheral mode.
otg_mode=1

[cm5]
dtoverlay=dwc2,dr_mode=host

[all]
dtparam=i2c_arm=on
dtoverlay=disable-bt
EOF
}
make_root() {  # $1 = dir
  mkdir -p "$1/boot/firmware" "$1/sys/class/net/eth0" "$1/etc/systemd/system" "$1/run"
  cp "$HERE/fixtures/bootfs/cmdline.txt" "$1/boot/firmware/cmdline.txt"
  write_config "$1/boot/firmware/config.txt"
  echo 0 >"$1/sys/class/net/eth0/carrier"
  echo down >"$1/sys/class/net/eth0/operstate"
}
# Content + type of every file and link in a tree (for "nothing changed" checks).
snap() { (cd "$1" && find . -type f -exec cksum {} + | sort; find . -type l | sort; find . -type d | sort); }

R1="$T/root"; make_root "$R1"
cp "$R1/boot/firmware/config.txt" "$T/config.orig"
cp "$R1/boot/firmware/cmdline.txt" "$T/cmdline.orig"

# dry run changes nothing and shows the diff
before=$(snap "$R1")
out=$("$PC" apply --root "$R1" --dry-run)
[ "$(snap "$R1")" = "$before" ] || fail "dry run changed the tree"
echo "$out" | grep -qx '+dtoverlay=vc4-kms-v3d,nohdmi' || fail "dry run diff: $out"
echo "$out" | grep -q 'would install .*/etc/systemd/system/g5-eth-off.service' || fail "dry run unit: $out"
echo "ok   power-cuts dry run (no change, diff shown)"

# apply
out=$("$PC" apply --root "$R1")
echo "$out" | grep -q '^reboot needed' || fail "apply did not say reboot needed: $out"
C="$R1/boot/firmware/config.txt"
grep -qx 'dtoverlay=vc4-kms-v3d,nohdmi' "$C" || fail "nohdmi not set"
[ "$(diff "$T/config.orig" "$C" | grep -c '^[<>]')" = 2 ] || fail "config.txt: more than the one line changed"
cmp -s "$T/config.orig" "$C.bak-g5-power-cuts" || fail "backup is not the original"
cmp -s "$T/cmdline.orig" "$R1/boot/firmware/cmdline.txt" || fail "cmdline.txt changed"
[ "$(wc -l <"$R1/boot/firmware/cmdline.txt" | tr -d ' ')" = 1 ] || fail "cmdline.txt not one line"
[ -x "$R1/usr/local/sbin/g5-eth-off" ] || fail "helper not installed/executable"
cmp -s "$BU/files/power-cuts/g5-eth-off.service" "$R1/etc/systemd/system/g5-eth-off.service" || fail "unit not installed"
[ -L "$R1/etc/systemd/system/multi-user.target.wants/g5-eth-off.service" ] || fail "unit not enabled"
echo "ok   power-cuts apply (one config.txt line, backup, cmdline.txt untouched, unit + helper)"

# apply again = no change
before=$(snap "$R1")
out=$("$PC" apply --root "$R1")
[ "$(snap "$R1")" = "$before" ] || fail "second apply changed the tree"
echo "$out" | grep -q 'hdmi-off: already applied' || fail "second apply hdmi: $out"
echo "$out" | grep -q 'eth-off: already applied' || fail "second apply eth: $out"
if echo "$out" | grep -q 'reboot needed'; then fail "second apply asked for a reboot"; fi
echo "ok   power-cuts apply twice = no change"

# status
out=$("$PC" status --root "$R1")
echo "$out" | grep -qx 'hdmi-off: applied (pending reboot)' || fail "status hdmi: $out"
echo "$out" | grep -qx 'eth-off: applied (pending reboot)' || fail "status eth: $out"
echo "$out" | grep -qx 'eth0: state=down carrier=0' || fail "status eth0: $out"
echo "$out" | grep -q '^throttled: ' || fail "status throttled: $out"
rm -f "$R1/run/g5-power-cuts.pending"   # = after a reboot
out=$("$BU/power-cuts.sh" status --local "$R1")   # through the Mac wrapper
echo "$out" | grep -qx 'hdmi-off: applied' || fail "status after reboot: $out"
echo "ok   power-cuts status (pending reboot, then applied; via power-cuts.sh --local)"

# revert restores byte-identical files
out=$("$PC" revert --root "$R1")
echo "$out" | grep -q '^reboot needed' || fail "revert did not say reboot needed: $out"
cmp -s "$T/config.orig" "$C" || fail "revert: config.txt not byte-identical"
cmp -s "$T/cmdline.orig" "$R1/boot/firmware/cmdline.txt" || fail "revert: cmdline.txt changed"
for f in etc/systemd/system/g5-eth-off.service usr/local/sbin/g5-eth-off etc/systemd/system/multi-user.target.wants/g5-eth-off.service; do
  if [ -e "$R1/$f" ] || [ -L "$R1/$f" ]; then fail "revert left $f"; fi
done
out=$("$PC" status --root "$R1")
echo "$out" | grep -qx 'hdmi-off: not applied (pending reboot)' || fail "status after revert hdmi: $out"
echo "$out" | grep -qx 'eth-off: not applied' || fail "status after revert eth: $out"
out=$("$PC" revert --root "$R1")
echo "$out" | grep -q 'already reverted' || fail "second revert: $out"
echo "ok   power-cuts revert (byte-identical config.txt, unit + helper gone, idempotent)"

# vc4 line with params, no final newline: still exact round trip
R2="$T/root2"; make_root "$R2"; C2="$R2/boot/firmware/config.txt"
printf 'dtoverlay=vc4-kms-v3d,cma-128\narm_64bit=1' >"$C2"; cp "$C2" "$T/c2.orig"
"$PC" apply --root "$R2" >/dev/null
[ "$(head -1 "$C2")" = 'dtoverlay=vc4-kms-v3d,cma-128,nohdmi' ] || fail "params line: $(head -1 "$C2")"
"$PC" revert --root "$R2" >/dev/null
cmp -s "$T/c2.orig" "$C2" || fail "params line revert not byte-identical"
# no vc4-kms-v3d line (or only vc4-kms-v3d-pi4 / commented): skipped, file untouched
printf '#dtoverlay=vc4-kms-v3d\ndtoverlay=vc4-kms-v3d-pi4\n' >"$C2"; cp "$C2" "$T/c3.orig"
out=$("$PC" apply --root "$R2")
echo "$out" | grep -q 'hdmi-off: skipped' || fail "no-line skip: $out"
cmp -s "$T/c3.orig" "$C2" || fail "no-line config changed"
echo "ok   power-cuts edge cases (params, no final newline, no vc4 line)"

# eth helper with fake ip/nmcli on PATH
mkdir -p "$T/bin"
for c in ip nmcli; do
  # shellcheck disable=SC2016  # $* and $G5_CALLS expand in the fake command, not here
  printf '#!/bin/sh\necho "%s $*" >>"$G5_CALLS"\n' "$c" >"$T/bin/$c"; chmod +x "$T/bin/$c"
done
export G5_CALLS="$T/calls"
NET="$T/net"; mkdir -p "$NET/eth0"
run_helper() { PATH="$T/bin:$PATH" G5_SYSFS_NET="$NET" G5_ETH_WAIT=1 "$HELPER"; }
: >"$G5_CALLS"; echo 1 >"$NET/eth0/carrier"
out=$(run_helper)
[ ! -s "$G5_CALLS" ] || fail "carrier 1: helper ran $(cat "$G5_CALLS")"
echo "$out" | grep -q 'cable on eth0.*leaving it on' || fail "carrier 1 log: $out"
[ "$(echo "$out" | wc -l | tr -d ' ')" = 1 ] || fail "carrier 1: more than one log line"
: >"$G5_CALLS"; echo 0 >"$NET/eth0/carrier"
out=$(run_helper)
[ "$(cat "$G5_CALLS")" = "$(printf 'nmcli device set eth0 managed no\nip link set eth0 down')" ] || fail "carrier 0 calls: $(cat "$G5_CALLS")"
echo "$out" | grep -q 'no cable on eth0.*unmanaged, link down' || fail "carrier 0 log: $out"
[ "$(echo "$out" | wc -l | tr -d ' ')" = 1 ] || fail "carrier 0: more than one log line"
: >"$G5_CALLS"; rm -f "$NET/eth0/carrier"   # link admin-down: carrier unreadable
run_helper >/dev/null
[ "$(head -1 "$G5_CALLS")" = 'ip link set eth0 up' ] || fail "unreadable carrier: $(cat "$G5_CALLS")"
: >"$G5_CALLS"; rm -rf "$NET/eth0"
out=$(run_helper)
[ ! -s "$G5_CALLS" ] || fail "no eth0: helper ran $(cat "$G5_CALLS")"
echo "ok   power-cuts eth helper (carrier 1: nothing; 0: unmanage + down; no eth0: nothing)"

grep -q '^WantedBy=multi-user.target' "$BU/files/power-cuts/g5-eth-off.service" || fail "unit WantedBy"
grep -q '^Type=oneshot' "$BU/files/power-cuts/g5-eth-off.service" || fail "unit Type"
if grep -v '^#' "$BU/files/power-cuts/g5-eth-off.service" | grep -q 'network-online'; then fail "unit depends on network-online"; fi
shellcheck -x "$PC" "$HELPER" "$BU/power-cuts.sh" "$HERE/power_cuts_test.sh" && echo "ok   power-cuts shellcheck"
