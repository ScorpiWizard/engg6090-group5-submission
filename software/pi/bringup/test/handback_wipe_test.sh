#!/usr/bin/env bash
# shellcheck disable=SC2015  # A && B || fail: fail is the intended branch either way
# Self-test of pi/g5-handback-wipe, no hardware. Fake root in mktemp, stub commands on PATH
# that record their argv into a calls file, fake secrets only.
set -euo pipefail
KT=ssh-ed25519  # key type kept out of the fake key literals below, so the repo leak check sees no key
YAML_PW=FAKEYAML1  # planted Wi-Fi value for the netplan file
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BU="$(dirname "$HERE")"
WIPE="$BU/pi/g5-handback-wipe"
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
fail() { echo "FAIL $*"; exit 1; }
mkdir -p "$T/bin"
for c in systemctl nmcli chown tailscale journalctl systemd-run ip; do
  # shellcheck disable=SC2016  # expands in the stub, not here
  printf '#!/bin/sh\necho "%s $*" >>"$G5_CALLS"\nexit 0\n' "$c" >"$T/bin/$c"
  chmod +x "$T/bin/$c"
done
export G5_CALLS="$T/calls" G5_WIPE_STUBS=1 G5_TA_KIT_STUBS=1 PATH="$T/bin:$PATH"
unset SSH_CONNECTION || true
: >"$G5_CALLS"
R="$T/root"; BOOT="$R/boot/firmware"
snap() { (cd "$1" && find . -type f | sort | while read -r f; do echo "$f $(shasum <"$f")"; done); }
plant() {
  rm -rf "$R"; mkdir -p "$R"
  local nm="$R/etc/NetworkManager/system-connections"
  mkdir -p "$nm" "$R/var/lib/tailscale" "$R/etc/g5" "$R/home/robot/.ssh" "$R/root" "$R/var/lib/g5/runs/r1" \
    "$R/opt/g5/config" "$R/opt/g5/bin" "$BOOT/g5" "$R/var/log/journal" "$R/var/lib/NetworkManager" "$R/etc/systemd/system"
  printf '[connection]\nid=fake-home\ntype=wifi\n[wifi-security]\npsk=FAKEPSK123\n' >"$nm/fake-home.nmconnection"
  printf '[connection]\nid=fake-eap\ntype=wifi\n[802-1x]\nidentity=fake@example.invalid\npassword=FAKEPW\n' >"$nm/fake-eap.nmconnection"
  printf '[connection]\nid=eth\ntype=ethernet\n[ipv4]\nmethod=auto\n' >"$nm/eth.nmconnection"
  echo '{"fake":"state"}' >"$R/var/lib/tailscale/tailscaled.state"
  echo 'tskey-auth-FAKEFAKEFAKE' >"$R/etc/g5/tailscale.key"
  echo ''"$KT"' AAAAC3NzaC1lZDI1NTE5AAAAIOLDOLDOLDOLDOLDOLDOLDOLDOLDOLDOLDOLDOLDOLD old@fake' >"$R/home/robot/.ssh/authorized_keys"
  echo 'fake run' >"$R/var/lib/g5/runs/r1/log.jsonl"
  echo 'teach' >"$R/var/lib/g5/arm-teach.jsonl"
  echo 'ls' >"$R/home/robot/.bash_history"; echo 'ls' >"$R/root/.bash_history"
  echo 'x' >"$R/home/robot/.python_history"
  echo 'fake log' >"$R/var/log/g5-panel.log"; echo 'w' >"$R/var/log/wtmp"
  echo 'fake diag' >"$BOOT/g5/netdiag.txt"; echo 'fb' >"$BOOT/g5/firstboot.log"
  echo 'lease' >"$R/var/lib/NetworkManager/fake.lease"
  printf '[vision]\ndetector_url = "http://192.0.2.7:8000/detect"\n[drive]\nspeed = 300\n' >"$R/opt/g5/config/robot.toml"
  echo 'old' >"$R/opt/g5/config/robot.toml.bak-1"
  echo 'binary' >"$R/opt/g5/bin/robotd"
  for u in robotd.service g5-panel.service g5-vision.service g5-poweroff.path g5-poweroff.service; do
    echo '[Unit]' >"$R/etc/systemd/system/$u"; done
  # M5/M6 (privacy audit): TA kit traces, cloud-init cache and logs, client keys, dotfiles, cron, netplan, wpa
  mkdir -p "$R/var/lib/g5/ta-kit" "$BOOT/g5/ta" "$R/etc/systemd/system/g5-panel.service.d" "$R/var/lib/cloud/instances/i1" \
    "$R/root/.ssh" "$R/var/spool/cron/crontabs" "$R/etc/netplan" "$R/etc/wpa_supplicant"
  echo 'ssh keys: 1 added (ta@fake-laptop)' >"$R/var/lib/g5/ta-kit/last-run"
  echo 'joined' >"$R/var/lib/g5/ta-kit/ts-join"; echo 'keys added: 1' >"$R/var/lib/g5/ta-kit/last-ok"
  echo 'last kit run' >"$BOOT/g5/ta-status.txt"; : >"$BOOT/g5/ta/panel-lan"
  echo '[Service]' >"$R/etc/systemd/system/g5-panel.service.d/ta-lan.conf"
  printf '\x80\x04fake pickle %s AAAAC3NzaC1lZDI1NTE5AAAAIOLDOLD flasher@fake\x00' "$KT" >"$R/var/lib/cloud/instances/i1/obj.pkl"
  echo 'fake cloud log' >"$R/var/log/cloud-init.log"; echo 'fake' >"$R/var/log/cloud-init-output.log"
  echo ''"$KT"' AAAAC3NzaC1lZDI1NTE5AAAAIROOTROOT root@fake' >"$R/root/.ssh/authorized_keys"
  echo 'fake-host '"$KT"' AAAA' >"$R/home/robot/.ssh/known_hosts"; echo 'FAKE PRIVATE' >"$R/home/robot/.ssh/id_ed25519"
  printf '[user]\nname = Fake\n' >"$R/home/robot/.gitconfig"; echo 'https://fake:tok@example.invalid' >"$R/home/robot/.git-credentials"
  echo 'fake' >"$R/home/robot/.viminfo"; echo '* * * * * true' >"$R/var/spool/cron/crontabs/robot"
  printf 'network:\n  wifis:\n    wlan0:\n      access-points:\n        "fake-net":\n          password: "%s"\n' "$YAML_PW" >"$R/etc/netplan/90-NM-fake.yaml"
  printf 'network:\n  ethernets:\n    eth0:\n      dhcp4: true\n' >"$R/etc/netplan/10-eth.yaml"
  printf 'ctrl_interface=DIR=/var/run/wpa_supplicant GROUP=netdev\nnetwork={\n ssid="fake"\n psk="FAKEWPA1"\n}\n' >"$R/etc/wpa_supplicant/wpa_supplicant.conf"
  printf 'link = "tcp:192.0.2.9:7878"\n' >"$R/etc/robotd.toml"
}
HK="$T/handover.pub"
echo ''"$KT"' AAAAC3NzaC1lZDI1NTE5AAAAIHANDHANDHANDHANDHANDHANDHANDHANDHANDHANDHAND ta@fake' >"$HK"
run() { local rc=0; bash "$WIPE" --root "$R" "$@" >"$T/out" 2>&1 || rc=$?; echo "$rc"; }

# 1 dry run: tree byte-identical, residual scan listed
plant; snap "$R" >"$T/before"
rc=$(run)
snap "$R" >"$T/after"
cmp -s "$T/before" "$T/after" || fail "dry run changed the tree"
[ "$rc" = 0 ] || fail "dry run exit $rc"
grep -q '9-scan read-only' "$T/out" && grep -q 'plan. 9-scan .*fake-home' "$T/out" || fail "dry run scan not listed"
grep -q 'plan. 1-stop robotd.service' "$T/out" || fail "dry run does not list real units"
if grep -Eq 'FAKEPSK|FAKEPW|tskey-auth' "$T/out"; then fail "secret value printed"; fi
[ ! -s "$G5_CALLS" ] || fail "dry run ran commands: $(cat "$G5_CALLS")"
echo "ok   dry run: tree identical, real units + scan hit paths listed, no values, no commands"

# 2 apply with handover key
snap "$R/opt/g5" | grep -v robot.toml >"$T/opt1"
rc=$(run --apply --handover-key "$HK")
[ "$rc" = 0 ] || { cat "$T/out"; fail "apply exit $rc"; }
nm="$R/etc/NetworkManager/system-connections"
for p in "$nm/fake-home.nmconnection" "$nm/fake-eap.nmconnection" "$R/etc/g5/tailscale.key" \
  "$R/var/lib/tailscale/tailscaled.state" "$R/var/lib/g5/runs" "$R/var/lib/g5/arm-teach.jsonl" \
  "$R/home/robot/.bash_history" "$R/root/.bash_history" "$R/home/robot/.python_history" "$R/var/log/g5-panel.log" \
  "$BOOT/g5/netdiag.txt" "$BOOT/g5/firstboot.log" "$R/var/lib/NetworkManager/fake.lease" "$R/opt/g5/config/robot.toml.bak-1" \
  "$R/var/lib/g5/ta-kit/last-run" "$R/var/lib/g5/ta-kit/ts-join" "$BOOT/g5/ta-status.txt" "$BOOT/g5/ta/panel-lan" \
  "$R/etc/systemd/system/g5-panel.service.d/ta-lan.conf" "$R/var/lib/cloud/instances/i1/obj.pkl" "$R/var/log/cloud-init.log" \
  "$R/var/log/cloud-init-output.log" "$R/root/.ssh" "$R/home/robot/.ssh/known_hosts" "$R/home/robot/.ssh/id_ed25519" \
  "$R/home/robot/.gitconfig" "$R/home/robot/.git-credentials" "$R/home/robot/.viminfo" "$R/var/spool/cron/crontabs/robot" \
  "$R/etc/netplan/90-NM-fake.yaml" "$R/etc/robotd.toml"; do
  [ ! -e "$p" ] || fail "left behind: ${p#"$R"}"
done
[ -f "$R/etc/netplan/10-eth.yaml" ] || fail "ethernet netplan file removed"
[ -f "$R/var/lib/g5/ta-kit/last-ok" ] || fail "kit last-ok removed (needed for --kit-tested)"
if grep -q -e network= -e FAKEWPA "$R/etc/wpa_supplicant/wpa_supplicant.conf"; then fail "wpa_supplicant.conf not reset"; fi
grep -q '^ctrl_interface=' "$R/etc/wpa_supplicant/wpa_supplicant.conf" || fail "wpa_supplicant.conf stock header missing"
if grep -Eq 'FAKEYAML|FAKEWPA|tok@' "$T/out"; then fail "secret value printed"; fi
[ ! -s "$R/var/log/wtmp" ] || fail "wtmp not truncated"
[ -f "$nm/eth.nmconnection" ] || fail "ethernet DHCP profile removed"
grep -q HANDHAND "$R/home/robot/.ssh/authorized_keys" && ! grep -q OLDOLD "$R/home/robot/.ssh/authorized_keys" || fail "keys not replaced"
grep -q '^detector_url = ""' "$R/opt/g5/config/robot.toml" && grep -q 'speed = 300' "$R/opt/g5/config/robot.toml" || fail "detector_url not blanked"
snap "$R/opt/g5" | grep -v robot.toml >"$T/opt2"
cmp -s "$T/opt1" "$T/opt2" || fail "/opt/g5 files changed"
grep -q 'done. 0-kit' "$T/out" || fail "kit not installed"
[ -f "$BOOT/g5/ta/README.txt" ] && ls "$BOOT/g5/ta/"*.example >/dev/null || fail "ta-kit templates not on card"
grep -q 'systemctl stop robotd.service' "$G5_CALLS" && grep -q 'systemctl stop g5-poweroff.path' "$G5_CALLS" || fail "real units not stopped"
lo=$(grep -n '^tailscale logout' "$G5_CALLS" | head -1 | cut -d: -f1)
jv=$(grep -n '^journalctl --vacuum' "$G5_CALLS" | tail -1 | cut -d: -f1)
last=$(wc -l <"$G5_CALLS" | tr -d ' ')
[ -n "$lo" ] && [ -n "$jv" ] && [ "$jv" = "$last" ] || fail "call order: $(cat "$G5_CALLS")"
if grep -n '^nmcli' "$G5_CALLS" | awk -F: -v l="$lo" '$1<l{f=1} END{exit !f}'; then fail "nmcli before tailscale logout"; fi
echo "ok   apply: planted items gone, /opt/g5 identical except detector_url, ethernet kept, kit + templates, logout first, journal last"

# 3 second run
rc=$(run --apply --handover-key "$HK")
[ "$rc" = 0 ] && grep -q 'nothing to do' "$T/out" || { cat "$T/out"; fail "second run not clean (exit $rc)"; }
echo "ok   second run: nothing to do"

# 4 refusals
plant
[ "$(run --apply)" = 3 ] || fail "no guard not refused"
rc=0; SSH_CONNECTION="192.0.2.1 1 192.0.2.2 22" bash "$WIPE" --root "$R" --apply --handover-key "$HK" >"$T/out" 2>&1 || rc=$?
[ "$rc" = 3 ] || fail "SSH without --detach not refused ($rc)"
[ "$(run --bogus)" = 2 ] || fail "bad args not 2"
[ "$(run --root)" = 2 ] || fail "missing value not 2"
echo 'not a key' >"$T/bad.pub"
[ "$(run --apply --handover-key "$T/bad.pub")" = 3 ] || fail "invalid key not refused"
[ "$(run --apply --kit-tested)" = 3 ] || fail "--kit-tested accepted without kit"
w="$R/etc/systemd/system/multi-user.target.wants"; mkdir -p "$w" "$R/var/lib/g5/ta-kit"
touch "$w/g5-ta-kit.service" "$w/g5-ts-join.service" "$R/var/lib/g5/ta-kit/last-ok"
rc=$(run --apply --kit-tested)
[ "$rc" != 3 ] || { cat "$T/out"; fail "--kit-tested refused with kit ready"; }
echo "ok   refusals: no guard 3, ssh 3, bad args 2, bad key 3, kit-tested only when ready"

# 5 residual under a kept path
plant
printf 'psk=FAKERESIDUAL99\n' >"$R/etc/fake-leftover.conf"
mkdir -p "$R/var/lib/cloud/data"; printf '\x00\x01binary tskey-auth-FAKEBIN\x00' >"$R/var/lib/cloud/data/fake.bin"
rc=$(run --apply --handover-key "$HK")
[ "$rc" = 1 ] || fail "residual not exit 1 ($rc)"
grep -q 'FAIL. 9-scan /etc/fake-leftover.conf' "$T/out" || fail "residual path not printed"
grep -q 'FAIL. 9-scan /var/lib/cloud/data/fake.bin' "$T/out" || fail "binary residual not found"
if grep -q -e FAKERESIDUAL -e FAKEBIN "$T/out"; then fail "residual value printed"; fi
echo "ok   residual: exit 1, path printed, value not"
echo "all ok"
