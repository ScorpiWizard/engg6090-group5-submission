#!/usr/bin/env bash
# Self-test of the flash kit, no hardware. Fake credentials only.
#  1. dry run into a copy of the real image's boot files (test/fixtures/bootfs, from
#     2026-10-06-raspios-trixie-arm64-lite.img)
#  2. YAML parse of user-data; cloud-init schema check if G5_CI_SRC points at the
#     image's cloudinit package (extract: debugfs rdump /usr/lib/python3/dist-packages/cloudinit)
#  3. NetworkManager keyfile check (keys allowed, secret round trip through escaping)
#  4. shellcheck
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BU="$(dirname "$HERE")"
# Python 3 with PyYAML if there is one (YAML check), else plain python3 (YAML check skipped).
if [ -z "${PYTHON:-}" ]; then
  PYTHON=python3
  for c in python3.12 python3; do
    if command -v "$c" >/dev/null && "$c" -c 'import yaml' 2>/dev/null; then PYTHON=$c; break; fi
  done
fi
PY=$PYTHON
export PYTHON
T=$(mktemp -d)
K=$(mktemp -d)
trap 'rm -rf "$T" "$K"' EXIT
# A throwaway key of the test's own: flash-sd then reads only this (never ~/.ssh or access/).
ssh-keygen -q -t ed25519 -N "" -C test@example -f "$K/key"
export G5_SSH_PUBKEYS="$K/key.pub"
cp "$HERE"/fixtures/bootfs/* "$T/"
PASS=' fake pa$$ \w;rd'
G5_UOG_USER='testid' G5_UOG_PASS="$PASS" G5_HOTSPOT_SSID='Fake Phone' \
  G5_HOTSPOT_PASS='fake-pass-123' G5_TAILSCALE_KEY='tskey-auth-FAKE' \
  "$BU/flash-sd.sh" --dry-run "$T" >/dev/null
for f in user-data g5/net-setup.sh g5/firstboot.sh g5/netdiag.sh \
         g5/secrets/uog-wifi-secure.nmconnection g5/secrets/hotspot.nmconnection g5/secrets/tailscale.key; do
  [ -f "$T/$f" ] || { echo "FAIL missing $f"; exit 1; }
done
grep -q 'cfg80211.ieee80211_regdom=CA' "$T/cmdline.txt" || { echo "FAIL cmdline"; exit 1; }
# exactly one key in user-data, and it is the test's own (nothing read from ~/.ssh or access/)
if [ "$(grep -c 'ssh-ed25519' "$T/user-data")" != 1 ] || ! grep -q 'test@example' "$T/user-data"; then echo "FAIL ssh key source"; exit 1; fi
if grep -q -e "$PASS" -e tskey "$T/user-data"; then echo "FAIL secret in user-data"; exit 1; fi
[ -z "$(find "$T" -iname '*eduroam*')" ] || { echo "FAIL eduroam file present"; exit 1; }
grep -q '^identity=testid$' "$T/g5/secrets/uog-wifi-secure.nmconnection" || { echo "FAIL identity"; exit 1; }
echo "ok   dry run + layout (no eduroam)"
# old env names still work
T2=$(mktemp -d); cp "$HERE"/fixtures/bootfs/* "$T2/"
G5_EDUROAM_USER='oldid@example.invalid' G5_EDUROAM_PASS='fake-old' G5_TAILSCALE_KEY='' "$BU/flash-sd.sh" --dry-run "$T2" >/dev/null
if grep -q '^identity=oldid$' "$T2/g5/secrets/uog-wifi-secure.nmconnection"; then echo "ok   old G5_EDUROAM_* names"; else echo "FAIL alias"; exit 1; fi
# no campus login: only the other network goes on the card
T3=$(mktemp -d); cp "$HERE"/fixtures/bootfs/* "$T3/"
G5_UOG_USER='' G5_UOG_PASS='' G5_HOTSPOT_SSID='Fake Home' G5_HOTSPOT_PASS='fake-pass-456' G5_TAILSCALE_KEY='' \
  "$BU/flash-sd.sh" --dry-run "$T3" >/dev/null
if [ -e "$T3/g5/secrets/uog-wifi-secure.nmconnection" ] || ! grep -q '^ssid=Fake Home$' "$T3/g5/secrets/hotspot.nmconnection" || [ ! -f "$T3/user-data" ]; then
  echo "FAIL no-campus dry run"; exit 1
fi
rm -rf "$T3"
echo "ok   no campus login: card has only the other network"
rm -rf "$T2"
if ! "$PY" -c 'import yaml' 2>/dev/null; then echo "skip user-data YAML (no PyYAML for $PY)"; else
"$PY" -I -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1])); assert d["user"]["name"]=="robot" and d["hostname"]=="g5-robot" and d["ssh_pwauth"] is False; print("ok   user-data YAML")' "$T/user-data"
fi
if [ -n "${G5_CI_SRC:-}" ] && [ -d "$G5_CI_SRC/cloudinit" ]; then
  "${G5_CI_PY:-$PY}" -I "$HERE/ci_schema.py" "$G5_CI_SRC" "$T/user-data" | tail -1
else
  echo "skip cloud-init schema (set G5_CI_SRC; see header)"
fi
"$PY" -I "$HERE/kf_check.py" "$T/g5/secrets/uog-wifi-secure.nmconnection" "$PASS" "$T/g5/secrets/hotspot.nmconnection" 'fake-pass-123'
"$HERE/verify_test.sh"
"$HERE/power_cuts_test.sh"
"$HERE/ta_kit_test.sh"
if [ -x "$HERE/handback_wipe_test.sh" ]; then "$HERE/handback_wipe_test.sh"; fi
"$HERE/deploy_kit_test.sh"
HB=()
# access/ is not in the shared copy of this folder: check its scripts only where they exist
for f in "$BU/pi/g5-handback-wipe" "$BU/handback-wipe.sh" "$HERE/handback_wipe_test.sh" "$BU"/access/*.sh; do
  if [ -f "$f" ]; then HB+=("$f"); fi
done
shellcheck -x "$BU"/*.sh "$BU"/lib/*.sh "$HERE"/verify_test.sh "$BU"/files/g5/*.sh "$HERE"/run.sh "$BU/pi/g5-ta-kit" "$BU/pi/g5-ts-join" "$HERE/ta_kit_test.sh" "$HERE/deploy_kit_test.sh" "${HB[@]}" && echo "ok   shellcheck"
