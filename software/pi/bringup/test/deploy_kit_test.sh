#!/usr/bin/env bash
# The deploy (tools/pi-deploy.sh) ships the TA card kit and the hand-back wipe: deploy into a local
# folder and check every kit file is there and identical to the source. Needs the robotd cross build
# (tools/pi-build.sh); skipped without it. Also checks the file list statically, so a kit file
# dropped from pi-deploy.sh fails even without a build.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BU="$(dirname "$HERE")"
SW="$(cd "$BU/../.." && pwd)"
deploy="$SW/tools/pi-deploy.sh"
want_bin=(g5-ta-kit g5-ts-join g5-handback-wipe)
want_unit=(g5-ta-kit.service g5-ts-join.service)
for f in "${want_bin[@]}"; do grep -q "pi/$f" "$deploy" || { echo "FAIL pi-deploy.sh does not ship pi/$f"; exit 1; }; done
for f in "${want_unit[@]}"; do grep -q "files/systemd/$f" "$deploy" || { echo "FAIL pi-deploy.sh does not ship $f"; exit 1; }; done
grep -q 'ta-kit/README.txt' "$deploy" || { echo "FAIL pi-deploy.sh does not ship ta-kit/"; exit 1; }
echo "ok   pi-deploy.sh lists the kit files"
# shellcheck source=/dev/null
. "$SW/tools/g5-env.sh"
if [ ! -x "$G5_BIN/robotd" ]; then echo "skip deploy-to-folder check (no robotd cross build; run tools/pi-build.sh)"; exit 0; fi
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
"$deploy" --no-build --local "$T/pi" >/dev/null
for f in "${want_bin[@]}"; do
  [ -x "$T/pi/bin/$f" ] || { echo "FAIL deploy: missing bin/$f"; exit 1; }
  cmp -s "$T/pi/bin/$f" "$BU/pi/$f" || { echo "FAIL deploy: bin/$f differs"; exit 1; }
done
for f in "${want_unit[@]}"; do
  cmp -s "$T/pi/systemd/$f" "$BU/files/systemd/$f" || { echo "FAIL deploy: systemd/$f missing or differs"; exit 1; }
done
for f in "$BU"/ta-kit/README.txt "$BU"/ta-kit/*.example; do
  cmp -s "$T/pi/ta-kit/$(basename "$f")" "$f" || { echo "FAIL deploy: ta-kit/$(basename "$f") missing or differs"; exit 1; }
done
# g5-install's kit step finds the shipped script; --install into a fake root works from the shipped copy
# shellcheck disable=SC2016  # literal \$prefix: the text in g5-install
grep -q '"$prefix/bin/g5-ta-kit"' "$SW/tools/pi/g5-install" || { echo "FAIL g5-install does not call bin/g5-ta-kit"; exit 1; }
mkdir -p "$T/root"
sh "$T/pi/bin/g5-ta-kit" --root "$T/root" --install >/dev/null
if [ ! -f "$T/root/usr/local/sbin/g5-ts-join" ] || [ ! -f "$T/root/etc/systemd/system/g5-ta-kit.service" ]; then echo "FAIL shipped g5-ta-kit --install"; exit 1; fi
echo "ok   deploy ships kit + wipe + units + templates; shipped g5-ta-kit --install works"
