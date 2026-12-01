#!/usr/bin/env bash
# Self-test of the Mac-side tooling, no Pi needed:
#  lint (shellcheck), check-elf on the cross build, deploy into a local folder (real + rsync -n),
#  layout check, flash script refusals, robotd + vision simulation.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=../g5-env.sh
. "$here/g5-env.sh"
pass() { printf 'PASS %s\n' "$*"; }

shellcheck -x -P SCRIPTDIR "$here"/*.sh "$here"/pi/g5-flash-esp32 "$here"/pi/g5-install "$here"/pi/g5-config-install "$here"/pi/g5-vision-ctl "$here"/pi/g5-power "$here"/test/run.sh
pass shellcheck

"$here/pi-build.sh" >/dev/null 2>&1 || "$here/pi-build.sh"
"$here/check-elf.sh" "$G5_BIN/robotd"
pass "cross build is aarch64 with glibc <= $G5_MAX_GLIBC"

fake="${TMPDIR:-/tmp}/g5-fake-pi"
rm -rf "$fake"
"$here/pi-deploy.sh" --no-build --local "$fake" >/dev/null
for f in bin/robotd bin/g5-flash-esp32 bin/g5-install bin/g5-vision-ctl bin/g5-power systemd/robotd.service systemd/g5-vision.service \
         systemd/g5-panel.service systemd/g5-poweroff.service systemd/g5-poweroff.path \
         python/src/g5vision/__main__.py python/pyproject.toml VERSION; do
  [ -e "$fake/$f" ] || g5_die "deploy layout: missing $f"
done
[ -z "$(find "$fake" -name __pycache__)" ] || g5_die "deploy shipped __pycache__"
mkdir -p "$fake/python/.venv" && touch "$fake/python/.venv/keep" "$fake/stale-file"
out="$("$here/pi-deploy.sh" --no-build --dry-run --local "$fake")"
grep -qE 'deleting +stale-file' <<<"$out"  # GNU rsync -i pads: "*deleting   stale-file" || g5_die "dry run should plan to delete stale-file"
[ -e "$fake/stale-file" ] || g5_die "dry run deleted a file"
"$here/pi-deploy.sh" --no-build --local "$fake" >/dev/null
[ ! -e "$fake/stale-file" ] && [ -e "$fake/python/.venv/keep" ] || g5_die "--delete scope wrong"
pass "deploy to local dir: layout ok, rsync -n changes nothing, .venv kept, stale files removed"

for f in config/robot.git.toml config/route.toml bin/g5-config-install panel/web/index.html; do
  [ -e "$fake/$f" ] || g5_die "deploy layout: missing $f"
done
[ ! -e "$fake/config/robot.toml" ] || g5_die "deploy must not ship the live robot.toml"
G5_PREFIX="$fake" "$fake/bin/g5-config-install" | grep -q 'first deploy' || g5_die "config: first install"
cmp -s "$fake/config/robot.toml" "$fake/config/robot.git.toml" || g5_die "config: first install content"
echo "# measured on robot day" >> "$fake/config/robot.toml"
touch "$fake/config/robot.toml.bak-20260101-000000"
"$here/pi-deploy.sh" --no-build --local "$fake" >/dev/null
grep -q 'measured on robot day' "$fake/config/robot.toml" || g5_die "deploy (rsync --delete) touched the live robot.toml"
[ -e "$fake/config/robot.toml.bak-20260101-000000" ] || g5_die "deploy deleted a robot.toml backup"
out="$(G5_PREFIX="$fake" "$fake/bin/g5-config-install")"
if ! grep -q 'KEPT the Pi copy' <<<"$out" || ! grep -q 'measured on robot day' <<<"$out"; then g5_die "config: differing copy must be kept with a diff: $out"; fi
grep -q 'measured on robot day' "$fake/config/robot.toml" || g5_die "config: kept copy changed"
G5_PREFIX="$fake" "$fake/bin/g5-config-install" --force-config | grep -q REPLACED || g5_die "config: --force-config"
cmp -s "$fake/config/robot.toml" "$fake/config/robot.git.toml" || g5_die "config: force content"
baks=("$fake"/config/robot.toml.bak-*)
[ ${#baks[@]} -ge 2 ] || g5_die "config: --force-config made no backup"
pass "config deploy: robot.toml first-install, kept + diff when measured, --force-config backs up; route/web shipped"

if "$here/flash-esp32.sh" "$here/g5-env.sh" --dry-run 2>/dev/null; then g5_die "flash accepted a non-ELF"; fi
out="$("$here/flash-esp32.sh" "$G5_BIN/robotd" --monitor --dry-run 2>&1)"
grep -q 'would copy.*--monitor' <<<"$out" || g5_die "flash dry run: $out"
if bash "$here/pi/g5-flash-esp32" "$here/g5-env.sh" 2>/dev/null; then g5_die "g5-flash-esp32 accepted a non-ELF"; fi
pass "flash scripts refuse non-ELF input; dry run prints the plan"

python3 "$here/pi/g5-probe" --help >/dev/null
python3 "$here/pi/g5-probe" motor --help >/dev/null
if python3 "$here/pi/g5-probe" --sock /nonexistent.sock levels 2>/dev/null; then g5_die "g5-probe without robotd should fail"; fi
[ -e "$fake/bin/g5-probe" ] || g5_die "deploy layout: missing bin/g5-probe"
# robotd, panel and vision start at boot; vision may be enabled only because it opens the camera on demand.
if ! grep -q 'enable --quiet robotd.service$' "$here/pi/g5-install" || ! grep -q 'enable --quiet g5-vision.service$' "$here/pi/g5-install"; then
  g5_die "g5-install must enable robotd and g5-vision"
fi
# Turn off Pi: the watcher is enabled; the power-off unit itself is never enabled, started or restarted by install.
grep -q 'enable --quiet g5-poweroff.path$' "$here/pi/g5-install" || g5_die "g5-install must enable g5-poweroff.path"
if sed 's/#.*//' "$here/pi/g5-install" | grep -E '(enable|start|restart).*g5-poweroff\.service' >/dev/null || grep -q '^\[Install\]' "$here/pi/systemd/g5-poweroff.service"; then
  g5_die "g5-poweroff.service must never be enabled/started by g5-install (it powers the Pi off)"
fi
if ! grep -q '^PathExists=/run/g5-panel/poweroff$' "$here/pi/systemd/g5-poweroff.path" || ! grep -q '^RuntimeDirectory=g5-panel$' "$here/pi/systemd/g5-panel.service"; then
  g5_die "g5-poweroff.path must watch g5-panel's RuntimeDirectory"
fi
pass "g5-probe CLI parses args, fails cleanly without robotd, ships in deploy"

"$here/pi-sim.sh" 3 | tail -1
pass "robotd + vision simulation"
