#!/usr/bin/env bash
# Build and push everything the Pi runs, then (re)start the services.
#
# usage: tools/pi-deploy.sh [--dry-run] [--no-build] [--no-restart] [--force-config] [--local DIR]
#   --dry-run     rsync -n (show what would change), print the remote commands, run nothing remote
#   --no-build    use the last build in pi/rust/target
#   --no-restart  install files and units but leave running services alone
#   --force-config  replace the Pi's config/robot.toml with git's (backup kept); default keeps it
#   --local DIR   deploy into a local folder instead of the Pi (tests; remote commands only printed)
#
# Layout on the Pi (G5_PREFIX, default /opt/g5, owned by the ssh user):
#   bin/robotd  bin/g5-flash-esp32  bin/g5-install  bin/g5-probe  systemd/*.service systemd/*.path
#   bin/g5-ta-kit bin/g5-ts-join bin/g5-handback-wipe  ta-kit/ (README.txt, *.example)  (TA card kit + hand-back wipe)
#   python/src/g5vision/  python/pyproject.toml  panel/g5panel.py  panel/web/*  VERSION
#   config/robot.git.toml (git copy), config/route.toml, config/maze.toml, config/arm_model.json (always replaced)
#   config/robot.toml = live calibration, never shipped: g5-config-install creates it on first deploy.
# rsync --delete is scoped to G5_PREFIX. python/.venv, config/robot.toml (+ .bak-*, .tmp) are excluded (kept).
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"

dry=0 build=1 restart=1 force_config=0 local_dir=""
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) dry=1 ;;
    --no-build) build=0 ;;
    --no-restart) restart=0 ;;
    --force-config) force_config=1 ;;
    --local) local_dir="${2:?--local needs a DIR}"; shift ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) g5_die "unknown argument: $1" ;;
  esac
  shift
done

if [ "$build" = 1 ]; then "$G5_ROOT/tools/pi-build.sh"; fi
[ -x "$G5_BIN/robotd" ] || g5_die "no robotd build at $G5_BIN/robotd (run tools/pi-build.sh)"
"$G5_ROOT/tools/check-elf.sh" "$G5_BIN/robotd" >/dev/null

# 1. Stage the exact tree the Pi gets.
stage="$G5_RUST/target/g5-stage"
rm -rf "$stage"
mkdir -p "$stage/bin" "$stage/systemd" "$stage/python" "$stage/panel/web" "$stage/config"
install -m 755 "$G5_BIN/robotd" "$stage/bin/robotd"
install -m 755 "$G5_ROOT/tools/pi/g5-flash-esp32" "$G5_ROOT/tools/pi/g5-install" "$G5_ROOT/tools/pi/g5-probe" \
  "$G5_ROOT/tools/pi/g5-vision-ctl" "$G5_ROOT/tools/pi/g5-power" "$G5_ROOT/tools/pi/g5-config-install" "$stage/bin/"
install -m 644 "$G5_ROOT"/tools/pi/systemd/*.service "$G5_ROOT"/tools/pi/systemd/*.path "$stage/systemd/"
# TA card kit + hand-back wipe (pi/bringup): g5-install runs bin/g5-ta-kit --install (boot units);
# g5-handback-wipe finds the card templates in ../ta-kit.
kit="$G5_ROOT/pi/bringup"
install -m 755 "$kit/pi/g5-ta-kit" "$kit/pi/g5-ts-join" "$kit/pi/g5-handback-wipe" "$stage/bin/"
install -m 644 "$kit"/files/systemd/g5-ta-kit.service "$kit"/files/systemd/g5-ts-join.service "$stage/systemd/"
mkdir -p "$stage/ta-kit"
install -m 644 "$kit/ta-kit/README.txt" "$kit"/ta-kit/*.example "$stage/ta-kit/"
rsync -a --exclude __pycache__ --exclude '*.pyc' "$G5_PYTHON/src" "$stage/python/"
install -m 644 "$G5_PYTHON/pyproject.toml" "$stage/python/"
install -m 644 "$G5_ROOT/pi/panel/g5panel.py" "$stage/panel/"
shopt -s nullglob
web=("$G5_ROOT"/pi/panel/web/*.html "$G5_ROOT"/pi/panel/web/*.css "$G5_ROOT"/pi/panel/web/*.js)
shopt -u nullglob
if [ ${#web[@]} -gt 0 ]; then install -m 644 "${web[@]}" "$stage/panel/web/"; fi
install -m 644 "$G5_ROOT/config/robot.toml" "$stage/config/robot.git.toml"
install -m 644 "$G5_ROOT/config/route.toml" "$stage/config/route.toml"
if [ -f "$G5_ROOT/config/maze.toml" ]; then install -m 644 "$G5_ROOT/config/maze.toml" "$stage/config/maze.toml"; fi
# arm model + trial poses: the panel's Arm tab (GET /arm_model.json) and armtrial.py read /opt/g5/config/arm_model.json
if [ -f "$G5_ROOT/config/arm_model.json" ]; then install -m 644 "$G5_ROOT/config/arm_model.json" "$stage/config/arm_model.json"; fi
{
  echo "built: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "git: $(git -C "$G5_ROOT" describe --always --dirty 2>/dev/null || echo unknown)"
} > "$stage/VERSION"

rsync_flags=(-rlptz --delete --exclude /python/.venv --exclude __pycache__
  --exclude /config/robot.toml --exclude '/config/robot.toml.bak-*' --exclude '/config/*.tmp' --itemize-changes)
[ "$dry" = 1 ] && rsync_flags+=(-n)

install_args=""
[ "$restart" = 1 ] || install_args+=" --no-restart"
[ "$force_config" = 1 ] && install_args+=" --force-config"
remote_cmds=(
  "sudo -n /usr/bin/install -d -o \"\$(id -un)\" -g \"\$(id -gn)\" $G5_PREFIX"
  "sudo -n G5_PREFIX=$G5_PREFIX $G5_PREFIX/bin/g5-install$install_args"
)

if [ -n "$local_dir" ]; then
  mkdir -p "$local_dir"
  g5_say "rsync -> $local_dir (local test target)"
  rsync "${rsync_flags[@]}" "$stage/" "$local_dir/"
  g5_say "on a real Pi these would run next:"
  printf '  %s\n' "${remote_cmds[@]}"
  exit 0
fi

if [ "$dry" = 1 ]; then
  g5_say "dry run against $G5_HOST:$G5_PREFIX"
  rsync "${rsync_flags[@]}" -e "ssh ${G5_SSH_OPTS[*]}" "$stage/" "$G5_HOST:$G5_PREFIX/"
  g5_say "would run on $G5_HOST:"
  printf '  %s\n' "${remote_cmds[@]}"
  exit 0
fi

g5_say "prepare $G5_HOST:$G5_PREFIX"
g5_ssh "${remote_cmds[0]}"
g5_say "rsync -> $G5_HOST:$G5_PREFIX"
rsync "${rsync_flags[@]}" -e "ssh ${G5_SSH_OPTS[*]}" "$stage/" "$G5_HOST:$G5_PREFIX/"
g5_say "install units + restart"
g5_ssh "${remote_cmds[1]}"
g5_say "done. Logs: just pi-logs"
