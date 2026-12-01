#!/usr/bin/env bash
# Cross-build the Pi binaries on the Mac (cargo-zigbuild, glibc pinned) and check them.
# usage: tools/pi-build.sh [extra cargo args]   (release build only; a --profile override is not supported here)
set -euo pipefail
# shellcheck source=g5-env.sh
. "$(dirname "$0")/g5-env.sh"
command -v cargo-zigbuild >/dev/null || g5_die "cargo-zigbuild missing: cargo binstall -y cargo-zigbuild (needs zig: brew install zig)"
cd "$G5_RUST"
g5_say "cargo zigbuild --release --target $G5_TARGET.$G5_MAX_GLIBC -p robotd"
cargo zigbuild --release --target "$G5_TARGET.$G5_MAX_GLIBC" -p robotd "$@"
"$G5_ROOT/tools/check-elf.sh" "$G5_BIN/robotd"
