#!/usr/bin/env bash
# flash-sd.sh: write Raspberry Pi OS Lite (64-bit, Trixie) to an SD card on macOS and
# pre-configure it for g5-robot (headless, uog-wifi-secure + optional hotspot + Ethernet, SSH keys,
# Tailscale). Step by step: docs/REBUILD-PI.md in the shared repository.
#
# Usage:
#   flash-sd.sh                      pick a disk, write image, write config, eject
#   flash-sd.sh --disk disk5         preselect the disk (you still confirm)
#   flash-sd.sh --image FILE         use this .img or .img.xz (default: pinned release, cached)
#   flash-sd.sh --config-only        card already has the image: only (re)write the config
#   flash-sd.sh --dry-run DIR        write the config into DIR (a fake boot partition). No disk.
#   flash-sd.sh --no-verify          skip the read-back check after writing
#   flash-sd.sh --campus-validate    check the uog-wifi-secure server certificate (unproven;
#                                    default off = the setting proven on an earlier Pi on this Wi-Fi)
#
# Secrets are prompted (read -s) and only ever written to the card (or DIR in dry-run).
# Non-interactive (tests): set G5_UOG_USER, G5_UOG_PASS (old: G5_EDUROAM_*), G5_HOTSPOT_SSID,
# G5_HOTSPOT_PASS, G5_TAILSCALE_KEY (empty = skip that item). G5_SSH_PUBKEYS = use only this public-key file.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILES="$HERE/files"
KEYDIR="$HERE/access/authorized_keys.d"
REPO="$(cd "$HERE/../.." && pwd)"

# Pinned image: Raspberry Pi OS Lite arm64, 2026-10-06 (Trixie). Supports Pi 3 B+.
IMG_NAME="2026-10-06-raspios-trixie-arm64-lite.img.xz"
IMG_URL="https://downloads.raspberrypi.com/raspios_lite_arm64/images/raspios_lite_arm64-2026-10-06/$IMG_NAME"
IMG_SHA256="483db18a48da399b5b7022ffae9a07bc6d99daab30e593aedac09b69ff422843"
IMG_DIR="${G5_IMAGE_DIR:-$HOME/Library/Caches/g5-robot}"

MAX_BYTES=$((256 * 1000 * 1000 * 1000))
MIN_BYTES=$((4 * 1000 * 1000 * 1000))

die() { echo "flash-sd: $*" >&2; exit 1; }
say() { echo "==> $*"; }

DISK="" IMAGE="" DRY_DIR="" CONFIG_ONLY=0 VERIFY=1 CAMPUS_VALIDATE=${G5_CAMPUS_VALIDATE:-no}
while [ $# -gt 0 ]; do
  case "$1" in
    --disk) DISK="${2:?}"; shift 2 ;;
    --image) IMAGE="${2:?}"; shift 2 ;;
    --dry-run) DRY_DIR="${2:?--dry-run needs a folder}"; shift 2 ;;
    --config-only) CONFIG_ONLY=1; shift ;;
    --no-verify) VERIFY=0; shift ;;
    --campus-validate) CAMPUS_VALIDATE=yes; shift ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) die "unknown option: $1 (try --help)" ;;
  esac
done

# ---------- helpers -----------------------------------------------------------------

# Escape a value for a NetworkManager keyfile (GLib key file string).
kf_escape() {
  local s=$1
  case "$s" in *$'\n'*|*$'\r'*) die "newline in a Wi-Fi value is not supported" ;; esac
  s=${s//\\/\\\\}
  s=${s//$'\t'/\\t}
  if [ "${s:0:1}" = " " ]; then s="\\s${s:1}"; fi
  printf '%s' "$s"
}

# Escape a value for a YAML double-quoted scalar.
yaml_dq() {
  local s=$1
  s=${s//\\/\\\\}
  s=${s//\"/\\\"}
  printf '%s' "$s"
}

ask() { # ask VAR "prompt" default
  local __var=$1 __prompt=$2 __def=${3-} __val
  read -r -p "$__prompt${__def:+ [$__def]}: " __val
  printf -v "$__var" '%s' "${__val:-$__def}"
}

ask_secret() { # ask_secret VAR "prompt" allow_empty
  local __var=$1 __prompt=$2 __empty=${3:-0} __a __b
  while true; do
    read -r -s -p "$__prompt: " __a; echo
    if [ -z "$__a" ]; then
      if [ "$__empty" = 1 ]; then printf -v "$__var" '%s' ""; return; fi
      echo "  (empty, try again)"; continue
    fi
    read -r -s -p "  again to confirm: " __b; echo
    [ "$__a" = "$__b" ] && break
    echo "  (did not match, try again)"
  done
  printf -v "$__var" '%s' "$__a"
}

collect_secrets() {
  # G5_UOG_USER / G5_UOG_PASS (old names G5_EDUROAM_USER / G5_EDUROAM_PASS still work)
  if [ -n "${G5_UOG_USER+x}${G5_EDUROAM_USER+x}" ]; then
    UOG_ID=${G5_UOG_USER:-${G5_EDUROAM_USER-}} UOG_PASS=${G5_UOG_PASS:-${G5_EDUROAM_PASS-}}
    HS_SSID=${G5_HOTSPOT_SSID-} HS_PASS=${G5_HOTSPOT_PASS-} TS_KEY=${G5_TAILSCALE_KEY-}
    say "using credentials from G5_* environment variables"
  else
    echo
    echo "Campus Wi-Fi (uog-wifi-secure) login: your Guelph central login ID, bare (no @uoguelph.ca)."
    echo "  Enter with no ID = no campus Wi-Fi (the card then has only the other network you give below)."
    # default login ID: first line of secrets/uog-user (gitignored), if present
    ask UOG_ID "Guelph login ID" "$(head -n1 "$REPO/secrets/uog-user" 2>/dev/null || true)"
    UOG_PASS=""
    if [ -n "$UOG_ID" ]; then ask_secret UOG_PASS "Guelph password (not shown)"; fi
    # Phone hotspot: silent low-priority fallback, off unless asked (default: campus Wi-Fi only).
    HS_SSID=${G5_HOTSPOT_SSID-} HS_PASS=${G5_HOTSPOT_PASS-}
    echo
    ask HS_YN "Add another Wi-Fi (phone hotspot or home network, WPA2 with a password)? (y/N)" "n"
    case "$HS_YN" in
      y|Y|yes)
        echo "  (2.4 GHz only: on iPhone turn on Maximize Compatibility)"
        # default hotspot name: first line of secrets/hotspot-ssid (gitignored), if present
        ask HS_SSID "hotspot name" "$(head -n1 "$REPO/secrets/hotspot-ssid" 2>/dev/null || true)"
        ask_secret HS_PASS "hotspot password (not shown)" ;;
    esac
    echo
    TS_SAVED="$REPO/secrets/tailscale-authkey"
    TS_KEY=""
    if [ -s "$TS_SAVED" ]; then
      ask TS_REUSE "Tailscale: use the key saved in secrets/tailscale-authkey? (Y/n)" "y"
      case "$TS_REUSE" in n|N|no) ;; *) TS_KEY=$(head -n1 "$TS_SAVED") ;; esac
    fi
    if [ -z "$TS_KEY" ]; then
      echo "Tailscale: opening the key page in your browser."
      echo "  1. Click 'Generate auth key'"
      echo "  2. Click 'Generate key', then 'Copy'"
      echo "  3. Paste it here (Enter to skip; the Pi then writes a login link to the card instead)"
      if [ -z "${G5_NO_OPEN-}" ]; then open "https://login.tailscale.com/admin/settings/keys" 2>/dev/null || true; fi
      ask_secret TS_KEY "Tailscale auth key (not shown)" 1
      if [ -n "$TS_KEY" ]; then
        mkdir -p "$REPO/secrets" && (umask 077; printf '%s\n' "$TS_KEY" >"$TS_SAVED") && chmod 600 "$TS_SAVED"
      fi
    fi
  fi
  UOG_ID=${UOG_ID%%@*}  # bare login ID: drop any @domain
  if [ -n "$UOG_ID" ] && [ -z "$UOG_PASS" ]; then die "Guelph password is empty"; fi
  if [ -z "$UOG_ID" ] && [ -z "$HS_SSID" ]; then
    echo "warning: no Wi-Fi given (no campus login, no other network): the Pi will only use Ethernet" >&2
  fi
  if [ -n "$HS_SSID" ] && [ ${#HS_PASS} -lt 8 ]; then die "hotspot password must be 8+ characters (WPA2)"; fi
}

collect_keys() {
  SSH_KEYS_YAML=""
  local f line body n=0 seen=""
  local files
  if [ -n "${G5_SSH_PUBKEYS:-}" ]; then
    files=("$G5_SSH_PUBKEYS")   # only this file: no access/ folder, no ~/.ssh (tests, other machines)
  else
    files=("$KEYDIR"/*.pub)
    if [ -f "$HOME/.ssh/id_ed25519.pub" ]; then files+=("$HOME/.ssh/id_ed25519.pub"); fi
  fi
  for f in "${files[@]}"; do
    [ -f "$f" ] || continue
    while IFS= read -r line || [ -n "$line" ]; do
      case "$line" in ssh-*|ecdsa-*|sk-*) ;; *) continue ;; esac
      body=$(echo "$line" | awk '{print $2}')
      case "$seen" in *"|$body|"*) continue ;; esac
      seen="$seen|$body|"
      SSH_KEYS_YAML+="    - \"$(yaml_dq "$line")\""$'\n'
      n=$((n + 1))
    done <"$f"
  done
  [ "$n" -gt 0 ] || die "no SSH public keys found (put one in $KEYDIR or ~/.ssh/id_ed25519.pub, or set G5_SSH_PUBKEYS)"
  SSH_KEYS_YAML=${SSH_KEYS_YAML%$'\n'}
  say "SSH keys: $n"
}

write_nm_profiles() { # write_nm_profiles BOOTDIR
  local d=$1/g5/secrets hs_uuid uog_uuid
  mkdir -p "$d"
  chmod 700 "$d" 2>/dev/null || true
  uog_uuid=$(uuidgen | tr '[:upper:]' '[:lower:]')
  CAMPUS_VALIDATE_LINES=""
  if [ "$CAMPUS_VALIDATE" = yes ]; then
    CAMPUS_VALIDATE_LINES=$'system-ca-certs=true\ndomain-suffix-match=uoguelph.ca\n'
  fi
  if [ -n "$UOG_ID" ]; then  # campus profile only when a login was given
  cat >"$d/uog-wifi-secure.nmconnection" <<EOF
# g5-robot: uog-wifi-secure (WPA2-Enterprise, PEAP + MSCHAPv2, bare login ID).
# Proven on an earlier Raspberry Pi on the same campus Wi-Fi (no certificate check = confirmed working):
# no server-certificate check. Primary network.
[connection]
id=uog-wifi-secure
uuid=$uog_uuid
type=wifi
autoconnect=true
autoconnect-priority=30
autoconnect-retries=0

[wifi]
mode=infrastructure
ssid=uog-wifi-secure
cloned-mac-address=permanent
powersave=2

[wifi-security]
key-mgmt=wpa-eap

[802-1x]
eap=peap;
identity=$(kf_escape "$UOG_ID")
phase2-auth=mschapv2
password=$(kf_escape "$UOG_PASS")
password-flags=0
$CAMPUS_VALIDATE_LINES
[ipv4]
dhcp-timeout=120
method=auto

[ipv6]
addr-gen-mode=default
method=auto
EOF
  fi
  if [ -n "$HS_SSID" ]; then
    hs_uuid=$(uuidgen | tr '[:upper:]' '[:lower:]')
    cat >"$d/hotspot.nmconnection" <<EOF
# g5-robot: phone hotspot, fallback (lower priority than uog-wifi-secure).
[connection]
id=hotspot
uuid=$hs_uuid
type=wifi
autoconnect=true
autoconnect-priority=10
autoconnect-retries=0

[wifi]
mode=infrastructure
ssid=$(kf_escape "$HS_SSID")
powersave=2

[wifi-security]
key-mgmt=wpa-psk
psk=$(kf_escape "$HS_PASS")

[ipv4]
method=auto

[ipv6]
addr-gen-mode=default
method=auto
EOF
  fi
  if [ -n "$TS_KEY" ]; then
    printf '%s\n' "$TS_KEY" >"$d/tailscale.key"
  fi
  chmod 600 "$d"/* 2>/dev/null || true
}

write_config() { # write_config BOOTDIR (mounted boot partition or dry-run folder)
  local b=$1 tmpl line
  [ -d "$b" ] || die "no such folder: $b"
  umask 077
  say "writing config to $b"
  mkdir -p "$b/g5"
  tmpl=$(cat "$FILES/user-data.tmpl")
  printf '%s\n' "${tmpl/@SSH_KEYS@/$SSH_KEYS_YAML}" >"$b/user-data"
  # cp -X (macOS) skips extended attributes, which would leave ._ files on the FAT card; GNU cp has no -X.
  local cpx=(cp); [ "$(uname)" = Darwin ] && cpx=(cp -X)
  "${cpx[@]}" "$FILES/g5/net-setup.sh" "$FILES/g5/firstboot.sh" "$FILES/g5/netdiag.sh" "$b/g5/"
  "${cpx[@]}" "$HERE/pi/g5-ta-kit" "$HERE/pi/g5-ts-join" "$FILES"/systemd/g5-*.service "$b/g5/"
  cat >"$b/g5/README.txt" <<'EOF'
g5-robot (ENGG*6090 Group 5) boot-partition files, written by pi/bringup/flash-sd.sh.
  firstboot.log  - log of the first boot (appears after first boot)
  netdiag.txt    - network report, refreshed ~3 min after every boot
  secrets/       - Wi-Fi profiles + Tailscale key; moved off this card on boot
EOF
  write_nm_profiles "$b"
  # Wi-Fi country on the kernel command line (as Raspberry Pi Imager does).
  if [ -f "$b/cmdline.txt" ]; then
    if ! grep -q 'cfg80211.ieee80211_regdom=' "$b/cmdline.txt"; then
      line=$(tr -d '\n' <"$b/cmdline.txt")
      printf '%s cfg80211.ieee80211_regdom=CA\n' "$line" >"$b/cmdline.txt"
    fi
  else
    echo "warning: $b/cmdline.txt not found; Wi-Fi country left to firstboot.sh" >&2
  fi
  find "$b" -maxdepth 3 -name '._*' -delete 2>/dev/null || true
  [ -f "$b/meta-data" ] || echo "warning: $b/meta-data missing (not a Raspberry Pi OS boot partition?)" >&2
}

# ---------- dry run -----------------------------------------------------------------

if [ -n "$DRY_DIR" ]; then
  mkdir -p "$DRY_DIR"
  collect_secrets
  collect_keys
  write_config "$DRY_DIR"
  say "dry run done: $DRY_DIR"
  exit 0
fi

# ---------- disk selection ----------------------------------------------------------

[ "$(uname)" = Darwin ] || die "this script is for macOS"
command -v xz >/dev/null || die "xz not found: brew install xz"

# One sudo prompt now, kept alive until the script ends.
say "sudo is needed to read/write the raw SD card (your Mac password)"
sudo -v
( while kill -0 $$ 2>/dev/null; do sudo -n true 2>/dev/null; sleep 50; done ) &
SUDO_KEEPALIVE=$!
trap 'kill "$SUDO_KEEPALIVE" 2>/dev/null || true' EXIT

plist_get() { plutil -extract "$2" raw -o - - <<<"$1" 2>/dev/null || true; }

ROOT_WHOLE=$(plist_get "$(diskutil info -plist /)" ParentWholeDisk)

check_disk() { # check_disk diskN -> sets DISK_SIZE; dies if unsafe
  local d=$1 info internal size proto media vp removable whole
  [[ "$d" =~ ^disk[0-9]+$ ]] || die "'$d' is not a whole-disk id like disk5"
  info=$(diskutil info -plist "$d") || die "no such disk: $d"
  whole=$(plist_get "$info" WholeDisk)
  internal=$(plist_get "$info" Internal)
  size=$(plist_get "$info" TotalSize)
  [ -n "$size" ] || size=$(plist_get "$info" Size)
  proto=$(plist_get "$info" BusProtocol)
  media=$(plist_get "$info" MediaName)
  vp=$(plist_get "$info" VirtualOrPhysical)
  removable=$(plist_get "$info" RemovableMedia)
  [ "$whole" = true ] || die "$d is not a whole disk"
  [ "$d" != "$ROOT_WHOLE" ] || die "$d holds the running macOS"
  [ "$vp" != Virtual ] || die "$d is a virtual disk (disk image?)"
  if [ "$internal" = true ]; then
    # The built-in SD slot of some Macs reports Internal=true; allow only that case.
    if [ "$proto" != "Secure Digital" ] || [ "$removable" != true ]; then
      die "$d is an internal disk ($media, $proto). Refusing."
    fi
  fi
  [ -n "$size" ] || die "cannot read the size of $d"
  [ "$size" -le "$MAX_BYTES" ] || die "$d is $((size / 1000000000)) GB (> 256 GB). Refusing: not an SD card?"
  [ "$size" -ge "$MIN_BYTES" ] || die "$d is too small ($((size / 1000000)) MB)"
  DISK_SIZE=$size
}

list_candidates() {
  local all d out=""
  all=$(diskutil list -plist physical | plutil -extract WholeDisks json -o - - | tr -d '[]"' | tr ',' ' ')
  for d in $all; do
    if (check_disk "$d") >/dev/null 2>&1; then out="$out $d"; fi
  done
  echo "$out"
}

DISK=${DISK#/dev/}
if [ -z "$DISK" ]; then
  CANDS=$(list_candidates)
  [ -n "${CANDS// /}" ] || die "no SD card found (internal disks and disks > 256 GB are skipped). Insert the card and retry."
  echo "Candidate disks:"
  for d in $CANDS; do diskutil list "$d"; done
else
  check_disk "$DISK"
  diskutil list "$DISK"
fi

echo
echo "This ERASES the whole disk you type. Check size, name and partitions above."
read -r -p "Type the disk id to write (e.g. disk5): " TYPED || TYPED=""
TYPED=${TYPED#/dev/}
[ -n "$TYPED" ] || die "nothing typed, stopping"
if [ -n "$DISK" ] && [ "$TYPED" != "$DISK" ]; then die "typed '$TYPED' but preselected '$DISK'. Stopping."; fi
DISK=$TYPED
check_disk "$DISK"
MEDIA=$(plist_get "$(diskutil info -plist "$DISK")" MediaName)
echo "Target: /dev/$DISK  $MEDIA  $((DISK_SIZE / 1000000000)) GB"

collect_secrets
collect_keys

# ---------- image -------------------------------------------------------------------

if [ "$CONFIG_ONLY" = 0 ]; then
  if [ -z "$IMAGE" ]; then
    IMAGE="$IMG_DIR/$IMG_NAME"
    # Reuse a copy already downloaded during kit setup, if there is one.
    alt="${G5_IMG_CACHE:-}/$IMG_NAME"  # optional folder holding an already downloaded image
    if [ ! -f "$IMAGE" ] && [ -n "${G5_IMG_CACHE:-}" ] && [ -f "$alt" ]; then IMAGE=$alt; fi
    if [ ! -f "$IMAGE" ]; then
      mkdir -p "$IMG_DIR"
      say "downloading $IMG_URL"
      curl -fL --progress-bar -o "$IMAGE.part" "$IMG_URL"
      mv "$IMAGE.part" "$IMAGE"
    fi
  fi
  [ -f "$IMAGE" ] || die "image not found: $IMAGE"
  if [ "$(basename "$IMAGE")" = "$IMG_NAME" ]; then
    say "checking image sha256"
    echo "$IMG_SHA256  $IMAGE" | shasum -a 256 -c - || die "checksum mismatch: delete $IMAGE and rerun"
  fi
  case "$IMAGE" in
    *.xz) IMG_BYTES=$(xz --robot --list "$IMAGE" | awk '$1=="totals"{print $5}'); CAT=(xz -dc "$IMAGE") ;;
    *.img) IMG_BYTES=$(wc -c <"$IMAGE" | tr -d ' '); CAT=(cat "$IMAGE") ;;
    *) die "image must be .img or .img.xz" ;;
  esac
  [ "$IMG_BYTES" -lt "$DISK_SIZE" ] || die "image ($IMG_BYTES bytes) does not fit on $DISK"
fi

# ---------- write -------------------------------------------------------------------

sudo -n true 2>/dev/null || sudo -v

# Optional backup of the old card (default no).
if [ "$CONFIG_ONLY" = 0 ]; then
  ask BK "Back up what is on the card now before erasing it? (y/N)" "n"
  case "$BK" in
    y|Y|yes)
      END=0
      for p in $(diskutil list -plist "$DISK" | plutil -extract AllDisks json -o - - | tr -d '[]"' | tr ',' ' '); do
        [ "$p" = "$DISK" ] && continue
        pi=$(diskutil info -plist "$p")
        off=$(plist_get "$pi" PartitionMapPartitionOffset); sz=$(plist_get "$pi" TotalSize)
        [ -n "$off" ] && [ -n "$sz" ] && [ $((off + sz)) -gt "$END" ] && END=$((off + sz))
      done
      [ "$END" -gt 0 ] || END=$DISK_SIZE
      BKDIR="$(cd "$REPO/.." && pwd)/robot-sw-backups"
      mkdir -p "$BKDIR"
      BKFILE="$BKDIR/sd-$(date +%Y%m%d-%H%M).img.gz"
      say "backing up $((END / 1048576)) MiB of /dev/$DISK to $BKFILE"
      diskutil unmountDisk "/dev/$DISK"
      sudo dd if="/dev/r$DISK" bs=1m count=$(( (END + 1048575) / 1048576 )) status=progress | gzip -1 >"$BKFILE"
      say "backup done: $(du -h "$BKFILE" | cut -f1)  $BKFILE" ;;
  esac
fi

if [ "$CONFIG_ONLY" = 0 ]; then
  say "unmounting $DISK"
  diskutil unmountDisk "/dev/$DISK"
  say "writing image to /dev/r$DISK (a few minutes; if macOS says the disk is not readable, click Ignore)"
  "${CAT[@]}" | sudo dd of="/dev/r$DISK" bs=4m status=progress
  sync
  if [ "$VERIFY" = 1 ]; then
    say "verifying (reading back ~$((IMG_BYTES / 1048576)) MiB; boot partition skipped, macOS touches it)"
    # shellcheck source=SCRIPTDIR/lib/verify.sh
    . "$HERE/lib/verify.sh"
    RAWDEV="/dev/r$DISK" SUDO=sudo
    UNMOUNT="diskutil unmountDisk /dev/$DISK"
    vrc=0
    verify_card >/dev/null 2>&1 || vrc=$?
    case "$vrc" in
      0) say "verify OK (partition table + root file system)" ;;
      2) echo "warning: could not read the image's partition table; verify skipped" >&2 ;;
      *) die "verify FAILED: card does not match the image outside the boot partition. Try another card or reader." ;;
    esac
  fi
  sleep 2
fi

say "mounting boot partition"
diskutil mountDisk "/dev/$DISK" >/dev/null 2>&1 || true
BOOT=""
for _ in 1 2 3 4 5 6 7 8 9 10; do
  BOOT=$(plist_get "$(diskutil info -plist "${DISK}s1" 2>/dev/null)" MountPoint)
  [ -n "$BOOT" ] && break
  sleep 1
  diskutil mount "${DISK}s1" >/dev/null 2>&1 || true
done
if [ -z "$BOOT" ] || [ ! -f "$BOOT/cmdline.txt" ]; then die "boot partition of $DISK did not mount (expected bootfs with cmdline.txt)"; fi

write_config "$BOOT"
sync
say "boot partition now has:"
ls -la "$BOOT/g5" "$BOOT/user-data"
diskutil eject "/dev/$DISK"
say "done. Put the card in the Pi and power it. Next: docs/REBUILD-PI.md step 2 (first boot)."
