#!/usr/bin/env bash
# provision.sh: dev tooling for g5-robot. Run ON THE PI as root; re-runnable (idempotent).
#   From the Mac: just pi-provision        (copies this file, runs it with sudo)
# Does: apt packages (camera/vision, serial, I2C), espflash (prebuilt, pinned + SHA-256),
# udev rule /dev/esp32 (CH343 1a86:55d3), groups for robot, camera, I2C, journald cap,
# NTP, swap check. Log: /var/log/g5-provision.log
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run as root: sudo bash $0" >&2; exit 1; }
USER_NAME=${G5_USER:-robot}
LOG=/var/log/g5-provision.log
exec > >(tee -a "$LOG") 2>&1
step() { echo "== $(date -Is) $*"; }

ESPFLASH_VER=4.7.0
ESPFLASH_URL="https://github.com/esp-rs/espflash/releases/download/v$ESPFLASH_VER/espflash-aarch64-unknown-linux-gnu.zip"
ESPFLASH_SHA256=3158e1c78f3e80ad0389c1d925b69736e1955a60b3cadf932e6d0d74d731b448

step "provision start ($(hostname), $(uname -m))"
[ "$(uname -m)" = aarch64 ] || echo "warning: not aarch64; espflash binary will not run"

step "apt packages"
export DEBIAN_FRONTEND=noninteractive
apt-get update -q
# --no-install-recommends keeps desktop/GUI pieces of picamera2 off a Lite image.
apt-get install -y -q --no-install-recommends \
  git rsync curl unzip i2c-tools picocom minicom socat \
  python3-serial python3-numpy python3-picamera2 python3-opencv python3-venv python3-pip \
  rpicam-apps-lite systemd-timesyncd

step "Wi-Fi: remove eduroam profile (not used; older cards have it)"
nmcli connection delete eduroam 2>/dev/null || true

step "espflash $ESPFLASH_VER"
if [ "$(/usr/local/bin/espflash --version 2>/dev/null | awk '{print $2}')" != "$ESPFLASH_VER" ]; then
  tmp=$(mktemp -d)
  curl -fsSL -o "$tmp/espflash.zip" "$ESPFLASH_URL"
  echo "$ESPFLASH_SHA256  $tmp/espflash.zip" | sha256sum -c -
  unzip -o -q "$tmp/espflash.zip" -d "$tmp"
  install -m 755 "$tmp/espflash" /usr/local/bin/espflash
  rm -rf "$tmp"
fi
/usr/local/bin/espflash --version

step "udev rule /dev/esp32"
cat >/etc/udev/rules.d/99-g5-esp32.rules <<'EOF'
# g5-robot: Freenove ESP32-S3 "UART" USB-C port = WCH CH343 (1a86:55d3), cdc_acm -> ttyACM*.
# Stable name /dev/esp32. Tell ModemManager (if ever installed) to leave it alone.
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", SYMLINK+="esp32", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
EOF
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty || true

step "groups for $USER_NAME"
for g in dialout video i2c gpio plugdev; do
  getent group "$g" >/dev/null && usermod -aG "$g" "$USER_NAME"
done
id "$USER_NAME"

step "camera + I2C"
CFG=/boot/firmware/config.txt
grep -q '^camera_auto_detect=1' "$CFG" || { echo "camera_auto_detect=1" >>"$CFG"; echo "(config.txt changed: reboot needed)"; }
raspi-config nonint do_i2c 0 || true
# Power: the Pi 3B+ sits at the under-voltage edge on the supplies used; Bluetooth is unused.
# More cuts (HDMI off, Ethernet off when no cable at boot): pi/bringup/power-cuts.sh (separate on purpose).
grep -q '^dtoverlay=disable-bt' "$CFG" || { echo "dtoverlay=disable-bt" >>"$CFG"; echo "(config.txt changed: reboot needed)"; }
systemctl disable --now bluetooth 2>/dev/null || true

step "journald cap"
mkdir -p /etc/systemd/journald.conf.d
cat >/etc/systemd/journald.conf.d/10-g5.conf <<'EOF'
# g5-robot: keep the SD card from filling with logs
[Journal]
SystemMaxUse=100M
RuntimeMaxUse=30M
MaxRetentionSec=2week
EOF
systemctl restart systemd-journald

step "NTP"
timedatectl set-ntp true || true
systemctl enable --now systemd-timesyncd || true
timedatectl show -p NTPSynchronized -p Timezone || true

step "swap (rpi-swap defaults: zram on 1 GB Pi; not changed)"
swapon --show || true
zramctl 2>/dev/null || true

mkdir -p /etc/g5
date -Is >/etc/g5/provisioned
step "provision done (log out and back in for new groups; reboot if config.txt changed)"
ls -l /dev/esp32 2>/dev/null || echo "/dev/esp32 not present (ESP32 not plugged in?)"
