#!/bin/sh
# g5-robot network setup. Runs on every boot (cloud-init bootcmd on first boot,
# then g5-net-setup.service). Idempotent.
#  - unblocks Wi-Fi (rfkill) and sets country CA
#  - moves Wi-Fi profiles (*.nmconnection) and the Tailscale key from the FAT boot
#    partition (world-readable) to root-only places, then deletes them from the card.
# To change Wi-Fi later: put new files in /boot/firmware/g5/secrets/ (flash-sd.sh
# --config-only does this) and reboot.
set -u
SRC=/boot/firmware/g5
NMDIR=/etc/NetworkManager/system-connections
umask 077

rfkill unblock wifi 2>/dev/null || true
for f in /var/lib/systemd/rfkill/*:wlan; do
  [ -e "$f" ] && echo 0 >"$f"
done
iw reg set CA 2>/dev/null || true

mkdir -p /etc/g5 && chmod 700 /etc/g5

moved=0
if [ -d "$SRC/secrets" ]; then
  for f in "$SRC"/secrets/*.nmconnection; do
    [ -f "$f" ] || continue
    install -m 600 -o root -g root "$f" "$NMDIR/$(basename "$f")"
    shred -u "$f" 2>/dev/null || rm -f "$f"
    moved=1
    echo "g5-net-setup: installed $(basename "$f")"
  done
  if [ -f "$SRC/secrets/tailscale.key" ]; then
    install -m 600 -o root -g root "$SRC/secrets/tailscale.key" /etc/g5/tailscale.key
    shred -u "$SRC/secrets/tailscale.key" 2>/dev/null || rm -f "$SRC/secrets/tailscale.key"
    echo "g5-net-setup: staged tailscale key"
  fi
  rm -f "$SRC"/secrets/._* 2>/dev/null
  rmdir "$SRC/secrets" 2>/dev/null || true
fi

if [ "$moved" = 1 ]; then
  nmcli connection reload 2>/dev/null || true
fi

# TA card kit (bootfs/g5/ta/): g5-ta-kit.service is the main path; this is the fallback.
if [ -x /usr/local/sbin/g5-ta-kit ]; then
  /usr/local/sbin/g5-ta-kit || echo "g5-net-setup: g5-ta-kit failed"
elif [ -f /boot/firmware/g5/g5-ta-kit ]; then
  sh /boot/firmware/g5/g5-ta-kit --install || echo "g5-net-setup: g5-ta-kit --install failed"
  if [ -x /usr/local/sbin/g5-ta-kit ]; then
    /usr/local/sbin/g5-ta-kit || echo "g5-net-setup: g5-ta-kit failed"
  fi
fi
exit 0
