#!/bin/sh
# g5-robot network report -> /boot/firmware/g5/netdiag.txt (readable on any computer:
# pull the SD card and open the "bootfs" drive). Runs ~3 min after every boot
# (g5-netdiag.timer) and at the end of first boot. Contains no passwords.
OUT=/boot/firmware/g5/netdiag.txt
{
  echo "g5-robot netdiag  $(date -Is)  up $(cut -d' ' -f1 /proc/uptime)s"
  echo "== hostname: $(hostname)"
  echo "== first boot done: $( [ -f /etc/g5/firstboot.done ] && echo yes || echo NO )"
  echo "== ip -br addr"; ip -br addr
  echo "== ip route"; ip route
  echo "== nmcli general"; nmcli general 2>&1
  echo "== nmcli connections"; nmcli -f NAME,TYPE,DEVICE,STATE,AUTOCONNECT-PRIORITY connection show 2>&1
  echo "== nmcli devices"; nmcli device 2>&1
  echo "== rfkill"; rfkill list 2>&1
  echo "== regdom"; iw reg get 2>&1 | head -3
  echo "== visible Wi-Fi"; nmcli -f SSID,CHAN,SIGNAL,SECURITY device wifi list 2>&1 | head -25
  echo "== internet"; curl -sS -o /dev/null -w "%{http_code} in %{time_total}s\n" --max-time 8 https://deb.debian.org/ 2>&1
  echo "== time"; timedatectl show -p NTPSynchronized -p TimeUSec 2>&1
  echo "== tailscale"; tailscale status 2>&1 | head -20; tailscale ip -4 2>&1
  echo "== ssh"; systemctl is-active ssh 2>&1
  echo "== failed units"; systemctl --failed --no-legend 2>&1
  echo "== cloud-init"; cloud-init status --long 2>&1 | head -15
  echo "== NetworkManager / wpa_supplicant log (this boot, last 120 lines)"
  journalctl -b -u NetworkManager -u wpa_supplicant --no-pager -o short-monotonic 2>&1 | tail -120
} >"$OUT.tmp" 2>&1
mv "$OUT.tmp" "$OUT"
# Tailscale not logged in yet? Put the login link where the owner can read it from the card.
TSL=/boot/firmware/g5/tailscale-login.txt
url=$(tailscale status 2>&1 | grep -o 'https://login.tailscale.com/[^ ]*' | head -n1)
if [ -n "$url" ]; then
  printf 'g5-robot Tailscale login (%s)\nOpen this link on any computer and approve g5-robot:\n%s\n' "$(date -Is)" "$url" >"$TSL"
else
  rm -f "$TSL"
fi
sync
