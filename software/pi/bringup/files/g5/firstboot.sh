#!/bin/bash
# g5-robot first boot. Run once, as root, by cloud-init runcmd (end of first boot).
# Log: /var/log/g5-firstboot.log, copied to /boot/firmware/g5/firstboot.log.
# Order: services that help debugging -> wait for internet -> Tailscale -> small apt
# packages. Heavy dev tooling is pi/bringup/provision.sh (run later over SSH).
set -u
G5=/boot/firmware/g5
LOG=/var/log/g5-firstboot.log
exec >>"$LOG" 2>&1
step() { echo "== $(date -Is) $*"; }
# shellcheck disable=SC2317,SC2329  # called by the EXIT trap (SC2317 in shellcheck 0.9, SC2329 in 0.11)
finish() {
  step "running netdiag"
  /usr/local/sbin/g5-netdiag || true
  cp "$LOG" "$G5/firstboot.log" 2>/dev/null || true
  sync
}
trap finish EXIT

step "first boot start"
raspi-config nonint do_wifi_country CA || echo "warn: do_wifi_country failed"
raspi-config nonint do_i2c 0 || echo "warn: do_i2c failed"   # active after next reboot

step "installing g5-net-setup + g5-netdiag services"
install -m 755 "$G5/net-setup.sh" /usr/local/sbin/g5-net-setup
install -m 755 "$G5/netdiag.sh" /usr/local/sbin/g5-netdiag
cat >/etc/systemd/system/g5-net-setup.service <<'EOF'
[Unit]
Description=g5-robot: move Wi-Fi profiles and keys off the boot partition
DefaultDependencies=no
RequiresMountsFor=/boot/firmware
After=local-fs.target
Before=NetworkManager.service
ConditionPathExists=/boot/firmware/g5/secrets

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/g5-net-setup

[Install]
WantedBy=multi-user.target
EOF
cat >/etc/systemd/system/g5-netdiag.service <<'EOF'
[Unit]
Description=g5-robot: write network report to /boot/firmware/g5/netdiag.txt

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/g5-netdiag
EOF
cat >/etc/systemd/system/g5-netdiag.timer <<'EOF'
[Unit]
Description=g5-robot: network report 3 min after boot

[Timer]
OnBootSec=3min

[Install]
WantedBy=timers.target
EOF
# Campus retry at most hourly: NetworkManager stops retrying after an 802.1X password
# failure; this tries once an hour so a wrong/changed password cannot lock the account.
cat >/usr/local/sbin/g5-wifi-retry <<'EOF'
#!/bin/sh
[ "$(nmcli -g GENERAL.STATE connection show uog-wifi-secure 2>/dev/null)" = activated ] && exit 0
nmcli connection show uog-wifi-secure >/dev/null 2>&1 || exit 0
logger -t g5-wifi-retry "uog-wifi-secure not active, trying once"
nmcli -w 180 connection up uog-wifi-secure || logger -t g5-wifi-retry "failed"
EOF
chmod 755 /usr/local/sbin/g5-wifi-retry
cat >/etc/systemd/system/g5-wifi-retry.service <<'EOF'
[Unit]
Description=g5-robot: try uog-wifi-secure once if it is not up

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/g5-wifi-retry
EOF
cat >/etc/systemd/system/g5-wifi-retry.timer <<'EOF'
[Unit]
Description=g5-robot: campus Wi-Fi retry, at most hourly

[Timer]
OnBootSec=60min
OnUnitActiveSec=60min

[Install]
WantedBy=timers.target
EOF
systemctl daemon-reload
systemctl enable g5-net-setup.service g5-netdiag.timer g5-wifi-retry.timer

step "waiting for internet (up to 15 min)"
online=0
for _ in $(seq 1 90); do
  if curl -fsS -o /dev/null --max-time 8 https://pkgs.tailscale.com/; then online=1; break; fi
  sleep 10
done
if [ "$online" != 1 ]; then
  step "NO INTERNET after 15 min. Tailscale and packages skipped. Fix Wi-Fi, then run: sudo bash $G5/firstboot.sh"
  exit 1
fi
nmcli -f NAME,DEVICE,STATE connection show --active || true

step "installing Tailscale (apt repo pkgs.tailscale.com/stable/raspbian trixie)"
if ! command -v tailscale >/dev/null; then
  curl -fsSL https://pkgs.tailscale.com/stable/raspbian/trixie.noarmor.gpg \
    -o /usr/share/keyrings/tailscale-archive-keyring.gpg
  curl -fsSL https://pkgs.tailscale.com/stable/raspbian/trixie.tailscale-keyring.list \
    -o /etc/apt/sources.list.d/tailscale.list
  if ! { apt-get update -q && apt-get install -y -q tailscale; }; then
    curl -fsSL https://tailscale.com/install.sh | sh
  fi
fi
systemctl enable --now tailscaled || true
if [ -s /etc/g5/tailscale.key ]; then
  step "tailscale up (auth key)"
  if tailscale up --auth-key=file:/etc/g5/tailscale.key --hostname=g5-robot --ssh=false \
     || tailscale up --auth-key="$(cat /etc/g5/tailscale.key)" --hostname=g5-robot --ssh=false; then
    shred -u /etc/g5/tailscale.key
    tailscale ip -4 || true
  else
    step "tailscale up FAILED (key kept in /etc/g5/tailscale.key; retry: sudo tailscale up --auth-key=file:/etc/g5/tailscale.key --hostname=g5-robot)"
  fi
else
  step "no Tailscale key given: writing the login link to $G5/tailscale-login.txt"
  timeout 60 tailscale up --hostname=g5-robot --ssh=false --timeout=50s >/tmp/ts-up.txt 2>&1 || true
  /usr/local/sbin/g5-netdiag || true   # writes tailscale-login.txt
  grep -o 'https://login.tailscale.com/[^ ]*' /tmp/ts-up.txt | head -1 || true
fi

step "apt basics"
apt-get update -q || true
DEBIAN_FRONTEND=noninteractive apt-get install -y -q git rsync i2c-tools picocom minicom python3-serial || echo "warn: apt basics failed"

mkdir -p /etc/g5
date -Is >/etc/g5/firstboot.done
step "first boot done"
exit 0
