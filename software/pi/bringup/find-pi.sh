#!/usr/bin/env bash
# find-pi.sh: where is g5-robot? Tries Tailscale, then mDNS (g5-robot.local), then says
# what to try next. Read-only.
set -uo pipefail
NAME=${1:-g5-robot}
TS=$(command -v tailscale || echo /Applications/Tailscale.app/Contents/MacOS/Tailscale)

echo "== Tailscale"
if [ -x "$TS" ] || command -v tailscale >/dev/null; then
  line=$("$TS" status 2>/dev/null | awk -v n="$NAME" '$2==n')
  if [ -n "$line" ]; then
    echo "$line"
    ip=$(echo "$line" | awk '{print $1}')
    case "$line" in
      *offline*) echo "-> on the tailnet but offline (not booted, no Wi-Fi, or Tailscale not up yet)" ;;
      *) echo "-> ssh robot@$NAME   (or ssh robot@$ip)"
         ssh -o BatchMode=yes -o ConnectTimeout=6 "robot@$ip" true 2>/dev/null && echo "   ssh works" || echo "   ssh did not answer yet" ;;
    esac
  else
    echo "not on your tailnet (no auth key given, or first boot not finished: allow 15 min)"
  fi
else
  echo "tailscale CLI not found on this Mac"
fi

echo "== mDNS ($NAME.local; works on hotspot / Ethernet / home Wi-Fi, not across campus Wi-Fi)"
addr=$( (dscacheutil -q host -a name "$NAME.local" 2>/dev/null | awk '/ip_address/{print $2; exit}') )
if [ -n "$addr" ] && ping -c1 -t2 "$addr" >/dev/null 2>&1; then
  echo "$NAME.local = $addr -> ssh robot@$NAME.local"
else
  echo "$NAME.local not found"
fi

cat <<'EOF'
== Next
- Not found anywhere: wait (first boot takes 5-15 min), then pull the SD card and read
  bootfs/g5/netdiag.txt and bootfs/g5/firstboot.log (docs/REBUILD-PI.md, step 3).
- Phone hotspot: the phone's hotspot screen lists g5-robot and its IP.
- Ethernet: cable to the Mac + Internet Sharing, then ssh robot@g5-robot.local.
EOF
