G5 robot - TA card kit
======================

This folder lets you give yourself access to the robot's Raspberry Pi
without a keyboard or screen. You edit files on the SD card from your laptop.

1. Power the robot off. Put its SD card in your laptop. The card's first
   partition shows up as a drive named "bootfs".
2. Copy this whole folder onto the card as  bootfs/g5/ta/
3. Fill in only the files you need, then remove ".example" from their names:
     authorized_keys   your SSH public key(s), e.g. the contents of
                       ~/.ssh/id_ed25519.pub (one key per line)
     wifi.txt          a simple Wi-Fi network (phone hotspot, home WPA2/WPA3):
                       SSID=<network name>  and  PSK=<password>
     *.nmconnection    a full NetworkManager profile. Use
                       wifi-hotspot.nmconnection.example (WPA-Personal) or
                       wifi-enterprise.nmconnection.example (eduroam style,
                       PEAP/MSCHAPv2). Keep the .nmconnection ending.
     tailscale.key     a Tailscale auth key, one line (optional)
     panel-lan         an EMPTY file. See panel-lan.example.
   Files that still end in .example, and this README, are ignored.
4. Eject the card safely, put it back in the robot and power it on.

What happens at boot
- Before the network starts, the robot reads bootfs/g5/ta/.
- SSH keys are added for user "robot". Wi-Fi profiles are installed.
- The Tailscale key is moved off the card; the robot joins your tailnet
  as "g5-robot" (it keeps trying for up to 15 minutes).
- Secret files (keys, Wi-Fi, Tailscale key) are erased from the card
  after use. Nothing on the card is ever run as a program.

Where to see the result
- Put the card back in your laptop and open  bootfs/g5/ta-status.txt
  It lists: time, keys added, Wi-Fi profiles, Tailscale state and
  address, dashboard mode, the robot's local IP addresses, last error.
  It never contains passwords or keys.

Connecting
- SSH:        ssh robot@<robot-ip>
- Dashboard:  http://g5-robot:8090 (Tailscale), or through an SSH tunnel:
              ssh -L 8090:127.0.0.1:8090 robot@<robot-ip>
              then open http://localhost:8090
- With panel-lan: http://<robot-ip>:8090 from the same network.

Safety of panel-lan
- Without it, the dashboard only answers on the robot itself and over
  Tailscale. That is the safe default.
- With it, anyone on the same local network can open the dashboard and
  drive the robot. It still refuses public internet addresses. Use it
  only on a network you trust (e.g. your own phone hotspot), and delete
  the panel-lan file when done (the change applies at the next boot).
