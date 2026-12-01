# TA guide: connect to the robot and use the dashboard

This guide is for someone who has the robot (or only this repository) and a laptop.
It shows three ways in. Pick the first one that fits.

## What you are connecting to

| Part | What it does |
|---|---|
| Raspberry Pi 3B+, host name `g5-robot` | Runs the robot software and the web dashboard on port **8090**. User `robot`, login with an SSH key only (no password). |
| ESP32-S3 board | Runs the motors, encoders, distance sensors, colour sensor and arm servos. The Pi talks to it over USB. |
| Dashboard | A web page served by the Pi (`software/pi/panel/`). Every control is described in [DASHBOARD.md](DASHBOARD.md). |

![The three routes to the dashboard](images/ta_access.png)

| Route | You need | Best for |
|---|---|---|
| 1. Your own Tailscale account | The robot, an SD card reader, a free Tailscale account, a Wi-Fi with internet (phone hotspot is fine) | Using the robot from anywhere, with every control (recommended) |
| 2. Same network, no Tailscale | The robot, an SD card reader, a phone hotspot or an Ethernet cable | Using the robot in the same room without any account |
| 3. No robot: simulator | Only a laptop (macOS or Linux) | Trying every page of the dashboard against a simulated robot |

**Safety first.** The robot moves. Keep it on the floor or with the wheels off the ground. **STOP** is the red header button,
or the **Esc** key, or **Space** (when you are not typing). STOP turns the motors off and makes the arm go limp, so the arm
drops anything it holds. Details: [DASHBOARD.md](DASHBOARD.md).

**Power switch (the physical stop).** A rocker switch sits after the 15 A fuse on the battery line; it cuts the motor driver, the
servo supply and the 5 V regulator, so the wheels and the arm lose power. It does not switch off the Raspberry Pi, which runs from its
own power bank, and the ESP32 board stays powered through the Pi's USB cable while the Pi is on ([electrical/netlist.csv](../electrical/netlist.csv)
nets +12V_SW and +5V_USB_PI, [HARDWARE.md](HARDWARE.md) power table). Its exact position on the body is not recorded in the drawings (the parts list marks the
switch model as assumed). The rear photo [robot_rear34.jpg](../media/photos/robot_rear34.jpg) shows a black rocker in a white screwed frame,
low on the rear face under the white trim. If you cannot find or reach the switch, pull the battery plug.

> **Battery.** A 3-cell (3S) LiPo, 11.1 V nominal, 4000 mAh ([HARDWARE.md](HARDWARE.md)). The dashboard shows the battery voltage
> (battery_mv) on the **Test** tab, under Sensors, but this firmware does not measure it (it always sends none, so the row shows "-"):
> check the pack with a LiPo voltage checker or the charger. General LiPo practice,
> not a measured limit of this robot: stop and recharge at about 10.5 V (3.5 V per cell); charge only with a balance charger;
> unplug the pack when the robot is stored; do not use a swollen or damaged pack. Battery runtime is not recorded.

**SD card dead, or you want your own card?** [REBUILD-PI.md](REBUILD-PI.md) rebuilds the Pi from a blank card to a working dashboard, using only files in this repository.

## The SD card kit (used by routes 1 and 2)

The Pi has no password and no screen output, so you give it your SSH key and your Wi-Fi through its SD card.

1. Turn the robot off. Take the micro-SD card out of the Pi and put it in your laptop.
2. The card shows a drive called **bootfs**. Open it. You will see a folder `g5/`.
3. Copy the folder `software/pi/bringup/ta-kit/` from this repository onto the card as `bootfs/g5/ta/`
   (if `g5/ta/` is already there, use it). It holds templates that end in `.example` and a `README.txt`.
4. Add the real files you need (no `.example` at the end):

| File in `bootfs/g5/ta/` | Put in it | Needed for |
|---|---|---|
| `authorized_keys` | Your SSH public key, for example the one line from `~/.ssh/id_ed25519.pub`. Several keys = several lines. | SSH (routes 1 and 2) |
| `wifi.txt` | Two lines: `SSID=<network name>` and `PSK=<password>`. For WPA2/WPA3-Personal networks such as a phone hotspot. | Wi-Fi |
| `<name>.nmconnection` | A full NetworkManager Wi-Fi profile, for networks that need a user name (copy `wifi-enterprise.nmconnection.example` and fill it in). | Wi-Fi with a login |
| `tailscale.key` | One line: a Tailscale auth key (route 1, step 1). | Route 1 only |
| `panel-lan` | Nothing (an empty file). It lets the dashboard answer on the local network. | Route 2b only |

5. Eject the card safely, put it back in the Pi.

What the robot does with it at every boot (`software/pi/bringup/pi/g5-ta-kit`):
- adds the keys to the `robot` user, installs the Wi-Fi profile, stages the Tailscale key;
- **deletes** `authorized_keys`, `wifi.txt`, `*.nmconnection` and `tailscale.key` from the card after reading them
  (so you need to copy them again if you want to change them); `panel-lan` and the templates stay;
- writes a report to `bootfs/g5/ta-status.txt`: time, how many keys were added, Wi-Fi profiles installed,
  Tailscale state and address, dashboard mode, local network addresses and the last error. It holds no passwords.

The Pi also writes `bootfs/g5/netdiag.txt` about 3 minutes after every boot (`software/pi/bringup/files/g5/netdiag.sh`):
network addresses, Wi-Fi state, visible networks and Tailscale state. Both files can be read on any laptop by
pulling the card.

## Route 1: your own Tailscale account (recommended)

Tailscale makes a private network between your laptop and the robot that works across Wi-Fi networks, including
networks that block connections between devices.

### Prerequisites
- A free Tailscale account (Personal plan: https://tailscale.com/pricing) and Tailscale on your laptop, signed in
  (https://tailscale.com/download).
- An SSH key pair on your laptop (`ssh-keygen -t ed25519` makes one).
- A Wi-Fi with internet the robot can join: a phone hotspot is simplest.
- An SD card reader.

### Steps
1. In the Tailscale admin console open **Settings > Keys > Generate auth key**. Choose one-off, pre-approved, any expiry
   from 1 to 90 days. Do not tick Ephemeral (the robot would disappear from your network when it is off).
   Copy the key. (https://tailscale.com/kb/1085/auth-keys)
2. Fill the card kit (section above): `tailscale.key` (the key on one line), `authorized_keys` and `wifi.txt`.
3. Put the card back. Switch the robot battery on, then plug the power bank into the Pi.
4. Wait about 2 minutes. The robot joins Wi-Fi, then joins your tailnet as `g5-robot`
   (`software/pi/bringup/pi/g5-ts-join`: it retries for up to 15 minutes and deletes the key after a successful join).
5. On your laptop run `tailscale status`. A line with `g5-robot` should appear (https://tailscale.com/kb/1080/cli).
6. In the admin console, **Machines > g5-robot > ... > Disable key expiry**. Without this the robot drops off after
   180 days (https://tailscale.com/kb/1028/key-expiry).
7. Open **http://g5-robot:8090** in a browser.
8. SSH: `ssh robot@g5-robot`.

Short name or full name: `g5-robot` works inside your own tailnet when MagicDNS is on (the default for new tailnets).
If it does not resolve, use the full name `http://g5-robot.<your-tailnet>.ts.net:8090` or the robot's Tailscale
address from `tailscale status` (`http://<tailscale-ip>:8090`). If your tailnet already had a machine called
`g5-robot`, the robot gets a name like `g5-robot-1` (https://tailscale.com/kb/1081/magicdns,
https://tailscale.com/kb/1098/machine-names). Then use the address: the dashboard only accepts the names `g5-robot`,
`g5-robot.<your-tailnet>.ts.net` and Tailscale addresses (`software/pi/panel/g5panel.py`, Host check), so rename or
remove the old machine to get `g5-robot` back.

### Check that it worked
1. `curl http://g5-robot:8090/health` prints a line starting `{"ok": true, "robotd": true` (robotd = the robot program
   that talks to the ESP32).
2. In the dashboard header the **robotd** and **link** pills are green.
3. `ssh robot@g5-robot 'systemctl is-active robotd g5-panel'` prints `active` twice.

### What works, what does not
- Works: every dashboard control, the camera, SSH, from any network with internet.
- The AI bottle detector does not work unless you run your own (see "AI bottle detector" below). The robot then uses
  its colour finder and front distance sensor.

### Troubleshooting
| What you see | What to do |
|---|---|
| `g5-robot` never shows in `tailscale status` | Unplug the Pi (you cannot shut it down cleanly when you cannot reach it), take the card out and read `g5/ta-status.txt` and `g5/netdiag.txt`. Look for the Wi-Fi state, "internet" and "tailscale" lines and the last error. |
| ta-status says the Wi-Fi profile was installed but netdiag shows no address | Wrong SSID or password, or a 5 GHz-only / captive-portal network. Fill `wifi.txt` again (it was deleted after use) and reboot. |
| ta-status shows a Tailscale error about the key | The key expired or was already used. Make a new one, put `tailscale.key` on the card again, reboot. |
| The page does not load but SSH works | Check `curl http://g5-robot:8090/health`. On the robot: `systemctl status g5-panel`. If the robot just joined a new tailnet, reboot once (the dashboard is also restarted after a join). |
| No `g5/ta-status.txt` on the card after a boot | The card kit is not installed on this card (an older or a different card). Rebuild the card with [REBUILD-PI.md](REBUILD-PI.md), which installs the kit. |
| "Host header not allowed" or "client address not allowed" | Use one of the addresses above (short name, full `.ts.net` name or Tailscale address), or the SSH tunnel of route 2a. |

## Route 2: same network, no Tailscale

Use this when your laptop and the robot are on the same network you control: a phone hotspot, or an Ethernet cable.
You still need the card kit for your SSH key (`authorized_keys`) and, for Wi-Fi, `wifi.txt`.

**Campus Wi-Fi often blocks connections between devices.** Use a phone hotspot or Ethernet instead.

**Ethernet: plug the cable in before you power the Pi.** To save power the robot switches `eth0` off for the whole boot
if no cable is seen in the first 20 seconds (`software/pi/bringup/files/power-cuts/g5-eth-off`). The other end needs
a DHCP server: a router, or your laptop with Internet Sharing turned on.

### Find the robot's address (`<robot-ip>`)
Any one of these:
1. Pull the card and read `g5/ta-status.txt` (local addresses) or `g5/netdiag.txt` (section `== ip -br addr`, line
   `wlan0` for Wi-Fi or `eth0` for Ethernet). Example: `wlan0 UP 192.0.2.23/24` means `<robot-ip>` is `192.0.2.23`.
2. The list of connected devices on your phone hotspot or router.
3. `g5-robot.local`, only if the card has the avahi-daemon (mDNS) service. Not every card does: use the address
   if the name does not resolve.

### 2a. SSH tunnel (recommended)
The dashboard keeps listening only on the robot itself; SSH carries it to your laptop.
1. `ssh -L 8090:127.0.0.1:8090 robot@<robot-ip>`
2. Leave that terminal open. Open **http://localhost:8090**.

### 2b. Dashboard on the local network (`panel-lan` flag)
1. Put an empty file `panel-lan` in `bootfs/g5/ta/` (template: `panel-lan.example`) and boot.
2. Open **http://<robot-ip>:8090** (or `http://g5-robot.local:8090` if mDNS works).

**Warning:** the dashboard has no password. With `panel-lan` anyone on that network can drive the robot and move the arm.
Use it only on your own hotspot. Delete `panel-lan` from the card to turn it off at the next boot.
The seat is first come, first served: Take control on a second browser takes the seat once the driver's page closes or idles 15 s. Pages and `/health` see only a short tag for the driver, never its client ID.
With the flag the dashboard accepts clients from private address ranges only (`10.0.0.0/8`, `172.16.0.0/12`,
`192.168.0.0/16`), plus the robot itself and Tailscale.

### Check that it worked
1. `curl http://localhost:8090/health` (2a) or `curl http://<robot-ip>:8090/health` (2b) prints `{"ok": true, "robotd": true ...`.
2. **robotd** and **link** pills are green.

### What works, what does not
- Works: every dashboard control and the camera.
- No internet on the robot = no AI detector (colour finder fallback), and the Pi clock may be wrong until it gets internet.

### Troubleshooting
| What you see | What to do |
|---|---|
| `ssh: connect ... timed out` | Wrong address, or the network blocks device-to-device traffic. Use a phone hotspot or Ethernet. |
| `Permission denied (publickey)` | Your key is not on the robot. Check the line `ssh keys: N added, ...` in `ta-status.txt`. Put `authorized_keys` on the card again and reboot. Use the matching private key (`ssh -i ~/.ssh/id_ed25519 ...`). |
| Ethernet: no address in netdiag | The cable was plugged in after power-on, or nothing on the cable hands out addresses. Plug in first, then power on. |
| 2b: "client address not allowed" | Your laptop is not in a private address range, or `panel-lan` was not on the card at boot. Use 2a. |
| `bind: Address already in use` on 2a | Something on your laptop already uses port 8090. Use `ssh -L 18090:127.0.0.1:8090 ...` and open http://localhost:18090. |

## Route 3: no robot, simulator on a laptop

The simulator runs the real robot program against a simulated robot and maze, with the same dashboard.
Steps: [SIMULATOR.md](SIMULATOR.md).

## Camera

The camera service (`g5-vision`) opens the camera only while it is needed. If the Camera tab or the Drive tab camera
says `camera service not reachable ... Start it: just pi-vision on`, start it:
- on the robot: `ssh robot@<robot-host> bash /opt/g5/bin/g5-vision-ctl on`
  (`software/tools/pi/g5-vision-ctl`: tells the robot program vision is wanted, then starts the service);
- or from `software/` on your laptop: `G5_HOST=robot@<robot-host> just pi-vision on` (`software/tools/pi-vision.sh`).

`<robot-host>` is `g5-robot` (route 1) or `<robot-ip>` (route 2). Use `off` to stop it and `status` to check.
Do not use a bare `systemctl start g5-vision`: the robot program must be told too.

## AI bottle detector

The bottle detector is a separate server that runs on a PC with a GPU (`software/detector/`, HTTP port 8766,
`POST /bottle` with a JPEG, `GET /health`). It is not part of the robot.
- **Without it** the robot falls back to the colour finder on the camera image and the front distance sensor
  (`software/pi/python/src/g5vision/detector_client.py`). Runs still work.
- **To use your own:** run the server from `software/detector/` on your GPU PC, reachable from the robot (same
  tailnet or same network). On the robot edit `/opt/g5/config/robot.toml`, section `[vision]`:
  `detector_url = "http://<your-detector-ip>:8766"`. Then restart vision:
  `bash /opt/g5/bin/g5-vision-ctl off` and `bash /opt/g5/bin/g5-vision-ctl on` (the file is read once at start).
- **Off:** leave it empty, `detector_url = ""`.

## Turning the robot off safely

1. Press **Turn off Pi** (Drive tab footer, or the **Pi + link** tab) and confirm. Or over SSH: `sudo poweroff`.
2. Wait about **20 seconds** (the dashboard says so) before you unplug the Pi's power bank.
3. Switch the robot battery off (the ESP32 board stays on through the Pi's USB cable until the Pi's power bank is unplugged).

Done with the robot and giving it back? Undo what you added: [For a TA handing the robot back](HANDBACK.md#for-a-ta-handing-the-robot-back).

Pulling power without step 1 can damage the SD card.

## Tested / not tested

Honest status of the access routes at the time of hand-in.

| Part | How it was checked | Status |
|---|---|---|
| Card kit: keys, Wi-Fi profiles, Tailscale key staging, `panel-lan` drop-in, `ta-status.txt` | Automated test on a laptop with a fake file system (`software/pi/bringup/test/ta_kit_test.sh`, run by `just pi-bringup-test`) on macOS and Ubuntu Linux | Tested |
| Hand-back wipe: dry run changes nothing, apply removes planted items, guards refuse | Automated fake-root test (`software/pi/bringup/test/handback_wipe_test.sh`, run by `just pi-bringup-test`) on macOS and Ubuntu Linux | Tested (fake file system only) |
| Hand-back wipe on the real Pi | Needs the Pi powered | **Not tested on hardware** |
| Dashboard server and page logic: allow-list, Host check, driver seat, STOP, watchdogs | `just pi-panel-test`, `just panel-js-test` | Tested |
| `panel-lan` allow list: private-range client allowed, public client refused, LAN Host names accepted | `software/pi/panel/test_panel_lan.py` | Tested |
| Simulator stack: robot program + simulated robot + dashboard | `just sim-stack` on macOS, following SIMULATOR.md: started, `/health` answered `"robotd": true`, the simulator redrew `device-live.svg` | Tested (macOS) |
| Dashboard controls in a browser against the simulator (headless Chrome, real mouse and key events) | **Take control**: seat pill changed to "you drive". **W held**: both motors forward (about 40 % each), encoders counted, MOTORS ON pill; released: motors 0. **A held**: wheels in opposite directions (spin in place). **Start run** (auto): run started, 8 legs listed, then waited at the simulated red light. **STOP button** during the red-light wait: run state went to idle "stopped" within 1 s. **Esc** during a running leg: leg aborted, run "stopped", motors 0. **Runs** tab: the stopped run listed and replayed. Link pill green throughout | Tested in the simulator |
| Boot order on the real Pi (kit before NetworkManager, Tailscale join after network) | Needs the Pi powered | Not tested |
| Joining a real Wi-Fi from `wifi.txt`; real `tailscale up` with a new account's key | Needs the Pi powered | Not tested |
| `g5-robot.local` (avahi-daemon on the card) | Needs the Pi powered | Not tested |
| Dashboard over Tailscale (the team's own tailnet, keys set at flash time) | Used throughout the project | Worked before hand-in |
| Route 2a SSH tunnel and 2b `panel-lan` on the real Pi | Needs the Pi powered | Not tested |

## Checks before hand-back (for the robot's owner)

Do these before the robot goes to someone else. Full details: [HANDBACK.md](HANDBACK.md).

1. Put a spare SSH public key of your own (`authorized_keys`) and a `wifi.txt` for your phone hotspot in
   `bootfs/g5/ta/`, and boot. This proves the card kit works on this card.
2. Read `bootfs/g5/ta-status.txt` (line `ssh keys: 1 added, ...`) and log in with the spare key over the hotspot.
3. Run the wipe as a dry run (`software/pi/bringup/handback-wipe.sh`): read the plan, nothing changes.
4. Run it for real with the guard and `--detach` (`--apply --kit-tested --detach`, or `--apply --handover-key <file> --detach`), and type `yes` when asked. The Pi
   powers off at the end and writes `bootfs/g5/handback-report.txt`.
5. Read `handback-report.txt` on the card. Boot once more with a test kit, confirm `ta-status.txt`, then log in and
   remove the test key from `/home/robot/.ssh/authorized_keys`, and turn the Pi off from the dashboard.
