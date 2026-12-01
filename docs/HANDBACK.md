# Hand-back: clean the robot before it goes to someone else

For the robot's owner. Run this before the Raspberry Pi (and its SD card) goes back to the lab or to the next user.
It removes your accounts, keys, Wi-Fi passwords and recorded data from the Pi, and leaves the robot software and
the SD card kit working, so the next person can get in with [TA-GUIDE.md](TA-GUIDE.md).

> **Status.** The wipe has **not been run on the real Pi**. It was checked by reading the scripts and by an automated test on a
> fake copy of the Pi's file system (macOS and Ubuntu Linux, 2026-11-30) that plants every item listed below and checks it is gone.
> Read the dry-run plan on the robot before you pass `--apply`, and look at the step 9 scan lines afterwards.

Tools:
- `software/pi/bringup/pi/g5-handback-wipe`: runs on the Pi as root and does the work.
- `software/pi/bringup/handback-wipe.sh`: runs on your laptop; copies the wipe and the card-kit files to the Pi over SSH
  and runs them there.

## What it removes and what it keeps

| Removed | Kept |
|---|---|
| Tailscale login and its state, and any staged Tailscale key | User `robot` and its sudo rule |
| Every SSH key of the `robot` user (after the hand-over key is in, see "The guard"), copies of keys in the cloud-init data and its cache (`obj.pkl`), every user's private keys, `known_hosts` and ssh config, and root's whole `~/.ssh` | The robot software in `/opt/g5` and its services (robotd, dashboard, vision, Turn off Pi) |
| Every saved Wi-Fi profile (with its password), netplan Wi-Fi files and old network leases; `wpa_supplicant.conf` reset to its stock header with no networks | The ESP32 USB rule, firmware tools, `config.txt` changes, journal size limit |
| Recorded runs, saved arm positions, calibration logs (keep them with `--keep-data`) | Ethernet with automatic addressing |
| The AI detector address in `/opt/g5/config/robot.toml` (set to empty) and old copies of that file; the optional `/etc/robotd.toml` (robotd then uses its built-in defaults, the values in `software/pi/rust/robotd.example.toml`) | The SD card kit (`g5-ta-kit`, `g5-ts-join` and their services), installed fresh, and its `last-ok` record (time and key count only) |
| Boot logs and status on the card (`g5/firstboot.log`, `g5/netdiag.txt`, `g5/tailscale-login.txt`, `g5/ta-status.txt`), leftover card-kit files, the `panel-lan` flag and its drop-in (the dashboard goes back to Tailscale only), and the kit's `last-run` and `ts-join` records | |
| Shell histories, `.gitconfig`, `.git-credentials`, `.viminfo`, cron tables, login records, robot and cloud-init log files, then the system journal (last) | |

At the end it scans for anything that still looks like a login, a Wi-Fi password, a Tailscale key or address, or an
e-mail address, and prints the **path** of each hit (never the content).

Every line it prints looks like `[plan|done|skip|FAIL] step path (count, size)`. It never prints file contents.
Exit codes: `0` clean, `1` something was left or a step failed, `2` wrong usage, `3` refused by a guard.

## Before you start

1. **Pull what you want to keep.** Recorded runs and calibration logs are deleted unless you pass `--keep-data`
   (copy them first, for example `rsync -a robot@g5-robot:/var/lib/g5/runs robot@g5-robot:g5-calib-log ./g5-data/`).
2. **Use Ethernet if you can.** The wipe deletes the Wi-Fi profiles and the Tailscale login, so a Wi-Fi or Tailscale SSH
   session will drop halfway. Ethernet with automatic addressing is kept. Plug the cable in **before** powering the Pi
   (`software/pi/bringup/files/power-cuts/g5-eth-off` turns `eth0` off for the boot otherwise).
3. **Test the card kit on this card** (so the next person is sure to get in): put a spare SSH public key of your own as
   `bootfs/g5/ta/authorized_keys` and a phone-hotspot `wifi.txt`, boot, read `bootfs/g5/ta-status.txt` and log in
   with that key.

## Steps

1. **Dry run** (the default; prints the plan, changes nothing):
   ```
   software/pi/bringup/handback-wipe.sh --host robot@<robot-ip>
   ```
   `<robot-ip>` is the robot's address: see [Find the robot's address](TA-GUIDE.md#find-the-robots-address-robot-ip)
   (over Tailscale, `g5-robot` works too). Read every `[plan]` line. `--host` can be left out when `G5_HOST` is set in `software/tools/g5-env.sh`.
2. **Apply**, with one of the two guards (next section). Over SSH you must also pass `--detach`.
   The script asks you to type `yes` before it starts:
   ```
   software/pi/bringup/handback-wipe.sh --host robot@<robot-ip> --apply --kit-tested --detach
   ```
   or, to leave one known key for the next person:
   ```
   software/pi/bringup/handback-wipe.sh --host robot@<robot-ip> --apply --handover-key <their-key.pub> --detach
   ```
3. With `--detach` the wipe keeps running on the Pi after your SSH session drops. It writes
   `bootfs/g5/handback-report.txt` and powers the Pi off.
4. Wait until the Pi is off (green LED stops flashing, about a minute), unplug it, take the card out.

## The guard: the next person must be able to get in

The Pi has no password and no screen output. If every key were removed and the card kit did not work, nobody could log
in again without reflashing the card. So `--apply` refuses (exit 3) unless you choose one of:

| Option | Meaning |
|---|---|
| `--handover-key FILE` | `FILE` is a valid SSH public key. It is installed for `robot` **before** the old keys are removed. |
| `--kit-tested` | The card-kit services are installed and enabled, **and** the kit has already added a key from a card at least once on this Pi (its record in `/var/lib/g5/ta-kit/last-ok`). Step 3 of "Before you start" makes this true. |

`--apply` also always (re)installs the card kit first (`g5-ta-kit --install`).

Over SSH (`SSH_CONNECTION` set) `--apply` also refuses without `--detach`, because the wipe cuts the network.

## After the wipe: checks

1. Put the card in your laptop. Open `bootfs/g5/handback-report.txt`. Every line should be `done` or `skip`, none
   `FAIL`, and the final scan should report nothing left. If it lists paths, boot again and run the wipe again
   (a second run only does what is left).
2. Check `bootfs/g5/ta/` holds the templates (`README.txt`, `*.example`) and no real `authorized_keys`, `wifi.txt`
   or `tailscale.key`.
3. Boot once more with a test kit (a spare key + hotspot `wifi.txt`). Read `ta-status.txt` (line `ssh keys: 1 added, ...`) and log in.
   This proves the next person can get in.
4. Remove that test key again: `ssh robot@<robot-ip>`, edit `~/.ssh/authorized_keys` and delete its line, then
   **Turn off Pi** from the dashboard (or `sudo poweroff`).

## For a TA handing the robot back

If you only borrowed the robot with the card kit ([TA-GUIDE.md](TA-GUIDE.md)), undo what you added:
1. Remove `g5-robot` from your tailnet: Tailscale admin console > Machines > `g5-robot` > ... > Remove.
2. Revoke the auth key you made for it: admin console > Settings > Keys.
3. Delete anything of yours still in `bootfs/g5/ta/` (`authorized_keys`, `wifi.txt`, `*.nmconnection`, `tailscale.key`) and the `panel-lan` file if you added it, then boot once so the dashboard goes back to Tailscale only.
4. Tell the owner, so they can run the wipe above before the next person.

## Outside the script (do these too)

1. **Change your Wi-Fi password** for any network whose password was ever on this card (campus login included).
   SD cards spread writes over the chip (wear levelling), so a deleted file can survive in a hidden copy that the wipe
   cannot reach.
2. **Remove the robot from your Tailscale admin console:** Machines > `g5-robot` > ... > Remove. A logged-out machine stays
   listed (offline) until an admin removes it (https://tailscale.com/kb/1085/auth-keys).
3. **Revoke the auth key** you used for the robot, if it was reusable or is still valid: admin console > Settings > Keys.
   Revoking a key does not remove machines already joined with it, so do step 2 as well
   (https://tailscale.com/kb/1085/auth-keys).
4. If you shared the robot with other Tailscale users, revoke those shares (https://tailscale.com/kb/1084/sharing).
5. Remove the robot's host key from your laptop's `~/.ssh/known_hosts` if you will not use it again
   (`ssh-keygen -R g5-robot`).
