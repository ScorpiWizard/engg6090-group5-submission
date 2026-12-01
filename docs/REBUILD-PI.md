# Rebuild the robot's Pi from a blank SD card

Use this if the robot's SD card dies or you want your own card. It takes you from a blank card to the dashboard at `http://g5-robot:8090`, using only files in this repository. Budget about 1 to 1.5 hours, most of it waiting.

The ESP32 boards keep their own firmware. A dead SD card does not touch them, so this page only rebuilds the Pi.

> **Status.** The scripts below are the team's own bring-up scripts. Running them from this repository copy has **not been tested on the robot**. Each step says what was tested and where. See [Tested / not tested](#tested--not-tested) at the end.

## What you need

| Item | Notes |
|---|---|
| The robot's Raspberry Pi 3 B+ | 5 V 2.5 A micro-USB supply. |
| A microSD card, 8 GB or more | Everything on it is erased. Cards over 256 GB are refused. |
| A Mac with an SD card reader | [flash-sd.sh](../software/pi/bringup/flash-sd.sh) is written for macOS (`diskutil`). For Linux or Windows, see [Not on a Mac](#not-on-a-mac). |
| Tools on the Mac | `brew install just xz zig`, [rustup](https://rustup.rs), then `cargo install cargo-zigbuild`. Linux: the same tools from your package manager (not tested). The Rust version and the `aarch64-unknown-linux-gnu` target come from [rust-toolchain.toml](../software/pi/rust/rust-toolchain.toml). |
| An SSH key | `~/.ssh/id_ed25519.pub`. Make one with `ssh-keygen -t ed25519` if you have none. |
| A network for the Pi | Campus Wi-Fi (`uog-wifi-secure`, needs your Guelph login) or any WPA2 network with a password (asked as "phone hotspot"). |
| A Tailscale account (recommended) | Free. Install Tailscale on your laptop and sign in. Make an auth key at Tailscale admin → Settings → Keys → **Generate auth key**. |

All commands run from the `software/` folder of this repository:

```sh
cd <path-to-this-repo>/software
```

## What ends up on the Pi

| Piece | Comes from | Installed by |
|---|---|---|
| Raspberry Pi OS Lite 64-bit, **2026-10-06 (Debian 13 "Trixie")** | Downloaded from raspberrypi.com; URL and SHA-256 pinned in [flash-sd.sh](../software/pi/bringup/flash-sd.sh) | step 1 |
| User `robot` (SSH key only, no password), host name `g5-robot`, SSH on, `avahi-daemon` | [files/user-data.tmpl](../software/pi/bringup/files/user-data.tmpl) (cloud-init) | step 1, applied at first boot |
| Wi-Fi profiles, Tailscale, Wi-Fi country, I2C, `git rsync i2c-tools picocom minicom python3-serial` | [files/g5/firstboot.sh](../software/pi/bringup/files/g5/firstboot.sh), [net-setup.sh](../software/pi/bringup/files/g5/net-setup.sh), [netdiag.sh](../software/pi/bringup/files/g5/netdiag.sh) | step 2 (first boot) |
| Camera and vision packages (`python3-picamera2 python3-opencv python3-numpy rpicam-apps-lite` and more), `espflash` 4.7.0, `/dev/esp32` udev rule | [provision.sh](../software/pi/bringup/provision.sh) | step 4 |
| `robotd` (Rust, cross-built on the Mac) | [software/pi/rust/](../software/pi/rust/) via [tools/pi-build.sh](../software/tools/pi-build.sh) | step 5 |
| `g5-vision` (Python camera service) | [software/pi/python/](../software/pi/python/) | step 5 |
| Dashboard `g5panel.py` and its web page | [software/pi/panel/](../software/pi/panel/) | step 5 |
| systemd units `robotd`, `g5-vision`, `g5-panel`, `g5-poweroff.path` | [software/tools/pi/systemd/](../software/tools/pi/systemd/), installed by [g5-install](../software/tools/pi/g5-install) | step 5 |
| Robot settings `/opt/g5/config/robot.toml` | [software/config/robot.toml](../software/config/robot.toml) (first deploy only) | step 5 |
| TA card kit units `g5-ta-kit`, `g5-ts-join` | [software/pi/bringup/pi/](../software/pi/bringup/pi/), [files/systemd/](../software/pi/bringup/files/systemd/) | step 5 |

Everything from the deploy lives in `/opt/g5` (`bin/`, `systemd/`, `python/`, `panel/`, `config/`, `ta-kit/`).

## Steps

### 1. Write the card (Mac, about 10 min)

```sh
just flash-sd
```

1. Type your Mac password once (needed to write the raw card).
2. The script lists SD cards only. Type the disk id it shows, for example `disk5`. That disk is erased.
3. Answer the prompts:
   - **Guelph login ID** and password, for `uog-wifi-secure`. Press Enter with no ID to skip campus Wi-Fi: the card then has only the other network you give next (or Ethernet only).
   - **Another Wi-Fi**: answer `y` to add any other WPA2 network with a password (phone hotspot or home Wi-Fi): its name and password.
   - **Tailscale auth key**: paste the key you made. Press Enter to skip; the Pi then writes a sign-in link to the card (step 3).
   - **Back up the old card**: Enter = no.
4. The script downloads the pinned image (once, to `~/Library/Caches/g5-robot`), checks its SHA-256, writes it, reads it back, then writes the boot files and ejects the card.

Your public key `~/.ssh/id_ed25519.pub` is the only login key. Wi-Fi passwords go only to the card; on first boot the Pi moves them off it. The Tailscale auth key is also saved for reuse in `software/secrets/tailscale-authkey`: that folder is ignored by git, so it is never committed, but it stays on your disk. Delete that file once the card works.

*Tested: the card files are produced correctly from fake values on a Mac (`just flash-sd-dry`, run by `just pi-bringup-test`). Writing a real card: not tested from this repository copy.*

### 2. First boot (about 15 min)

Put the card in the Pi and power it. Wait about 15 minutes. The Pi grows its file system, joins Wi-Fi (campus Wi-Fi takes 2 to 3 minutes to log in), installs and joins Tailscale, and installs a few packages.

*Not tested on the robot.*

### 3. Find it and log in

```sh
just pi-find
ssh robot@g5-robot          # or: ssh robot@<robot-ip>
```

- `just pi-find` tries Tailscale, then `g5-robot.local` on the same network. It is macOS-only (it uses `dscacheutil` and the Tailscale app). On Linux: `tailscale status | grep g5-robot`, or on the same network `avahi-resolve -n g5-robot.local`.
- To use the short name, paste [ssh_config.snippet](../software/pi/bringup/ssh_config.snippet) into `~/.ssh/config`.
- Rebuilt a card the robot used before? Clear the old host key first: `ssh-keygen -R g5-robot`.
- Skipped the Tailscale key? Power off, put the card in the Mac, open `bootfs/g5/tailscale-login.txt`, open the link and approve `g5-robot`. Card back in, power on.
- In the Tailscale admin console: Machines → `g5-robot` → **Disable key expiry**.

**It did not come up?** Power off, card in the Mac, open `bootfs/g5/`:
- `firstboot.log` lists every first-boot step. "NO INTERNET" means Wi-Fi never worked.
- `netdiag.txt` (about 3 min after every boot) shows addresses, the active Wi-Fi profile, visible networks and Tailscale state.
- A `secrets/` folder still on the card means first boot never ran: check that `user-data` is on the card.

*Not tested on the robot.*

### 4. Install the camera and serial tools (about 15 min)

```sh
just pi-provision                 # host defaults to g5-robot
just pi-provision <robot-ip>      # if the name does not resolve
```

Runs [provision.sh](../software/pi/bringup/provision.sh) on the Pi as root. It is safe to run again. Log: `/var/log/g5-provision.log` on the Pi.

*Not tested on the robot.*

### 5. Build and install the robot software (about 5 to 10 min)

```sh
just pi-build                                  # cross-builds robotd for the Pi on the Mac
just pi-deploy                                 # copies everything to /opt/g5 and starts the services
G5_HOST=robot@<robot-ip> just pi-deploy        # if the name g5-robot does not resolve
```

[pi-deploy.sh](../software/tools/pi-deploy.sh) stages the files, copies them to `/opt/g5` with rsync, then runs [g5-install](../software/tools/pi/g5-install) as root on the Pi. That installs and enables the systemd units, puts `config/robot.toml` in place on the first deploy, restarts `robotd`, `g5-vision` and `g5-panel`, and installs the TA card kit units. It ends with a table of the services and their state.

The calibration on a dead card is lost. The deploy puts back the committed copy in [software/config/robot.toml](../software/config/robot.toml). Re-check the gyro and distances on the Calibration tab ([DASHBOARD.md](DASHBOARD.md)).

*Tested on a Mac: `pi-deploy.sh --no-build --local <dir>` stages the full tree, and the shipped `g5-ta-kit --install` works in a fake root (`just pi-bringup-test`). Copying to a Pi and `g5-install`: not tested on the robot.*

### 6. Open the dashboard

```sh
curl http://g5-robot:8090/health         # {"ok": true, "robotd": true, ...}
```

Then open `http://g5-robot:8090` in a browser on a device in the same tailnet, and press **Take control**. Without Tailscale, use the SSH tunnel or the `panel-lan` flag from [TA-GUIDE.md](TA-GUIDE.md) route 2. Every tab is described in [DASHBOARD.md](DASHBOARD.md).

*Dashboard tested against the simulator on a Mac ([SIMULATOR.md](SIMULATOR.md)). On the rebuilt Pi: not tested on the robot.*

### 7. Later: more keys, other Wi-Fi, another Tailscale account

Use the SD card kit in [TA-GUIDE.md](TA-GUIDE.md#the-sd-card-kit-used-by-routes-1-and-2): put files in `bootfs/g5/ta/` on the card and boot. No rebuild needed.

## ESP32 firmware (only if a board was replaced)

The ESP32 keeps its firmware when the SD card dies. If a board itself was replaced, build and flash it through the Pi: `just flash-esp32 <elf>` (see [software/justfile](../software/justfile) and [software/esp32/](../software/esp32/)). *Not tested on the robot.*

## Not on a Mac

Only step 1 needs a Mac: [flash-sd.sh](../software/pi/bringup/flash-sd.sh) writes the card with macOS tools (`diskutil`). Everything below is written from reading the scripts; none of it has been run end to end on Linux or Windows.

**Linux**
1. Write the same image (name, URL and SHA-256 at the top of `flash-sd.sh`) with Raspberry Pi Imager, with **no** OS customisation.
2. Make the boot files in a folder: `G5_NO_OPEN=1 pi/bringup/flash-sd.sh --dry-run <folder>` from `software/`. It asks the same questions as step 1 and writes `user-data` and `g5/`. It needs `bash` and `uuidgen` (Ubuntu: `sudo apt install uuid-runtime` if missing).
3. Copy `user-data` and `g5/` onto the card's `bootfs` partition. Add ` cfg80211.ieee80211_regdom=CA` to the end of the single line in `bootfs/cmdline.txt`.
4. Continue at step 2. Steps 3 to 6 need `just`, `bash`, `ssh`, `rsync`, Tailscale, and for step 5 rustup, `zig` and `cargo-zigbuild` from your package manager.
5. Step 3: `just pi-find` is macOS-only. Find the robot with `tailscale status | grep g5-robot`, or on the same network with `avahi-resolve -n g5-robot.local` (package `avahi-utils`).

The dry run and the whole bring-up self-test pass on Ubuntu (`just pi-bringup-test`, 2026-11-30). Writing and booting a card this way: **not tested**.

**Windows**: use WSL2 with Ubuntu and follow the Linux steps inside it; copy the files to the `bootfs` drive with Explorer. **Not tested** at all.

## Tested / not tested

| Part | Status |
|---|---|
| Card config from fake values (`just flash-sd-dry`) | Tested on a Mac and on Ubuntu Linux (`just pi-bringup-test`, all ok, 2026-11-30) |
| Deploy staging and TA kit install into a folder | Tested on a Mac and on Ubuntu Linux (`just pi-bringup-test`, 2026-11-30) |
| Dashboard and robotd against the simulator | Tested on a Mac ([SIMULATOR.md](SIMULATOR.md)) |
| Image download and SHA-256 check | Not tested from this repository copy |
| Writing a real card, first boot, Wi-Fi join, Tailscale join | **Not tested on the robot** |
| `pi-provision`, `pi-deploy` to a real Pi, `g5-install`, services at boot | **Not tested on the robot** |
| ESP32 flashing through the Pi | **Not tested on the robot** |
| Linux or Windows: writing a card, build and deploy from there | **Not tested** |
