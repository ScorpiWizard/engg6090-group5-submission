# Software

This folder holds all of the robot software. It has the ESP32-S3 firmware (Rust, no operating system), the programs that run on the Raspberry Pi 3B+ (the `robotd` daemon in Rust, the `g5-vision` camera service in Python and the `g5panel` web dashboard), a 2D maze simulator, the bottle detector server for a GPU PC, and the configuration files with the measured calibration. The Pi plans the run one leg at a time. The ESP32 drives each leg with its own control loops and reports how it ended.

This copy was exported from the team's robot software repository at commit `0b776f3` on 2026-11-30 (see [EXPORT-INFO.txt](EXPORT-INFO.txt)). Commit ids quoted in the report and on the dashboard refer to that repository.

## Folder map

| Folder | What it holds |
|---|---|
| [esp32/](esp32/) | Firmware `g5-firmware` for the ESP32-S3: encoders, ToF sensors, gyro, colour sensor, motors, arm servos, link watchdog. Pins are in [esp32/src/config/pins.rs](esp32/src/config/pins.rs). Toolchain, build, flashing and LED: [esp32/README.md](esp32/README.md). |
| [motion/](motion/) | Library `g5-motion` (no_std): odometry, wheel speed PI loop, gyro heading, wall following, turns, legs, safety stops. Used by the firmware and by the simulator. |
| [protocol/](protocol/) | Library `g5-protocol`: the Pi and ESP32 messages, packed with postcard, framed with COBS and CRC16. Both sides use the same crate. |
| [pi/rust/](pi/rust/) | Pi workspace: [robotd](pi/rust/crates/robotd/) (owns the ESP32 link, runs the maze plan, records every run), [g5-run](pi/rust/crates/g5-run/) (run logic) and [g5-link](pi/rust/crates/g5-link/) (Pi end of the serial link). Example settings: [pi/rust/robotd.example.toml](pi/rust/robotd.example.toml). |
| [pi/python/](pi/python/) | Package `g5vision`: camera capture, traffic-light colour finder, bottle finder, client for the detector server. |
| [pi/panel/](pi/panel/) | Web dashboard: `g5panel.py` (Python standard library server) and the browser code in [pi/panel/web/](pi/panel/web/). |
| [pi/bringup/](pi/bringup/) | Pi bring-up: SD-card flashing (`flash-sd.sh`, first-boot files in `files/`), the TA access kit (Wi-Fi and SSH key templates read from the SD card at boot, see [pi/bringup/ta-kit/README.txt](pi/bringup/ta-kit/README.txt)), the hand-back wipe, a network finder and power-saving settings, with shell tests in [pi/bringup/test/](pi/bringup/test/). Personal SSH keys are not included. |
| [sim/](sim/) | Simulator `g5-sim` (runs on a laptop): maze, robot physics, sensors, batch runs, and a fake ESP32 over TCP. |
| [config/](config/) | [robot.toml](config/robot.toml) (every offset, gain and limit, with units), [route.toml](config/route.toml) (the maze legs), [maze.toml](config/maze.toml) (maze walls for the simulator), [arm_model.json](config/arm_model.json) (arm geometry and poses). |
| [detector/](detector/) | Bottle detector server (FastAPI, YOLOE) for a PC with a GPU. Details in [detector/README.md](detector/README.md). |
| [tools/arm/](tools/arm/) | Arm kinematics in Python: `armgeo.py` (forward kinematics, collision check), `armplan.py` (grab poses for a stand height), `armfit.py` (fits the arm model to the real arm), with tests. |
| [tools/pi/](tools/pi/) | Install and service scripts for the Pi (`g5-install`, `g5-config-install`, `g5-flash-esp32`, `g5-power`, `g5-probe`, `g5-vision-ctl`) and the systemd units in [tools/pi/systemd/](tools/pi/systemd/). |

## How it fits together

1. A browser opens the dashboard `g5panel` on port 8090 of the Pi (`http://<robot-ip>:8090`).
2. `g5panel` talks to `robotd` over a Unix socket on the Pi.
3. `robotd` talks to the ESP32 over USB serial at 921600 baud. It sends the settings from `config/robot.toml` and then one leg at a time from `config/route.toml`.
4. The ESP32 runs the leg at 100 Hz, sends telemetry 20 times a second, and stops the drive if the Pi sends nothing valid for 500 ms.
5. `g5-vision` reads the Pi camera and reports the traffic light and the bottle to `robotd`. The traffic light is fused with the colour sensor. For the bottle it sends frames to the YOLOE detector on a GPU PC (`<detector-ip>`). If the detector is not reachable, it falls back to the HSV colour finder and the front ToF sensor.

`config/robot.toml` is the one calibration file. Wheel diameters, track width, gyro bias and scale, ToF offsets, motor lag and all controller gains live there.

## Build and test

Prerequisites (commands for Ubuntu 24.04):

| Tool | Needed for | Install |
|---|---|---|
| Rust 1.85 or newer (rustup) | protocol, motion, Pi daemon, simulator | `curl -sSf https://sh.rustup.rs \| sh -s -- -y` |
| `esp` Rust toolchain (espup) and espflash 4.7.0 | ESP32 firmware | see [esp32/README.md](esp32/README.md) |
| cargo-zigbuild and Zig | Pi binary (`just pi-build`) | `cargo install --locked cargo-zigbuild`; Zig from https://ziglang.org/download/ on PATH; `sudo apt install file` |
| Python 3.11 or newer and uv | vision, dashboard | `curl -LsSf https://astral.sh/uv/install.sh \| sh` (Ubuntu's pip refuses system installs, so the commands below use uv) |
| Node.js 18 or newer | dashboard JavaScript tests | https://nodejs.org/ |
| just | the `just ...` recipes in [justfile](justfile) | `curl -sSfL https://just.systems/install.sh \| bash -s -- --to ~/.local/bin` |
| shellcheck | Pi bring-up script test | `sudo apt install shellcheck` (0.9.0 on Ubuntu 24.04 works) |

| Part | Command (run from this folder) | Time |
|---|---|---|
| protocol | `cd protocol && cargo test` | |
| motion | `cd motion && cargo test` | |
| esp32 firmware | `just esp-build full` (the robot firmware; see [esp32/README.md](esp32/README.md) for flashing). A plain `cd esp32 && cargo build --release` builds the **bring-up** firmware, because `bringup` is the default feature; it needs `. ~/export-esp.sh` loaded in that shell first. | |
| Pi daemon | tests: `cd pi/rust && cargo test`; Pi binary: `just pi-build` (cross build with cargo-zigbuild for the Pi's glibc 2.36, then [tools/check-elf.sh](tools/check-elf.sh) checks the result) | |
| vision | `cd pi/python && uv run pytest -q` (on the Pi, numpy, OpenCV and picamera2 come from apt, see [pi/python/pyproject.toml](pi/python/pyproject.toml)) | |
| dashboard | `cd pi/panel && uv run --no-project --with pytest python -m pytest -q test_g5panel.py` (81 passed, 1 skipped), or without pytest: `python3 pi/panel/test_g5panel.py` | about 80 s |
| dashboard JavaScript | `for f in pi/panel/web/*.js; do node --check "$f"; done` then `node --test pi/panel/web/test_*.*js` (same as `just panel-js-test`) | under 1 s |
| arm tools | `python3 tools/arm/test_armplan.py` and `python3 tools/arm/test_armfit.py` (4 known failures, see [Known failing tests](#known-failing-tests)) | about 190 s and 30 s, mostly silent |
| Pi bring-up scripts | `just pi-bringup-test` | |
| detector | `cd detector && python -m pytest -q tests` (packages in [detector/requirements.txt](detector/requirements.txt); the `test_real_*` tests also need CUDA and the model weights) | |
| simulator | `cd sim && cargo test` | |

### Known failing tests

Four arm tests fail and are left failing: they report that the arm model is out of date against a fresh fit, and the model is kept exactly as the robot ran it in the scored runs (no refit without the hardware).

| Test | Fails because |
|---|---|
| `tools/arm/test_armfit.py` FitTests.test_real_fit_is_sane | the fitted shoulder zero no longer matches a fresh fit of the logged poses |
| `tools/arm/test_armfit.py` FitTests.test_region_table_covers_the_real_pick | the grip point of the real pick lands about 2 mm off the 300 mm table entry (limit 1.5 mm) |
| `tools/arm/test_armplan.py` PlanTests.test_write_stamps_the_plan_and_all_poses_safe | `dry_ready` is reported as unsafe |
| `tools/arm/test_armplan.py` FloorTests.test_floor_poses_written_and_checked | same cause, checked in the floor set-down plan |

Cause: the base servo zero was re-trimmed on the robot on 2026-11-26 without refitting the arm model. Later, the `ready` pose became the pulled-back drive rest, and armplan builds `dry_ready` from it. The deployed [config/arm_model.json](config/arm_model.json) is the as-run file, so the tests were left red rather than loosened or skipped.

A refit needs the real arm: log new poses, run `python3 tools/arm/armfit.py --write`, then `python3 tools/arm/armgeo.py --fill`, regenerate the dashboard's arm fixtures with `python3 pi/panel/gen_arm_fixtures.py`, and recheck the floor set-down poses on the robot before a run.

## Simulator

`g5-sim` reads `config/maze.toml`, `config/route.toml` and `config/robot.toml` and runs the real `g5-motion` and `g5-run` code against a simulated robot. Run it from `sim/` with `cargo run --release -- <command>`:

- `run [--seed N] [--perturb FILE] [--red S] [--out DIR]`: one run, results in `sim/out`.
- `batch [--n 200] [--perturb sim/perturb.toml] [--threads 3]`: many runs with random errors from [sim/perturb.toml](sim/perturb.toml).
- `mazes [--maze-perturb sim/perturb-maze.toml]`: SVG pictures of hand-placed maze variants.
- `device --tcp 127.0.0.1:7878`: a fake ESP32 on TCP, so `robotd` and the dashboard can run against the simulator.

For a dashboard demo with no robot, `python3 pi/panel/smoke/serve_fake.py pi/panel <port> <stat.json>` serves the panel on a fake `robotd`. See [../docs/SIMULATOR.md](../docs/SIMULATOR.md) for the full walk-through. Simulator results are simulation, not robot measurements.

## On the robot

The Pi runs three systemd services from [tools/pi/systemd/](tools/pi/systemd/):

- `robotd.service`: the main daemon.
- `g5-vision.service`: the camera service. It holds the camera only while a run, a stream viewer or a recording needs it.
- `g5-panel.service`: the dashboard on port 8090.
- `g5-poweroff.path` with `g5-poweroff.service`: the dashboard's "Turn off Pi" button writes a flag file and this unit powers the Pi off.

[tools/pi/g5-install](tools/pi/g5-install) installs changed units and restarts the services (`sudo G5_PREFIX=/opt/g5 g5-install [--no-restart] [--force-config]`). It puts `robot.toml` in place only on the first install or with `--force-config`, so the measured calibration is not overwritten.

## More documentation

- [../docs/TA-GUIDE.md](../docs/TA-GUIDE.md): connect to the robot and drive it.
- [../docs/DASHBOARD.md](../docs/DASHBOARD.md): every dashboard tab and control.
- [../docs/SIMULATOR.md](../docs/SIMULATOR.md): the simulator.
- [../docs/SYSTEM-OVERVIEW.md](../docs/SYSTEM-OVERVIEW.md): the whole system.
- [../electrical/pin-map.md](../electrical/pin-map.md): ESP32 pins and wiring.
