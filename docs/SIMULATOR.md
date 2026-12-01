# Simulator: the dashboard without the robot

This runs the real robot program (`robotd`) on your laptop against a simulated robot in a simulated maze, with the same
web dashboard the robot serves. Nothing physical is needed. All commands below run from the `software/` folder of this
repository.

## Prerequisites

| Item | Version | Where it comes from |
|---|---|---|
| macOS or Linux | macOS: used by the team. Linux: expected to work, not tested. | Scripts are bash; `robotd` uses Unix sockets. |
| Windows | Only through WSL2 (a Linux inside Windows). Not tested. Native Windows does not work (Unix sockets). | |
| Rust, stable toolchain (rustup or a package manager such as `brew install rust`) | 1.85 or newer | `software/pi/rust/Cargo.toml` (`rust-version = "1.85"`, edition 2024); `software/pi/rust/rust-toolchain.toml` (`channel = "stable"`). Install: https://rustup.rs |
| `just` (command runner) | any recent | runs `software/justfile`. Install: `brew install just` (macOS) or your package manager. |
| Python 3 | 3.11 or newer, standard library only | the dashboard server `software/pi/panel/g5panel.py` (uses `tomllib` from 3.11) |
| A web browser | any current one | |

`cargo` must be on your `PATH`. The recipe puts `~/.cargo/bin` (where rustup installs it) first, so a rustup install wins over a package-manager one.
The first build downloads the Rust packages and compiles two programs: the simulator (`software/sim/`, release build)
and `robotd` (`software/pi/rust/`, debug build). It takes a few minutes on a laptop; later starts take seconds.
Because `rust-toolchain.toml` also lists the Pi's target (`aarch64-unknown-linux-gnu`), rustup may download that target
the first time. It is not used by the simulator.

## Start it

1. Open a terminal in `software/`.
2. Run:
   ```
   just sim-stack
   ```
   Another port: `just sim-stack 18090`.
   Or, with the same result plus opening the browser for you: `tools/g5 --sim`.
3. Wait for the line `G5 sim panel: http://127.0.0.1:8090 ...`.
4. Open **http://127.0.0.1:8090** in a browser.

What `just sim-stack` starts (recipe `sim-stack` in `software/justfile`):

| Part | Command in the recipe | Talks on |
|---|---|---|
| Simulated ESP32 (robot physics, distance sensors, gyro, traffic light, bottle) | `sim/target/release/g5-sim device --tcp 127.0.0.1:7878 ...` | TCP 127.0.0.1:7878 (dashboard port minus 212: `just sim-stack 18090` uses 17878) |
| Robot program | `pi/rust/target/debug/robotd --link tcp:127.0.0.1:7878 ...` | a Unix socket in the temp folder |
| Dashboard | `python3 pi/panel/g5panel.py --sock ... --bind 127.0.0.1 --port 8090` | http://127.0.0.1:8090 |

It uses a temporary copy of `config/robot.toml` (one setting changed for the simulated distance sensor) and
`config/route.toml`. Logs and recorded runs go to `${TMPDIR:-/tmp}/g5-sim-stack/` (`device.log`, `robotd.log`,
`panel.log`, `runs/`).

To watch the simulated robot in its maze, open `software/sim/out/device-live.svg` in a second browser tab and reload it
(the simulator rewrites it while it runs).

## Check that it worked
1. `curl http://127.0.0.1:8090/health` prints `{"ok": true, "robotd": true, ...}`. This proves the robot program runs. Whether its link to the simulated robot is up shows only as the green **link** pill in the next step.
2. In the dashboard header the **robotd** and **link** pills are green.
3. On the **Drive** tab, hold an arrow of the pad: the speed readouts change and the robot moves in `device-live.svg`.

## What works in the simulator, what does not

| Works | Does not work |
|---|---|
| Drive tab driving (simulated wheels, collisions, three distance sensors, gyro) | Camera tab and Drive camera: `503 camera service not reachable` (no camera service in the simulator) |
| Legs: follow wall, turns, straight, back | AI bottle detector (the simulator sends its own bottle detections) |
| Run tab: auto, assisted and manual runs, with a simulated traffic light and bottle | Arm motion is not simulated: arm commands are accepted and logged only |
| Grab and release buttons (simulated answers) | Pi power readout (`available: false`) |
| Runs tab: list, replay, download | **Turn off Pi**: `503 ... not set up here` (nothing to turn off) |
| Calibration tab (edits the temporary robot.toml copy) | Test tab: I2C scan and Probe commands answer "Unsupported" |
| Arm tab, Plan (sim) mode | Battery sag and camera delay are not modelled |

## UI only: no Rust needed

To look at every page without building anything, run the dashboard against a fake robot program
(`software/pi/panel/smoke/serve_fake.py`). Nothing moves; it is for looking at the pages.

```
python3 pi/panel/smoke/serve_fake.py "$PWD/pi/panel" 18590 "${TMPDIR:-/tmp}/g5-fake-stat.json" telemetry
```

Usage line from the script: `serve_fake.py <pi/panel dir> <port> <stat.json> [telemetry]`. The `stat.json` file is a small
status file it keeps writing (any temporary path is fine); `telemetry` makes the fake send sensor updates.
Wait for the line `up ...`, then open **http://localhost:18590**. Stop it with Ctrl-C.

## Stop it

Press **Ctrl-C** in the terminal. `just sim-stack` stops all three parts and prints `sim stack stopped`
(`tools/g5 --sim` prints `sim stopped`). After `sim stack stopped`, `just` also prints `error: recipe 'sim-stack' failed with exit code 1`: that is normal after Ctrl-C.

## Troubleshooting

| What you see | What to do |
|---|---|
| `sim-stack: port 8090 is already in use` (or 7878), or the page is some other program | Another program (often an older sim stack) holds the port. Stop it, or use `just sim-stack 18090` and open http://127.0.0.1:18090. |
| `sim-stack: did not start` | One of the three programs stopped. Read the three logs in the folder it names. |
| robotd or link pill red | Look at `robotd.log` and `device.log` in `${TMPDIR:-/tmp}/g5-sim-stack/`. The start-up checks that ports 8090 and 7878 are free; if the link drops later, another program may have taken one (`lsof -i :7878`). |
| `cargo: command not found` or an old Rust | Install rustup, then `rustup update stable`. Check `rustc --version` is 1.85 or newer. |
| `just: command not found` | Install `just`, or use the UI-only fake above. |
| `sim-stack: tof.range_trusted override failed` | `config/robot.toml` was changed and lost its `range_trusted` line. Restore it from the repository. |
| The dashboard ignores the `[panel]` settings in robot.toml, or Calibration/Arm pages miss values | Python older than 3.11 (no `tomllib`). Use 3.11 or newer. |
| Build takes very long | Normal on the first run. The recipe builds with 3 jobs and low priority to keep the laptop usable. |
