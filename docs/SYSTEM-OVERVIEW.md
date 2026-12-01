# System overview

ENGG*6090 Group 5, University of Guelph, Fall 2026.

This page explains how the robot's software is put together. It is written for a reader who knows mobile robots but has not seen this robot. Wiring and parts are in [HARDWARE.md](HARDWARE.md). How to connect to the robot and use the dashboard is in [TA-GUIDE.md](TA-GUIDE.md) and [DASHBOARD.md](DASHBOARD.md).

## 1. Overview

The robot is a two-wheel differential-drive vehicle with a 6-servo arm. It drives a fixed maze route, waits at a traffic light, picks up a bottle from a stand at the far end, drives back and releases the bottle in the start square. Control is split into two layers. A Raspberry Pi 3B+ is the planning layer: it reads the route, runs the camera, decides which piece of the maze to drive next, and serves a web dashboard. An ESP32-S3 microcontroller is the real-time layer: it runs a 100 Hz control loop next to the wheel encoders, the gyro and the distance sensors, and it owns every emergency stop. The Pi sends one "leg" (a simple drive order with its own stop rule) at a time over a USB serial cable. The ESP32 drives that leg on its own and reports back when it ends. The Pi never steers wheel by wheel during a run.

![Software architecture](images/architecture.png)

## 2. Processes on the Raspberry Pi 3B+

Three programs run on the Pi as systemd services. They start at boot and restart if they crash. A fourth program runs on a separate PC with a GPU.

| Process | Language | Job | Code |
|---|---|---|---|
| robotd | Rust | Owns the serial link to the ESP32 (Hello, heartbeat every 100 ms, settings push). Runs the route logic (the g5-run library), the traffic-light fusion and the grab sequence. Records every run. Serves a local API on the Unix socket `/run/robotd/api.sock` (one JSON object per line). | [robotd/src](../software/pi/rust/crates/robotd/src/), [g5-run/src](../software/pi/rust/crates/g5-run/src/), [g5-link/src](../software/pi/rust/crates/g5-link/src/) |
| g5-vision | Python (picamera2, OpenCV) | Reads the Camera Module 3 at 320 x 180 pixels, 5 frames per second. Finds the traffic light colour and the bottle. Sends results to robotd as JSON lines. Serves the camera stream for the dashboard. robotd sets its mode: `find_light` from the start, `find_bottle` near the bottle, `idle` on the way back. | [g5vision](../software/pi/python/src/g5vision/) |
| g5-panel | Python (standard library only) + plain HTML/JS | The dashboard. A web server on port 8090 that passes an allow-list of commands to robotd over the same Unix socket and pushes live data to the browser with Server-Sent Events. It never talks to the ESP32 directly. | [panel](../software/pi/panel/), manual in [DASHBOARD.md](DASHBOARD.md) |
| Bottle detector (GPU PC) | Python (FastAPI, Ultralytics) | Runs YOLOE with the text prompt "bottle". g5-vision posts a JPEG over the local network and gets a bounding box back (400 ms timeout per request). | [detector](../software/detector/) |

If the detector PC does not answer, g5-vision marks it unhealthy and falls back to an HSV colour finder. The final aim at the bottle always uses the front time-of-flight (ToF) distance sensor, so the grab does not depend on the network. Driving does not use the network at all.

**How they start.** The unit files are in [software/tools/pi/systemd/](../software/tools/pi/systemd/): `robotd.service` (user `robot`, in the `dialout` group for the serial port), `g5-vision.service` (in the `video` group, 5 fps) and `g5-panel.service` (port 8090). Both Python services start after robotd. `g5-poweroff.path` and `g5-poweroff.service` let the dashboard shut the Pi down cleanly. The install scripts are in [software/tools/pi/](../software/tools/pi/).

## 3. ESP32-S3 firmware

The firmware is Rust with no operating system (esp-hal with Embassy async tasks). At boot it holds the motor pins low and the servo output-enable pin high (servos limp) before anything else, then starts one task per job ([main.rs](../software/esp32/src/bin/main.rs)).

| Task | What it does | Code |
|---|---|---|
| Link (rx, tx, dispatch, telemetry, watchdog) | Decodes frames from the Pi, acts on stop messages at once, queues the rest, sends telemetry at 20 Hz, trips the link watchdog | [link.rs](../software/esp32/src/link.rs) |
| Control | Every 10 ms: reads encoders, ToF and gyro, calls the shared motion library, sets motor duty | [control.rs](../software/esp32/src/control.rs) |
| Motors | Cytron MDD3A, two PWM inputs per motor at 20 kHz | [drive.rs](../software/esp32/src/drive.rs) |
| Encoders | Hall quadrature encoders read by the hardware pulse counters, polled every 5 ms | [encoders.rs](../software/esp32/src/encoders.rs) |
| Gyro / IMU | BMI270 at 200 Hz, range +-500 deg/s; heading is the integrated z rate | [imu.rs](../software/esp32/src/imu.rs), [bmi270/](../software/esp32/src/bmi270/) |
| ToF | Three VL53L4CD sensors behind a PCA9546 I2C mux, 20 ms per reading (about 50 Hz each) | [tof.rs](../software/esp32/src/tof.rs) |
| Colour sensor | TCS34725 on the same mux, 50.4 ms per reading, gain 4x, lamp off | [colour.rs](../software/esp32/src/colour.rs) |
| Servos | PCA9685 16-channel driver at 50 Hz; each arm pose is a smooth ramp in 20 ms steps | [arm.rs](../software/esp32/src/arm.rs) |
| Hardware watchdog | Resets the chip if the control loop stalls for 300 ms | [hwdt.rs](../software/esp32/src/hwdt.rs) |

Pins and bus settings live in two files only: [pins.rs](../software/esp32/src/config/pins.rs) and [config/mod.rs](../software/esp32/src/config/mod.rs).

**Shared motion crate.** All driving logic is in the `g5-motion` crate ([motion/src](../software/motion/src/)): wheel speed PI loop with feedforward, heading hold, wall estimator and wall-following loop, turn profile, leg state machine and stop conditions, and the safety checks. It is `no_std` and has no hardware code. The firmware and the simulator call the same `Device::on_msg` and `Device::tick` functions ([device.rs](../software/motion/src/device.rs)), so the simulator runs the exact control code that runs on the robot.

## 4. Protocol between the Pi and the ESP32

The shared crate [software/protocol/](../software/protocol/) defines every message. Both sides compile it, so they always agree on the format.

| Item | Value | Code |
|---|---|---|
| Link | USB cable to the ESP32 board's CH343 USB-serial chip (ESP32 UART0, GPIO43/44). The Pi opens it with DTR and RTS off, because those lines reset the ESP32. | [g5-link serial.rs](../software/pi/rust/crates/g5-link/src/serial.rs) |
| Speed | 921600 baud, 8N1 | [protocol lib.rs](../software/protocol/src/lib.rs) |
| Framing | Message encoded with postcard, CRC-16 (IBM-SDLC) appended, then COBS encoded and ended with a 0x00 byte. Payload at most 240 bytes. | [frame.rs](../software/protocol/src/frame.rs) |
| Version check | The first message both ways is `Hello` with the protocol version (now 1). A mismatch means the ESP32 refuses motion. | [msg.rs](../software/protocol/src/msg.rs) |
| Pi to ESP32 | `Heartbeat`, `Leg`, `LegAbort`, `Stop`, `Drive` (teleop with a time-to-live), `SetMotors` (raw), `ArmPose`, `SetServo`, `SetParam`, `GetParams`, `ZeroHeading`, `GyroCalibrate`, `ResetEncoders` | [msg.rs](../software/protocol/src/msg.rs) |
| ESP32 to Pi | `Hello`, `Telemetry`, `LegDone` (result, distance, heading change, time), `Ack`, `Fault`, `Log`, `Param` | [msg.rs](../software/protocol/src/msg.rs) |
| Rates | Heartbeat every 100 ms. Telemetry 20 Hz. One `Leg` per route step. Every command except heartbeats gets an `Ack`. | [protocol lib.rs](../software/protocol/src/lib.rs), [config/mod.rs](../software/esp32/src/config/mod.rs) |
| Priority | Stop, LegAbort and zero-speed commands act at once on the ESP32. Ack, LegDone, Fault and Hello are never dropped; only Telemetry and Log may be dropped under load. | [link.rs](../software/esp32/src/link.rs) |

A leg message holds an id, a kind, a speed, a timeout and a maximum distance. Kinds: `FollowWall` (side left, right or auto, and a set-point), `Straight` (gyro heading hold), `Turn` (relative angle), `Reverse`, and `ScanAim` (a slow sweep that points the front ToF at the closest object). Stop conditions: distance travelled, front wall at a distance, side wall opens, object at a distance, or none. A leg ends with one of: Done, Timeout, MaxDistance, Aborted, TooClose, SensorLost, Refused, Stalled. Angles are positive counter-clockwise everywhere.

## 5. The leg concept and the run

### 5.1 Route as a list of legs

The route is [software/config/route.toml](../software/config/route.toml): 8 inbound legs (`in1` to `in8`) and 8 return legs (`rt1` to `rt8`), 16 in total. Every route leg is a wall-following leg that ends at a front-wall distance. Most legs also have `turn_after_deg` (plus or minus 90 deg), which g5-run turns into a separate turn leg. Between the two halves sits a 180 deg turn in the end hallway, after the grab. On the full run of 2026-11-27, robotd sent 39 leg commands in total (route legs, turns and bottle steps).

| Leg type | What the ESP32 does | How it ends |
|---|---|---|
| Wall following | Holds a set distance from the left or right wall, or the corridor centre (set-point 0), using the side ToF sensors and a look-ahead steering loop. Falls back to gyro heading hold when no wall is valid. | Front wall reaches the leg's stop distance (300 to 480 mm on this route), or timeout or maximum distance |
| Front-wall stop | The speed is capped so the robot can stop at the target with the deceleration limit, allowing for 150 ms of sensor and loop latency. | Front ToF (corrected for its offset) reads the target |
| Turn | In-place turn to an absolute heading target on the gyro, with a 140 ms look-ahead to cancel motor lag | Error under 0.5 deg and settled. A side ToF under 30 mm ends it as TooClose. |
| Straight / Reverse | Heading hold on the gyro, distance on the encoders | Distance, or an object stop |
| ScanAim | Sweeps left and right and turns to the closest front reading | Done with the heading change, or SensorLost if nothing is found |

Code: [route.rs](../software/pi/rust/crates/g5-run/src/route.rs), [leg.rs (g5-run)](../software/pi/rust/crates/g5-run/src/leg.rs), [wall.rs](../software/motion/src/wall.rs), [turn.rs](../software/motion/src/turn.rs), [leg.rs (motion)](../software/motion/src/leg.rs).

A leg that ends with Timeout, MaxDistance, SensorLost or Stalled is retried once at a slower speed (`retry_speed_factor` 0.6; `is_retryable` in [leg.rs (g5-run)](../software/pi/rust/crates/g5-run/src/leg.rs)). A second failure, a TooClose result or a refused leg ends the run. An unknown object in front of the robot ends the leg through the front stop and the robot stops there. There is no routine to drive around an obstacle.

### 5.2 Run state machine

![Run state machine](images/state_machine.png)

The run logic is in [runner.rs](../software/pi/rust/crates/g5-run/src/runner.rs). It runs inside robotd at 10 Hz and also at once on every `LegDone` and every vision line. The states pushed to the dashboard are `idle`, `running`, `paused`, `waiting_light`, `approach_bottle`, `grabbing`, `returning`, `done` and `failed`. A run can be started in auto, assisted (waits for "Next" before each leg) or manual mode. The run pauses with a reason when the ESP32 resets, the arm is lost or the camera stops, and waits for Resume. The run time limit is 300 s, with the red-light wait left out.

At the run start, before the bottle approach and during the red-light wait, the robot calibrates the gyro bias for 500 ms while standing still and zeroes the heading.

### 5.3 Traffic light

Leg `in5` is the traffic-light leg. It drives at 70 mm/s and starts only with a fresh light reading (under 300 ms old). The light state is a fusion of two sources in robotd ([robotd colour.rs](../software/pi/rust/crates/robotd/src/colour.rs)): the camera classifier in g5-vision ([traffic_light.py](../software/pi/python/src/g5vision/traffic_light.py)) and the TCS34725 colour sensor read by the ESP32. The colour sensor rule and its debouncer are in [g5-run colour.rs](../software/pi/rust/crates/g5-run/src/colour.rs). A red from either source means stop. On red, the leg is aborted and the robot holds until the light is green. If no fresh camera reading arrives for 600 ms on this leg, the robot also stops and holds; it does not drive on blind.

On the four complete runs of 2026-11-27 the robot rolled 35 to 38 mm after the first red camera frame. A change that acts on the first raw red frame was deployed afterwards. Its stopping distance is expected to be 9 to 15 mm and has not yet been measured.

### 5.4 Grab and release

Leg `in8` follows the end hallway and stops with the axle 450 mm from the far wall, near the bottle. The bottle stands on a 213 mm stand. The grab steps are ([runner.rs](../software/pi/rust/crates/g5-run/src/runner.rs), [arm.rs (g5-run)](../software/pi/rust/crates/g5-run/src/arm.rs)):

1. Approach: turn toward the camera bearing of the bottle, then a ScanAim sweep with the front ToF finds the stand. The robot drives in and stops short, 80 mm before the grab spot.
2. Re-centre: a second, close ScanAim sweep (+-14 deg) re-centres the heading on the stand.
3. Pre-grab poses: `bottle_ready`, `bottle_rise`, `bottle_reach` (jaws open at grip height, claw level).
4. Drive-in: 80 mm straight on the wheel encoders, with the jaws around the bottle.
5. Close (`bottle_close`, gripper to 1100 us), lift (`bottle_lift`) and carry (`bottle_carry`). The code has a front-ToF lift check (`lift_check_pose`), but with `lift_check = "auto"` and the 213 mm stand it is skipped: the stand stays in the front ToF beam after the lift (`lift_check_skip` in [config.rs](../software/pi/rust/crates/g5-run/src/config.rs)). So no grip check ran on the recorded runs.
6. Back off, then the 180 deg turn. The turn direction is chosen from the two side ToF readings.

The grab sequence took 14.3 to 16.5 s on the recorded runs. After the last return leg (`rt8`) the robot releases the bottle in the start square (`deposit_at_finish = true`): it lowers the bottle, opens the jaws and lifts the claw (`floor_release_sequence`). In the filmed run (001132) the bottle tipped over on release and ended on its side. Whether it stayed upright in the other three complete runs was not recorded. The arm poses are joint pulse widths stored in [arm_model.json](../software/config/arm_model.json). They are computed from the arm model by [armplan.py](../software/tools/arm/armplan.py) and checked for collisions and joint limits by [armgeo.py](../software/tools/arm/armgeo.py). robotd refuses a grab if a pose is missing or unsafe.

### 5.5 Results in short

The robot completed 4 full autonomous runs of the real maze on 2026-11-27 (16 legs, grab, return, release at the start square; in the filmed run (001132) the bottle tipped over on release). Scored times were 155.6, 154.4, 165.4 and 153.9 s (mean 157.3 s). Across the recorded runs, 75 turn legs ended with a gyro-referenced error of +0.02 deg mean (SD 0.29, max 0.73), and 64 front-wall stops ended +0.6 +- 3.3 mm from the target (ToF-referenced). Wall following held 260 +- 26 mm against a 250 mm target. These references come from the robot's own sensors; no external measurement (tape or protractor) was recorded.

## 6. Safety layers

| Layer | Where it lives | Trigger | Action |
|---|---|---|---|
| Safe boot | ESP32 [main.rs](../software/esp32/src/bin/main.rs) | Power-on or reset | Motor pins low, servo /OE high (limp) before anything else. Motion refused until a matching `Hello`. |
| Hardware watchdog | ESP32 [hwdt.rs](../software/esp32/src/hwdt.rs) | Control loop not fed for 300 ms | Chip reset, then safe boot |
| Link watchdog | ESP32 [link.rs](../software/esp32/src/link.rs) | No valid frame from the Pi for 500 ms | Teleop and raw motor commands stop, servos go limp, `Fault WatchdogTimeout`. A running leg ends on its own stop rules, and after at most 600 mm more. |
| Front emergency stop | g5-motion [safety.rs](../software/motion/src/safety.rs) | Front ToF under 35 mm, any mode | Leg ends TooClose. Every front stop uses a speed cap with 150 ms latency allowance, so the robot brakes early. |
| Side and spin clearance | g5-motion [safety.rs](../software/motion/src/safety.rs) | Side ToF under 30 mm | Too-close veto; a turn or sweep ends TooClose |
| Sensor timeout | g5-motion | ToF reading older than 150 ms, or a failed read | Leg ends SensorLost |
| Leg limits | g5-motion [leg.rs](../software/motion/src/leg.rs) | Leg timeout or maximum distance (set per leg in route.toml) | Leg ends Timeout or MaxDistance; a stall ends it Stalled |
| Settings check | robotd [link.rs](../software/pi/rust/crates/robotd/src/link.rs) | A robot.toml value not acknowledged, or refused, by the ESP32 | Legs and driving refused; a refused value is never saved |
| Run checks | g5-run [runner.rs](../software/pi/rust/crates/g5-run/src/runner.rs) | Red light, stale camera on the light leg, ESP32 reset, arm lost, time limit | Hold, pause with a reason, or end the run |
| Command owner | robotd [api.rs](../software/pi/rust/crates/robotd/src/api.rs) | Another client sends motion during a run | Refused; only the client that started the run may drive. STOP is always allowed. |
| Dashboard STOP | [panel](../software/pi/panel/) and robotd | STOP button, Space or Esc | robotd sends `Stop` on a fast path past its command queue; the ESP32 acts at once: motors 0, servos limp, leg ended |

Known limit: STOP and a link loss make the arm go limp, so a held bottle drops.

## 7. Simulator

The simulator ([software/sim/](../software/sim/)) is a 2D model of the maze and the robot, written in Rust. It runs the real `g5-motion` and `g5-run` code with the same robot.toml and route.toml. Walls come from [maze.toml](../software/config/maze.toml) and can be shifted and turned at random to test a hand-placed maze. Mode A runs many simulated runs in one program for batch statistics. Mode B is a fake ESP32 on a TCP port that speaks the real protocol, so the real robotd and dashboard can be used with no robot. The simulator does not model battery sag, ToF reflections, camera delay, arm dynamics or real vision. Numbers from the simulator are labelled as simulation results. How to run it: [SIMULATOR.md](SIMULATOR.md).

## 8. Configuration

All configuration is in [software/config/](../software/config/). robotd re-reads it at every run start.

| File | What it holds |
|---|---|
| [robot.toml](../software/config/robot.toml) | The one calibration file. ESP32 keys use the same names as [param.rs](../software/protocol/src/param.rs); robotd pushes them as `SetParam` after every `Hello` and waits for each to be acknowledged. Pi-only sections (camera, colour, vision, bottle, arm, run) stay on the Pi. The dashboard can change a value live and save it back. |
| [route.toml](../software/config/route.toml) | The 16 route legs: side, set-point, stop distance, speed, timeout, maximum distance, turn after |
| [maze.toml](../software/config/maze.toml) | Maze geometry for the simulator, estimated from the lab manual figure |
| [arm_model.json](../software/config/arm_model.json) | Arm geometry, joint limits, and the planned poses as servo pulse widths |

Key values in robot.toml:

| Value | Setting | Basis |
|---|---|---|
| Wheel diameters (left / right) | 67.52 / 67.93 mm | Measured 2026-11-24 |
| Track width | 268.7 mm | Measured 2026-11-24 |
| Gyro bias / scale | 0.0119 deg/s / 0.98375 | Measured 2026-11-24 |
| ToF offsets (left / front / right) | -4.0 / -1.5 / +3.9 mm | Measured 2026-11-24 |
| Motor lag, turn look-ahead | 139 ms measured, `turn.lead_ms` 140 | Measured 2026-11-24 |
| Turn tolerance | 0.5 deg | Tuned |
| Safety latency | 150 ms | Tuned |
| Front stop | 35 mm | Tuned |
| Encoder counts per wheel turn | 560 | Nominal (7 pulses x 20:1 x 4 edges), not measured |
| Forearm length | 125 mm | Measured with callipers |
| Controller gains | Speed PI kp 0.4, ki 4.0; heading kp 5.0 | Initial values, never retuned |

Route speeds are 300 to 350 mm/s on most legs, 300 mm/s on the way back, 70 mm/s on the light leg and 120 mm/s on the bottle leg.

## 9. Where to read the code

Paths are under [software/](../software/README.md).

| Subsystem | Path |
|---|---|
| Message definitions, framing, parameters | [software/protocol/src/](../software/protocol/src/) |
| Motion control (shared by firmware and simulator) | [software/motion/src/](../software/motion/src/) |
| ESP32 firmware | [software/esp32/src/](../software/esp32/src/) |
| ESP32 pins and bus settings | [software/esp32/src/config/](../software/esp32/src/config/) |
| robotd (link, API, recorder, run control) | [software/pi/rust/crates/robotd/src/](../software/pi/rust/crates/robotd/src/) |
| Route and run logic, grab, light classifier | [software/pi/rust/crates/g5-run/src/](../software/pi/rust/crates/g5-run/src/) |
| Pi side of the serial link | [software/pi/rust/crates/g5-link/src/](../software/pi/rust/crates/g5-link/src/) |
| Vision (camera, traffic light, bottle) | [software/pi/python/src/g5vision/](../software/pi/python/src/g5vision/) |
| Dashboard | [software/pi/panel/](../software/pi/panel/) |
| Bottle detector server (GPU PC) | [software/detector/](../software/detector/) |
| Simulator | [software/sim/](../software/sim/) |
| Configuration | [software/config/](../software/config/) |
| Arm planning and checks | [software/tools/arm/](../software/tools/arm/) |
| Pi services and install | [software/tools/pi/](../software/tools/pi/) |
