# ENGG*6090 Group 5: autonomous maze robot

Drive the robot yourself: [docs/TA-GUIDE.md](docs/TA-GUIDE.md)

<p>
  <img src="media/renders/render_iso.png" alt="CAD render of the as-built robot, three-quarter view" width="440">
  <img src="media/photos/robot_front34.jpg" alt="The assembled robot, front three-quarter view" width="300">
</p>

Left: CAD render of the as-built robot. Right: the assembled robot, front three-quarter view. Turntable video: [media/photos/robot_turntable.mp4](media/photos/robot_turntable.mp4).

## What it is

A two-wheel differential drive robot that runs the course maze on its own.

- An ESP32-S3 runs the firmware (Rust): wheel speed loops, wall following, turns, three time-of-flight (ToF) distance sensors, the gyro, the colour sensor, the arm servos and the safety stops.
- A Raspberry Pi 3B+ runs three programs: `robotd` (Rust) holds the USB serial link to the ESP32 and runs the route; `g5-vision` (Python) reads the camera and finds the traffic light and the bottle; the web dashboard lets a person watch and drive the robot from a browser.
- The route is a list of 16 legs (8 in, 8 back) in [software/config/route.toml](software/config/route.toml). The Pi sends one leg at a time and the ESP32 drives it.
- The robot waits at the traffic light while it is red. It uses the camera and the colour sensor together.
- At the end of the maze it finds the bottle on its stand, grabs it with the 6-servo arm, carries it back and releases it at the start square (in the filmed run (001132) the bottle tipped over on release).
- The bottle detector (YOLOE) runs on a separate GPU PC. Without it, the robot falls back to an HSV colour finder and the front ToF sensor.
- The robot does not drive around obstacles. It stops at an unknown obstacle.

## Where is what

| You are looking for | Go to |
|---|---|
| Source code | [software/README.md](software/README.md); lab code in [labs/](labs/) |
| Mechanical designs | [mechanical/README.md](mechanical/README.md): STEP and STL of every printed part in [mechanical/parts/](mechanical/parts/), assembly GLB in [mechanical/assembly/](mechanical/assembly/); parts lists in [bom/README.md](bom/README.md) |
| Wiring diagrams | [electrical/README.md](electrical/README.md): [schematic.pdf](electrical/schematic.pdf), [wiring-steps.html](electrical/wiring-steps.html) (download and open in a browser), [pin-map.md](electrical/pin-map.md) |
| Dashboard and how to connect | [docs/TA-GUIDE.md](docs/TA-GUIDE.md) (connect), [docs/DASHBOARD.md](docs/DASHBOARD.md) (every tab and control); code in [software/pi/panel/](software/pi/panel/) |
| Simulator | [docs/SIMULATOR.md](docs/SIMULATOR.md) |
| Rebuild the Pi from a blank SD card | [docs/REBUILD-PI.md](docs/REBUILD-PI.md) |
| Documentation | [docs/SYSTEM-OVERVIEW.md](docs/SYSTEM-OVERVIEW.md) (how the parts talk), [docs/HARDWARE.md](docs/HARDWARE.md) (boards, sensors, motors) |
| Media | [media/README.md](media/README.md): renders, diagrams, plots |
| Test data and analysis | [data/README.md](data/README.md): run and calibration data behind the results and plots; `cd data && python3 run_all.py` remakes them |
| Lab 1 and Lab 2 code | [labs/README.md](labs/README.md) |
| Privacy check | [tools/leak-check/](tools/leak-check/) |

### Common questions

| Question | Answer |
|---|---|
| Where is the code that follows the wall? | [software/motion/src/wall.rs](software/motion/src/wall.rs) (wall estimate and steering loop); it runs inside a leg from [software/motion/src/leg.rs](software/motion/src/leg.rs) |
| Where is the CAD of the nose cowl? | [mechanical/parts/nose_cowl_v2.step](mechanical/parts/nose_cowl_v2.step) and [nose_cowl_v2.stl](mechanical/parts/nose_cowl_v2.stl) |
| Where is the wiring diagram? | [electrical/schematic.pdf](electrical/schematic.pdf); step-by-step version in [electrical/wiring-steps.html](electrical/wiring-steps.html) (download and open in a browser; GitHub shows it as source) |
| How do I open the dashboard? | [docs/TA-GUIDE.md](docs/TA-GUIDE.md), or the quick start below |
| What happens at the traffic light, and where is that code? | Leg `in5` drives slowly and stops on red from the camera or the colour sensor: [docs/SYSTEM-OVERVIEW.md](docs/SYSTEM-OVERVIEW.md) section 5.3. Code: [software/pi/rust/crates/robotd/src/colour.rs](software/pi/rust/crates/robotd/src/colour.rs) (fusion), [software/pi/rust/crates/g5-run/src/colour.rs](software/pi/rust/crates/g5-run/src/colour.rs) (colour sensor rule), [software/pi/python/src/g5vision/traffic_light.py](software/pi/python/src/g5vision/traffic_light.py) (camera) |
| Where is the run state machine? | [software/pi/rust/crates/g5-run/src/runner.rs](software/pi/rust/crates/g5-run/src/runner.rs) (`RunState` and the `Step` enum); rules in plain text in [lib.rs](software/pi/rust/crates/g5-run/src/lib.rs) |

## Quick start: the dashboard

1. Pick a route in [docs/TA-GUIDE.md](docs/TA-GUIDE.md): your own Tailscale account, the same network without Tailscale, or no robot (simulator). Routes 1 and 2 start with the SD card kit described there.
2. Switch on the battery, plug the power bank into the Pi and wait about 2 minutes.
3. Route 1: open `http://g5-robot:8090` in a browser. Route 2: the dashboard listens only on the robot itself by default, so run `ssh -L 8090:127.0.0.1:8090 robot@<robot-ip>`, keep that terminal open and open `http://localhost:8090`; `http://<robot-ip>:8090` works only with the `panel-lan` flag on the SD card (TA guide, 2b).
4. Take control in the dashboard. The STOP button and the Esc key stop the robot at any time. Every control is in [docs/DASHBOARD.md](docs/DASHBOARD.md).
5. No robot? Run the simulator and the same dashboard on a laptop: [docs/SIMULATOR.md](docs/SIMULATOR.md).

## Results

- 4 complete autonomous runs on 2026-11-27 (16 legs, grab, return, release at the start square; in the filmed run (001132) the bottle tipped over on release). Scored times 155.6, 154.4, 165.4 and 153.9 s (mean 157.3 s).
- Red light: the robot rolled 35-38 mm after the first red frame. A fix was deployed later; expected 9-15 mm, not yet measured.
- Turn error (gyro-referenced, 75 turns): mean +0.02 deg, SD 0.29 deg. Wall following: 260 +- 26 mm against a 250 mm target. Plots: [media/plots/](media/plots/).

## Team

ENGG*6090 Group 5, University of Guelph, Fall 2026. The final report is submitted separately on CourseLink.

## Licence

The project files are shared for marking and for reference. All rights stay with the members of Group 5; no licence is granted to copy, change or reuse them.

Third-party code under `software/` keeps its own licence. The BMI270 driver in [software/esp32/src/bmi270/](software/esp32/src/bmi270/) is vendored from the `oxstack-drivers` crate 0.2.1 (MIT, [LICENSE-OXSTACK](software/esp32/src/bmi270/LICENSE-OXSTACK)) and carries Bosch's BMI270 configuration file `config.bin` (BSD-3-Clause, [LICENSE-BOSCH](software/esp32/src/bmi270/LICENSE-BOSCH)).
