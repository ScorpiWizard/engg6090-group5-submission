# Media

This folder holds the pictures used by the documentation: CAD renders, photos of the assembled robot from a turntable video, diagrams and plots. The photos are listed in [photos/README.md](photos/README.md).

All text inside the images is set in Times New Roman.

## renders/

CAD renders of the as-built robot, made from the mechanical model in [../mechanical/](../mechanical/README.md). Plain light background, no text in the image.

| File | Shows | Source |
|---|---|---|
| [render_iso.png](renders/render_iso.png) | Isometric view with the covers on. Arm in the drive-rest pose. Hero image. | As-built CAD model |
| [render_side.png](renders/render_side.png) | Side view, covers on. | As-built CAD model |
| [render_top.png](renders/render_top.png) | Top view, covers on. | As-built CAD model |
| [render_grab.png](renders/render_grab.png) | Arm reaching a bottle on its 213 mm stand. Illustrative: bottle and stand are plain cylinders, the bottle size is an estimate, and the stand is drawn 60 mm wide while the real stand is a canister about 105 mm wide. | As-built CAD model |
| [render_exploded.png](renders/render_exploded.png) | Exploded view: chassis and drive, lower deck, upper deck, sensors and camera, body covers, arm. | As-built CAD model |
| [render_covers_off.png](renders/render_covers_off.png) | Same view as render_iso with the body covers hidden, showing the decks and wiring. | As-built CAD model |

## diagrams/

| File | Shows | Source |
|---|---|---|
| wiring_* | Wiring diagrams (power, signal, pin connections). See [../electrical/README.md](../electrical/README.md). | As-built wiring record |
| [architecture.png](diagrams/architecture.png) | Software architecture: ESP32-S3 firmware, Raspberry Pi services, dashboard and the links between them. | Software source in [../software/](../software/README.md) |
| [state_machine.png](diagrams/state_machine.png) | The run state machine: states and the events that move between them. | Software source |
| [grab_sequence.png](diagrams/grab_sequence.png) | Arm poses from drive rest through the last pre-grab pose, the 80 mm drive-in, close and lift, carry, and release at the start square. | Deployed arm model and configuration |
| [wiring_overview.png](diagrams/wiring_overview.png) | One-page overview of the power and signal paths, as built (the other wiring_* sheets show each subsystem). | As-built wiring record, [../electrical/README.md](../electrical/README.md) |

## plots/

Plots come from real run and calibration data. Calibration values were measured on 2026-11-24. The maze runs were done on the evening of 2026-11-27 (4 complete autonomous runs and 1 assisted run). Run names are the start times of the run logs. The data, the analysis script and the tables are in [../data/](../data/README.md); `cd data && python3 run_all.py` remakes the tables and plots.

| File | Shows | Data source |
|---|---|---|
| [maze_route.png](plots/maze_route.png) | The planned inbound route on the maze map: legs in1 to in8 with their front-wall stop distances, the traffic light and the bottle on its 213 mm stand. | Route configuration used for the runs |
| [maze_odometry.png](plots/maze_odometry.png) | Path of one complete run from wheel odometry and the gyro, inbound and return, with the grab point. | One complete run, 2026-11-27 |
| [turn_accuracy.png](plots/turn_accuracy.png) | Error at the end of each turn leg, per run. 75 turns: mean +0.02 deg, SD 0.29 deg, max 0.73 deg. The reference is the gyro, so there is no external truth. | 4 complete runs and the assisted run, 2026-11-27 |
| [redstop.png](plots/redstop.png) | Forward travel after the first raw red camera frame at the traffic light. The robot stopped 35 to 38 mm after it. A later change that acts on the first raw red frame is expected to give 9 to 15 mm; it has not been measured. | Red-light stops, 2026-11-27 |
| [wallfollow.png](plots/wallfollow.png) | Distance from the axle centre to the followed wall during the inbound wall-following legs of one run, against each leg's target. | One complete run, 2026-11-27 |
| [tof_calib.png](plots/tof_calib.png) | Raw reading of each of the three time-of-flight sensors against a box at 100, 200 and 400 mm, and the residual after the fitted correction. | Calibration, 2026-11-24 |
| [run_times.png](plots/run_times.png) | Time of each run split into scored time, red-light wait, and start and set-down (not scored). Scored times 155.6, 154.4, 165.4 and 153.9 s (mean 157.3 s). | 4 complete runs and the assisted run, 2026-11-27 |
