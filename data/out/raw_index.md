<!-- data: REAL -->
<!-- src: data/real/, data/calib-log/ -->
| File | Rows | Note |
|---|---|---|
| data/real/front_stop_real.csv | 81 | front-wall leg ends: stop target and corrected front ToF reading at the end of each leg |
| data/real/grab_attempts_runs.csv | 22 | grab events per run folder (started, done, refused, reasons) |
| data/real/grab_sessions_real.csv | 12 | hand-started grab sessions 2026-11-24 to 11-27, one row per session |
| data/real/grab_timing_real.csv | 64 | grab macro steps with times and servo pulses, complete and assisted runs |
| data/real/leg_times_real.csv | 193 | every leg of the complete and assisted runs: kind, target, result, time, distance, heading |
| data/real/maze_runs_real.csv | 14 | the 14 autonomous and assisted run folders of 2026-11-27 |
| data/real/red_stop_real.csv | 13 | red-light events: source, timing and distance rolled to standstill |
| data/real/run_totals_real.csv | 5 | times per run section of the complete and assisted runs |
| data/real/speed_real.csv | 5 | wheel speeds per run (maximum and mean while moving) |
| data/real/trace_redstop.csv | 101 | encoder travel and wheel speed around each red stop made while moving (red-stop figure, Section 3.5.3, panel b) |
| data/real/trace_redstop_events.csv | 4 | timing of each red stop made while moving: first raw red frame, confirmed red, standstill |
| data/real/trace_wallfollow.csv | 854 | side distance samples of run 000350 used in the wall-following figure of this appendix |
| data/real/turn_trials_real.csv | 76 | every turn leg: commanded angle and gyro angle at the end |
| data/real/wall_lateral_stats_real.csv | 80 | side distance per wall-following leg (mean, SD, min, max) |
| data/real/wall_side_samples_real.csv | 5268 | side distance samples of the wall-following legs of the complete runs |
| data/real/wall_trace_real.csv | 3576 | all telemetry of run 000350: ToF, wheel speeds, heading |
| data/real/summary.json | json | summary statistics written by the extractor (turns, stops, wall distance, end points) |
| data/calib-log/20261124-151914-check.json | json | calibration day 2026-11-24: robot self-check (sensors, servo board, power) |
| data/calib-log/20261124-151949-check.json | json | calibration day 2026-11-24: robot self-check (sensors, servo board, power) |
| data/calib-log/20261124-154134-check.json | json | calibration day 2026-11-24: robot self-check (sensors, servo board, power) |
| data/calib-log/20261124-160348-tof.json | json | calibration day 2026-11-24: ToF box test at 100, 200, 400 mm |
| data/calib-log/20261124-161558-tilt.json | json | calibration day 2026-11-24: IMU mounting tilt |
| data/calib-log/20261124-161933-gyro.json | json | calibration day 2026-11-24: gyro still test (bias, noise) |
| data/calib-log/20261124-162517-spincal.json | json | calibration day 2026-11-24: three-turn spin against the camera board |
| data/calib-log/20261124-162912-wheelcal.json | json | calibration day 2026-11-24: wheel calibration, two runs against the front ToF |
| data/calib-log/20261124-164214-check.json | json | calibration day 2026-11-24: robot self-check (sensors, servo board, power) |
| data/calib-log/20261124-165735-arm.json | json | calibration day 2026-11-24: arm servo check |
| data/calib-log/20261124-170533-arm.json | json | calibration day 2026-11-24: arm servo check |
| data/calib-log/20261124-172507-check.json | json | calibration day 2026-11-24: robot self-check (sensors, servo board, power) |
