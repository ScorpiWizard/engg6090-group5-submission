# data: test data and analysis for Section 3.5 of the report

This folder holds the numbers behind Section 3.5 (Experimental Test Results) and Appendix 3.C of the final report:
the data extracted from the robot's own logs, the script that turns them into the report tables and plots,
and the tables it made. Nothing here is estimated or simulated.

## Regenerate everything

```
cd data
uv run --with matplotlib python3 run_all.py     # tables and plots
python3 run_all.py --no-plots                    # tables only, standard library
```

Needs Python 3.10 or later. The tables need only the standard library. The plots need matplotlib
(`uv run --with matplotlib ...` as above, or `pip install matplotlib`) and the Times New Roman font
(present on macOS and Windows; on Ubuntu: `sudo apt install ttf-mscorefonts-installer`, then
`rm -rf ~/.cache/matplotlib`). If the `python3` you run has no matplotlib, the script tries `python3.12`
(or the interpreter named in the environment variable MPL_PYTHON).

The script writes the tables to `out/` and prints `summary.json cross-check: OK` when the turn and stop
statistics match the extractor's summary. It then writes the plots to `plots/`. If the plots cannot be made it
says so in one line ("tables written to out/; plots NOT made: ...") and exits with status 1; `--no-plots`
gives a tables-only run that exits 0. `plots/` and `out/facts_c5.yaml` (the values the report text uses)
are generated and not tracked (see `.gitignore`). The plots as printed in the report are in `media/plots/`.

## Files

| File | What it is | Feeds |
|---|---|---|
| `run_all.py` | makes every table in `out/` from the CSV and JSON files, then calls `c5_figures.py` | all tables below |
| `c5_figures.py`, `_style.py` | plots (Times New Roman, 300 dpi) and the shared plot style | plots below |
| `data/calib-log/20261124-*.json` | calibration day 2026-11-24: wheel, spin, gyro, tilt, ToF, arm and self-check logs written by the robot's calibration tools | calibration log table, ToF table and ToF plot (3.5.2, App. 3.C) |
| `data/calib-log/robot_toml_calib_lines.txt` | the calibrated values as deployed in the robot configuration, with their comments | calibration log table |
| `data/real/maze_runs_real.csv` | the 14 autonomous and assisted maze runs of 2026-11-27 | run list (App. 3.C) |
| `data/real/run_totals_real.csv`, `leg_times_real.csv`, `speed_real.csv` | times per run section, every leg, wheel speeds | complete-run table (3.5.5), run-times plot |
| `data/real/turn_trials_real.csv` | every turn leg: commanded angle and gyro angle at the end | turn table, turn-error plot (a) |
| `data/real/front_stop_real.csv` | front-wall leg ends: target and corrected front ToF reading | front-stop table |
| `data/real/wall_side_samples_real.csv`, `wall_lateral_stats_real.csv`, `wall_trace_real.csv`, `trace_wallfollow.csv` | side distance while following a wall | wall table, wall-following plot |
| `data/real/red_stop_real.csv`, `trace_redstop.csv`, `trace_redstop_events.csv` | red-light events and the distance rolled to standstill | red-stop table, red-stop plot (b) |
| `data/real/grab_timing_real.csv`, `grab_attempts_runs.csv`, `grab_sessions_real.csv` | grab macro steps and times; hand-started grab sessions | grab table |
| `data/real/analysis_format/maze_trace.csv` | dead-reckoned path of each run | odometry plot |
| `data/real/summary.json` | summary statistics from the extractor, used as a cross-check | (check only) |
| `out/*.md` | the generated tables, as used in the report | Section 3.5 and App. 3.C |

Run ids (for example `001132`) are the UTC start times (hhmmss) of the runs on 2026-11-27/28; local time is 5 h behind.

## Limits

The CSV files were extracted from the robot's raw run logs (20 Hz telemetry, leg commands and results, camera detections).
The raw run folders and the extraction scripts stay with the team. There is no external ground truth: turn angles are
gyro-referenced, stop and wall distances are ToF-referenced and paths are dead-reckoned. Wall contacts and drops are not in
the logs, and grip success was not recorded.
