#!/usr/bin/env python3
"""Real-data analysis pipeline for Section 3.5/3.6 (ENGG*6090 Group 5).

Reads only real data (paths relative to this file):
  data/real/*.csv + summary.json   (extracted from the robot's run logs)
  data/calib-log/20261124-*.json    (calibration day logs)
  run folders <id>/meta.json        (14-run table cross-check, only if the raw run folders are present)
Writes out/*.md (pipe tables, first line <!-- data: REAL -->) and out/facts_c5.yaml,
then calls c5_figures.main() for the plots (--no-plots skips them; exit 1 if they fail).
Tables need only the standard library. Run:  python3 run_all.py
"""
import csv
import json
import statistics as st
import sys
from datetime import datetime, timedelta
from pathlib import Path

AD = Path(__file__).resolve().parent
REAL = AD / "data" / "real"
CAL = AD / "data" / "calib-log"
OUT = AD / "out"
RUNS = AD.parent.parent / "robot-sw" / "runs"
COMPLETE = ["230142", "232800", "000350", "001132"]
FACTS = []  # (key, value, source)


def rel(p):
    p = Path(p)
    try:
        return str(p.relative_to(AD))
    except ValueError:
        return str(p)


def read_csv(name):
    p = REAL / name
    with open(p, newline="") as f:
        rows = [ln for ln in f if not ln.startswith("#")]
    return list(csv.DictReader(rows))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def short(run):
    """'20261127-230142-auto' or '230142' -> '230142'."""
    run = str(run)
    parts = run.split("-")
    return parts[1] if len(parts) >= 2 and len(parts[0]) == 8 else run


def local_start(run_id):
    """UTC run id 'YYYYMMDD-HHMMSS-...' -> local EST string (UTC - 5 h)."""
    d = datetime.strptime("-".join(run_id.split("-")[:2]), "%Y%m%d-%H%M%S") - timedelta(hours=5)
    return d.strftime("%Y-%m-%d %H:%M")


def run_label(run_id):
    """'20261128-001132-auto' or '001132' -> '001132 (19:11)': UTC run id with the local (EST) start time."""
    rid = run_id if "-" in run_id else next(r["run"] for r in read_csv("maze_runs_real.csv") if short(r["run"]) == run_id)
    return f"{short(rid)} ({local_start(rid)[-5:]})"


def stats(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return dict(n=0, mean=None, sd=None, min=None, max=None, max_abs=None)
    return dict(n=len(v), mean=st.mean(v), sd=st.stdev(v) if len(v) > 1 else 0.0,
                min=min(v), max=max(v), max_abs=max(abs(x) for x in v))


def f(x, nd=1, sign=False):
    if x is None:
        return "n/a"
    s = f"{x:+.{nd}f}" if sign else f"{x:.{nd}f}"
    return s.lstrip("+-") if float(s) == 0 else s   # no "-0.00" or "+0.00"


def fact(key, value, src):
    FACTS.append((key, value, src))


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def write_md(name, srcs, header, rows, note=None):
    text = "<!-- data: REAL -->\n<!-- src: " + ", ".join(srcs) + " -->\n" + table(header, rows) + "\n"
    if note:
        text += "\n" + note + "\n"
    (OUT / name).write_text(text)
    print(f"{name}: {len(rows)} rows  (src: {', '.join(srcs)})")


# ---------------------------------------------------------------- calibration
def calib():
    files = {k: sorted(CAL.glob(f"20261124-*-{k}.json")) for k in ("tof", "tilt", "gyro", "spincal", "wheelcal")}
    J = {k: json.loads(v[-1].read_text()) for k, v in files.items() if v}
    srcs = [rel(v[-1]) for v in files.values() if v]
    rows = []
    w = J.get("wheelcal")
    if w:
        new = w.get("new", {})
        dl, dr = new.get("drive.wheel_diameter_left_mm"), new.get("drive.wheel_diameter_right_mm")
        true = [r["true_mm"] for r in w["runs"]]
        rows.append(["Wheel diameter L / R", f"{dl:.2f} / {dr:.2f} mm",
                     f"{len(w['runs'])} straight runs (back, forward) over {min(true):.0f}-{max(true):.0f} mm, front ToF as truth"])
        fact("c5.cal_wheel_d_left_mm", f"{dl:.2f}", rel(files['wheelcal'][-1]))
        fact("c5.cal_wheel_d_right_mm", f"{dr:.2f}", rel(files['wheelcal'][-1]))
        fact("c5.cal_wheel_runs_n", len(w["runs"]), rel(files['wheelcal'][-1]))
    s = J.get("spincal")
    if s:
        rows.append(["Gyro bias (spin cal.)", f"{s['bias']:.4f} deg/s", f"still period before a {s['N']}-turn spin"])
        tag = "" if s.get("ok") else ", logged spin not accepted by the tool"
        rows.append(["Gyro scale (logged spin)", f"{s['scale_new']:.5f}",
                     f"gyro {s['gyro_deg']:.1f} deg vs camera/ArUco {s['actual_deg']:.1f} deg{tag}"])
        rows.append(["Track width (logged spin, 69.85 mm wheels)", f"{s['track_new']:.1f} mm",
                     f"encoder {s['enc_deg']:.1f} deg vs camera {s['actual_deg']:.1f} deg{tag}"])
        fact("c5.cal_gyro_bias_dps", f"{s['bias']:.4f}", rel(files['spincal'][-1]))
        fact("c5.cal_spin_turns", s["N"], rel(files['spincal'][-1]))
    g = J.get("gyro")
    if g:
        m = g["meas"]
        rows.append(["Gyro noise at rest", f"SD {m['still_sd_dps']:.3f} deg/s (n {m['n']})", "robot still on the floor"])
        fact("c5.cal_gyro_noise_sd_dps", f"{m['still_sd_dps']:.3f}", rel(files['gyro'][-1]))
        fact("c5.cal_gyro_noise_n", m["n"], rel(files['gyro'][-1]))
    t = J.get("tilt")
    if t:
        n = t["new"]
        rows.append(["IMU mount roll / pitch", f"{n['imu.mount_roll_deg']:.2f} / {n['imu.mount_pitch_deg']:.2f} deg",
                     "accelerometer at rest"])
    # deployed values (robot.toml lines copied next to the logs)
    tl = CAL / "robot_toml_calib_lines.txt"
    if tl.exists():
        srcs.append(rel(tl))
        for ln in tl.read_text().replace("\\n", "\n").splitlines():  # file may hold literal \n
            s_ = ln.strip()
            if s_.startswith("#") or "=" not in s_:
                continue
            k, v = [x.strip() for x in s_.split("=", 1)]
            k = k.split(":", 1)[-1].strip()  # lines are copied as "NN: key = value"
            v = v.split("#")[0].strip()
            want = {"track_width_mm": ("Track width (deployed)", "mm", "c5.cal_track_mm"),
                    "gyro_scale": ("Gyro scale (deployed)", "", "c5.cal_gyro_scale"),
                    "lead_ms": ("Turn lead (deployed)", "ms", "c5.cal_turn_lead_ms"),
                    "tolerance_deg": ("Turn tolerance (deployed)", "deg", "c5.cal_turn_tol_deg"),
                    "counts_per_rev_left": ("Encoder counts/rev (nominal, not measured)", "", "c5.enc_counts_per_rev")}
            if k in want:
                label, unit, fk = want[k]
                how = {"track_width_mm": "277.1 mm from the accepted spin checks at 69.85 mm wheels, x 67.725/69.85 (mean calibrated diameter); deployed",
                       "gyro_scale": "mean of the four accepted spin checks (0.9834-0.9841); deployed"}.get(k, "robot.toml value in use for the maze runs")
                rows.append([label, f"{v} {unit}".strip(), how])
                fact(fk, v, rel(tl))
    write_md("calib_summary.md", srcs, ["Quantity", "Value", "How measured"], rows)
    return J, files


def tof(J, files):
    t = J.get("tof")
    rows = []
    if t:
        m = t["meas"]
        new = t.get("new", {})
        for side in ("left", "front", "right"):
            raw, true = m.get(f"{side}_raw"), m.get(f"{side}_true")
            if not raw:
                continue
            off = new.get(f"tof.{side}.offset_mm")
            sc = new.get(f"tof.{side}.scale")
            res = m.get(f"{side}_resid_mm")
            rows.append([side, " / ".join(f"{x:.0f}" for x in true), " / ".join(f"{x:.0f}" for x in raw),
                         f(sc, 3) if sc is not None else "n/a", f(off, 1, True) if off is not None else "n/a",
                         f(res, 1) if res is not None else "n/a"])
            if off is not None:
                fact(f"c5.tof_{side}_offset_mm", f"{off:+.1f}", rel(files['tof'][-1]))
            if sc is not None:
                fact(f"c5.tof_{side}_scale", f"{sc:.3f}", rel(files['tof'][-1]))
            if res is not None:
                fact(f"c5.tof_{side}_resid_mm", f"{res:.1f}", rel(files['tof'][-1]))
    write_md("tof_table.md", [rel(files['tof'][-1])] if files.get("tof") else [],
             ["Sensor", "Target (mm)", "Raw (mm)", "Scale", "Offset (mm)", "Fit residual (mm)"], rows)


# ---------------------------------------------------------------- runs
def maze_runs():
    rows_in = read_csv("maze_runs_real.csv")
    srcs = ["data/real/maze_runs_real.csv"]
    used_meta = 0
    rows = []
    for r in rows_in:
        rid = r["run"]
        mp = RUNS / rid / "meta.json"
        mode, rev, dur, red = r["mode"], r["git_rev"], num(r["total_s"]), num(r["red_wait_s"])
        if mp.exists():
            m = json.loads(mp.read_text())
            mode, rev = m.get("mode", mode), m.get("git_rev", rev)
            dur = m.get("duration_s", dur)
            red = m.get("red_wait_s", red)
            used_meta += 1
        rows.append([run_label(rid), mode, rev, f"{r['legs_done']} of {r['legs_sent']}", r["maze_legs_done"],
                     f(dur, 1), f(num(r["scored_s"]), 1), f(red, 1), r["grab"], r["ended"]])
    if used_meta:
        srcs.append("robot-sw/runs/<id>/meta.json")
    write_md("maze_runs_table.md", srcs,
             ["Run id (local start)", "Mode", "Build", "Legs done", "Maze legs (of 16)", "Total (s)",
              "Scored (s)", "Red wait (s)", "Grab", "How ended"], rows,
             note="Run ids are the UTC start times (hhmmss) on 2026-11-27/28; local time (in brackets) is 5 h behind.")
    fact("c5.maze_runs_n", len(rows_in), srcs[0])
    full_auto = [r for r in rows_in if r["mode"] == "auto" and r["maze_legs_done"] == "16"]
    fact("c5.complete_auto_runs_n", len(full_auto), srcs[0])
    return rows_in


def complete_runs():
    tot = {short(r["run"]): r for r in read_csv("run_totals_real.csv")}
    mz = {short(r["run"]): r for r in read_csv("maze_runs_real.csv")}
    rows, acc = [], {k: [] for k in ("tot", "red", "sc", "inb", "grab", "ret", "pen")}
    for i, rid in enumerate(COMPLETE, 1):
        t = tot[rid]
        sc = num(t["scored_s"])
        pen = 0.2 * max(0.0, sc - 180.0)
        vals = dict(tot=num(t["duration_s"]), red=num(t["red_wait_s"]), sc=sc, inb=num(t["inbound_s"]),
                    grab=num(t["grab_macro_s"]), ret=num(t["return_s"]), pen=pen)
        for k, v in vals.items():
            acc[k].append(v)
        rows.append([run_label(mz[rid]["run"]), t["git_rev"], f(vals["tot"]), f(vals["red"]), f(sc), f(vals["inb"]),
                     f(vals["grab"]), f(vals["ret"]), f(pen)])
        fact(f"c5.run{i}_id", rid, "data/real/run_totals_real.csv")
        fact(f"c5.run{i}_scored_s", f"{sc:.1f}", "data/real/run_totals_real.csv")
        fact(f"c5.run{i}_total_s", f"{vals['tot']:.1f}", "data/real/run_totals_real.csv")
        fact(f"c5.run{i}_red_wait_s", f"{vals['red']:.1f}", "data/real/run_totals_real.csv")
    mean = {k: st.mean(v) for k, v in acc.items()}
    rows.append(["**Mean (4 runs)**", "", f(mean["tot"]), f(mean["red"]), f(mean["sc"]), f(mean["inb"]),
                 f(mean["grab"]), f(mean["ret"]), f(mean["pen"])])
    write_md("complete_runs_table.md", ["data/real/run_totals_real.csv", "data/real/maze_runs_real.csv"],
             ["Run id (local start)", "Build", "Total (s)", "Red wait (s)", "Scored (s)", "Inbound (s)", "Grab (s)",
              "Return (s)", "Time penalty (%)"], rows,
             note=("Run id = UTC start hhmmss, 2026-11-27/28; local time in brackets (UTC−5). Scored: runner clock, start to start-square arrival, less red wait. Total: whole log incl. the set-down. "
                   "Inbound: in1-in8; Return: from the 180° turn to rt8. Penalty: 0.2 % per second of scored time over 180 s."))
    fact("c5.scored_mean_s", f"{mean['sc']:.1f}", "data/real/run_totals_real.csv")
    fact("c5.scored_min_s", f"{min(acc['sc']):.1f}", "data/real/run_totals_real.csv")
    fact("c5.scored_max_s", f"{max(acc['sc']):.1f}", "data/real/run_totals_real.csv")
    fact("c5.total_mean_s", f"{mean['tot']:.1f}", "data/real/run_totals_real.csv")
    fact("c5.time_penalty_max_pct", f"{max(acc['pen']):.1f}", "data/real/run_totals_real.csv")
    fact("c5.grab_macro_min_s", f"{min(acc['grab']):.1f}", "data/real/run_totals_real.csv")
    fact("c5.grab_macro_max_s", f"{max(acc['grab']):.1f}", "data/real/run_totals_real.csv")


def turns():
    rows_in = read_csv("turn_trials_real.csv")
    done = [r for r in rows_in if r["result"] == "Done"]
    groups = [("All turn legs, pooled (auto + assisted)", done),
              ("All, about 90 deg", [r for r in done if abs(num(r["command_deg"])) < 135]),
              ("All, about 180 deg", [r for r in done if abs(num(r["command_deg"])) >= 135]),
              ("Autonomous", [r for r in done if r["mode"] == "auto"]),
              ("Autonomous, about 90 deg", [r for r in done if r["mode"] == "auto" and abs(num(r["command_deg"])) < 135]),
              ("Autonomous, about 180 deg", [r for r in done if r["mode"] == "auto" and abs(num(r["command_deg"])) >= 135])]
    rows = []
    for name, g in groups:
        s = stats([num(r["err_deg"]) for r in g])
        rows.append([name, s["n"], f(s["mean"], 2, True), f(s["sd"], 2), f(s["min"], 2, True), f(s["max"], 2, True),
                     f(s["max_abs"], 2)])
    write_md("turn_table.md", ["data/real/turn_trials_real.csv"],
             ["Turn set", "n", "Mean err (deg)", "SD (deg)", "Min (deg)", "Max (deg)", "Max abs (deg)"], rows,
             note="Error = gyro yaw at leg end minus commanded angle. Gyro-referenced; no external truth.")
    s = stats([num(r["err_deg"]) for r in done])
    src = "data/real/turn_trials_real.csv"
    fact("c5.turn_n", s["n"], src)
    fact("c5.turn_err_mean_deg", f"{s['mean']:+.2f}", src)
    fact("c5.turn_err_sd_deg", f"{s['sd']:.2f}", src)
    fact("c5.turn_err_max_abs_deg", f"{s['max_abs']:.2f}", src)
    ms = stats([num(r["ms"]) for r in done if r["mode"] == "auto"])
    fact("c5.turn_time_mean_s", f"{ms['mean'] / 1000:.1f}", src)


def front_stops():
    rows_in = read_csv("front_stop_real.csv")
    cr = [r for r in rows_in if r["mode"] == "auto" and short(r["run"]) in COMPLETE]
    sets = [("Complete auto runs, Done", [r for r in cr if r["result"] == "Done"]),
            ("Complete and assisted runs, Done", [r for r in rows_in if r["result"] == "Done"])]
    rows = []
    for name, g in sets:
        s = stats([num(r["err_mm"]) for r in g])
        rows.append([name, s["n"], f(s["mean"], 1, True), f(s["sd"], 1), f(s["min"], 1, True), f(s["max"], 1, True)])
    nab = sum(1 for r in rows_in if r["result"] != "Done")
    write_md("front_stop_table.md", ["data/real/front_stop_real.csv"],
             ["Stop set", "n", "Mean err (mm)", "SD (mm)", "Min (mm)", "Max (mm)"], rows,
             note=f"Error = corrected front ToF reading logged with the leg's Done message, minus target (negative = stopped closer). ToF-referenced. "
                  + ("One stop leg that did not end Done is left out." if nab == 1 else
                     f"{nab} stop legs that did not end Done are left out." if nab else ""))
    s = stats([num(r["err_mm"]) for r in sets[0][1]])
    src = "data/real/front_stop_real.csv"
    fact("c5.stop_n", s["n"], src)
    fact("c5.stop_err_mean_mm", f"{s['mean']:+.1f}", src)
    fact("c5.stop_err_sd_mm", f"{s['sd']:.1f}", src)
    fact("c5.stop_err_max_abs_mm", f"{s['max_abs']:.1f}", src)


def wall():
    samp = read_csv("wall_side_samples_real.csv")
    rows = []
    by = {}
    for r in samp:
        by.setdefault(short(r["run"]), []).append(num(r["side_mm"]))
    for rid in sorted(by, key=lambda x: (x < "100000", x)):
        s = stats(by[rid])
        rows.append([rid, s["n"], f(s["mean"]), f(s["sd"]), f(s["min"], 0), f(s["max"], 0)])
    allv = [num(r["side_mm"]) for r in samp]
    s = stats(allv)
    rows.append(["**All**", s["n"], f(s["mean"]), f(s["sd"]), f(s["min"], 0), f(s["max"], 0)])
    write_md("wall_table.md", ["data/real/wall_side_samples_real.csv"],
             ["Run", "Samples", "Mean side dist (mm)", "SD (mm)", "Min (mm)", "Max (mm)"], rows,
             note="Axle centre to the followed wall on centre-line legs (target 250 mm), samples <= 350 mm. "
                  "ToF-referenced, heading not removed.")
    src = "data/real/wall_side_samples_real.csv"
    fact("c5.wall_target_mm", 250, src)
    fact("c5.wall_side_mean_mm", f"{s['mean']:.0f}", src)
    fact("c5.wall_side_sd_mm", f"{s['sd']:.0f}", src)
    fact("c5.wall_samples_n", s["n"], src)


def red_stops():
    ev = read_csv("trace_redstop_events.csv")
    rs = read_csv("red_stop_real.csv")
    rows = []
    for r in ev:
        rows.append([r["run"], r["fused_ms"], r["standstill_ms"], f(num(r["mm_at_fused"])), f(num(r["mm_at_standstill"])),
                     f(num(r["mm_at_standstill"]) - num(r["mm_at_fused"])), r["raw_red_frames_to_fused"],
                     " / ".join(r["wheel_mm_s_at_fused"].split())])
    write_md("red_stop_table.md", ["data/real/trace_redstop_events.csv", "data/real/red_stop_real.csv"],
             ["Run", "Red confirmed (ms)", "Standstill (ms)", "Travel to confirm (mm)", "Travel to standstill (mm)",
              "After abort (mm)", "Raw red frames", "Wheel speed L / R at confirm (mm/s)"], rows,
             note="Times and distances from the first raw red camera frame; old 3-of-5 debounce. "
                  f"{len(rs)} red events in all; the {len(rows)} above came while moving. Every red came from the camera.")
    tot = [num(r["mm_at_standstill"]) for r in ev]
    aft = [num(r["mm_at_standstill"]) - num(r["mm_at_fused"]) for r in ev]
    src = "data/real/trace_redstop_events.csv"
    fact("c5.red_inflight_n", len(ev), src)
    fact("c5.red_events_n", len(rs), "data/real/red_stop_real.csv")
    fact("c5.red_creep_min_mm", f"{min(tot):.1f}", src)
    fact("c5.red_creep_max_mm", f"{max(tot):.1f}", src)
    fact("c5.red_after_abort_min_mm", f"{min(aft):.1f}", src)
    fact("c5.red_after_abort_max_mm", f"{max(aft):.1f}", src)
    fact("c5.red_confirm_ms_mean", f"{st.mean(num(r['fused_ms']) for r in ev):.0f}", src)


def grab():
    tot = {short(r["run"]): r for r in read_csv("run_totals_real.csv")}
    gt = read_csv("grab_timing_real.csv")
    rows = []
    for rid in COMPLETE + ["225546"]:
        t = tot.get(rid)
        if not t:
            continue
        steps = [r for r in gt if short(r["run"]) == rid and r["state"] == "step"]
        rows.append([run_label(rid), t["mode"], f(num(t["bottle_section_s"])), f(num(t["grab_macro_s"])), len(steps)])
    write_md("grab_table.md", ["data/real/run_totals_real.csv", "data/real/grab_timing_real.csv"],
             ["Run id (local start)", "Mode", "Bottle section (s)", "Grab macro (s)", "Macro steps logged"], rows,
             note="Grab macro = grab started to grab done. Grip success rate: not recorded.")
    # hand-started sessions 2026-11-24..27 (bottle placed by hand, grab started from the panel)
    hs = read_csv("grab_sessions_real.csv")
    hrows = [[r["local_start"], r["macro_done"], r["skipped_attempts"], r["skip_reasons"] or "-"] for r in hs]
    done = sum(int(r["macro_done"]) for r in hs)
    skip = sum(int(r["skipped_attempts"]) for r in hs)
    notarget = sum(int(p.split("x")[-1]) for r in hs for p in r["skip_reasons"].split(";") if "no target" in p)
    hrows.append([f"**Total ({len(hs)} sessions)**", done, skip, f"no target in ToF scan x{notarget}"])
    with open(OUT / "grab_table.md", "a") as fh:
        fh.write("\nHand-started grab sessions (bottle placed by hand, grab started from the panel; dry runs without a bottle not counted):\n\n"
                 + table(["Session (local start)", "Macro run to the end", "Approaches refused", "Reason"], hrows) + "\n")
    fact("c5.grab_manual_sessions", len(hs), "data/real/grab_sessions_real.csv")
    fact("c5.grab_manual_done", done, "data/real/grab_sessions_real.csv")
    fact("c5.grab_manual_skipped", skip, "data/real/grab_sessions_real.csv")
    fact("c5.grab_manual_notarget", notarget, "data/real/grab_sessions_real.csv")


DESC = {
    "front_stop_real.csv": "front-wall leg ends: stop target and corrected front ToF reading at the end of each leg",
    "grab_attempts_runs.csv": "grab events per run folder (started, done, refused, reasons)",
    "grab_sessions_real.csv": "hand-started grab sessions 2026-11-24 to 11-27, one row per session",
    "grab_timing_real.csv": "grab macro steps with times and servo pulses, complete and assisted runs",
    "leg_times_real.csv": "every leg of the complete and assisted runs: kind, target, result, time, distance, heading",
    "maze_runs_real.csv": "the 14 autonomous and assisted run folders of 2026-11-27",
    "red_stop_real.csv": "red-light events: source, timing and distance rolled to standstill",
    "run_totals_real.csv": "times per run section of the complete and assisted runs",
    "speed_real.csv": "wheel speeds per run (maximum and mean while moving)",
    "summary.json": "summary statistics written by the extractor (turns, stops, wall distance, end points)",
    "trace_redstop.csv": "encoder travel and wheel speed around each red stop made while moving (red-stop figure, Section 3.5.3, panel b)",
    "trace_redstop_events.csv": "timing of each red stop made while moving: first raw red frame, confirmed red, standstill",
    "trace_wallfollow.csv": "side distance samples of run 000350 used in the wall-following figure of this appendix",
    "turn_trials_real.csv": "every turn leg: commanded angle and gyro angle at the end",
    "wall_lateral_stats_real.csv": "side distance per wall-following leg (mean, SD, min, max)",
    "wall_side_samples_real.csv": "side distance samples of the wall-following legs of the complete runs",
    "wall_trace_real.csv": "all telemetry of run 000350: ToF, wheel speeds, heading",
}
CDESC = {"check": "robot self-check (sensors, servo board, power)", "tof": "ToF box test at 100, 200, 400 mm",
         "tilt": "IMU mounting tilt", "gyro": "gyro still test (bias, noise)", "spincal": "three-turn spin against the camera board",
         "wheelcal": "wheel calibration, two runs against the front ToF", "arm": "arm servo check"}


def raw_index():
    rows = []
    for p in sorted(REAL.glob("*.csv")) + [REAL / "summary.json"]:
        with open(p) as fh:
            lines = fh.read().splitlines()
        data = [l for l in lines if l and not l.startswith("#")]
        n = max(0, len(data) - 1) if p.suffix == ".csv" else "json"
        rows.append([rel(p), n, DESC.get(p.name, "extracted run data")])
    for p in sorted(CAL.glob("20261124-*.json")):
        kind = p.stem.split("-")[-1]
        rows.append([rel(p), "json", "calibration day 2026-11-24: " + CDESC.get(kind, kind)])
    write_md("raw_index.md", ["data/real/", "data/calib-log/"], ["File", "Rows", "Note"],
             [[r[0], r[1], r[2].replace("|", "/")] for r in rows])


def write_facts():
    lines = ["# c5 facts from REAL data, computed by analysis/run_all.py. Do not hand-edit."]
    for k, v, src in FACTS:
        lines.append(f"{k}: {v}  # Source: {src}, computed by run_all.py")
    (OUT / "facts_c5.yaml").write_text("\n".join(lines) + "\n")
    print(f"facts_c5.yaml: {len(FACTS)} keys")


def check_summary():
    """Cross-check against summary.json from the extractor."""
    sj = json.loads((REAL / "summary.json").read_text())
    got = {k: v for k, v, _ in FACTS}
    t = sj.get("turns_all", {})
    fe = sj.get("front_err_auto_done", {})
    bad = []
    if t and (int(got["c5.turn_n"]) != t["n"] or abs(float(got["c5.turn_err_sd_deg"]) - t["sd"]) > 0.01):
        bad.append("turns")
    if fe and (int(got["c5.stop_n"]) != fe["n"] or abs(float(got["c5.stop_err_sd_mm"]) - fe["sd"]) > 0.05):
        bad.append("front stops")
    print("summary.json cross-check:", "OK" if not bad else "MISMATCH " + ", ".join(bad))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    no_plots = "--no-plots" in argv
    OUT.mkdir(parents=True, exist_ok=True)
    J, files = calib()
    tof(J, files)
    maze_runs()
    complete_runs()
    turns()
    front_stops()
    wall()
    red_stops()
    grab()
    raw_index()
    write_facts()
    check_summary()
    if no_plots:
        print("tables written to out/; plots skipped (--no-plots)")
        return 0
    try:
        sys.path.insert(0, str(AD))
        import c5_figures
        c5_figures.main()
    except Exception as e:  # the tables are already written; say so, and fail the run
        print(f"tables written to out/; plots NOT made: {type(e).__name__}: {e}. "
              "The plots need matplotlib and the Times New Roman font (see README.md); "
              "use --no-plots for a tables-only run.")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
