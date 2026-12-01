#!/usr/bin/env python3
"""Tests for armfit.py (and the gain-aware bits of armgeo.py). stdlib unittest; run:
    python3 -m pytest -q tools/arm/test_armfit.py     (or python3 test_armfit.py)"""
import copy
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import armfit  # noqa: E402
import armgeo  # noqa: E402

MODEL = armgeo.load(armgeo.DEFAULT_PATH)
# base.zero_us when armfit.py --write last fitted the pitch joints (2026-11-25). The base zero moved to 2010 on
# 2026-11-26 (measured aim fix, commit d7b3989) without a refit. Update this when you re-run --write.
FIT_BASE_ZERO_US = 2100

TRUTH = {"shoulder.zero_us": 1340.0, "shoulder.us_per_deg": 10.5, "elbow.zero_us": 2000.0,
         "elbow.us_per_deg": 7.6, "wrist.zero_us": 1420.0, "wrist.us_per_deg": 8.4,
         "forearm_mm": 121.0, "grip_mm": 85.0}


def synthetic_obs(truth):
    """Every OBS of armfit (ranges dropped), its value replaced by what the TRUTH arm would show."""
    m = armfit.apply_params(MODEL, truth)
    out = []
    for ob in armfit.OBS:
        if ob["kind"] == "range":
            continue
        ob = dict(ob)
        ob["val"] = armfit.predict(m, ob)
        out.append(ob)
    return out


class FitTests(unittest.TestCase):
    def test_params_roundtrip(self):
        m = armfit.apply_params(MODEL, TRUTH)
        p = armfit.params_of(m)
        for k, v in TRUTH.items():
            self.assertAlmostEqual(p[k], v, delta=0.06, msg=k)

    def test_angle_rule_matches_armgeo(self):
        # link_angles must agree with armgeo's own angle rule (sign carries the gain)
        m = armfit.apply_params(MODEL, TRUTH)
        us = armfit.POSES["slider_grab"]
        a = armfit.link_angles(m, us)
        jm = armgeo.joint_map(m)
        sh = armgeo.angle_deg(m, jm["shoulder"], us["shoulder"])
        el = armgeo.angle_deg(m, jm["elbow"], us["elbow"])
        wr = armgeo.angle_deg(m, jm["wrist"], us["wrist"])
        self.assertAlmostEqual(a["upper_arm"], sh, places=6)
        self.assertAlmostEqual(a["forearm"], sh + el, places=6)
        self.assertAlmostEqual(a["claw"], sh + el + wr, places=6)
        # a higher elbow pulse folds the forearm forward by 1 deg per elbow.us_per_deg
        us2 = dict(us, elbow=us["elbow"] + TRUTH["elbow.us_per_deg"] * 10)
        self.assertAlmostEqual(armfit.link_angles(m, us2)["forearm"] - a["forearm"], 10.0, places=3)  # sign stored to 5 decimals

    def test_recovers_known_arm(self):
        # noiseless observations of a known arm, flat priors: the fit must find that arm again
        obs = synthetic_obs(TRUTH)
        priors = {k: (v + 3.0, 50.0, "") for k, v in TRUTH.items() if k in ("forearm_mm", "grip_mm")}
        start = armfit.params_of(MODEL)
        start.update({"shoulder.zero_us": 1350.0, "shoulder.us_per_deg": 11.111, "elbow.zero_us": 1930.0,
                      "elbow.us_per_deg": 11.111, "wrist.zero_us": 1500.0, "wrist.us_per_deg": 11.111,
                      "forearm_mm": 125.0, "grip_mm": 92.0})
        res = armfit.fit(MODEL, obs, priors, start=start)
        for k in ("shoulder.zero_us", "elbow.zero_us", "wrist.zero_us"):
            self.assertAlmostEqual(res["params"][k], TRUTH[k], delta=3.0, msg=k)
        for k in ("shoulder.us_per_deg", "elbow.us_per_deg", "wrist.us_per_deg"):
            self.assertAlmostEqual(res["params"][k], TRUTH[k], delta=0.1, msg=k)
        self.assertAlmostEqual(res["params"]["forearm_mm"], TRUTH["forearm_mm"], delta=2.0)
        self.assertLess(res["chi2"], 0.05)

    def test_real_fit_is_sane(self):
        # the committed model is the fit of the committed observations, and it explains the floor grab
        res = armfit.fit(MODEL)
        self.assertLess(res["chi2"] / res["dof"], 4.0)
        p = res["params"]
        self.assertTrue(6.0 < p["elbow.us_per_deg"] < 9.5, p["elbow.us_per_deg"])
        self.assertTrue(115 < p["forearm_mm"] < 132, p["forearm_mm"])
        g = armgeo.fk(res["model"], armfit.POSES["floor_closed"])["points"]["grip_point"]
        self.assertLess(abs(g[1] - (armfit.TOF_Y + 127 + armfit.TUBE_R)), 30.0)
        # the file holds this fit (re-run armfit.py --write if this fails). The position observations see the base
        # yaw, so the refit moves with base.zero_us; the pitch fit was written with base at FIT_BASE_ZERO_US. Hold the
        # base there and the refit must match the file tightly (catches hand edits, OBS/PRIORS changed without a refit).
        cur = armfit.params_of(MODEL)
        held = copy.deepcopy(MODEL)
        armgeo.joint_map(held)["base"]["zero_us"] = FIT_BASE_ZERO_US
        ph = armfit.fit(held)["params"]
        for k in armfit.PARAMS:
            tol = 0.5 if k.endswith("zero_us") or k.endswith("_mm") else 0.02
            self.assertAlmostEqual(cur[k], ph[k], delta=tol, msg=k)
        # and at the CURRENT base zero the file is still the fit to within fit noise (0.1 sigma; base 2100 -> 2010
        # moved it <= 0.05 sigma). A base change that makes the pitch fit really stale fails here: refit then.
        for k in armfit.PARAMS:
            self.assertLess(abs(cur[k] - p[k]), 0.1 * res["sigma"][k], k)
        # the taught floor grab is SAFE with the fitted model
        self.assertTrue(armgeo.check(res["model"], armfit.POSES["floor_lowered"])["safe"])

    def test_bottle_table_reaches_every_height(self):
        rows = armfit.bottle_table(MODEL, heights=(0, 100, 200))
        self.assertTrue(all(r["ok"] for r in rows), rows)
        for r in rows:
            g = armgeo.fk(MODEL, r["us"])["points"]["grip_point"]
            self.assertAlmostEqual(g[2], r["z"], delta=1.5)

    def test_region_table_covers_the_real_pick(self):
        # bottle on the 213 mm stand: jaws ~250-320 up, 300-350 ahead must have SAFE poses
        res = armfit.fit(MODEL)
        rows = armfit.region_table(MODEL, res, zs=(285, 320), ys=(300, 350))
        self.assertTrue(all(r["ok"] for r in rows), rows)
        for r in rows:
            g = armgeo.fk(MODEL, r["us"])["points"]["grip_point"]
            self.assertAlmostEqual(g[1], r["y"], delta=1.5)
            self.assertAlmostEqual(g[2], r["z"], delta=1.5)

    def test_measurement_value_runs(self):
        res = armfit.fit(MODEL)
        out = armfit.measurement_value(MODEL, res, [armfit.POSES["floor_closed"]])
        self.assertEqual(len(out), len(armfit.CANDIDATES))
        for _label, now, after in out:
            self.assertLessEqual(after, now + 1e-6)


class ArmgeoGainTests(unittest.TestCase):
    def test_speed_counts_the_gain(self):
        m = copy.deepcopy(MODEL)
        jm = armgeo.joint_map(m)
        jm["elbow"]["sign"] = 2.0
        rate, who = armgeo.speed(m, {"elbow": 2000}, {"elbow": 2000 + m["us_per_deg"] * 10}, 1000)
        self.assertEqual(who, "elbow")
        self.assertAlmostEqual(rate, 20.0, places=6)

    def test_peak_speed_is_the_eased_ramp_peak(self):
        # firmware ramp = smoothstep (protocol/src/ramp.rs): peak 1.5 x average, same as armsim.js RAMP_PEAK
        self.assertEqual(armgeo.RAMP_PEAK, 1.5)
        m = copy.deepcopy(MODEL)
        a, b = {"elbow": 2000}, {"elbow": 2000 + m["us_per_deg"] * 10}
        avg, _ = armgeo.speed(m, a, b, 1000)
        peak, who = armgeo.peak_speed(m, a, b, 1000)
        self.assertEqual(who, "elbow")
        self.assertAlmostEqual(peak, avg * 1.5, places=9)

    def test_ease_matches_the_firmware_smoothstep(self):
        self.assertEqual((armgeo.ease(0.0), armgeo.ease(0.5), armgeo.ease(1.0)), (0.0, 0.5, 1.0))
        self.assertEqual((armgeo.ease(-1.0), armgeo.ease(2.0)), (0.0, 1.0))
        prev = 0.0
        for i in range(1, 101):
            f = armgeo.ease(i / 100.0)
            self.assertGreaterEqual(f, prev)
            self.assertAlmostEqual(f + armgeo.ease(1 - i / 100.0), 1.0, places=12)
            prev = f
        self.assertAlmostEqual((armgeo.ease(0.5001) - armgeo.ease(0.4999)) / 0.0002, 1.5, places=4)

    def test_fast_check_uses_the_peak(self):
        # a move at 45 deg/s average peaks at 67.5 > max_deg_per_s 60: UNSAFE (too fast); 39 average (58.5) passes
        m = copy.deepcopy(MODEL)
        m["max_deg_per_s"] = 60
        jm = armgeo.joint_map(m)
        g = abs(jm["wrist"].get("sign", 1) or 1)
        base = dict(next(p for p in m["poses"] if p["name"] == "ready")["us"])
        for avg, fast in ((45.0, True), (39.0, False)):
            to = dict(base, wrist=base["wrist"] + avg * m["us_per_deg"] / g)
            m["poses"] = [{"name": "a", "us": base}, {"name": "b", "us": to, "duration_ms": 1000}]
            row = armgeo.run_poses(m)[1]
            self.assertEqual(row["fast"], fast, avg)
            self.assertAlmostEqual(row["rate"], avg * 1.5, places=6)

    def test_ik_inverts_fk_with_gains(self):
        us = armgeo.ik(MODEL, 330.0, 250.0, 100.0)
        self.assertIsNotNone(us)
        g = armgeo.fk(MODEL, us)["points"]["grip_point"]
        self.assertAlmostEqual(g[1], 330.0, delta=1.5)
        self.assertAlmostEqual(g[2], 250.0, delta=1.5)

    def test_perturb_moves_real_degrees(self):
        reps = armgeo.perturb_report(MODEL, 10)
        names = {jn for jn, _d, _rows in reps}
        self.assertIn("elbow", names)   # fitted joints are perturbed too


if __name__ == "__main__":
    unittest.main()
