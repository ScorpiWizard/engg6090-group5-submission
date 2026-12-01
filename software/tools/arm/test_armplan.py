#!/usr/bin/env python3
"""Tests for armplan.py (raised-bottle drive-in poses). stdlib unittest; run:
    /usr/local/bin/python3.12 tools/arm/test_armplan.py     (or python3 -m pytest -q ...)"""
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import armgeo  # noqa: E402
import armplan  # noqa: E402

MODEL = armgeo.load(armplan.DEFAULT_MODEL)
TOML = armplan.read_toml(armplan.DEFAULT_TOML)
# the real target (team 2026-11-25): yogurt bottle r 20 x 100 on the 213 mm Lysol canister
REAL = {"radius": "20", "height": "100", "stand_face": "52"}
TUBE = {"radius": "16.25", "height": "300", "grip_us": "1250"}


def params(args):
    return armplan.Params(MODEL, TOML, dict(args))


class PlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p = params(REAL)
        cls.plan = armplan.plan_h(MODEL, cls.p, 213)

    def test_real_target_reachable_and_safe(self):
        r = self.plan
        self.assertTrue(r["ok"], r.get("why"))
        for name, c in r["checks"].items():
            self.assertTrue(c["safe"], "%s: %s" % (name, c.get("worst")))
        # bottle centre kept >= 300 mm ahead of the axle (team: model error grows closer in)
        self.assertGreaterEqual(r["y"], 300)
        self.assertLessEqual(r["y"], 450)
        # grip on the body, between the stand top and the bottle top
        self.assertGreater(r["z"], 213)
        self.assertLess(r["z"], 213 + 100)
        # the canister (stand) is what the front ToF sees at the grab
        self.assertEqual(r["tof_sees"], "stand")
        # the base turns the claw onto the axle line (where the approach puts the bottle)
        for k in ("reach", "close", "lift"):
            self.assertAlmostEqual(armgeo.fk(MODEL, r[k])["grip_point"][0], 0.0, delta=1.0, msg=k)

    def test_close_uses_grip_us_and_never_past_1250(self):
        r = self.plan
        self.assertEqual(r["close"]["gripper"], self.p.grip_us)
        self.assertEqual(r["reach"]["gripper"], 500)
        for q in armplan.build_poses(MODEL, self.p, r):
            self.assertLessEqual(q["us"]["gripper"], 1250, q["name"])
            self.assertGreaterEqual(q["duration_ms"], 1200, q["name"])

    def test_grip_us_past_1250_refused(self):
        with self.assertRaises(SystemExit):
            params(dict(REAL, grip_us="1300"))

    def test_write_stamps_the_plan_and_all_poses_safe(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "arm_model.json")
            bad = armplan.write_plan(armplan.DEFAULT_MODEL, out, MODEL, self.p, self.plan)
            self.assertEqual(bad, [])
            with open(out) as fh:
                m = json.load(fh)
        plan = m["plan"]
        self.assertEqual((plan["sequence"], plan["stand_mm"]), ("drive-in", 213))
        self.assertEqual(plan["grip_us"], self.p.grip_us)
        self.assertEqual(plan["drive_in_mm"], self.p.drive_in)
        for j in MODEL["joints"]:
            if j["name"] in armgeo.CHAIN:
                self.assertEqual(plan["joints"][j["name"]]["zero_us"], j["zero_us"])
        self.assertEqual(m["bottle"]["xy"][1], self.plan["y"])
        names = {q["name"]: q for q in m["poses"]}
        for n in ("bottle_ready", "bottle_reach", "bottle_close", "bottle_lift", "bottle_carry",
                  "dry_ready", "dry_reach", "dry_close", "dry_lift", "dry_carry"):
            self.assertIn(n, names)
            self.assertTrue(names[n]["check"]["safe"], n)
        # dry run rehearses the same pulses
        for n in ("ready", "reach", "close", "lift", "carry"):
            self.assertEqual(names["dry_" + n]["us"], names["bottle_" + n]["us"], n)
        # the stand is only added for the check, never written into the body list
        self.assertFalse(any(b["name"] == "stand" for b in m["body"]))

    def test_committed_model_is_this_plan(self):
        """config/arm_model.json must be armplan's current output for robot.toml's stand height
        (else: rerun armplan.py --h <stand> --write after a model refit)."""
        stand = self.p.stand_mm_toml
        mp = MODEL.get("plan") or {}
        self.assertEqual(mp.get("stand_mm"), stand)
        if stand != 213:
            self.skipTest("robot.toml is set for another target (stand %s)" % stand)
        names = {q["name"]: q["us"] for q in MODEL["poses"]}
        self.assertEqual(names["bottle_reach"], self.plan["reach"])
        self.assertEqual(names["bottle_close"], self.plan["close"])
        self.assertEqual(MODEL["bottle"]["xy"][1], self.plan["y"])

    def test_unreachable_height_says_why(self):
        r = armplan.plan_h(MODEL, self.p, 600)
        self.assertFalse(r["ok"])
        self.assertIn("no safe IK", r["why"])


class FloorTests(unittest.TestCase):
    """Floor set-down at the finish (recycle depot), from the carry pose, no stand."""
    @classmethod
    def setUpClass(cls):
        cls.p = params(REAL)
        cls.plan = armplan.plan_h(MODEL, cls.p, 213)
        cls.f = cls.plan["floor"]

    def test_planned_plumb_and_safe(self):
        f = self.f
        self.assertTrue(f["ok"], f.get("why"))
        for name, c in f["checks"].items():
            self.assertTrue(c["safe"], "%s: %s" % (name, c.get("worst")))
        m = armplan.no_stand(self.plan["model"])
        hl = self.plan["hl"]
        bottom, rim, y, tilt = armplan.held_axis(m, f["lower"], hl, 20.0)
        self.assertLess(tilt, 2.0)                                       # lower: bottle upright, firm grip
        self.assertEqual(f["lower"]["gripper"], self.p.grip_us)
        for k in ("ease", "tip", "above", "touch"):
            self.assertEqual(f[k]["gripper"], self.p.floor_swing_us, k)  # eased: the bottle hangs plumb
            self.assertAlmostEqual(armgeo.fk(MODEL, f[k])["grip_point"][0], 0.0, delta=1.0, msg=k)
        self.assertEqual(f["open"]["gripper"], 500)
        # claw angle capped where the swung bottle meets the palm
        lim = armgeo.hang_max_swing_deg(m)
        self.assertIsNotNone(lim)
        self.assertLessEqual(f["claw_deg"], 90 + lim)
        self.assertLessEqual(armgeo.hang_swing_deg(armgeo.fk(m, f["touch"]), hl), lim + 0.5)
        # tip turns the claw about the grip point: the plumb bottle does not move
        g0, g1 = armgeo.fk(m, f["ease"])["grip_point"], armgeo.fk(m, f["tip"])["grip_point"]
        self.assertLess(math.dist(g0, g1), 25.0)
        # the touch is the lowest hang: lower than the upright hold, above = higher at the same spot
        self.assertLess(f["touch_bottom_mm"], f["lower_bottom_mm"])
        self.assertGreaterEqual(f["touch_bottom_mm"], -armplan.FLOOR_PRESS_MM - 0.5)
        self.assertAlmostEqual(f["drop_mm"], max(0.0, f["touch_bottom_mm"]))
        self.assertGreater(armgeo.fk(m, f["above"])["grip_point"][2], armgeo.fk(m, f["touch"])["grip_point"][2] + 10)
        self.assertGreater(f["y"], self.p.nose_y + 50)                  # in front of the nose
        self.assertLessEqual(f["load"], MODEL["shoulder_load"]["max_gmm"])

    def test_palm_cap_follows_the_model(self):
        # a palm far behind the bottle lets the claw tip further and the bottle get lower
        lim0 = armgeo.hang_max_swing_deg({"hang": {"palm_back_mm": 23}, "bottle": {"radius_mm": 20}})
        lim1 = armgeo.hang_max_swing_deg({"hang": {"palm_back_mm": 45}, "bottle": {"radius_mm": 20}})
        self.assertAlmostEqual(lim0, 16.2, delta=0.5)
        self.assertAlmostEqual(lim1, 54.5, delta=0.5)
        self.assertEqual(armgeo.hang_max_swing_deg({"hang": {"palm_back_mm": 15}, "bottle": {"radius_mm": 20}}), 0.0)
        self.assertIsNone(armgeo.hang_max_swing_deg({"bottle": {"radius_mm": 20}}))

    def test_check_flags_swing_past_the_palm_and_load(self):
        m = armplan.no_stand(self.plan["model"])
        hl = self.plan["hl"]
        us = dict(self.f["touch"], wrist=self.f["touch"]["wrist"] - 250)   # claw tipped ~28 deg further
        c = armgeo.check(m, us, {"bottle": True, "held": True, "hang": True}, hl)
        self.assertFalse(c["safe"])
        self.assertIn("swings", c["worst"])
        # the old 135-deg floor release was 1.25 x the grab's shoulder load
        old = {"base": 1984, "shoulder": 1091, "elbow": 2687, "wrist": 1309, "wrist_roll": 850, "gripper": 1100}
        self.assertGreater(armgeo.shoulder_moment(MODEL, old, held=True), MODEL["shoulder_load"]["max_gmm"])
        lift = next(q["us"] for q in MODEL["poses"] if q["name"] == "bottle_lift")
        self.assertLess(armgeo.shoulder_moment(MODEL, lift, held=True), MODEL["shoulder_load"]["max_gmm"])

    def test_floor_poses_written_and_checked(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "arm_model.json")
            self.assertEqual(armplan.write_plan(armplan.DEFAULT_MODEL, out, MODEL, self.p, self.plan), [])
            with open(out) as fh:
                m = json.load(fh)
        names = {q["name"]: q for q in m["poses"]}
        seq = TOML["arm"]["floor_release_sequence"]
        # default = upright set-down (open at the lowest safe upright hold); swing poses stay in the file, unused
        self.assertEqual(seq, ["bottle_floor_lower", "bottle_floor_drop_open", "bottle_floor_drop_rise", "bottle_floor_drop_ready_end"])
        self.assertEqual(names["bottle_floor_drop_open"]["us"], dict(names["bottle_floor_lower"]["us"], gripper=500))
        self.assertGreaterEqual(names["bottle_floor_drop_open"]["duration_ms"], armplan.FLOOR_HANG_MS)   # slow open
        self.assertLessEqual(names["bottle_floor_lower"]["check"]["shoulder_load_gmm"] if "shoulder_load_gmm" in names["bottle_floor_lower"]["check"] else 0, MODEL["shoulder_load"]["max_gmm"])
        for n in seq + ["bottle_floor_start"]:
            self.assertTrue(names[n]["check"]["safe"], n)
            self.assertEqual(names[n.replace("bottle_", "dry_", 1)]["us"], names[n]["us"], n)
        self.assertEqual(names["bottle_floor_start"]["us"], names["bottle_carry"]["us"])
        self.assertEqual(names["bottle_floor_ready_end"]["us"], names["ready"]["us"])   # rest, never straight up
        for n in ("lower", "ease", "tip", "above", "touch"):
            self.assertTrue(names["bottle_floor_" + n]["held"], n)
        for n in ("ease", "tip", "above", "touch"):
            self.assertTrue(names["bottle_floor_" + n].get("hang"), n)
        self.assertTrue(names["bottle_floor_touch"].get("touch"))
        for n in ("open", "rise", "ready_end"):
            self.assertFalse(names["bottle_floor_" + n]["held"], n)
            self.assertEqual(len(names["bottle_floor_" + n]["standing_xy"]), 2, n)
        # eased peak speed inside max_deg_per_s along the real sequence (carry first); the hanging moves slower
        prev = names["bottle_carry"]
        for n in seq:
            q = names[n]
            rate = armgeo.peak_speed(m, prev["us"], q["us"], q["duration_ms"])[0]
            self.assertLessEqual(rate, m["max_deg_per_s"], n)
            if q.get("hang"):
                self.assertLessEqual(rate, armplan.FLOOR_RATE_DEG_S * armgeo.RAMP_PEAK + 0.5, n)
                self.assertGreaterEqual(q["duration_ms"], armplan.FLOOR_HANG_MS, n)
            prev = q

    def test_held_bottle_local_uses_the_stand(self):
        hl = armgeo.held_bottle_local(MODEL)
        close = next(q["us"] for q in MODEL["poses"] if q["name"] == "bottle_close")
        ref = armplan.held_local(MODEL, MODEL["bottle"]["stand_mm"], close)
        for a, b in zip(hl, ref):
            for u, v in zip(a, b):
                self.assertAlmostEqual(u, v, places=6)


class GeometryTests(unittest.TestCase):
    def test_front_tof_target(self):
        p = params(REAL)
        # canister 213 tall, ToF at z 75: only the stand is in the beam at 100 mm
        self.assertEqual(armplan.front_tof_target(p, 213, 100)[0], "stand")
        self.assertEqual(armplan.front_tof_target(p, 213, 100)[1], 52)
        # bottle on the floor: the bottle
        self.assertEqual(armplan.front_tof_target(params(TUBE), 0, 150)[0], "bottle")

    def test_practice_tube_on_the_floor_reachable(self):
        p = params(TUBE)
        r = armplan.plan_h(MODEL, p, 0)
        self.assertTrue(r["ok"], r.get("why"))
        self.assertEqual(r["close"]["gripper"], 1250)
        self.assertEqual(r["tof_sees"], "bottle")


if __name__ == "__main__":
    unittest.main()
