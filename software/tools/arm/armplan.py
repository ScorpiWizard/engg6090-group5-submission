#!/usr/bin/env python3
"""armplan.py: arm poses for a bottle standing on a stand of height h (mm), from config/arm_model.json.

Stdlib only (Python 3.8+; reads robot.toml with tomllib when there is one, else a tiny parser).
Uses armgeo.py (same folder) for forward kinematics, IK, joint limits and the clearance check, so the
poses always come from whatever the model says. Rerun it after every model change (the team's fit).

Grab plan ("drive-in"), the one g5-run runs with [arm] pregrab_sequence (design notes):
  approach (camera + front ToF) stops drive_in_mm short of the grab spot
  pregrab_sequence: bottle_ready (arm up) -> bottle_reach (jaws open, claw ~level, at grip height h + grip_above,
                    grip point drive_in_mm short of the bottle centre)
  drive-in on the wheel encoders (drive_in_mm), the bottle slides between the open jaws
  grab_sequence:    bottle_close (gripper -> grip_us) -> bottle_lift (+lift_mm) -> bottle_carry (balanced driving pose)
The grip point y (bottle centre ahead of the axle at the grab) is chosen here and written to bottle.xy, which the
approach uses as arm.claw_y_mm.

CLI:
  python3 armplan.py                          table for h = 0, 50, 100, 150, 200 (reachable or why not)
  python3 armplan.py --h 120                  one height, full pose table + checks
  python3 armplan.py --h 120 --write [OUT]    write the dry_* / bottle_* poses, bottle and plan into OUT
                                              (default: the model file itself). Refuses an unreachable h.
  options: --model PATH  --toml PATH  --grip-above MM  --lift MM  --grip-us US  --drive-in MM
           --claw-x MM (grip point right of the axle line, default 0: the base turns the claw onto the
           axle line, where the approach puts the bottle)
           --radius MM --height MM (object; default: the model's bottle)  --stand-face MM (bottle centre to the
           stand's front face, default = radius)  --set joint.field=value (what-if, e.g. elbow.zero_us=1550)
           --taught (FK of the team's taught poses with this model)
Exit 0 = every asked h reachable (or --write done), 1 = some h unreachable, 2 = bad input.
"""
import copy
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import armgeo  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
DEFAULT_MODEL = os.path.join(REPO, "config", "arm_model.json")
DEFAULT_TOML = os.path.join(REPO, "config", "robot.toml")
HEIGHTS = [0, 50, 100, 150, 200]

# The team's taught poses, 2026-11-25 (tools/robot-day/calib-log/arm-teach-20261125/log.jsonl). Pulses by joint.
BALANCED = {"base": 2080, "shoulder": 1600, "elbow": 2700, "wrist": 550, "wrist_roll": 850}  # "Balanced good pose"
TAUGHT = [
    ("Reach_2 (start)", {"base": 2050, "shoulder": 1500, "elbow": 2700, "wrist_roll": 890, "wrist": 1310, "gripper": 500}),
    ("lowered, tube in jaws", {"base": 2050, "shoulder": 1250, "elbow": 2700, "wrist_roll": 890, "wrist": 1310, "gripper": 500}),
    ("lifted, pointing up", {"base": 2050, "shoulder": 1370, "elbow": 2360, "wrist_roll": 880, "wrist": 2450, "gripper": 1250}),
    ("Balanced good pose", dict(BALANCED, gripper=775)),
]
# grab-teach-rec.jsonl: last good front ToF 143-145 mm, then 16 mm more by encoders before the close; after the
# close the ToF read the tube at 119-134 mm. Tube centre ahead of the axle = 211.8 + ~129 + 16.25 = ~357 mm.
TAUGHT_TUBE_Y = 357.0

# claw angle tried, deg from straight up: 90 = level, > 90 = tips down. The team's taught floor grab closed with the claw
# ~130 (tube held fine), so down to 150 is allowed; the cost prefers level.
CLAW_TRY = list(range(70, 151, 5))


# ------------------------------------------------------------------------------------------- inputs
def read_toml(path):
    try:
        import tomllib
        with open(path, "rb") as fh:
            return tomllib.load(fh)
    except ImportError:
        pass
    out, sect = {}, None
    with open(path) as fh:
        for line in fh:
            line = line.split("#", 1)[0].strip()
            m = re.match(r"^\[([A-Za-z0-9_.]+)\]$", line)
            if m:
                sect = out
                for k in m.group(1).split("."):
                    sect = sect.setdefault(k, {})
                continue
            m = re.match(r"^([A-Za-z0-9_]+)\s*=\s*(.+)$", line)
            if m and sect is not None:
                v = m.group(2).strip()
                try:
                    sect[m.group(1)] = json.loads(v.replace("'", '"'))
                except ValueError:
                    sect[m.group(1)] = v.strip('"')
    return out


def apply_sets(model, sets):
    jm = armgeo.joint_map(model)
    for s in sets:
        key, val = s.split("=", 1)
        name, field = key.split(".", 1)
        v = json.loads(val)
        if name in jm:
            jm[name][field] = v
        else:
            model.setdefault(name, {})[field] = v


class Params:
    def __init__(self, model, toml, args):
        b, a = toml.get("bottle", {}), toml.get("arm", {})
        robot, safety = toml.get("robot", {}), toml.get("safety", {})
        mb = model.get("bottle") or {}
        self.radius = float(args.get("radius", mb.get("radius_mm", b.get("radius_mm", 16.25))))
        self.height = float(args.get("height", mb.get("height_mm", 300.0)))
        sf = b.get("stand_radius_mm", b.get("stand_face_mm"))
        self.stand_face = float(args.get("stand_face", sf if sf is not None else self.radius))
        self.grip_above = float(args.get("grip_above", b.get("grasp_height_mm", 80.0)))   # preferred grip height
        self.grip_min = float(args.get("grip_min", 45.0))   # claw (r 28) + 15 clearance above the stand top
        self.grip_max = float(args["grip_max"]) if "grip_max" in args else None   # default height - 30
        self.lift = float(args.get("lift", b.get("lift_mm", 40.0)))
        self.drive_in = float(args.get("drive_in", b.get("drive_in_mm", 80.0)))
        self.grip_us = int(args.get("grip_us", a.get("grip_us", 1250)))
        if not 500 <= self.grip_us <= 1250:   # the team 2026-11-25: 1250 = fully closed, never past
            raise SystemExit("grip_us %d outside 500..1250 (1250 = fully closed, never past)" % self.grip_us)
        self.nose_y = float(robot.get("nose_y_mm", 215.0))
        self.nose_clear = float(b.get("nose_clear_mm", 16.8))
        tof = toml.get("tof", {}).get("front", {})
        self.tof_y = float(tof.get("y_mm", 211.8))
        self.tof_z = float(b.get("tof_z_mm", 75.0))
        self.tof_up = float(b.get("tof_up_deg", 13.0))
        self.tof_down = float(b.get("tof_down_deg", 5.0))
        self.stand_mm_toml = float(b.get("stand_height_mm", b.get("stand_mm", 0.0)))
        self.object_stop = float(safety.get("object_stop_mm", 5.0))
        # mm right of the axle line where the grip point goes: the approach puts the bottle on the axle
        # line (ScanAim aims it), so the base turns the claw onto x = 0 (the arm's own plane is ~6 mm
        # right). --claw-x keeps another target.
        self.x = float(args.get("claw_x", 0.0))
        self.tip_behind_grip = norm3(sub3(model["tip"]["origin"], model["grip_point"]["origin"]))
        # floor set-down (plan_floor): the eased grip the bottle swings plumb on, and the claw angle at the touch
        self.floor_swing_us = int(args.get("floor_swing_us", a.get("floor_swing_us", 950)))
        if not 500 <= self.floor_swing_us <= self.grip_us:
            raise SystemExit("floor_swing_us %d outside 500..grip_us %d" % (self.floor_swing_us, self.grip_us))
        self.floor_claw_deg = float(args.get("floor_claw_deg", a.get("floor_claw_deg", 170)))


def sub3(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm3(a):
    return math.sqrt(sum(v * v for v in a))


# ------------------------------------------------------------------------------------------- geometry
def front_tof_target(p, h, reading):
    """What the front ToF sees at a reading (mm along the beam) with the bottle on a stand of height h:
    ("bottle"|"stand"|"none", offset = bottle centre minus the seen surface, mm)."""
    top = p.tof_z + reading * math.tan(math.radians(p.tof_up))
    bot = p.tof_z - reading * math.tan(math.radians(p.tof_down))
    seen = []
    if h < top and h + p.height > bot:
        seen.append(("bottle", p.radius))
    if h > 0 and h > bot:
        seen.append(("stand", p.stand_face))
    if not seen:
        return ("none", p.radius)
    return max(seen, key=lambda s: s[1])


def grab_reading(p, h, y):
    """Front ToF reading at the grab stop (iterated: the seen surface depends on the range)."""
    r = y - p.radius - p.tof_y
    what = "bottle"
    for _ in range(3):
        what, off = front_tof_target(p, h, max(r, 0.0))
        r = y - off - p.tof_y
    return r, what


def with_stand(model, p, h, y):
    m = copy.deepcopy(model)
    m["bottle"] = {"radius_mm": p.radius, "height_mm": p.height, "xy": [p.x, y], "grab_pose": "bottle_close"}
    if h > 0:
        s = p.stand_face
        m["body"] = m["body"] + [{"name": "stand", "min": [p.x - s, y - s, 0.0], "max": [p.x + s, y + s, h]}]
    return m


def held_local(model, h, close_us):
    """Held bottle axis (bottom, top) in the wrist_roll frame of the close pose, bottle standing on the stand."""
    b = model["bottle"]
    inv = armgeo.invert_rigid(armgeo.fk(model, close_us)["frames"]["wrist_roll"])
    x, y = b["xy"]
    r = b["radius_mm"]
    return armgeo.apply(inv, [x, y, h + r]), armgeo.apply(inv, [x, y, h + b["height_mm"] - r])


def standing_clear(model, h, us):
    """Closest non-claw link to the standing bottle (mm, capsule to capsule)."""
    b = model["bottle"]
    x, y = b["xy"]
    r = b["radius_mm"]
    pts = armgeo.fk(model, us)["points"]
    p, q = [x, y, h + r], [x, y, h + b["height_mm"] - r]
    best = None
    for ln in model["links"]:
        if ln["name"] in ("claw", "turret"):
            continue
        d = armgeo.seg_seg(p, q, pts[ln["from"]], pts[ln["to"]]) - r - ln["radius_mm"]
        if best is None or d < best[0]:
            best = (d, ln["name"])
    return best


# Ramp speed of the planned moves. The team 2026-11-26 after the first dry run: "extremely fast, could have knocked
# the bottle over"; 12 deg/s was "really slow", the team asked 50 % faster -> 18. Was 30 deg/s in NOMINAL degrees (the fitted elbow gain made that ~44 real deg/s), floor 1200 ms.
RATE_DEG_S = 18.0      # fastest joint, REAL degrees per second (fitted gain in "sign")
FLOOR_MS = 1400        # shortest move
GRIP_FLOOR_MS = 1700   # any move that opens/closes the jaws (slow, gentle close on a light bottle)


def duration(model, a, b, rate=None, floor_ms=None):
    rate = RATE_DEG_S if rate is None else rate
    floor_ms = FLOOR_MS if floor_ms is None else floor_ms
    jm = armgeo.joint_map(model)
    worst = 0.0
    for k, v in b.items():
        if k in a and k != "gripper":
            gain = abs(jm[k].get("sign", 1)) if k in jm else 1.0
            worst = max(worst, abs(v - a[k]) * gain / model["us_per_deg"])
    if "gripper" in a and "gripper" in b and a["gripper"] != b["gripper"]:
        floor_ms = max(floor_ms, GRIP_FLOOR_MS)
    return int(math.ceil(max(floor_ms, worst / rate * 1000.0) / 100.0) * 100)


# rise waypoint between rest and reach: (mm further back, mm higher) than the grip point, tried in order
RISE_TRY = ((60, 40), (80, 60), (100, 80), (40, 60), (120, 100), (60, 100))


def ready_us(model):
    pose = next((q for q in model.get("poses", []) if q["name"] == "ready"), None)
    if pose:
        return dict(pose["us"])
    jm = armgeo.joint_map(model)
    return {n: j["zero_us"] for n, j in jm.items()}


def upright_ready(model):
    """The model's "ready" with the elbow moved so the forearm stands upright (wrist straight above the
    elbow; the fitted model's ready leans the forearm back ~13 deg). Pitch and the rest kept. Falls back to
    ready when no SAFE upright elbow is inside the elbow's limits. Returns (us, note)."""
    base = ready_us(model)
    e = armgeo.joint_map(model)["elbow"]
    best = None
    for us in range(int(e.get("min_us", 400)), int(e.get("max_us", 2700)) + 1, 5):
        u = dict(base, elbow=us)
        pts = armgeo.fk(model, u)["points"]
        lean = math.degrees(math.atan2(pts["wrist"][1] - pts["elbow"][1], pts["wrist"][2] - pts["elbow"][2]))
        if best is None or abs(lean) < abs(best[1]):
            best = (u, lean)
    u, lean = best
    c = armgeo.check(model, u, {"name": "ready_upright"})
    pts0 = armgeo.fk(model, base)["points"]
    lean0 = math.degrees(math.atan2(pts0["wrist"][1] - pts0["elbow"][1], pts0["wrist"][2] - pts0["elbow"][2]))
    if abs(lean) > 3 or not c.get("safe", False):
        return base, "ready kept (forearm %.0f deg from upright; no safe upright elbow)" % lean0
    return u, "ready corrected: elbow %d -> %d us (forearm %.0f -> %.0f deg from upright)" % (
        base["elbow"], u["elbow"], lean0, lean)


def aim_base(model, us, x_target):
    """Turn the base so the grip point lands at x = x_target (mm right of the axle line); the rest of
    the pose unchanged. A few secant steps on the base pulse (the turn is ~1 deg)."""
    if us is None:
        return None
    def gx(b):
        return armgeo.fk(model, dict(us, base=b))["grip_point"][0] - x_target
    b0 = float(us["base"])
    b1 = b0 + 10.0
    f0, f1 = gx(b0), gx(b1)
    for _ in range(6):
        if abs(f1) < 0.2 or f1 == f0:
            break
        b0, b1, f0 = b1, b1 - f1 * (b1 - b0) / (f1 - f0), f1
        f1 = gx(b1)
    return dict(us, base=int(round(b1)))


def no_stand(m):
    n = dict(m)
    n["body"] = [b for b in m["body"] if b["name"] != "stand"]
    return n


def check_pose(m, us, prev_us, flags, hl, held_floor=True, ramp_m=None):
    return _check_pose(m, us, prev_us, flags, hl, held_floor, ramp_m)


def _check_pose(m, us, prev_us, flags, hl, held_floor=True, ramp_m=None):
    """End pose + straight pulse ramp from prev_us. ramp_m: model for the ramp (the lift off the stand uses one
    without the stand: the bottle starts on it, like armgeo's held_floor=False for the floor)."""
    pose = dict(flags)
    c = armgeo.check(m, us, pose, hl, held_floor)
    if prev_us is not None:
        ph = bool(flags.get("held_prev"))
        rp = dict(pose, held=ph or bool(pose.get("held")))
        rc = armgeo.ramp_check(ramp_m or m, prev_us, us, rp, hl, held_floor=ph and bool(pose.get("held")))
        if rc and rc["margin_mm"] < c["margin_mm"]:
            c = dict(c, margin_mm=rc["margin_mm"], worst=rc["worst"] + " (on the way)", safe=c["safe"] and rc["safe"],
                     min_clearance_mm=rc["min_clearance_mm"])
    return c


def plan_h(model, p, h):
    """Best drive-in plan for stand height h: searches the grip height on the object (grip_min..height - 30),
    the claw angle (CLAW_TRY) and the grip y; cost prefers the shoulder near upright, the claw level, the grip
    near grip_above and y near the taught spot. Returns dict(ok, why, ...)."""
    g_lo, g_hi = p.grip_min, (p.grip_max if p.grip_max is not None else p.height - 30.0)
    if g_hi < g_lo:
        return {"ok": False, "h": h, "why": "object too short (height %.0f) for a grip %.0f..%.0f up" % (p.height, g_lo, g_hi)}
    grips = sorted({min(max(p.grip_above, g_lo), g_hi)} | set(float(g) for g in range(int(g_lo), int(g_hi) + 1, 10)))
    jm = armgeo.joint_map(model)
    ready = ready_us(model)
    shoulder = armgeo.fk(model, ready)["points"]["shoulder"]
    y_min = p.nose_y + p.nose_clear + max(p.radius, p.stand_face if h > 0 else p.radius)
    y_max = 560
    best, reasons = None, {}
    sh_j = jm["shoulder"]
    cands = []
    for g, claw, y in ((g, c, y) for g in grips for c in CLAW_TRY for y in range(int(math.ceil(y_min)), y_max + 1, 5)):
        z = h + g
        us = armgeo.ik(model, y, z, claw, gripper_us=jm["gripper"].get("open_us", 500))
        if us is None:
            reasons["out of reach"] = reasons.get("out of reach", 0) + 1
            continue
        lim = [(n, v) for n, v in us.items() if n in jm and not (jm[n].get("min_us", 400) <= v <= jm[n].get("max_us", 2700))]
        if lim:
            n, v = lim[0]
            k = "%s past its limit (%d..%d)" % (n, jm[n].get("min_us", 400), jm[n].get("max_us", 2700))
            reasons[k] = reasons.get(k, 0) + 1
            continue
        lift = armgeo.ik(model, y, z + p.lift, claw, gripper_us=p.grip_us)
        if lift is None or any(not (jm[n].get("min_us", 400) <= v <= jm[n].get("max_us", 2700))
                               for n, v in lift.items() if n in jm):
            reasons["lift pose past a limit"] = reasons.get("lift pose past a limit", 0) + 1
            continue
        sh_deg = armgeo.angle_deg(model, sh_j, us["shoulder"])
        # cost: shoulder near upright (MG996R cannot hold a far lean), claw near level, grip near grip_above,
        # y near the taught spot
        cost = abs(sh_deg) + abs(claw - 90) + 0.05 * abs(y - TAUGHT_TUBE_Y) + 0.1 * abs(g - p.grip_above)
        cands.append((cost, g, claw, y, z, us, lift, sh_deg))
    cands.sort(key=lambda c: c[0])
    checks_failed = {}
    for cost, g, claw, y, z, us, lift, sh_deg in cands[:400]:
        # expensive clearance checks only in cost order, first safe one wins
        us, lift = aim_base(model, us, p.x), aim_base(model, lift, p.x)
        m = with_stand(model, p, h, y)
        close = dict(us, gripper=p.grip_us)
        hl = held_local(m, h, close)
        bad = None
        for nm, u, prev, fl, hf in (("reach", us, ready, {"bottle": True}, True),
                                    ("close", close, us, {"bottle": True}, True),
                                    ("lift", lift, close, {"bottle": True, "held": True}, False)):
            if not armgeo.check(m, u, fl, hl, hf)["safe"]:     # end pose first (cheap), ramps only after
                bad = (nm, armgeo.check(m, u, fl, hl, hf)["worst"])
                break
        if bad is None:
            # The pre-grab runs at the pre-grab stop, drive_in_mm before the grab spot (the reach pose itself at
            # the grab spot is checked by "close", same arm pose). From the rest pose (folded back, jaws low at
            # the nose; the team 2026-11-26: never straight up) a straight ramp to the reach sweeps the claw low
            # through the stand, so it goes via "rise": claw at the reach angle, higher and further back.
            m_pre = with_stand(model, p, h, y + p.drive_in)
            rise, c_rise, c_reach = None, None, None
            for back, up in RISE_TRY:
                r = aim_base(model, armgeo.ik(model, y - back, z + up, claw, gripper_us=jm["gripper"].get("open_us", 500)), p.x)
                if r is None or any(not (jm[n].get("min_us", 400) <= v <= jm[n].get("max_us", 2700)) for n, v in r.items() if n in jm):
                    continue
                cr = check_pose(m_pre, r, ready, {"bottle": True}, hl)
                cc = check_pose(m_pre, us, r, {"bottle": True}, hl)
                if cr["safe"] and cc["safe"]:
                    rise, c_rise, c_reach = r, cr, cc
                    break
            if rise is None:
                c_reach = check_pose(m_pre, us, ready, {"bottle": True}, hl)
            c_close = check_pose(m, close, us, {"bottle": True}, hl)
            c_lift = check_pose(m, lift, close, {"bottle": True, "held": True}, hl, held_floor=False, ramp_m=no_stand(m))
            for nm, c in (("reach", c_reach), ("close", c_close), ("lift", c_lift)):
                if c is None:
                    continue
                if not c["safe"]:
                    bad = (nm, c["worst"])
                    break
        if bad:
            k = "%s unsafe: %s" % bad
            checks_failed[k] = checks_failed.get(k, 0) + 1
            continue
        best = {"ok": True, "h": h, "y": y, "z": z, "g": g, "claw": claw, "reach": us, "close": close, "lift": lift,
                "rise": rise if rise is not None else ready,
                "cost": cost, "shoulder_deg": sh_deg, "model": m, "hl": hl,
                "checks": {"reach": c_reach, "close": c_close, "lift": c_lift}}
        break
    if best is None:
        top = sorted(checks_failed.items(), key=lambda kv: -kv[1])[:2] + sorted(reasons.items(), key=lambda kv: -kv[1])[:3]
        return {"ok": False, "h": h,
                "why": "no safe IK for a grip %.0f..%.0f mm up the object (z %.0f..%.0f, y %.0f..%d, claw %d..%d deg): %s" % (
                    g_lo, g_hi, h + g_lo, h + g_hi, y_min, y_max, min(CLAW_TRY), max(CLAW_TRY),
                    "; ".join("%s x%d" % kv for kv in top) or "-") + (
                    " (%d candidates within limits, none clear)" % len(cands) if cands else " (none within the joint limits)"),
                "shoulder_xyz": shoulder}
    # carry: the balanced driving pose with the bottle; else stay at the lift pose
    m, hl = best["model"], best["hl"]
    carry = dict(BALANCED, gripper=p.grip_us)
    c_carry = check_pose(m, carry, best["lift"], {"bottle": True, "held": True, "held_prev": True}, hl)
    best["carry_src"] = "balanced driving pose (the team 2026-11-25)"
    if not c_carry["safe"]:
        why = c_carry["worst"]
        # fallback: same claw angle, bottle pulled in toward the robot (smaller spin radius, less shoulder load),
        # bottle bottom kept at least lift_mm above the stand top; first safe one from the closest y
        carry, c_carry = None, None
        mm = no_stand(m)
        for yc in range(int(p.nose_y) + 30, best["y"] + 1, 10):
            for dz in (0, 20, 40, 60):
                u = armgeo.ik(model, yc, best["z"] + p.lift + dz, best["claw"], gripper_us=p.grip_us)
                if u is None or any(not (jm[n].get("min_us", 400) <= v <= jm[n].get("max_us", 2700))
                                    for n, v in u.items() if n in jm):
                    continue
                if not armgeo.check(mm, u, {"bottle": True, "held": True}, hl)["safe"]:
                    continue
                c = check_pose(mm, u, best["lift"], {"bottle": True, "held": True, "held_prev": True}, hl)
                if c["safe"]:
                    carry, c_carry = u, c
                    break
            if carry:
                break
        if carry:
            best["carry_src"] = "bottle pulled in to y %d (balanced pose unsafe with the bottle held)" % yc
        else:
            carry = dict(best["lift"])
            c_carry = check_pose(m, carry, best["lift"], {"bottle": True, "held": True, "held_prev": True}, hl)
            best["carry_src"] = "lift pose (balanced pose unsafe with the bottle held, no safe pulled-in pose)"
        best["carry_note"] = "balanced pose UNSAFE with the bottle held (%s): carry = %s" % (why, best["carry_src"])
    best["carry"] = carry
    best["checks"]["carry"] = c_carry
    best["reading"], best["tof_sees"] = grab_reading(p, h, best["y"])
    best["standoff_reading"], best["standoff_sees"] = grab_reading(p, h, best["y"] + p.drive_in)
    best["stand_clear"] = standing_clear(m, h, best["reach"])
    best["floor"] = plan_floor(model, p, best)
    return best


# Floor set-down (track: "drive back and drop the bottle safely at the start (recycle depot)"), from the carry pose.
# The team 2026-11-26: the bottle must END STANDING UPRIGHT. With the claw level (bottle upright, rigid grip) the arm
# cannot get it near the floor: the lowest upright hold inside the shoulder-load limit leaves the bottom ~200 mm up,
# and the old answer (tip the claw to 135 deg and let go ~5 cm up) let it fall over, from a pose 1.25 x the grab's
# shoulder load (team 2026-11-26). The kit claw holds the bottle with two thin finger edges, so on a light
# grip it swings on the line between the two contacts and hangs PLUMB (grip ~65 up a 100 mm bottle: its weight is
# below the jaws). Then the claw can tip down and the plumb bottle's bottom gets lower. How far it may tip is set by
# the palm: the bottle passes through the gripper slab, and swung in the jaws its side meets the palm (model "hang":
# palm_back_mm -> armgeo.hang_max_swing_deg; the claw angle is capped at 90 + that).
#   lower  (claw level, firm grip, bottle upright, in front of the nose)
#   ease   (same pose, jaws ease to floor_swing_us: the bottle can swing)
#   tip    (claw turns to the set-down angle about the grip point: the plumb bottle does not move; slow)
#   above  (plumb bottom FLOOR_ABOVE_MM above the touch; slow)
#   touch  (straight down until the bottom presses FLOOR_PRESS_MM into the floor (the floor squares it) or, when that
#           is out of reach, the lowest safe plumb hang: the open is then a short plumb drop; slow)
#   open   (jaws open: the bottle stands)
#   rise   (claw straight up FLOOR_RISE_MM, the open jaws slide up off the bottle's top)
#   ready_end (rest; via the grab's rise way point if the straight ramp clips something)
# Every pose and ramp is armgeo-checked with the bottle hanging plumb (pose "hang"), the shoulder-load limit and,
# after the open, the set-down bottle as an obstacle (pose "standing_xy").
FLOOR_ABOVE_MM = 20.0       # plumb bottle bottom above the floor before the last straight-down move
FLOOR_PRESS_MM = 3.0        # bottom pressed this far into the floor at the touch (model error is larger: the eased
                            # jaws let the bottle slide up, the arm's own give takes the rest)
FLOOR_MAX_DROP_MM = 250.0   # touch out of reach: the lowest safe plumb hang, at most this far up (then a plumb drop)
FLOOR_RISE_MM = 100.0       # claw straight up after the open: fingertips (~39 below the grip) clear the bottle top
FLOOR_LOWER_CLAW = 90       # lower: bottle upright (the grab's claw angle)
FLOOR_Y = (280, 470)        # grip point y searched (mm ahead of the axle)
FLOOR_RATE_DEG_S = 10.0     # slower ramps while the bottle hangs on the eased grip (no swinging)
FLOOR_HANG_MS = 2500        # shortest move while it hangs


def held_axis(model, us, hl, radius, hang=False):
    """Held bottle in pose us: (bottom face centre z, lowest rim point z, bottom centre y, tilt deg from upright)."""
    res = armgeo.fk(model, us)
    if hang:
        hl = armgeo.hang_local(model, res, hl)
    wr = res["frames"]["wrist_roll"]
    a, b = armgeo.apply(wr, hl[0]), armgeo.apply(wr, hl[1])
    if a[2] > b[2]:
        a, b = b, a
    ax = sub3(b, a)
    n = norm3(ax)
    u = [v / n for v in ax]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, u[2]))))
    bc = [a[i] - radius * u[i] for i in range(3)]   # hl ends sit radius in from the bottle's ends
    return bc[2], bc[2] - radius * math.sin(math.radians(tilt)), bc[1], tilt


def _floor_ok_lim(jm, us):
    return us is not None and all(jm[n].get("min_us", 400) <= v <= jm[n].get("max_us", 2700)
                                  for n, v in us.items() if n in jm)


def plan_floor(model, p, plan):
    """Floor set-down poses from the carry pose of a plan. Returns dict(ok, why | lower, ease, tip, above, touch, open,
    rise, via, checks, ...)."""
    jm = armgeo.joint_map(model)
    m, hl = no_stand(plan["model"]), plan["hl"]
    vs = [mv for _, mv in armgeo.variants(m)]
    gc = p.grip_us
    sw = p.floor_swing_us

    def check_pose(mm, us, prev, flags, hl_, held_floor=True):
        """armplan's check_pose over every model variant (the forearm +-2 sigma what-ifs): worst one wins, so the
        poses near the floor stay clear whichever forearm length is real."""
        worst = None
        for mv in vs:
            c = _check_pose(mv, us, prev, flags, hl_, held_floor)
            if worst is None or (worst["safe"] and not c["safe"]) or (c["safe"] == worst["safe"] and c["margin_mm"] < worst["margin_mm"]):
                worst = c
        return worst
    lim = armgeo.hang_max_swing_deg(m)
    claw_cap = None if lim is None else FLOOR_LOWER_CLAW + math.floor(lim) - 1
    claw_end = p.floor_claw_deg if claw_cap is None else min(p.floor_claw_deg, claw_cap)
    H = {"bottle": True, "held": True, "hang": True}

    def bottom_at(us, hang):
        return held_axis(m, us, hl, p.radius, hang)[0]

    def at(y, z, claw, grip):
        us = armgeo.ik(model, y, z, claw, gripper_us=grip)
        us = aim_base(model, us, p.x) if us is not None else None
        return us if _floor_ok_lim(jm, us) else None

    # lower: the lowest SAFE upright hold (claw level, firm grip), ramp from the carry checked
    lower = None
    for y in range(FLOOR_Y[0], FLOOR_Y[1] + 1, 5):
        for z in range(0, 420, 3):
            us = at(y, z, FLOOR_LOWER_CLAW, gc)
            if us is None:
                continue
            c = check_pose(m, us, plan["carry"], {"bottle": True, "held": True, "held_prev": True}, hl)
            if not c["safe"]:
                continue
            if lower is None or bottom_at(us, False) < bottom_at(lower[0], False):
                lower = (us, c, y, z)
            break
    if lower is None:
        return {"ok": False, "why": "no safe upright floor pose (claw %d)" % FLOOR_LOWER_CLAW}
    # FALLBACK (default, team 2026-11-27: the claw does not let the bottle swing plumb, the team's experiment 2): open the
    # jaws at the lowest safe upright hold, slowly, then straight up and rest
    open_us0 = jm["gripper"].get("open_us", 500)
    d_open = dict(lower[0], gripper=open_us0)
    c_dopen = check_pose(m, d_open, lower[0], {"bottle": True}, hl)
    d_rise = c_drise = None
    for up in (FLOOR_RISE_MM, 80, 60, 40):
        r_ = at(lower[2], lower[3] + up, FLOOR_LOWER_CLAW, open_us0)
        if r_ is None:
            continue
        cr = check_pose(m, r_, d_open, {"bottle": True}, hl)
        if cr["safe"]:
            d_rise, c_drise = r_, cr
            break
    if d_rise is None or not c_dopen["safe"]:
        return {"ok": False, "why": "no safe open/rise at the upright floor hold"}
    c_dready = check_pose(m, ready_us(model), d_rise, {"bottle": True}, hl)
    drop_part = {"drop_open": d_open, "drop_rise": d_rise,
                 "drop_checks": {"lower": lower[1], "open": c_dopen, "rise": c_drise, "ready_end": c_dready}}
    ease = dict(lower[0], gripper=sw)
    c_ease = check_pose(m, ease, lower[0], dict(H, held_prev=True), hl)
    if not c_ease["safe"]:
        return {"ok": False, "why": "floor ease unsafe: %s" % c_ease["worst"]}
    gz0 = armgeo.fk(m, ease)["grip_point"][2]
    off = gz0 - bottom_at(ease, True)          # grip point height above the plumb bottom

    # tip: the claw turns to claw_end about the grip point, so the plumb bottle does not move (or the nearest safe
    # grip point above / around it)
    tip = None
    for dz in sorted(range(-60, 121, 6), key=abs):
        for dy in (0, -10, 10, -20, 20, -40, 40):
            u = at(lower[2] + dy, lower[3] + dz, claw_end, sw)
            if u is None:
                continue
            ct = check_pose(m, u, ease, dict(H, held_prev=True), hl)
            if ct["safe"]:
                tip = (u, ct)
                break
        if tip:
            break
    if tip is None:
        return {"ok": False, "why": "no safe tip to claw %d from the upright hold" % claw_end}

    # touch: at each grip y the lowest safe plumb hang (bottom pressed FLOOR_PRESS_MM into the floor at best);
    # above = FLOOR_ABOVE_MM higher at the same y (the last move is slow and straight down)
    best = None
    open_us = jm["gripper"].get("open_us", 500)
    for y in range(FLOOR_Y[0], FLOOR_Y[1] + 1, 5):
        touch = c_touch = None
        for dz in range(0, int(FLOOR_MAX_DROP_MM + FLOOR_PRESS_MM) + 1):
            z = off - FLOOR_PRESS_MM + dz
            if z > lower[3] + 60:
                break
            t = at(y, z, claw_end, sw)
            a = at(y, z + FLOOR_ABOVE_MM, claw_end, sw)
            if t is None or a is None:
                continue
            ct = check_pose(m, t, a, dict(H, held_prev=True, touch=True), hl, held_floor=False)
            if ct["safe"]:
                touch, c_touch, above = t, ct, a
                break
        if touch is None:
            continue
        drop = max(0.0, bottom_at(touch, True))
        if best is not None and round(drop) > round(best["drop_mm"]):
            continue
        c_above = check_pose(m, above, tip[0], dict(H, held_prev=True), hl)
        if not c_above["safe"]:
            continue
        opened = dict(touch, gripper=open_us)
        gp = armgeo.fk(m, touch)["grip_point"]
        stand = {"bottle": True, "standing_xy": [gp[0], gp[1]]}
        c_open = check_pose(m, opened, touch, stand, hl)
        if not c_open["safe"]:
            continue
        rise = c_rise = None
        for up in (FLOOR_RISE_MM, 80, 60):
            r_ = at(y, z + up, claw_end, open_us)
            if r_ is None:
                continue
            cr = check_pose(m, r_, opened, stand, hl)
            if cr["safe"]:
                rise, c_rise = r_, cr
                break
        if rise is None:
            continue
        ready = ready_us(model)
        via = None
        c_ready = check_pose(m, ready, rise, stand, hl)
        if not c_ready["safe"]:
            via = dict(plan["rise"])
            c_via = check_pose(m, via, rise, stand, hl)
            c_ready = check_pose(m, ready, via, stand, hl)
            if not (c_via["safe"] and c_ready["safe"]):
                continue
        load = max(c.get("shoulder_load_gmm", 0) for c in (lower[1], tip[1], c_above, c_touch))
        cand = {"ok": True, "lower": lower[0], "ease": ease, "tip": tip[0], "above": above, "touch": touch,
                "open": opened, "rise": rise, "via": via, "y": y, "grip_above_bottom_mm": off, "claw_deg": claw_end,
                "claw_cap_deg": claw_cap, "swing_max_deg": lim,
                "lower_bottom_mm": bottom_at(lower[0], False), "tip_bottom_mm": bottom_at(tip[0], True),
                "touch_bottom_mm": bottom_at(touch, True), "drop_mm": drop, "claw_floor_mm": _claw_floor(m, touch),
                "load": load,
                "checks": {"lower": lower[1], "ease": c_ease, "tip": tip[1], "above": c_above, "touch": c_touch,
                           "open": c_open, "rise": c_rise, "ready_end": c_ready}}
        if best is None or (round(drop), load) < (round(best["drop_mm"]), best["load"]):
            best = dict(cand, **drop_part)
    if best is None:
        return {"ok": False, "why": "no safe hanging set-down (claw %d, swing grip %d us)" % (claw_end, sw)}
    return best


def _claw_floor(m, us):
    pts = armgeo.fk(m, us)["points"]
    ln = next(l for l in m["links"] if l["name"] == "claw")
    r = ln["radius_mm"]
    return min(pts[ln["from"]][2] - r, pts[ln["to"]][2] - float(ln.get("floor_tip_radius_mm", r))) - m.get("floor_z", 0.0)


def floor_seq(model, p, plan):
    """(name, us, flags, say) steps of the floor set-down, [] when it cannot be planned."""
    f = plan.get("floor")
    if not f or not f["ok"]:
        return []
    H = {"held": True, "hang": True, "slow": True}
    gp = armgeo.fk(no_stand(plan["model"]), f["touch"])["grip_point"]
    S = {"standing_xy": [round(gp[0], 1), round(gp[1], 1)]}
    seq = [
        ("floor_start", plan["carry"], {"anchor": True}, "Anchor = the carry pose the floor set-down starts from (never sent;"
         " armgeo checks the carry -> floor_lower ramp from here)."),
        ("floor_lower", f["lower"], {"held": True}, "Floor set-down: bottle upright in front of the robot, claw level, firm grip"
         " (bottom %.0f mm above the floor)." % f["lower_bottom_mm"]),
        ("floor_ease", f["ease"], dict(H), "Jaws ease to %d us: the bottle can swing on the line between the two finger"
         " contacts and hangs plumb." % p.floor_swing_us),
        ("floor_tip", f["tip"], dict(H), "Claw turns to %d deg about the grip point, slowly; the bottle keeps hanging plumb"
         " (bottom %.0f mm up)." % (f["claw_deg"], f["tip_bottom_mm"])),
        ("floor_above", f["above"], dict(H), "Claw at %d deg, plumb bottle bottom %.0f mm above the floor, %.0f mm ahead of the"
         " axle." % (f["claw_deg"], f["touch_bottom_mm"] + FLOOR_ABOVE_MM, f["y"])),
        ("floor_touch", f["touch"], dict(H, touch=True), ("Straight down until the bottom presses ~%.0f mm into the floor: the floor"
         " squares the bottle." % FLOOR_PRESS_MM) if f["drop_mm"] <= 0 else ("Straight down to the lowest safe hang: plumb bottle bottom"
         " %.0f mm above the floor (lower is out of reach inside the shoulder-load, joint and clearance limits)." % f["drop_mm"])),
        ("floor_open", f["open"], dict(S), "Jaws open: the bottle stands on the floor." if f["drop_mm"] <= 0 else
         "Jaws open: the plumb bottle drops %.0f mm and stands." % f["drop_mm"]),
        ("floor_rise", f["rise"], dict(S), "Claw straight up, the open jaws slide up off the bottle's top."),
    ]
    if f.get("via"):
        seq.append(("floor_via", f["via"], dict(S), "Up over the set-down spot (way point)."))
    seq.append(("floor_ready_end", ready_us(model), dict(S), "Back to rest (balanced pose)."))
    # FALLBACK set-down (robot.toml default): open at the lowest safe upright hold
    seq += [
        ("floor_drop_start", f["lower"], {"anchor": True}, "Anchor = bottle_floor_lower (upright set-down starts there; never sent)."),
        ("floor_drop_open", f["drop_open"], {"slow": True}, "Upright set-down: jaws open slowly at the lowest safe upright hold; the"
         " bottle drops ~%.0f mm (model bottle; the 130 mm practice object ~35 mm more)." % f["lower_bottom_mm"]),
        ("floor_drop_rise", f["drop_rise"], {}, "Claw straight up, jaws open."),
        ("floor_drop_ready_end", ready_us(model), {}, "Back to rest (balanced pose)."),
    ]
    return seq


def build_poses(model, p, plan):
    """dry_* and bottle_* poses (armgeo pose format) for one plan."""
    # The team 2026-11-26: the arm never points straight up. Start and end at the model's "ready" = the team's balanced
    # rest pose (folded back over the robot), not upright_ready().
    ready = ready_us(model)
    seq = [
        ("ready", ready, {}, "Rest (balanced pose, folded back), start of the pre-grab."),
        ("rise", plan["rise"], {}, "Claw up and forward above the stand, jaws open (way point from rest)."),
        ("reach", plan["reach"], {}, "Jaws open, claw %d deg from up, grip point %.0f mm high (%.0f up the bottle), %.0f mm ahead of the"
         " axle; the robot then drives in %.0f mm." % (plan["claw"], plan["z"], plan["g"], plan["y"], p.drive_in)),
        ("close", plan["close"], {}, "Jaws close to %d us on the bottle." % p.grip_us),
        ("lift", plan["lift"], {"held": True}, "Lift the bottle %.0f mm off the stand." % p.lift),
        ("carry", plan["carry"], {"held": True}, "Carry: %s." % plan["carry_src"]),
        ("lower_carry", plan["lift"], {"held": True}, "Back to just above the stand / drop spot."),
        ("set_down", plan["close"], {}, "Bottle set down."),
        ("open", plan["reach"], {}, "Jaws open."),
        ("back_off", plan["reach"], {}, "Robot backs off with the jaws open."),
        ("rise_end", plan["rise"], {}, "Back up over the stand (way point)."),
        ("ready_end", ready, {}, "Back to rest (balanced pose)."),
    ]
    out = []
    fseq = floor_seq(model, p, plan)
    for prefix, bottle in (("dry_", False), ("bottle_", True)):
        prev = ready
        for name, us, flags, say in seq + fseq:
            anchor_ms = duration(model, prev, us) if flags.get("anchor") else None   # never sent: timed from the file's
            if flags.get("anchor"):                                                 # previous pose for armgeo's ramp check
                prev = us
            q = {"name": prefix + name, "say": say, "us": dict(us), "bottle": bottle,
                 "held": bool(flags.get("held")) and bottle,
                 "duration_ms": duration(model, prev, us, FLOOR_RATE_DEG_S, FLOOR_HANG_MS) if flags.get("slow")
                 else duration(model, prev, us)}
            if anchor_ms is not None:
                q["duration_ms"] = anchor_ms
            if bottle and flags.get("hang"):
                q["hang"] = True
            if bottle and flags.get("touch"):
                q["touch"] = True
            if bottle and flags.get("standing_xy"):
                q["standing_xy"] = list(flags["standing_xy"])
            out.append(q)
            prev = us
    return out


def write_plan(model_path, out_path, model, p, plan):
    m = copy.deepcopy(model)
    keep = [q for q in m["poses"] if not (q["name"].startswith("dry_") or q["name"].startswith("bottle_"))]
    m["poses"] = keep + build_poses(model, p, plan)
    m["bottle"] = {"radius_mm": p.radius, "height_mm": p.height, "xy": [p.x, plan["y"]], "grab_pose": "bottle_close",
                   "stand_mm": plan["h"]}
    m["plan"] = {"tool": "armplan.py", "sequence": "drive-in", "stand_mm": plan["h"], "grip_z_mm": plan["z"],
                 "grip_above_stand_mm": plan["g"],
                 "claw_deg": plan["claw"], "drive_in_mm": p.drive_in, "lift_mm": p.lift, "grip_us": p.grip_us,
                 "stand_face_mm": p.stand_face, "front_reading_at_grab_mm": round(plan["reading"], 1),
                 "front_sees": plan["tof_sees"], "carry": plan["carry_src"],
                 # g5-run refuses the grab when these differ from the joints in the same file (model refit
                 # after this plan: rerun armplan.py --write)
                 "joints": {j["name"]: {"zero_us": j["zero_us"], "sign": j.get("sign", 1), "origin": j.get("origin")}
                            for j in model["joints"] if j["name"] in armgeo.CHAIN}}
    m["body"] = [b for b in m["body"] if b["name"] != "stand"]
    with open(out_path, "w") as fh:
        json.dump(m, fh, indent=1)
        fh.write("\n")
    # fill the check fields with armgeo's own pass (with the stand in the body list for the check only).
    # armgeo puts the held bottle's bottom on the floor; here it stands on the stand, so its held_bottle_local
    # is swapped for ours during the pass. The moves that pick the bottle up off the stand or put it down
    # (bottle_lift, bottle_set_down: the bottle touches the stand at one end) are checked against a stand
    # clearance_mm + 1 lower, like armgeo skips the held bottle's floor check for the floor-level moves.
    h = plan["h"]
    close = next(q["us"] for q in m["poses"] if q["name"] == "bottle_close")
    orig = armgeo.held_bottle_local
    armgeo.held_bottle_local = lambda mm: held_local(mm, h, close)
    try:
        rows = armgeo.run_poses(with_stand(m, p, h, plan["y"]) if h > 0 else m)
        if h > 0:
            low = max(0.0, h - m.get("clearance_mm", 15.0) - 1.0)
            rows_low = armgeo.run_poses(with_stand(m, p, low, plan["y"]) if low > 0 else m)
            touch = ("bottle_lift", "bottle_set_down")
            rows = [rl if r["pose"]["name"] in touch else r for r, rl in zip(rows, rows_low)]
            # rest -> reach happens at the pre-grab stop and back to rest after the back-off: those ramps are
            # checked with the stand drive_in_mm further away (the reach pose at the grab spot = *_close row).
            rows_pre = armgeo.run_poses(with_stand(m, p, h, plan["y"] + p.drive_in))
            pre = ("dry_ready", "dry_rise", "dry_reach", "bottle_ready", "bottle_rise", "bottle_reach",
                   "dry_rise_end", "bottle_rise_end", "dry_ready_end", "bottle_ready_end")
            rows = [rp if r["pose"]["name"] in pre else r for r, rp in zip(rows, rows_pre)]
            # poses that are not part of the grab plan (ready, confirm_* for armtrial) never run near the stand
            rows_free = armgeo.run_poses(m)
            # nor do the floor set-down poses (at the finish / depot, no stand)
            rows = [rf if (not r["pose"]["name"].startswith(("dry_", "bottle_")) or "_floor_" in r["pose"]["name"]) else r
                    for r, rf in zip(rows, rows_free)]
    finally:
        armgeo.held_bottle_local = orig
    for row in rows:
        mc = row["variants"]["main"]
        for q in m["poses"]:
            if q["name"] == row["pose"]["name"]:
                q["check"] = {"tip": mc["tip"], "min_clearance_mm": mc["body_min_mm"], "worst": mc["body_worst"],
                              "self_min_mm": mc["self_min_mm"], "safe": row["safe"],
                              "min_clearance_all_variants_mm": round(min(c["body_min_mm"] for c in row["variants"].values()), 1)}
    with open(out_path, "w") as fh:
        json.dump(m, fh, indent=1)
        fh.write("\n")
    bad = [r["pose"]["name"] for r in rows if not r["safe"]]
    return bad


# ------------------------------------------------------------------------------------------- output
ORDER = ["base", "shoulder", "elbow", "wrist", "wrist_roll", "gripper"]


def fmt_us(us):
    return "/".join("%d" % us[n] for n in ORDER)


def print_summary(rows, p):
    print("raised pick, drive-in plan: grip ~%.0f mm up the object (%.0f..%.0f), lift %.0f, drive-in %.0f, grip %d us,"
          " object r %.1f x %.0f" % (p.grip_above, p.grip_min, p.grip_max if p.grip_max is not None else p.height - 30, p.lift, p.drive_in, p.grip_us, p.radius, p.height))
    print("%-5s %-6s %5s %5s %5s %5s %6s  %-27s %-27s %-14s %s" % (
        "h mm", "result", "y", "grip", "z", "claw", "sh deg", "reach (b/s/e/w/r/g us)", "carry", "ToF at grab", "notes"))
    for r in rows:
        if not r["ok"]:
            print("%-5d %-6s %s" % (r["h"], "NO", r["why"]))
            continue
        note = r.get("carry_note", "")
        note = note.replace("balanced pose UNSAFE with the bottle held", "balanced UNSAFE held")
        print("%-5d %-6s %5d %5.0f %5.0f %5d %6.1f  %-27s %-27s %-14s %s" % (
            r["h"], "ok", r["y"], r["g"], r["z"], r["claw"], r["shoulder_deg"], fmt_us(r["reach"]), fmt_us(r["carry"]),
            "%s %.0f" % (r["tof_sees"], r["reading"]), note))
    ok = [r["h"] for r in rows if r["ok"]]
    print("reachable h with this model: %s" % (", ".join(str(h) for h in ok) if ok else "none"))


def print_plan(model, p, r):
    print("h %d: grip point y %d z %.0f (bottle centre %d mm ahead of the axle), claw %d deg from straight up"
          % (r["h"], r["y"], r["z"], r["y"], r["claw"]))
    print("front ToF at the grab stop: sees the %s at %.0f mm; at the pre-grab stop (+%.0f): %s at %.0f mm"
          % (r["tof_sees"], r["reading"], p.drive_in, r["standoff_sees"], r["standoff_reading"]))
    if r["stand_clear"]:
        print("closest non-claw link to the standing bottle at reach: %.0f mm (%s)" % r["stand_clear"])
    print("%-18s %-30s %8s %-36s %s" % ("pose", "b/s/e/w/roll/grip us", "ms", "grip point x,y,z", "check"))
    for q in build_poses(model, p, r):
        if not q["name"].startswith("bottle_"):
            continue
        g = armgeo.fk(r["model"], q["us"])["grip_point"]
        c = check_pose(no_stand(r["model"]) if "_floor_" in q["name"] else r["model"], q["us"], None, {"bottle": True, "held": q["held"]}, r["hl"], held_floor=not q["held"] or q["name"] != "bottle_lift")
        print("%-18s %-30s %8d %-36s %s" % (q["name"], fmt_us(q["us"]), q["duration_ms"], "%.0f, %.0f, %.0f" % tuple(g),
                                            "SAFE %.0f mm" % c["body_min_mm"] if c["safe"] else "UNSAFE: " + c["worst"]))
    if r.get("carry_note"):
        print("note: " + r["carry_note"])
    f = r.get("floor") or {}
    if not f.get("ok"):
        print("floor set-down: NOT planned (%s)" % f.get("why", "-"))
        return
    cap = "" if f.get("claw_cap_deg") is None or f["claw_deg"] >= p.floor_claw_deg else (
        " (floor_claw_deg %.0f capped: the bottle meets the palm past a %.0f deg swing)" % (p.floor_claw_deg, f["swing_max_deg"]))
    print("floor set-down (from the carry pose, no stand, bottle hanging plumb on a %d us grip): upright hold bottom %.0f mm"
          " up; claw to %.0f deg%s; lowest hang grip y %d, bottom %.0f mm (%s), claw %.0f mm off the floor, shoulder load"
          " %.0f k g.mm" % (p.floor_swing_us, f["lower_bottom_mm"], f["claw_deg"], cap, f["y"], f["touch_bottom_mm"],
                            "pressed onto the floor" if f["drop_mm"] <= 0 else "PLUMB DROP %.0f mm" % f["drop_mm"],
                            f["claw_floor_mm"], f["load"] / 1000.0))
    for name, us, flags, say in floor_seq(model, p, r):
        print("  bottle_%-16s %-30s %s" % (name, fmt_us(us), say))


def print_taught(model):
    print("the team's taught poses through this model (grip point = bottle centre in the jaws):")
    for name, us in TAUGHT:
        res = armgeo.fk(model, us)
        a = res["angles"]
        forearm = a["shoulder"] + a["elbow"]
        claw = forearm + a["wrist"]
        print("  %-24s %-28s grip %-20s forearm %5.1f deg from up (90 = level), claw %5.1f" % (
            name, fmt_us(dict(us)), "%.0f, %.0f, %.0f" % tuple(res["grip_point"]), forearm, claw))
    print("  measured (encoders + ToF, grab-teach-rec.jsonl): tube centre ~%.0f mm ahead of the axle at the close;"
          " The team: forearm LEVEL at shoulder ~1500 / elbow 2700" % TAUGHT_TUBE_Y)


def parse(argv):
    args, sets, flags = {}, [], set()
    i = 1
    keys = {"--h": "h", "--model": "model", "--toml": "toml", "--grip-above": "grip_above", "--lift": "lift",
            "--grip-us": "grip_us", "--drive-in": "drive_in", "--radius": "radius", "--height": "height",
            "--stand-face": "stand_face", "--grip-min": "grip_min", "--grip-max": "grip_max",
            "--claw-x": "claw_x"}
    while i < len(argv):
        a = argv[i]
        if a in keys:
            args[keys[a]] = argv[i + 1]
            i += 2
        elif a == "--set":
            sets.append(argv[i + 1])
            i += 2
        elif a == "--write":
            flags.add("write")
            if i + 1 < len(argv) and not argv[i + 1].startswith("--"):
                args["out"] = argv[i + 1]
                i += 1
            i += 1
        elif a in ("--taught",):
            flags.add(a[2:])
            i += 1
        elif a in ("-h", "--help"):
            print(__doc__)
            sys.exit(0)
        else:
            raise SystemExit("unknown argument %r (see --help)" % a)
    return args, sets, flags


def main(argv):
    args, sets, flags = parse(argv)
    mpath = args.get("model", DEFAULT_MODEL)
    model = armgeo.load(mpath)
    apply_sets(model, sets)
    toml = read_toml(args.get("toml", DEFAULT_TOML))
    p = Params(model, toml, args)
    if sets:
        print("what-if: " + ", ".join(sets))
    if "taught" in flags:
        print_taught(model)
        print()
    hs = [float(x) for x in str(args["h"]).split(",")] if "h" in args else HEIGHTS
    rows = [plan_h(model, p, int(round(h))) for h in hs]
    print_summary(rows, p)
    if len(rows) == 1 and rows[0]["ok"]:
        print()
        print_plan(model, p, rows[0])
    if "write" in flags:
        if len(rows) != 1:
            print("--write needs one --h")
            return 2
        r = rows[0]
        if not r["ok"]:
            print("NOT written: h %d unreachable with this model (%s)" % (r["h"], r["why"]))
            return 1
        if abs(p.stand_mm_toml - r["h"]) > 0.5:
            print("warning: robot.toml bottle.stand_mm is %.0f, plan is for %d: set stand_mm = %d or g5-run refuses the grab"
                  % (p.stand_mm_toml, r["h"], r["h"]))
        if sets:
            print("NOT written: --set what-ifs are never written (edit the model itself)")
            return 2
        out = args.get("out", mpath)
        bad = write_plan(mpath, out, model, p, r)
        print("wrote %s: dry_* + bottle_* poses, bottle.xy [%.1f, %d], plan stand_mm %d%s" % (
            out, p.x, r["y"], r["h"], "" if not bad else "; armgeo UNSAFE: " + ", ".join(bad)))
        return 1 if bad else 0
    return 0 if all(r["ok"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
