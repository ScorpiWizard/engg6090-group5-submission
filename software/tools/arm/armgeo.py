#!/usr/bin/env python3
"""armgeo.py: arm geometry checker for config/arm_model.json (stdlib only, runs on the Pi).

Forward kinematics (same rule as the panel's Arm sim tab):
    T = identity
    for joint in base, shoulder, elbow, wrist, wrist_roll:
        T = T . Translate(joint.origin) . Rotate(joint.axis, angle)
        angle_deg = joint.sign * (us - joint.zero_us) / us_per_deg
    joint point = T . (0, 0, 0);  tip = T_wrist_roll . tip.origin
"sign" carries the direction AND, when |sign| != 1, the joint's own gain: a servo that turns 1 deg per K us has
|sign| = us_per_deg / K (fitted by armfit.py from real poses; the panel sim reads the same rule unchanged).
Each link is a capsule (segment from -> to, radius). A pose is SAFE when every link stays
clearance_mm from every body box and the floor, non-neighbour links stay self_clearance_mm
apart, a held bottle stays clearance_mm from the body (and the floor while lifted), every
pulse is inside its limits, no joint turns faster than max_deg_per_s at its PEAK, and the straight-line
pulse ramp from the previous pose stays clear too.
Ramp timing: the firmware eases every ArmPose in and out (smoothstep 3s^2 - 2s^3, esp32 config ARM_RAMP,
g5_protocol::ramp) over the same duration_ms. The path is the same straight pulse line as a linear ramp, so the
clearance checks are unchanged, but the fastest moment is RAMP_PEAK = 1.5 x the average speed: speed() gives the
average, peak_speed() = speed() x RAMP_PEAK is what is compared with max_deg_per_s.

CLI:
    python3 armgeo.py [path]            table per pose, exit 1 if any pose is UNSAFE
    python3 armgeo.py [path] --fill     also write each pose's "check" back into the JSON
    python3 armgeo.py [path] --perturb 10   repeat with each estimate zero off by +-10 deg
                                        (--perturb-all: every chain joint; --strict: perturb failures exit 1)
    python3 armgeo.py [path] --ik Y Z A     pulses that put the grip point at robot (y, z) with the claw
                                        A deg forward of straight up (90 = level, 180 = down), and their check
Import:
    fk(model, us_by_joint) -> {"points": {name: [x, y, z]}, "tip": [...], "grip_point": [...], "frames": {...}}
    ik(model, y, z, claw_deg) -> {joint: us} or None
    check(model, us_by_joint, pose=None) -> {"tip", "min_clearance_mm", "worst", "safe", "items"}
"""
import copy
import json
import math
import os
import sys

CHAIN = ["base", "shoulder", "elbow", "wrist", "wrist_roll"]
DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "config", "arm_model.json")


# ---------------------------------------------------------------- small 4x4 math
def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def translate(v):
    return [[1, 0, 0, v[0]], [0, 1, 0, v[1]], [0, 0, 1, v[2]], [0, 0, 0, 1]]


def rotate(axis, deg):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    a = math.radians(deg)
    c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0],
            [0, 0, 0, 1]]


def apply(m, p):
    return [m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3)]


def invert_rigid(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]          # transpose of the rotation
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [t[0]], r[1] + [t[1]], r[2] + [t[2]], [0, 0, 0, 1]]


def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def lerp(a, b, t):
    return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]


def norm(a):
    return math.sqrt(dot(a, a))


# ---------------------------------------------------------------- distances
def seg_seg(p1, q1, p2, q2):
    """Shortest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = sub(q1, p1), sub(q2, p2), sub(p1, p2)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    eps = 1e-9
    if a <= eps and e <= eps:
        return norm(r)
    if a <= eps:
        s, t = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = dot(d1, r)
        if e <= eps:
            t, s = 0.0, min(max(-c / a, 0.0), 1.0)
        else:
            b = dot(d1, d2)
            den = a * e - b * b
            s = min(max((b * f - c * e) / den, 0.0), 1.0) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, min(max(-c / a, 0.0), 1.0)
            elif t > 1.0:
                t, s = 1.0, min(max((b - c) / a, 0.0), 1.0)
    return norm(sub(lerp(p1, q1, s), lerp(p2, q2, t)))


def point_box(p, lo, hi):
    d = [max(lo[i] - p[i], 0.0, p[i] - hi[i]) for i in range(3)]
    out = norm(d)
    if out > 0:
        return out
    return -min(min(p[i] - lo[i], hi[i] - p[i]) for i in range(3))   # inside: negative depth


def seg_box(p, q, lo, hi):
    """Distance segment-box (negative = segment axis inside the box). Convex in t: golden-section search."""
    f = lambda t: point_box(lerp(p, q, t), lo, hi)
    a, b = 0.0, 1.0
    g = (math.sqrt(5) - 1) / 2
    c, d = b - g * (b - a), a + g * (b - a)
    fc, fd = f(c), f(d)
    for _ in range(48):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - g * (b - a)
            fc = f(c)
        else:
            a, c, fc = c, d, fd
            d = a + g * (b - a)
            fd = f(d)
    return min(fc, fd, f(0.0), f(1.0))


# ---------------------------------------------------------------- model
def load(path=None):
    with open(path or DEFAULT_PATH) as fh:
        return json.load(fh)


def joint_map(model):
    return {j["name"]: j for j in model["joints"]}


def angle_deg(model, joint, us):
    return joint.get("sign", 1) * (us - joint["zero_us"]) / model["us_per_deg"]


def fk(model, us_by_joint):
    """Joint points, tip and grip point in the robot frame, plus each chain joint's 4x4 frame."""
    jm = joint_map(model)
    t = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    points, frames, angles = {}, {}, {}
    for name in CHAIN:
        j = jm[name]
        us = us_by_joint.get(name, j["zero_us"])
        ang = angle_deg(model, j, us)
        t = mat_mul(mat_mul(t, translate(j["origin"])), rotate(j["axis"], ang))
        points[name] = apply(t, [0, 0, 0])
        frames[name] = t
        angles[name] = ang
    points["tip"] = apply(t, model["tip"]["origin"])
    points["grip_point"] = apply(t, model["grip_point"]["origin"])
    return {"points": points, "tip": points["tip"], "grip_point": points["grip_point"],
            "frames": frames, "angles": angles}


def _neighbours(a, b):
    return len({a["from"], a["to"]} & {b["from"], b["to"]}) > 0


def held_bottle_local(model):
    """Held bottle axis (bottom, top) in the wrist_roll frame, from the grab pose (bottle standing at bottle.xy, on
    a stand of bottle.stand_mm when armplan.py wrote one: the raised pick)."""
    b = model.get("bottle")
    if not b or not b.get("grab_pose"):
        return None
    pose = next((p for p in model["poses"] if p["name"] == b["grab_pose"]), None)
    if pose is None:
        return None
    inv = invert_rigid(fk(model, pose["us"])["frames"]["wrist_roll"])
    r = b["radius_mm"]
    x, y = b["xy"]
    z0 = model.get("floor_z", 0) + float(b.get("stand_mm", 0) or 0)
    bot, top = [x, y, z0 + r], [x, y, z0 + b["height_mm"] - r]
    return apply(inv, bot), apply(inv, top)


def hang_max_swing_deg(model):
    """Largest swing (deg) of a bottle hanging in the eased jaws before its side meets the palm, or None (no "hang"
    block in the model). The bottle passes through the gripper slab (2 x slab_half_mm thick) at the grip point; swung
    by psi about the jaw line its section in the slab reaches r / cos(psi) + slab_half * tan(psi) back along the
    claw, and the palm sits palm_back_mm behind the grip point."""
    h, bt = model.get("hang"), model.get("bottle") or {}
    if not h or "palm_back_mm" not in h:
        return None
    r, s, back = float(bt.get("radius_mm", 20.0)), float(h.get("slab_half_mm", 7.5)), float(h["palm_back_mm"])
    if back <= r:
        return 0.0
    lo, hi = 0.0, 89.0
    for _ in range(50):
        mid = (lo + hi) / 2
        t = math.radians(mid)
        if r / math.cos(t) + s * math.tan(t) <= back:
            lo = mid
        else:
            hi = mid
    return lo


def hang_swing_deg(res, hl):
    """Angle (deg) between the rigid held axis (as gripped) and plumb in this pose: how far a bottle hanging on an
    eased grip has swung in the jaws."""
    wr = res["frames"]["wrist_roll"]
    a, b = apply(wr, hl[0]), apply(wr, hl[1])
    ax = sub(b, a)
    n = norm(ax) or 1.0
    return math.degrees(math.acos(min(1.0, abs(ax[2]) / n)))


def hang_local(model, res, hl):
    """Held bottle hanging plumb from the grip point (pose "hang": the jaws hold it loosely on the line between the
    two finger contacts, it swings so its weight sits straight below them). hl = the rigid held axis (bottom, top
    capsule ends in the wrist_roll frame) from the grab: only its distances to the grip point along the bottle are
    kept. Returns the plumb axis in this pose's wrist_roll frame."""
    wr = res["frames"]["wrist_roll"]
    g = res["grip_point"]
    a, b = apply(wr, hl[0]), apply(wr, hl[1])
    if a[2] > b[2]:
        a, b = b, a
    ax = sub(b, a)
    n = norm(ax) or 1.0
    u = [v / n for v in ax]
    below = dot(sub(g, a), u)           # grip point above the lower capsule end, along the bottle
    above = dot(sub(b, g), u)
    inv = invert_rigid(wr)
    return apply(inv, [g[0], g[1], g[2] - below]), apply(inv, [g[0], g[1], g[2] + above])


def check(model, us_by_joint, pose=None, held_local=None, held_floor=True):
    """Clearances of one configuration. pose (optional) supplies "bottle" / "held" flags.
    held_floor=False skips the held bottle's floor check (the moves that pick it up or put it down)."""
    res = fk(model, us_by_joint)
    bt = model.get("bottle")
    if pose is not None and pose.get("touch"):
        held_floor = False   # the pose sets the held bottle down onto the floor on purpose
    pts = res["points"]
    clear = model.get("clearance_mm", 15.0)
    self_clear = model.get("self_clearance_mm", clear)
    floor = model.get("floor_z", 0.0)
    items = []   # (margin = distance - required, label, distance)

    caps = []
    for ln in model["links"]:
        caps.append((ln, pts[ln["from"]], pts[ln["to"]], ln["radius_mm"]))

    for ln, p, q, r in caps:
        if ln.get("check_body", True):
            for box in model["body"]:
                d = seg_box(p, q, box["min"], box["max"]) - r
                items.append((d - clear, "%s vs %s" % (ln["name"], box["name"]), d, "body"))
        if ln.get("check_floor", True):
            # floor_tip_radius_mm: the link narrows toward its "to" end for the floor check (claw: the gripper body
            # is ~28 round near the roll servo, the finger tips are thin plates); body checks keep radius_mm
            d = min(p[2] - r, q[2] - float(ln.get("floor_tip_radius_mm", r))) - floor
            items.append((d - clear, "%s vs floor" % ln["name"], d, "body"))
    pair_req = {}
    for pr in model.get("self_pair_clearance", []):
        pair_req[frozenset((pr["a"], pr["b"]))] = pr["clearance_mm"]
    for i in range(len(caps)):
        for k in range(i + 1, len(caps)):
            a, b = caps[i], caps[k]
            if _neighbours(a[0], b[0]):
                continue
            req = pair_req.get(frozenset((a[0]["name"], b[0]["name"])), self_clear)
            d = seg_seg(a[1], a[2], b[1], b[2]) - a[3] - b[3]
            items.append((d - req, "%s vs %s" % (a[0]["name"], b[0]["name"]), d, "self"))

    warn = []
    if pose is not None and pose.get("bottle") and bt:
        r = bt["radius_mm"]
        if pose.get("held"):
            hl = held_local if held_local is not None else held_bottle_local(model)
            if hl and pose.get("hang"):
                swing = hang_swing_deg(res, hl)
                lim = hang_max_swing_deg(model)
                if lim is not None and swing > float(lim) + 0.5:
                    # the bottle swings on the jaw line until its side meets the palm (the slab it passes through):
                    # past that it tips with the claw and is no longer plumb
                    items.append((float(lim) - swing, "held bottle swings %.0f deg in the jaws (palm at %.0f)"
                                  % (swing, float(lim)), float(lim) - swing, "self"))
                hl = hang_local(model, res, hl)
            if hl:
                wr = res["frames"]["wrist_roll"]
                p, q = apply(wr, hl[0]), apply(wr, hl[1])
                for box in model["body"]:
                    d = seg_box(p, q, box["min"], box["max"]) - r
                    items.append((d - clear, "held bottle vs %s" % box["name"], d, "body"))
                if held_floor:
                    d = min(p[2], q[2]) - r - floor
                    items.append((d - clear, "held bottle vs floor", d, "body"))
                for ln, a, b2, rr in caps:
                    if ln["name"] in ("claw", "wrist"):
                        continue
                    d = seg_seg(p, q, a, b2) - r - rr
                    items.append((d - self_clear, "held bottle vs %s" % ln["name"], d, "self"))
        elif pose.get("standing_xy"):
            # the bottle just set down on the floor (floor set-down): the arm must not knock it over on the way
            # out. The open claw straddles its top, so (like a held bottle) claw and wrist are not checked.
            x, y = pose["standing_xy"]
            p, q = [x, y, floor + r], [x, y, floor + bt["height_mm"] - r]
            for ln, a, b2, rr in caps:
                if ln["name"] in ("claw", "wrist") or not ln.get("check_body", True):
                    continue
                d = seg_seg(p, q, a, b2) - r - rr
                items.append((d - self_clear, "%s vs the set-down bottle" % ln["name"], d, "self"))
        else:
            x, y = bt["xy"]
            p, q = [x, y, floor + r], [x, y, floor + bt["height_mm"] - r]
            for ln, a, b2, rr in caps:
                if ln["name"] == "claw" or not ln.get("check_body", True):
                    continue
                d = seg_seg(p, q, a, b2) - r - rr
                if d < clear:
                    warn.append("%s %.0f mm from the standing bottle" % (ln["name"], d))

    jm = joint_map(model)
    lim = model.get("pulse_limits", [400, 2700])
    for name, us in us_by_joint.items():
        j = jm.get(name)
        if j is None:
            continue
        lo, hi = max(j.get("min_us", lim[0]), lim[0]), min(j.get("max_us", lim[1]), lim[1])
        if us < lo or us > hi:
            items.append((-999.0, "%s %d us outside %d..%d" % (name, us, lo, hi), -999.0, "limit"))

    # sensor views: which capsules (and a held bottle) enter each view cone (information, not safety)
    caps_v = [(ln["name"], p, q, r) for ln, p, q, r in caps if ln.get("check_body", True)]
    if pose is not None and pose.get("bottle") and bt and pose.get("held"):
        hl = held_local if held_local is not None else held_bottle_local(model)
        if hl and pose.get("hang"):
            hl = hang_local(model, res, hl)
        if hl:
            wr = res["frames"]["wrist_roll"]
            caps_v.append(("held bottle", apply(wr, hl[0]), apply(wr, hl[1]), bt["radius_mm"]))
    views = {}
    for v in model.get("views", []):
        hits = [name for name, p, q, r in caps_v if in_view(v, p, q, r)]
        views[v["name"]] = hits
        if hits:
            warn.append("in the %s view: %s" % (v["name"], ", ".join(hits)))

    items.sort(key=lambda it: it[0])
    worst = items[0]
    body = [it for it in items if it[3] == "body"]
    selfs = [it for it in items if it[3] == "self"]
    return _load_flag(model, {"tip": [round(v, 1) for v in res["tip"]], "grip_point": [round(v, 1) for v in res["grip_point"]],
            "min_clearance_mm": round(worst[2], 1), "margin_mm": round(worst[0], 1), "worst": worst[1],
            "body_min_mm": round(body[0][2], 1) if body else None, "body_worst": body[0][1] if body else "",
            "self_min_mm": round(min(it[2] for it in selfs), 1) if selfs else None,
            "safe": worst[0] >= 0, "warn": warn, "views": views, "items": items, "angles": res["angles"]},
        us_by_joint, pose, res)


# Shoulder load (2026-11-26, team). The shoulder MG996R dropped the whole arm twice leaning ~67 deg out
# (655 us, 2026-11-25), so a forward-lean pulse limit alone is not enough: what matters is the static moment about the
# shoulder axis of everything beyond it. Masses from the CAD design notes section 6 (MG996R 55 g
# datasheet, claw 64 g listing, brackets ESTIMATE), each put on the model's own points; g x mm of lever, the lever
# measured forward in the arm's plane. A held bottle (pose "held") adds model["shoulder_load"]["bottle_g"] at the grip
# point. model["shoulder_load"]["max_gmm"] set = a pose above it is UNSAFE ("shoulder load").
LOAD_MASSES = (   # (grams, point a, point b, fraction from a to b)
    (55.0, "elbow", "elbow", 0.0),            # elbow servo
    (90.0, "shoulder", "elbow", 0.5),         # upper-arm brackets
    (80.0, "elbow", "wrist", 0.5),            # forearm brackets
    (55.0, "wrist", "wrist", 0.0),            # wrist-pitch servo
    (95.0, "wrist_roll", "wrist_roll", 0.0),  # wrist-roll servo + wrist brackets
    (119.0, "wrist_roll", "tip", 0.5),        # claw body + gripper servo
)


def shoulder_moment(model, us_by_joint, held=False, res=None):
    """Static moment about the shoulder axis (g.mm, + = tipping forward) of the arm beyond it (+ a held bottle)."""
    res = res or fk(model, us_by_joint)
    pts, fr = res["points"], res["frames"]["shoulder"]
    ax = [sum(fr[i][k] * joint_map(model)["shoulder"]["axis"][k] for k in range(3)) for i in range(3)]
    fwd = [ax[1], -ax[0], 0.0]                 # axis x up: horizontal, perpendicular to the shoulder axis
    n = math.hypot(fwd[0], fwd[1]) or 1.0
    fwd = [fwd[0] / n, fwd[1] / n, 0.0]
    s = pts["shoulder"]

    def lever(p):
        return (p[0] - s[0]) * fwd[0] + (p[1] - s[1]) * fwd[1]
    tot = 0.0
    for g, a, b, f in LOAD_MASSES:
        tot += g * lever(lerp(pts[a], pts[b], f))
    if held:
        tot += float((model.get("shoulder_load") or {}).get("bottle_g", 50.0)) * lever(pts["grip_point"])
    return tot


def _load_flag(model, c, us_by_joint, pose, res=None):
    """Adds shoulder_load_gmm to a check() result; over model.shoulder_load.max_gmm = UNSAFE."""
    sl = model.get("shoulder_load")
    if not sl:
        return c
    held = bool(pose and pose.get("bottle") and pose.get("held"))
    m = shoulder_moment(model, us_by_joint, held, res)
    c["shoulder_load_gmm"] = round(m)
    if m > sl["max_gmm"]:
        c["safe"] = False
        c["worst"] = "shoulder load %.0f k g.mm > %.0f k" % (m / 1000.0, sl["max_gmm"] / 1000.0)
    return c


def in_view(view, p, q, r, samples=24):
    """True if any sample of the capsule axis p-q (inflated by r) lies inside the view cone."""
    o = view["origin"]
    yaw, pitch = view.get("yaw_deg", 0.0), view.get("pitch_deg", 0.0)
    hh, vh = view["hfov_deg"] / 2.0, view["vfov_deg"] / 2.0
    rng = view.get("range_mm", 1000.0)
    for i in range(samples + 1):
        s = lerp(p, q, i / float(samples))
        v = sub(s, o)
        dist = norm(v)
        if dist < 1e-6 or dist > rng + r:
            continue
        if v[1] <= 0:
            continue
        pad = math.degrees(math.asin(min(1.0, r / dist)))
        h = math.degrees(math.atan2(-v[0], v[1])) - yaw            # + = left of the view axis
        e = math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))) - pitch
        if abs(h) <= hh + pad and abs(e) <= vh + pad:
            return True
    return False


def ramp_check(model, us_from, us_to, pose, held_local=None, held_floor=True, steps=12):
    """Worst check() along the straight pulse ramp between two poses (both ends excluded)."""
    worst, load_bad = None, None
    for i in range(1, steps):
        t = i / steps
        us = {k: us_from.get(k, us_to[k]) + (us_to[k] - us_from.get(k, us_to[k])) * t for k in us_to}
        c = check(model, us, pose, held_local, held_floor)
        if worst is None or c["margin_mm"] < worst["margin_mm"]:
            worst = c
        if c["margin_mm"] >= 0 and not c["safe"] and load_bad is None:
            load_bad = c   # clear of everything but over the shoulder load limit on the way
    if worst is not None and worst["safe"] and load_bad is not None:
        worst = dict(worst, safe=False, worst=load_bad["worst"])
    return worst


# Firmware ramp (esp32/src/config/mod.rs ARM_RAMP = Smoothstep, protocol/src/ramp.rs SMOOTHSTEP_PEAK):
# peak joint speed over average joint speed. 1.0 if the firmware is built with Profile::Linear (1.5 is then
# just conservative).
RAMP_PEAK = 1.5


def ease(f):
    """Fraction of the move done at time fraction f (0..1) of the ramp: smoothstep, like the firmware."""
    f = min(1.0, max(0.0, f))
    return f * f * (3.0 - 2.0 * f)


def peak_speed(model, us_from, us_to, duration_ms):
    """Fastest joint at its fastest moment (deg/s): speed() x RAMP_PEAK (the firmware's eased ramp)."""
    rate, who = speed(model, us_from, us_to, duration_ms)
    return rate * RAMP_PEAK, who


def speed(model, us_from, us_to, duration_ms):
    """Fastest joint (deg/s), AVERAGE over a move of duration_ms (real degrees: a fitted gain in "sign" counts).
    The eased firmware ramp peaks at RAMP_PEAK x this: checks use peak_speed()."""
    jm = joint_map(model)
    best, who = 0.0, ""
    for k, v in us_to.items():
        if k not in jm or k not in us_from:
            continue
        d = abs(v - us_from[k]) * abs(jm[k].get("sign", 1) or 1) / model["us_per_deg"]
        rate = d / max(duration_ms / 1000.0, 1e-3)
        if rate > best:
            best, who = rate, k
    return best, who


def ik(model, y, z, claw_deg, roll_us=None, gripper_us=None):
    """Planar IK with the base at its zero (arm in its own plane): grip point at robot (y, z) with the claw
    claw_deg forward of straight up (90 = level forward, 180 = straight down). Forward-folding elbow.
    Returns {joint: us} or None if out of reach."""
    jm = joint_map(model)
    zero = {n: jm[n]["zero_us"] for n in CHAIN}
    s = fk(model, zero)["points"]["shoulder"]
    l1 = norm(jm["elbow"]["origin"])
    l2 = norm(jm["wrist"]["origin"])
    wo, gp = jm["wrist_roll"]["origin"], model["grip_point"]["origin"]
    cy, cz = wo[1] + gp[1], wo[2] + gp[2]
    a = math.radians(claw_deg)
    oy, oz = cy * math.cos(a) + cz * math.sin(a), -cy * math.sin(a) + cz * math.cos(a)
    dy, dz = y - oy - s[1], z - oz - s[2]
    d = math.hypot(dy, dz)
    if d > l1 + l2 - 0.5 or d < abs(l1 - l2) + 0.5:
        return None
    eps = 180 - math.degrees(math.acos((l1 * l1 + l2 * l2 - d * d) / (2 * l1 * l2)))
    phi = math.degrees(math.atan2(dy, dz)) - math.degrees(math.acos((l1 * l1 + d * d - l2 * l2) / (2 * l1 * d)))
    fwd = {"shoulder": phi, "elbow": eps, "wrist": claw_deg - phi - eps}
    out = {"base": jm["base"]["zero_us"]}
    for n, ang in fwd.items():
        j = jm[n]
        k = j.get("sign", 1) * -j["axis"][0]          # +1 when a higher pulse folds forward
        out[n] = int(round(j["zero_us"] + ang * model["us_per_deg"] / k))
    out["wrist_roll"] = roll_us if roll_us is not None else jm["wrist_roll"]["zero_us"]
    out["gripper"] = gripper_us if gripper_us is not None else jm["gripper"].get("open_us", 500)
    return out


def variants(model):
    """The model itself plus each entry of model["alternatives"] (e.g. the 128 mm forearm)."""
    out = [("main", model)]
    for alt in model.get("alternatives", []):
        m = copy.deepcopy(model)
        jm = joint_map(m)
        for key, val in alt["set"].items():
            jn, field = key.split(".", 1)
            if jn in jm:
                jm[jn][field] = val
            else:
                m[jn][field] = val
        # the shoulder-load limit is calibrated on the main model's own numbers (poses that hold on the real arm),
        # so it is not re-judged with a what-if link length
        m.pop("shoulder_load", None)
        out.append((alt["name"], m))
    return out


def run_poses(model):
    """Check every pose (end pose + ramp from the previous) in every variant. Returns rows."""
    rows = []
    vs = variants(model)
    held = {name: held_bottle_local(m) for name, m in vs}
    prev = None
    max_rate = model.get("max_deg_per_s", 30.0)
    for pose in model["poses"]:
        row = {"pose": pose, "variants": {}}
        for name, m in vs:
            c = check(m, pose["us"], pose, held[name])
            if prev is not None:
                # during the move the bottle is in the jaws if either end holds it; its floor check
                # only applies when both ends hold it (picking up / putting down touches the floor on purpose)
                ph, nh = bool(prev.get("held")), bool(pose.get("held"))
                ramp_pose = dict(pose, held=ph or nh)
                rc = ramp_check(m, prev["us"], pose["us"], ramp_pose, held[name], held_floor=ph and nh)
                if rc:
                    upd = {}
                    if rc["margin_mm"] < c["margin_mm"]:
                        upd.update(margin_mm=rc["margin_mm"], min_clearance_mm=rc["min_clearance_mm"],
                                   worst=rc["worst"] + " (on the way)", safe=c["safe"] and rc["safe"])
                    if rc["body_min_mm"] is not None and rc["body_min_mm"] < c["body_min_mm"]:
                        upd.update(body_min_mm=rc["body_min_mm"], body_worst=rc["body_worst"] + " (on the way)")
                    if rc["self_min_mm"] is not None and rc["self_min_mm"] < c["self_min_mm"]:
                        upd.update(self_min_mm=rc["self_min_mm"])
                    c = dict(c, **upd)
            row["variants"][name] = c
        rate, who = peak_speed(model, prev["us"], pose["us"], pose.get("duration_ms", 0)) if prev else (0.0, "")
        row["rate"], row["rate_joint"] = rate, who
        row["fast"] = rate > max_rate + 0.5
        row["safe"] = all(c["safe"] for c in row["variants"].values()) and not row["fast"]
        rows.append(row)
        prev = pose
    return rows


def print_table(model, rows, title=None, verbose=True):
    jm = model["joints"]
    order = [j["name"] for j in jm]
    names = list(rows[0]["variants"].keys()) if rows else []
    if title:
        print(title)
    hdr = "%-16s %s  %-15s %6s %-30s %5s %s %5s  %s" % (
        "pose", " ".join("%5s" % n[:5] for n in order), "tip x,y,z", "body", "closest to body/floor",
        "self", " ".join("%6s" % ("alt" + str(i)) for i in range(1, len(names))), "pk/s", "result")
    print(hdr)
    print("-" * len(hdr))
    for row in rows:
        p = row["pose"]
        main = row["variants"]["main"]
        alts = [row["variants"][n] for n in names[1:]]
        print("%-16s %s  %-15s %6.1f %-30s %5.1f %s %5.1f  %s" % (
            p["name"][:16], " ".join("%5d" % p["us"].get(n, 0) for n in order),
            "%.0f,%.0f,%.0f" % tuple(main["tip"]), main["body_min_mm"], main["body_worst"][:30],
            main["self_min_mm"], " ".join("%6.1f" % a["body_min_mm"] for a in alts), row["rate"],
            "SAFE" if row["safe"] else ("UNSAFE (too fast: %s)" % row["rate_joint"] if row["fast"] and all(
                c["safe"] for c in row["variants"].values()) else "UNSAFE: " + "; ".join(
                    "%s %s" % (n, c["worst"]) for n, c in row["variants"].items() if not c["safe"]))))
        if verbose:
            seen = set()
            for n in names:
                for w in row["variants"][n]["warn"]:
                    if w not in seen:
                        seen.add(w)
                        print("%-16s   note: %s%s" % ("", w, "" if n == "main" else " (%s)" % n))
    print("body = closest link (or held bottle) to a body box or the floor, mm (needs >= clearance_mm); "
          "self = closest pair of non-neighbour links, mm; pk/s = fastest joint at the eased ramp's peak "
          "(%.1f x its average), deg/s, limit max_deg_per_s" % RAMP_PEAK)
    if len(names) > 1:
        print("alt columns = body clearance with: " + "; ".join("alt%d = %s" % (i, n) for i, n in enumerate(names[1:], 1)))


def perturb_report(model, deg, every=False):
    """Each estimate- or fit-confidence joint zero (every chain joint with every=True) moved by +-deg (real
    degrees, the joint's own gain), one at a time. Returns list of (joint, delta, rows)."""
    out = []
    for j in model["joints"]:
        if j["name"] not in CHAIN or (not every and j.get("confidence") not in ("estimate", "fit")):
            continue
        for sgn in (1, -1):
            m = copy.deepcopy(model)
            jj = joint_map(m)[j["name"]]
            jj["zero_us"] = j["zero_us"] + sgn * deg * m["us_per_deg"] / abs(j.get("sign", 1) or 1)
            out.append((j["name"], sgn * deg, run_poses(m)))
    return out


def main(argv):
    args = [a for a in argv[1:]]
    fill = "--fill" in args
    strict = "--strict" in args
    pert = None
    if "--perturb" in args:
        i = args.index("--perturb")
        pert = float(args[i + 1])
        del args[i:i + 2]
    ikq = None
    if "--ik" in args:
        i = args.index("--ik")
        ikq = [float(v) for v in args[i + 1:i + 4]]
        del args[i:i + 4]
    pert_all = "--perturb-all" in args
    args = [a for a in args if not a.startswith("--")]
    path = args[0] if args else DEFAULT_PATH
    model = load(path)
    if ikq:
        us = ik(model, *ikq)
        if us is None:
            print("out of reach: grip (y %g, z %g) with the claw %g deg from straight up" % tuple(ikq))
            return 1
        c = check(model, us)
        print("ik grip y %g z %g claw %g deg -> %s" % (ikq[0], ikq[1], ikq[2], json.dumps(us)))
        print("tip %s grip %s body clearance %.1f (%s) %s" % (c["tip"], c["grip_point"], c["body_min_mm"],
                                                         c["body_worst"], "SAFE" if c["safe"] else "UNSAFE: " + c["worst"]))
        return 0 if c["safe"] else 1
    rows = run_poses(model)
    print_table(model, rows, "armgeo: %s  (clearance %.0f mm body/floor, %.0f mm link-link)" % (
        os.path.basename(path), model.get("clearance_mm", 15), model.get("self_clearance_mm", model.get("clearance_mm", 15))))
    bad = [r["pose"]["name"] for r in rows if not r["safe"]]
    pert_bad = []
    if pert is not None:
        print()
        reps = perturb_report(model, pert, pert_all)
        print("perturb: each %s zero off by +-%g deg (one joint at a time), every model variant; cell = worst body"
              " clearance mm" % ("joint" if pert_all else "estimate", pert))
        print("%-16s %s" % ("pose", "  ".join("%-13s" % ("%s %+g" % (jn, d)) for jn, d, _ in reps)))
        for idx, row in enumerate(rows):
            cells = []
            for jn, d, rr in reps:
                r = rr[idx]
                worst = min(c["body_min_mm"] for c in r["variants"].values())
                ok = r["safe"]
                cells.append("%-13s" % ("%6.1f %s" % (worst, "ok" if ok else "FAIL")))
                if not ok:
                    pert_bad.append((row["pose"]["name"], jn, d))
            print("%-16s %s" % (row["pose"]["name"][:16], "  ".join(cells)))
        if pert_bad:
            print("perturb failures: " + ", ".join("%s (%s %+g)" % f for f in pert_bad))
        else:
            print("perturb: every pose stays SAFE")
    if fill:
        for row in rows:
            main_c = row["variants"]["main"]
            row["pose"]["check"] = {
                "tip": main_c["tip"], "min_clearance_mm": main_c["body_min_mm"], "worst": main_c["body_worst"],
                "self_min_mm": main_c["self_min_mm"], "safe": row["safe"],
                "min_clearance_all_variants_mm": round(min(c["body_min_mm"] for c in row["variants"].values()), 1)}
        with open(path, "w") as fh:
            json.dump(model, fh, indent=1)
            fh.write("\n")
        print("filled check fields in %s" % path)
    print()
    print("RESULT: %s" % ("all %d poses SAFE" % len(rows) if not bad else "UNSAFE poses: " + ", ".join(bad)))
    return 1 if bad or (strict and pert_bad) else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
