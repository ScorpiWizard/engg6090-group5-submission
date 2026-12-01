#!/usr/bin/env python3
"""armfit.py: fit the arm model's pitch joints to what the real arm did (stdlib only, Mac or Pi).

Why: the CAD/eye guesses in config/arm_model.json put the forearm ~35 deg above level at elbow 2700 when the
real forearm is level (photos 2026-11-25). This script fits, by weighted least squares,
    shoulder / elbow / wrist pitch: zero pulse (link straight up / in line) and pulses per degree,
    forearm length (elbow shaft -> wrist pitch shaft) and the grip point (jaw centre) along the claw,
to every observation in OBS below (the team's saved poses, eye calibrations, side photos, the front ToF at the
taught floor grab). Each observation carries its source and an honest 1-sigma. CAD-only facts (upper arm 103,
shoulder height, wrist crank 27 / 55.7) stay as they are.

How the fit is stored (no reader changes needed): armgeo.py, the panel sim (armsim.js) and armtrial all use
    angle_deg = sign * (us - zero_us) / us_per_deg            (us_per_deg = the model's global 11.111)
so a joint whose servo turns 1 deg per K us gets  sign = direction * us_per_deg / K  (|sign| != 1 = a fitted
gain). Each fitted joint also gets a "fit" block (K, 1-sigma, sources) for people; code ignores it.

CLI (repo root or anywhere):
    python3 armfit.py [model.json]            fit, print parameters, residual table, checks; writes nothing
    python3 armfit.py [model.json] --write    also write the fitted joints into the model (then run
                                              armgeo.py --fill to refresh every pose's "check")
    python3 armfit.py [model.json] --loo      also leave-one-pose-out refits (how much each pose moves the answer)
    python3 armfit.py [model.json] --bottle   raised-bottle table: pulses for a bottle on a stand h = 0..200 mm
    python3 armfit.py [model.json] --region   the real pick region (jaws y 250-350, z 250-320): pose, 1-sigma, LOO
Import: fit(model, obs=OBS, priors=PRIORS) -> result dict; apply_params(model, p); link_angles(model, us).
"""
import copy
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import armgeo  # noqa: E402

DEFAULT_PATH = armgeo.DEFAULT_PATH
NOMINAL_US_PER_DEG = 2000.0 / 180.0
# + = a higher pulse tips the link FORWARD (+y). Measured directions (2026-11-25), not fitted.
DIRECTION = {"shoulder": -1, "elbow": +1, "wrist": -1}
PITCH = ["shoulder", "elbow", "wrist"]
PARAMS = ["shoulder.zero_us", "shoulder.us_per_deg", "elbow.zero_us", "elbow.us_per_deg",
          "wrist.zero_us", "wrist.us_per_deg", "forearm_mm", "grip_mm"]
STEP = {"zero_us": 1.0, "us_per_deg": 0.01, "forearm_mm": 0.1, "grip_mm": 0.1}

# Priors (mean, 1-sigma): what we believed before looking at the poses. Wide on purpose.
PRIORS = {
    "shoulder.us_per_deg": (NOMINAL_US_PER_DEG, 3.0, "servo nominal 2000 us / 180 deg (MG996R listing); wide"),
    "elbow.us_per_deg": (NOMINAL_US_PER_DEG, 3.0, "servo nominal; wide"),
    "wrist.us_per_deg": (NOMINAL_US_PER_DEG, 3.0, "servo nominal; wide"),
    "forearm_mm": (125.0, 4.0, "the team, calipers 2026-11-25 (CAD said 96.5, old firmware 128)"),
    "grip_mm": (92.0, 15.0, "CAD: tips 117 past the roll horn face, jaw centre ~25 behind the tips (estimate)"),
}

# Poses (raw pulses, / log.jsonl / /var/lib/g5/arm-teach.jsonl order base, shoulder, elbow,
# wrist_roll(ch3), wrist pitch(ch4), gripper). Angles: deg forward of straight up, in the arm's own plane.
POSES = {
    "shoulder_up": {"base": 2100, "shoulder": 1350, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500},
    "shoulder_level": {"base": 2100, "shoulder": 400, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500},
    "slider_grab": {"base": 2050, "shoulder": 1510, "elbow": 2700, "wrist": 1310, "wrist_roll": 950, "gripper": 400},
    "balanced_1": {"base": 2080, "shoulder": 1600, "elbow": 2700, "wrist": 550, "wrist_roll": 850, "gripper": 775},
    "balanced_2": {"base": 2080, "shoulder": 1600, "elbow": 2230, "wrist": 700, "wrist_roll": 850, "gripper": 775},
    "reach_2": {"base": 2050, "shoulder": 1500, "elbow": 2700, "wrist": 1310, "wrist_roll": 890, "gripper": 500},
    "floor_lowered": {"base": 2050, "shoulder": 1250, "elbow": 2700, "wrist": 1310, "wrist_roll": 890, "gripper": 500},
    "floor_closed": {"base": 2050, "shoulder": 1250, "elbow": 2700, "wrist": 1310, "wrist_roll": 890, "gripper": 1250},
    "floor_lifted": {"base": 2050, "shoulder": 1370, "elbow": 2360, "wrist": 2450, "wrist_roll": 880, "gripper": 1250},
}

TUBE_R = 16.25          # test tube 32.5 x 300 mm (robot.toml arm.claw_y_mm note)
TOF_Y = 211.8           # front ToF face, mm ahead of the axle (arm_model.json views)

# kind: "abs" = link angle (upper_arm / forearm / claw), "rel" = joint angle (link minus the link before it),
#       "pos" = grip_point / tip coordinate (x/y/z, mm), "range" = pos that only has to stay inside [lo, hi].
OBS = [
    {"id": "shoulder 1350 = straight up", "pose": "shoulder_up", "kind": "abs", "link": "upper_arm", "val": 0.0,
     "sigma": 4.0, "src": "The team + joint.py after the horn re-seat (2026-11-25); by eye"},
    {"id": "shoulder 400 = forward level", "pose": "shoulder_level", "kind": "abs", "link": "upper_arm", "val": 90.0,
     "sigma": 8.0, "src": "The team + joint.py; by eye, arm hanging out (servo sags, backlash)"},
    {"id": "elbow 1930 = in line", "pose": "shoulder_up", "kind": "rel", "link": "forearm", "val": 0.0,
     "sigma": 6.0, "src": "The team sliders 2026-11-24 (servo map); elbow horn not re-seated since; by eye"},
    {"id": "slider grab: upper arm", "pose": "slider_grab", "kind": "abs", "link": "upper_arm", "val": -8.0,
     "sigma": 7.0, "src": "photos (oblique): upper arm a little back of vertical"},
    {"id": "slider grab: forearm level", "pose": "slider_grab", "kind": "abs", "link": "forearm", "val": 90.0,
     "sigma": 6.0, "src": "The team ('forearm level forward') + photos IMG_6085..6088"},
    {"id": "slider grab: claw level", "pose": "slider_grab", "kind": "abs", "link": "claw", "val": 95.0,
     "sigma": 8.0, "src": "photos IMG_6085..6088: claw level, maybe a little down"},
    {"id": "slider grab: jaws at tube top", "pose": "slider_grab", "kind": "pos", "point": "grip_point", "axis": 2,
     "val": 290.0, "sigma": 40.0, "src": "team notes: jaws open at ~tube-top height (tube 300 tall); rough"},
    # IMG_6090 is the only near side-on photo. Pivot centres picked on the servo horns (screw crosses), 4032 px
    # image: shoulder (1379, 1740), elbow (1264, 849), wrist pitch (2151, 191), roll horn ~(2431, 974),
    # claw tip ~(2558, 1979). Scale from the upper arm (103 mm = 898 px); forearm/upper-arm pixel ratio 1.23
    # (125/103 = 1.21) says the view is close to side-on. Camera yaw/pitch unknown: +-6..8 deg.
    {"id": "balanced 1: upper arm", "pose": "balanced_1", "kind": "abs", "link": "upper_arm", "val": -8.0,
     "sigma": 6.0, "src": "side photo IMG_6090: shoulder->elbow 7.3 deg back of vertical in the image"},
    {"id": "balanced 1: forearm", "pose": "balanced_1", "kind": "abs", "link": "forearm", "val": 53.0,
     "sigma": 7.0, "src": "IMG_6090: elbow->wrist 36.6 deg above level in the image"},
    {"id": "balanced 1: claw hangs down", "pose": "balanced_1", "kind": "abs", "link": "claw", "val": 173.0,
     "sigma": 7.0, "src": "IMG_6090: roll horn->tip 7 deg forward of straight down"},
    {"id": "balanced 1: tip height", "pose": "balanced_1", "kind": "pos", "point": "tip", "axis": 2,
     "val": 121.0, "sigma": 20.0, "src": "IMG_6090: tip 27 mm below the shoulder shaft (z 148)"},
    {"id": "balanced 1: jaws flush with nose", "pose": "balanced_1", "kind": "pos", "point": "tip", "axis": 1,
     "val": 215.0, "sigma": 20.0, "src": "The team: 'jaws basically flush with the nose' (nose 207..215); IMG_6090 "
                                         "scale says ~240"},
    {"id": "balanced 2: upper arm", "pose": "balanced_2", "kind": "abs", "link": "upper_arm", "val": -8.0,
     "sigma": 12.0, "src": "same shoulder pulse as balanced 1; IMG_6092..6095 are front views (fore-aft tilt hidden)"},
    {"id": "balanced 2: forearm upright", "pose": "balanced_2", "kind": "abs", "link": "forearm", "val": 5.0,
     "sigma": 15.0, "src": "IMG_6092..6095: forearm tube about vertical (front views: weak)"},
    {"id": "balanced 2: claw level forward", "pose": "balanced_2", "kind": "abs", "link": "claw", "val": 90.0,
     "sigma": 12.0, "src": "The team: 'jaws point to the front' + IMG_6094/6095"},
    {"id": "balanced 2: jaws behind nose", "pose": "balanced_2", "kind": "range", "point": "tip", "axis": 1,
     "lo": -500.0, "hi": 215.0, "sigma": 10.0, "src": "The team: 'jaws basically behind the front nose'"},
    {"id": "floor grab: jaw centre y", "pose": "floor_closed", "kind": "pos", "point": "grip_point", "axis": 1,
     "val": TOF_Y + 127.0 + TUBE_R, "sigma": 15.0,
     "src": "grab-teach-rec.jsonl t=181-185 s: front ToF 127 (121..127) right after the jaws closed on the "
            "tube + tube radius; encoders from the last 145 reading (t=148 s) agree within 3 mm"},
    {"id": "floor grab: jaws on the tube", "pose": "floor_lowered", "kind": "range", "point": "grip_point", "axis": 2,
     "lo": 45.0, "hi": 285.0, "sigma": 15.0, "src": "tube 300 tall standing on the floor; jaws around it"},
    {"id": "lifted: tube upright", "pose": "floor_lifted", "kind": "abs", "link": "claw", "val": -90.0,
     "sigma": 20.0, "src": "The team's name 'tube in jaws pointing up': tube upright = claw level (it points BACK: "
                           "no forward-level solution exists at these pulses). Interpretation: weak"},
    {"id": "wrist 2500 = claw up (forearm level)", "pose": None, "us_rel": {"wrist": 2500}, "kind": "relw",
     "val": -90.0, "sigma": 30.0, "src": "servo map 2026-11-24 ('2500 = claw points up'); old, rough"},
]

EXCLUDED = [
    ("armtrial bottle_lower 655/2350/1615: jaws on the floor", "shoulder could not hold the arm (sagged, log.jsonl 21:30)"),
    ("front ToF 110 with shoulder 1350 (21:34)", "shoulder slipping/limp, arm not where commanded"),
    ("Reach_2 approach ToF readings", "ToF loses the tube near the jaws (multi-target), no position fix"),
]


# ---------------------------------------------------------------- model <-> parameters
def params_of(model):
    jm = armgeo.joint_map(model)
    upd = model["us_per_deg"]
    p = {}
    for n in PITCH:
        p[n + ".zero_us"] = float(jm[n]["zero_us"])
        p[n + ".us_per_deg"] = upd / abs(jm[n].get("sign", 1))
    p["forearm_mm"] = float(jm["wrist"]["origin"][2])
    p["grip_mm"] = float(model["grip_point"]["origin"][2])
    return p


def apply_params(model, p):
    """Copy of model with the fitted pitch joints, forearm and grip point."""
    m = copy.deepcopy(model)
    jm = armgeo.joint_map(m)
    upd = m["us_per_deg"]
    for n in PITCH:
        jm[n]["zero_us"] = round(p[n + ".zero_us"], 1)
        jm[n]["sign"] = round(DIRECTION[n] * upd / p[n + ".us_per_deg"], 5)
    jm["wrist"]["origin"] = [0, 0, round(p["forearm_mm"], 1)]
    m["grip_point"]["origin"] = [0, 0, round(p["grip_mm"], 1)]
    return m


def _set(model, p):
    """Fast in-place variant of apply_params (no rounding) for the solver."""
    jm = armgeo.joint_map(model)
    upd = model["us_per_deg"]
    for n in PITCH:
        jm[n]["zero_us"] = p[n + ".zero_us"]
        jm[n]["sign"] = DIRECTION[n] * upd / p[n + ".us_per_deg"]
    jm["wrist"]["origin"] = [0, 0, p["forearm_mm"]]
    model["grip_point"]["origin"] = [0, 0, p["grip_mm"]]


# ---------------------------------------------------------------- what the model predicts
LINK_FRAME = {"upper_arm": "shoulder", "forearm": "elbow", "claw": "wrist_roll"}
LINK_BEFORE = {"forearm": "upper_arm", "claw": "forearm"}


def link_angles(model, us):
    """Absolute pitch of each link, deg forward of straight up, in the arm's own plane (base yaw removed)."""
    jm = armgeo.joint_map(model)
    q = dict(us)
    q["base"] = jm["base"]["zero_us"]
    fr = armgeo.fk(model, q)["frames"]
    out = {}
    for link, f in LINK_FRAME.items():
        m = fr[f]
        out[link] = math.degrees(math.atan2(m[1][2], m[2][2]))
    return out


def _wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def predict(model, ob):
    if ob["kind"] == "relw":
        jm = armgeo.joint_map(model)
        return armgeo.angle_deg(model, jm["wrist"], ob["us_rel"]["wrist"])
    us = POSES[ob["pose"]]
    if ob["kind"] in ("abs", "rel"):
        a = link_angles(model, us)
        if ob["kind"] == "abs":
            return a[ob["link"]]
        return a[ob["link"]] - a[LINK_BEFORE[ob["link"]]]
    return armgeo.fk(model, us)["points"][ob["point"]][ob["axis"]]


def residual(model, ob):
    """(prediction - observation) in the observation's units; 0 inside a range."""
    pr = predict(model, ob)
    if ob["kind"] == "range":
        return 0.0 if ob["lo"] <= pr <= ob["hi"] else (pr - ob["hi"] if pr > ob["hi"] else pr - ob["lo"])
    d = pr - ob["val"]
    return _wrap(d) if ob["kind"] in ("abs", "rel", "relw") else d


# ---------------------------------------------------------------- small linear algebra
def solve(a, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[piv][c]) < 1e-15:
            raise ValueError("singular")
        m[c], m[piv] = m[piv], m[c]
        for r in range(n):
            if r != c:
                f = m[r][c] / m[c][c]
                for k in range(c, n + 1):
                    m[r][k] -= f * m[c][k]
    return [m[i][n] / m[i][i] for i in range(n)]


def inverse(a):
    n = len(a)
    cols = [solve(a, [1.0 if i == j else 0.0 for i in range(n)]) for j in range(n)]
    return [[cols[j][i] for j in range(n)] for i in range(n)]


# ---------------------------------------------------------------- the fit
def _vector(model, x, obs, priors):
    p = dict(zip(PARAMS, x))
    _set(model, p)
    r = [residual(model, ob) / ob["sigma"] for ob in obs]
    r += [(p[k] - mu) / sg for k, (mu, sg, *_rest) in priors.items()]
    return r


def fit(model, obs=None, priors=None, start=None, iters=60):
    """Levenberg-Marquardt on the weighted residuals. Returns {"params", "sigma", "chi2", "dof", "model", ...}."""
    obs = OBS if obs is None else obs
    priors = PRIORS if priors is None else priors
    work = copy.deepcopy(model)
    p0 = params_of(model) if start is None else dict(start)
    x = [p0[k] for k in PARAMS]
    steps = [STEP.get(k.split(".")[-1], 0.1) for k in PARAMS]
    lam = 1e-3
    r = _vector(work, x, obs, priors)
    cost = sum(v * v for v in r)
    for _ in range(iters):
        jac = []
        for i, h in enumerate(steps):
            xp = x[:]
            xp[i] += h
            rp = _vector(work, xp, obs, priors)
            jac.append([(a - b) / h for a, b in zip(rp, r)])
        n = len(x)
        jtj = [[sum(jac[i][k] * jac[j][k] for k in range(len(r))) for j in range(n)] for i in range(n)]
        jtr = [sum(jac[i][k] * r[k] for k in range(len(r))) for i in range(n)]
        improved = False
        for _try in range(12):
            a = [[jtj[i][j] + (lam * jtj[i][i] if i == j else 0.0) for j in range(n)] for i in range(n)]
            dx = solve(a, [-v for v in jtr])
            xn = [xi + di for xi, di in zip(x, dx)]
            rn = _vector(work, xn, obs, priors)
            cn = sum(v * v for v in rn)
            if cn < cost:
                x, r, lam, improved = xn, rn, max(lam / 3.0, 1e-9), True
                done = cost - cn < 1e-9
                cost = cn
                break
            lam *= 4.0
        if not improved or done:
            break
    # covariance from the final Jacobian
    jac = []
    for i, h in enumerate(steps):
        xp = x[:]
        xp[i] += h
        rp = _vector(work, xp, obs, priors)
        jac.append([(a - b) / h for a, b in zip(rp, r)])
    n = len(x)
    jtj = [[sum(jac[i][k] * jac[j][k] for k in range(len(r))) for j in range(n)] for i in range(n)]
    cov = inverse(jtj)
    p = dict(zip(PARAMS, x))
    nres = len([ob for ob in obs if ob["kind"] != "range"]) + len(priors)
    dof = max(nres - n, 1)
    return {"params": p, "sigma": {k: math.sqrt(max(cov[i][i], 0.0)) for i, k in enumerate(PARAMS)},
            "cov": cov, "chi2": cost, "dof": dof, "model": apply_params(model, p), "obs": obs, "priors": priors}


def grip_sigma(res, us, point="grip_point"):
    """1-sigma (mm) of the grip point at pulses us from the fit covariance (linear propagation), per axis."""
    base = copy.deepcopy(res["model"])
    p = dict(res["params"])
    _set(base, p)
    g0 = armgeo.fk(base, us)["points"][point]
    jac = []
    for k in PARAMS:
        h = STEP.get(k.split(".")[-1], 0.1)
        q = dict(p)
        q[k] += h
        _set(base, q)
        g = armgeo.fk(base, us)["points"][point]
        jac.append([(g[i] - g0[i]) / h for i in range(3)])
    cov = res["cov"]
    out = []
    for ax in range(3):
        v = sum(jac[i][ax] * cov[i][j] * jac[j][ax] for i in range(len(PARAMS)) for j in range(len(PARAMS)))
        out.append(math.sqrt(max(v, 0.0)))
    return out


def us_for_angles(model, us, ang):
    """Pulses (fitted model) that put the links at the absolute angles in ang (missing links keep us)."""
    cur = link_angles(model, us)
    a = dict(cur, **ang)
    rel = {"shoulder": a["upper_arm"], "elbow": a["forearm"] - a["upper_arm"], "wrist": a["claw"] - a["forearm"]}
    jm = armgeo.joint_map(model)
    out = dict(us)
    for n, deg in rel.items():
        j = jm[n]
        out[n] = j["zero_us"] + deg * model["us_per_deg"] / j["sign"]
    return out


def pose_rows(res):
    """Per pose: link-angle residuals (deg) and how far the jaw centre moves between the fitted pose and the
    pose the observations describe (mm), plus position residuals."""
    m = res["model"]
    rows = []
    for name, us in POSES.items():
        obs = [ob for ob in res["obs"] if ob.get("pose") == name]
        if not obs:
            continue
        ang = {}
        for ob in obs:
            if ob["kind"] == "abs":
                ang[ob["link"]] = ob["val"]
        gfit = armgeo.fk(m, us)["points"]["grip_point"]
        jaw = None
        if ang:
            gobs = armgeo.fk(m, us_for_angles(m, us, ang))["points"]["grip_point"]
            jaw = math.dist(gfit, gobs)
        rows.append({"pose": name, "us": us, "grip": gfit, "jaw_mm": jaw,
                     "obs": [(ob["id"], predict(m, ob), ob.get("val"), residual(m, ob), ob["sigma"]) for ob in obs]})
    return rows


# ---------------------------------------------------------------- checks with the fitted model
def taught_checks(model):
    out = []
    for name, us in POSES.items():
        if name in ("shoulder_level",):
            continue
        c = armgeo.check(model, us)
        out.append((name, us, c))
    return out


def perturb_min(model, us, deg=10.0):
    """Worst body clearance (mm) and whether every check stays SAFE with each pitch joint's zero moved by
    +-deg (real degrees), one joint at a time (same rule as armgeo.py --perturb)."""
    worst, ok = None, True
    for n in PITCH:
        for sgn in (1, -1):
            m = copy.deepcopy(model)
            j = armgeo.joint_map(m)[n]
            j["zero_us"] += sgn * deg * m["us_per_deg"] / abs(j["sign"])
            c = armgeo.check(m, us)
            ok = ok and c["safe"]
            worst = c["body_min_mm"] if worst is None else min(worst, c["body_min_mm"])
    return worst, ok


def bottle_table(model, heights=(0, 50, 100, 150, 200), grip_above_top=-14.0, bottle_h=204.0,
                 bottle_r=32.5, nose_y=215.0, nose_gap=15.0, claws=(90.0, 100.0, 110.0, 120.0)):
    """Raised bottle: grip point at the neck/cap (bottle top + grip_above_top) for a bottle standing on a stand
    of height h. Searches the stop distance y (bottle centre ahead of the axle, >= nose + gap + radius) and the
    claw angle (90 = level, up to 30 deg down like the taught floor grab); picks the SAFE in-limit pose with the
    shortest shoulder lever (least load on the MG996R). Base at its zero (straight ahead)."""
    jm = armgeo.joint_map(model)
    s = armgeo.fk(model, {n: jm[n]["zero_us"] for n in armgeo.CHAIN})["points"]["shoulder"]
    y_min = nose_y + nose_gap + bottle_r
    rows = []
    for h in heights:
        z = h + bottle_h + grip_above_top
        best = None
        y = y_min
        while y <= 520:
            for cd in claws:
                us = armgeo.ik(model, y, z, cd, roll_us=890, gripper_us=500)
                if us is None:
                    continue
                c = armgeo.check(model, us)
                if not c["safe"]:
                    continue
                lever = y - s[1]
                cand = (lever, abs(cd - 90), y, cd, us, c)
                if best is None or cand[:2] < best[:2]:
                    best = cand
            y += 5
        if best is None:
            rows.append({"h": h, "z": z, "ok": False})
        else:
            lever, _d, y, cd, us, c = best
            lean = armgeo.angle_deg(model, jm["shoulder"], us["shoulder"])
            rows.append({"h": h, "z": z, "ok": True, "y": y, "claw_deg": cd, "us": us, "lever_mm": lever,
                         "shoulder_lean_deg": lean, "body_mm": c["body_min_mm"], "worst": c["body_worst"]})
    return rows


# Measurements the team could take next power-on (one sentence each), as hypothetical observations: the fit
# covariance with them added says how much each would shrink the jaw-centre uncertainty where it matters.
CANDIDATES = [
    ("ruler: elbow shaft centre to wrist-pitch shaft centre (forearm), +-1 mm",
     [{"kind": "param", "param": "forearm_mm", "sigma": 1.0}]),
    ("Reach_2 pose: ruler from the floor to the jaw centre and from the nose front to the jaw centre, +-5 mm",
     [{"pose": "reach_2", "kind": "pos", "point": "grip_point", "axis": 2, "sigma": 5.0},
      {"pose": "reach_2", "kind": "pos", "point": "grip_point", "axis": 1, "sigma": 5.0}]),
    ("Reach_2 + arm-lowered poses: one straight side-on photo each (phone at shoulder height, 1 m away), "
     "link angles +-3 deg",
     [{"pose": p, "kind": "abs", "link": l, "sigma": 3.0} for p in ("reach_2", "floor_lowered")
      for l in ("upper_arm", "forearm", "claw")]),
    ("phone level app on the upper arm, forearm and claw in the Reach_2 pose, +-2 deg",
     [{"pose": "reach_2", "kind": "abs", "link": l, "sigma": 2.0} for l in ("upper_arm", "forearm", "claw")]),
    ("arm-lowered tube pose: ruler from the floor to the jaw centre, +-5 mm",
     [{"pose": "floor_lowered", "kind": "pos", "point": "grip_point", "axis": 2, "sigma": 5.0}]),
]


def _rows_jac(model, p, obs_list):
    """Jacobian rows (d residual / d param, already divided by sigma) of hypothetical observations."""
    work = copy.deepcopy(model)
    rows = []
    for ob in obs_list:
        if ob["kind"] == "param":
            rows.append([1.0 / ob["sigma"] if k == ob["param"] else 0.0 for k in PARAMS])
            continue
        _set(work, p)
        f0 = predict(work, ob)
        row = []
        for k in PARAMS:
            h = STEP.get(k.split(".")[-1], 0.1)
            q = dict(p)
            q[k] += h
            _set(work, q)
            row.append((predict(work, ob) - f0) / h / ob["sigma"])
        rows.append(row)
    _set(work, p)
    return rows


def _grip_sigma3(model, p, cov, us):
    work = copy.deepcopy(model)
    _set(work, p)
    g0 = armgeo.fk(work, us)["points"]["grip_point"]
    jac = []
    for k in PARAMS:
        h = STEP.get(k.split(".")[-1], 0.1)
        q = dict(p)
        q[k] += h
        _set(work, q)
        g = armgeo.fk(work, us)["points"]["grip_point"]
        jac.append([(g[i] - g0[i]) / h for i in range(3)])
    n = len(PARAMS)
    return math.sqrt(sum(sum(jac[i][ax] * cov[i][j] * jac[j][ax] for i in range(n) for j in range(n))
                         for ax in range(3)))


def measurement_value(model, res, targets):
    """For each CANDIDATE: mean 3D jaw-centre 1-sigma (mm) over the target pulses, now vs with it added."""
    p, cov = res["params"], res["cov"]
    n = len(PARAMS)
    info = inverse(cov)
    now = sum(_grip_sigma3(model, p, cov, us) for us in targets) / len(targets)
    out = []
    for label, obs_list in CANDIDATES:
        rows = _rows_jac(model, p, obs_list)
        inf2 = [[info[i][j] + sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
        cov2 = inverse(inf2)
        after = sum(_grip_sigma3(model, p, cov2, us) for us in targets) / len(targets)
        out.append((label, now, after))
    return out


def region_table(model, res, zs=(250, 285, 320), ys=(250, 300, 350), claws=(90.0, 100.0, 110.0, 120.0, 135.0)):
    """Raised-pick region (bottle on a ~213 mm stand): for each jaw-centre target (y, z) the SAFE pose with the
    most upright shoulder, its fit 1-sigma (y, z) and the largest leave-one-pose-out shift of the jaw centre."""
    loos = []
    for g in sorted({ob.get("pose") or ob["id"] for ob in OBS}):
        obs = [ob for ob in OBS if (ob.get("pose") or ob["id"]) != g]
        loos.append((g, fit(model, obs, start=res["params"])["model"]))
    m = res["model"]
    jm = armgeo.joint_map(m)
    rows = []
    for z in zs:
        for y in ys:
            best = None
            for cd in claws:
                us = armgeo.ik(m, y, z, cd, roll_us=890, gripper_us=500)
                if us is None or not armgeo.check(m, us)["safe"]:
                    continue
                lean = armgeo.angle_deg(m, jm["shoulder"], us["shoulder"])
                if best is None or abs(lean) < abs(best[2]):
                    best = (cd, us, lean)
            if best is None:
                rows.append({"y": y, "z": z, "ok": False})
                continue
            cd, us, lean = best
            g0 = armgeo.fk(m, us)["points"]["grip_point"]
            shift, who = max((math.dist(armgeo.fk(mm, us)["points"]["grip_point"], g0), n) for n, mm in loos)
            rows.append({"y": y, "z": z, "ok": True, "claw_deg": cd, "us": us, "shoulder_lean_deg": lean,
                         "sigma": grip_sigma(res, us), "loo_mm": shift, "loo_pose": who,
                         "perturb_ok": perturb_min(m, us)[1]})
    return rows


def loo(model, res):
    """Leave one pose out: refit and report how far the floor-grab jaw centre and the fitted gains move."""
    ref = armgeo.fk(res["model"], POSES["floor_closed"])["points"]["grip_point"]
    out = []
    groups = sorted({ob.get("pose") or ob["id"] for ob in OBS})
    for g in groups:
        obs = [ob for ob in OBS if (ob.get("pose") or ob["id"]) != g]
        r = fit(model, obs, start=res["params"])
        gp = armgeo.fk(r["model"], POSES["floor_closed"])["points"]["grip_point"]
        out.append((g, math.dist(gp, ref), r["params"]))
    return out


# ---------------------------------------------------------------- report
def fmt_params(p, s=None):
    lines = []
    for k in PARAMS:
        lines.append("  %-20s %8.1f%s" % (k, p[k], "" if s is None else "  +- %.1f" % s[k]))
    return "\n".join(lines)


def main(argv):
    args = argv[1:]
    write = "--write" in args
    do_loo = "--loo" in args
    do_bottle = "--bottle" in args
    paths = [a for a in args if not a.startswith("--")]
    path = paths[0] if paths else DEFAULT_PATH
    model = armgeo.load(path)
    old = params_of(model)
    # start from the plain nominal guess, not the file, so the answer does not depend on the last write
    start = dict(old)
    res = fit(model, start=start)
    p, s = res["params"], res["sigma"]
    red = res["chi2"] / res["dof"]
    print("armfit: %s  (%d observations, %d priors, chi2 %.1f / dof %d = %.2f)" % (
        os.path.basename(path), len(OBS), len(PRIORS), res["chi2"], res["dof"], red))
    scale = math.sqrt(max(red, 1.0))
    print("%-20s %9s %9s %8s %9s" % ("parameter", "old", "fitted", "1-sigma", "x%.2f" % scale))
    for k in PARAMS:
        print("%-20s %9.1f %9.1f %8.1f %9.1f" % (k, old[k], p[k], s[k], s[k] * scale))
    print("(1-sigma from the fit; last column scaled by sqrt(chi2/dof) because the data disagree more than "
          "their sigmas say)")
    old_chi2 = sum((residual(model, ob) / ob["sigma"]) ** 2 for ob in OBS)
    print("old model on the same observations: chi2 %.1f (fitted %.1f without priors: %.1f)" % (
        old_chi2, res["chi2"], sum((residual(res["model"], ob) / ob["sigma"]) ** 2 for ob in OBS)))
    print()
    print("per observation: prediction vs observation (deg or mm), residual, residual / sigma")
    rows = pose_rows(res)
    allr = []
    for row in rows:
        print("%s  [%s]  grip %s%s" % (row["pose"], "/".join(str(int(row["us"][k])) for k in (
            "base", "shoulder", "elbow", "wrist_roll", "wrist", "gripper")),
            "(%.0f, %.0f, %.0f)" % tuple(row["grip"]),
            "" if row["jaw_mm"] is None else "  jaw centre vs photo angles: %.0f mm" % row["jaw_mm"]))
        for oid, pr, val, rr, sg in row["obs"]:
            ob = next(o for o in OBS if o["id"] == oid)
            print("    %-38s pred %7.1f  obs %7s  resid %6.1f  (%.1f sigma)   old model %7.1f" % (
                oid, pr, "-" if val is None else "%.1f" % val, rr, abs(rr) / sg, predict(model, ob)))
            allr.append(abs(rr) / sg)
    for ob in OBS:
        if ob.get("pose") is None:
            rr = residual(res["model"], ob)
            print("%-40s pred %7.1f  obs %7.1f  resid %6.1f  (%.1f sigma)" % (
                ob["id"], predict(res["model"], ob), ob["val"], rr, abs(rr) / ob["sigma"]))
    jaws = [r["jaw_mm"] for r in rows if r["jaw_mm"] is not None]
    if jaws:
        print("jaw centre (fitted pulses vs photo angles): max %.0f mm, mean %.0f mm over %d poses" % (
            max(jaws), sum(jaws) / len(jaws), len(jaws)))
    gs = grip_sigma(res, POSES["floor_closed"])
    print("floor grab jaw centre 1-sigma from the fit: x %.0f y %.0f z %.0f mm (x%.2f: y %.0f z %.0f)" % (
        gs[0], gs[1], gs[2], scale, gs[1] * scale, gs[2] * scale))
    og = armgeo.fk(model, POSES["floor_closed"])["points"]["grip_point"]
    ng = armgeo.fk(res["model"], POSES["floor_closed"])["points"]["grip_point"]
    print("floor grab jaw centre: old model (%.0f, %.0f, %.0f), fitted (%.0f, %.0f, %.0f), ToF says y %.0f" % (
        og[0], og[1], og[2], ng[0], ng[1], ng[2], TOF_Y + 127.0 + TUBE_R))
    print("excluded: " + "; ".join("%s (%s)" % e for e in EXCLUDED))
    print()
    print("armgeo check of the taught poses with the fitted model (+-10 = every pitch zero off by 10 deg):")
    for name, us, c in taught_checks(res["model"]):
        pw, pok = perturb_min(res["model"], us)
        print("  %-15s grip %-20s body %6.1f  %-28s %-34s +-10: %5.1f %s" % (
            name, "(%.0f, %.0f, %.0f)" % tuple(c["grip_point"]), c["body_min_mm"], c["body_worst"][:28],
            "SAFE" if c["safe"] else "UNSAFE: " + c["worst"][:26], pw, "ok" if pok else "FAIL"))
    if do_loo:
        print()
        print("leave one pose out: floor-grab jaw centre moves by (mm), elbow / wrist us per deg")
        for g, d, pp in loo(model, res):
            print("  %-38s %5.1f   elbow %5.2f  wrist %5.2f  forearm %5.1f" % (
                g, d, pp["elbow.us_per_deg"], pp["wrist.us_per_deg"], pp["forearm_mm"]))
    if do_bottle:
        print()
        print("raised 500 mL bottle (grip 14 mm below its 204 mm top), stand h -> best SAFE pose (shortest lever):")
        for r in bottle_table(res["model"]):
            if not r["ok"]:
                print("  h %3d  grip z %3.0f  NO safe pose in limits" % (r["h"], r["z"]))
                continue
            u = r["us"]
            pw, pok = perturb_min(res["model"], u)
            gs3 = grip_sigma(res, u)
            print("  h %3d  grip z %3.0f  y %3.0f  claw %3.0f deg  pulses %d/%d/%d/%d/%d  shoulder %+5.1f deg  "
                  "lever %3.0f mm  body %5.1f  +-10: %s  jaw 1-sigma y %.0f z %.0f mm (x%.2f)" % (
                      r["h"], r["z"], r["y"], r["claw_deg"], u["base"], u["shoulder"], u["elbow"], u["wrist_roll"],
                      u["wrist"], r["shoulder_lean_deg"], r["lever_mm"], r["body_mm"], "ok" if pok else "FAIL",
                      gs3[1] * scale, gs3[2] * scale, scale))
    if "--region" in args:
        print()
        print("raised-pick region (jaw centre y 250-350, z 250-320): most upright SAFE pose per target")
        for r in region_table(model, res):
            if not r["ok"]:
                print("  y %3d z %3d  no SAFE pose (needs the shoulder past 1600 or the wrist past its limit)" % (
                    r["y"], r["z"]))
                continue
            u = r["us"]
            print("  y %3d z %3d  claw %3.0f  sh/el/pitch %d/%d/%d  shoulder %+5.1f deg  +-10 %s  1-sigma y %.0f z %.0f "
                  "mm (x%.2f)  leave-one-out shift %.0f mm (%s)" % (
                      r["y"], r["z"], r["claw_deg"], u["shoulder"], u["elbow"], u["wrist"], r["shoulder_lean_deg"],
                      "ok" if r["perturb_ok"] else "FAIL", r["sigma"][1] * scale, r["sigma"][2] * scale, scale,
                      r["loo_mm"], r["loo_pose"]))
    if "--value" in args:
        print()
        targets = [r["us"] for r in bottle_table(res["model"]) if r["ok"]] + [POSES["floor_closed"]]
        print("which measurement cuts the jaw-centre error most (mean 3D 1-sigma over the raised-bottle grab "
              "poses h 0..200 + the floor grab, fit sigmas):")
        for label, now, after in sorted(measurement_value(model, res, targets), key=lambda t: t[2]):
            print("  %5.1f -> %5.1f mm  %s" % (now, after, label))
    if write:
        out = armgeo.load(path)
        new = apply_params(out, p)
        jm = armgeo.joint_map(new)
        for n in PITCH:
            jm[n]["fit"] = {"us_per_deg": round(p[n + ".us_per_deg"], 2), "us_per_deg_sigma": round(s[n + ".us_per_deg"], 2),
                            "zero_us_sigma": round(s[n + ".zero_us"], 1),
                            "by": "tools/arm/armfit.py 2026-11-25, (design notes)"}
            jm[n]["confidence"] = "fit"
        jm["wrist"]["fit"]["forearm_mm_sigma"] = round(s["forearm_mm"], 1)
        new["grip_point"]["fit"] = {"sigma_mm": round(s["grip_mm"], 1), "by": "armfit.py"}
        tag = "FIT 2026-11-25 (armfit.py, (design notes): "
        for n, what in (("shoulder", "straight up"), ("elbow", "forearm in line with the upper arm"),
                        ("wrist", "claw in line with the forearm")):
            old_note = jm[n].get("note", "").split(" | before the fit: ")[-1]
            jm[n]["note"] = tag + "%s at %.0f us, %.2f us per deg (+-%.0f us, +-%.1f; 1-sigma, data scatter x%.2f). "\
                "| before the fit: %s" % (what, p[n + ".zero_us"], p[n + ".us_per_deg"], s[n + ".zero_us"] * scale,
                                          s[n + ".us_per_deg"] * scale, scale, old_note)
        new["alternatives"] = [
            {"name": "forearm %.0f (fit +2 sigma)" % (p["forearm_mm"] + 2 * s["forearm_mm"] * scale),
             "set": {"wrist.origin": [0, 0, round(p["forearm_mm"] + 2 * s["forearm_mm"] * scale)]}},
            {"name": "forearm %.0f (fit -2 sigma)" % (p["forearm_mm"] - 2 * s["forearm_mm"] * scale),
             "set": {"wrist.origin": [0, 0, round(p["forearm_mm"] - 2 * s["forearm_mm"] * scale)]}},
        ]
        with open(path, "w") as fh:
            json.dump(new, fh, indent=1)
            fh.write("\n")
        print("wrote fitted joints to %s: now run armgeo.py --fill" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
