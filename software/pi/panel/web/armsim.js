"use strict";
// armsim.js: pure arm model maths for the Arm tab (no DOM). Loaded by the page (window.ArmSim) and by
// node tests (module.exports). Contract: config/arm_model.json (see pi/panel/README.md, "Arm tab").
// FK rule (same as armtrial.py / armgeo.py): T = I; for each chain joint in order
//   T = T * Translate(origin) * Rotate(axis, angle),  angle_deg = sign * (us - zero_us) / us_per_deg;
// the joint's point = T * (0,0,0); tip = T_last * tip.origin.
(function () {
const DEG = Math.PI / 180;
const PULSE_MIN = 400, PULSE_MAX = 2700;
const TICK_US = 19988 / 4096;  // PCA9685 at prescale 121: one tick in us (esp32 config SERVO_PERIOD_US)
const SERVOS_ON = 8;  // telemetry status bit (esp32 state.rs status::SERVOS_ON)

// ---------- small vector maths (3-vectors as arrays, 3x3 matrices as arrays of rows)
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = a => Math.sqrt(dot(a, a));
const mulMV = (m, v) => [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
function mulMM(a, b) {
  const o = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
  return o;
}
const I3 = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
// Rotation matrix about a unit axis (right-hand rule), angle in degrees (Rodrigues).
function rot(axis, deg) {
  const n = norm(axis) || 1, [x, y, z] = scale(axis, 1 / n), a = deg * DEG, c = Math.cos(a), s = Math.sin(a), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
          [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
          [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
}

// ---------- model helpers
// The FK chain: every joint except the gripper (and any joint marked "chain": false), in file order.
const chainJoints = m => m.joints.filter(j => j.name !== "gripper" && j.chain !== false);
const gripperJoint = m => m.joints.find(j => j.name === "gripper") || null;
const usPerDeg = m => +m.us_per_deg || 2000 / 180;
function jointDeg(m, j, us) { return (j.sign == null ? 1 : +j.sign) * (us - j.zero_us) / usPerDeg(m); }
function limits(m, j) {
  const pl = m.pulse_limits || [PULSE_MIN, PULSE_MAX];
  return [Math.max(pl[0], j.min_us == null ? pl[0] : j.min_us), Math.min(pl[1], j.max_us == null ? pl[1] : j.max_us)];
}
// robotd "arm" list (by PCA9685 channel) -> {joint: us}
function byJoint(m, usByCh) {
  const o = {};
  for (const j of m.joints) o[j.name] = Array.isArray(usByCh) && usByCh[j.ch] != null ? +usByCh[j.ch] : 0;
  return o;
}
function byChannel(m, usByJoint) {
  const o = [0, 0, 0, 0, 0, 0];
  for (const j of m.joints) if (j.ch >= 0 && j.ch < 6) o[j.ch] = Math.round(+usByJoint[j.name] || 0);
  return o;
}
function jointForCh(m, ch) { return m.joints.find(j => j.ch === ch) || null; }

// Forward kinematics. us: {joint: pulse}. A chain joint with no pulse (0/undefined) is drawn at its zero.
// Returns {points: {name: [x,y,z]} incl. "tip" and "grip_point", frames: {name: {R, p}}, deg: {name: angle}}.
function fk(m, us) {
  let R = I3(), p = [0, 0, 0];
  const points = {}, frames = {}, deg = {};
  for (const j of chainJoints(m)) {
    p = add(p, mulMV(R, j.origin || [0, 0, 0]));
    const u = us && +us[j.name] ? +us[j.name] : j.zero_us;
    deg[j.name] = jointDeg(m, j, u);
    R = mulMM(R, rot(j.axis || [0, 0, 1], deg[j.name]));
    points[j.name] = p.slice();
    frames[j.name] = { R, p: p.slice() };
  }
  const at = o => add(p, mulMV(R, o || [0, 0, 0]));
  points.tip = at(m.tip && m.tip.origin);
  points.grip_point = at(m.grip_point && m.grip_point.origin);
  return { points, frames, deg, last: { R, p } };
}

// ---------- clearance (port of tools/arm/armgeo.py check(); keep the two in step)
// Signed point-box distance: negative inside (depth).
function pointBoxDist(q, mn, mx) {
  let s = 0;
  for (let i = 0; i < 3; i++) { const d = Math.max(mn[i] - q[i], 0, q[i] - mx[i]); s += d * d; }
  if (s > 0) return Math.sqrt(s);
  let depth = Infinity;
  for (let i = 0; i < 3; i++) depth = Math.min(depth, q[i] - mn[i], mx[i] - q[i]);
  return -depth;
}
// Distance from segment a-b to the box (negative = axis inside): convex in t -> golden-section search.
function segBoxDist(a, b, mn, mx) {
  const f = t => pointBoxDist(add(a, scale(sub(b, a), t)), mn, mx);
  const g = (Math.sqrt(5) - 1) / 2;
  let lo = 0, hi = 1, c = hi - g * (hi - lo), d = lo + g * (hi - lo), fc = f(c), fd = f(d);
  for (let i = 0; i < 48; i++) {
    if (fc < fd) { hi = d; d = c; fd = fc; c = hi - g * (hi - lo); fc = f(c); }
    else { lo = c; c = d; fc = fd; d = lo + g * (hi - lo); fd = f(d); }
  }
  return Math.min(fc, fd, f(0), f(1));
}
// Shortest distance between segments p1-q1 and p2-q2 (Ericson 5.1.9), as armgeo.seg_seg.
function segSegDist(p1, q1, p2, q2) {
  const d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2), a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r), eps = 1e-9;
  let s, t;
  if (a <= eps && e <= eps) return norm(r);
  if (a <= eps) { s = 0; t = Math.min(Math.max(f / e, 0), 1); }
  else {
    const c = dot(d1, r);
    if (e <= eps) { t = 0; s = Math.min(Math.max(-c / a, 0), 1); }
    else {
      const b = dot(d1, d2), den = a * e - b * b;
      s = den > eps ? Math.min(Math.max((b * f - c * e) / den, 0), 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = Math.min(Math.max(-c / a, 0), 1); }
      else if (t > 1) { t = 1; s = Math.min(Math.max((b - c) / a, 0), 1); }
    }
  }
  return norm(sub(add(p1, scale(d1, s)), add(p2, scale(d2, t))));
}
const apply = (fr, o) => add(fr.p, mulMV(fr.R, o));
function invApply(fr, q) { const d = sub(q, fr.p); return [0, 1, 2].map(i => fr.R[0][i] * d[0] + fr.R[1][i] * d[1] + fr.R[2][i] * d[2]); }
// Held bottle axis (bottom+r, top-r) in the wrist_roll frame, from bottle.grab_pose (bottle standing at bottle.xy).
function heldBottleLocal(m) {
  const b = m.bottle;
  if (!b || !b.grab_pose) return null;
  const pose = (m.poses || []).find(p => p.name === b.grab_pose);
  if (!pose) return null;
  const fr = fk(m, pose.us).frames.wrist_roll || fk(m, pose.us).last;
  // bottle stands on bottle.stand_mm (armplan.py raised pick; 0 = floor), same as armgeo.py held_bottle_local
  const r = +b.radius_mm, fz = (+m.floor_z || 0) + (+b.stand_mm || 0), [x, y] = b.xy;
  return [invApply(fr, [x, y, fz + r]), invApply(fr, [x, y, fz + +b.height_mm - r])];
}
// Pose "hang" (floor set-down on an eased grip): the held bottle swings plumb from the grip point, keeping the rigid
// axis's distances below / above it (armgeo.py hang_local). k = fk() of the pose, hl = rigid held axis (wrist_roll frame).
// Largest swing (deg) before the hanging bottle's side meets the palm (model "hang"; armgeo.py hang_max_swing_deg).
function hangMaxSwing(m) {
  const h = m.hang, b = m.bottle || {};
  if (!h || h.palm_back_mm == null) return null;
  const r = b.radius_mm == null ? 20 : +b.radius_mm, s = h.slab_half_mm == null ? 7.5 : +h.slab_half_mm, back = +h.palm_back_mm;
  if (back <= r) return 0;
  let lo = 0, hi = 89;
  for (let i = 0; i < 50; i++) { const mid = (lo + hi) / 2, t = mid * Math.PI / 180; if (r / Math.cos(t) + s * Math.tan(t) <= back) lo = mid; else hi = mid; }
  return lo;
}
// Angle (deg) between the rigid held axis and plumb in this pose (armgeo.py hang_swing_deg).
function hangSwing(k, hl) {
  const wr = k.frames.wrist_roll || k.last, ax = sub(apply(wr, hl[1]), apply(wr, hl[0]));
  return Math.acos(Math.min(1, Math.abs(ax[2]) / (norm(ax) || 1))) * 180 / Math.PI;
}
function hangLocal(k, hl) {
  const wr = k.frames.wrist_roll || k.last, g = k.points.grip_point;
  let a = apply(wr, hl[0]), b = apply(wr, hl[1]);
  if (a[2] > b[2]) [a, b] = [b, a];
  const ax = sub(b, a), n = norm(ax) || 1, u = scale(ax, 1 / n);
  const below = dot(sub(g, a), u), above = dot(sub(b, g), u);
  return [invApply(wr, [g[0], g[1], g[2] - below]), invApply(wr, [g[0], g[1], g[2] + above])];
}
const neighbours = (a, b) => a.from === b.from || a.from === b.to || a.to === b.from || a.to === b.to;
// One configuration. opts.pose gives the "bottle" / "held" flags; opts.heldFloor false skips the held
// bottle's floor check (pick-up / put-down moves). Items: {margin, label, d, kind: body|self|limit, links}.
// Returns {min (distance of the worst item), margin, worst, safe, bad, items, perLink (min margin), need, warn, heldAxis, points}.
function clearance(m, us, opts) {
  opts = opts || {};
  const k = opts.fk || fk(m, us), pts = k.points;
  const need = m.clearance_mm == null ? 15 : +m.clearance_mm, selfNeed = m.self_clearance_mm == null ? need : +m.self_clearance_mm;
  const floorZ = +m.floor_z || 0, items = [], warn = [];
  const caps = [];
  for (const L of m.links || []) if (pts[L.from] && pts[L.to]) caps.push([L, pts[L.from], pts[L.to], +L.radius_mm || 0]);
  for (const [L, p, q, r] of caps) {
    if (L.check_body !== false) {
      for (const B of m.body || []) {
        const d = segBoxDist(p, q, B.min, B.max) - r;
        items.push({ margin: d - need, label: L.name + " vs " + B.name, d, kind: "body", links: [L.name], box: B.name });
      }
    }
    if (L.check_floor !== false) {
      // floor_tip_radius_mm: the link narrows toward its "to" end for the floor check (armgeo.py check, same rule)
      const rt = L.floor_tip_radius_mm == null ? r : +L.floor_tip_radius_mm;
      const d = Math.min(p[2] - r, q[2] - rt) - floorZ;
      items.push({ margin: d - need, label: L.name + " vs floor", d, kind: "body", links: [L.name], box: "floor" });
    }
  }
  const pairReq = {};
  for (const pr of m.self_pair_clearance || []) pairReq[[pr.a, pr.b].sort().join("|")] = +pr.clearance_mm;
  for (let i = 0; i < caps.length; i++) for (let j = i + 1; j < caps.length; j++) {
    const a = caps[i], b = caps[j];
    if (neighbours(a[0], b[0])) continue;
    const key = [a[0].name, b[0].name].sort().join("|"), req = pairReq[key] != null ? pairReq[key] : selfNeed;
    const d = segSegDist(a[1], a[2], b[1], b[2]) - a[3] - b[3];
    items.push({ margin: d - req, label: a[0].name + " vs " + b[0].name, d, kind: "self", links: [a[0].name, b[0].name] });
  }
  const bt = m.bottle, pose = opts.pose;
  let heldAxis = null;
  if (pose && pose.bottle && bt) {
    const r = +bt.radius_mm;
    if (pose.held) {
      let hl = opts.heldLocal !== undefined ? opts.heldLocal : heldBottleLocal(m);
      if (hl && pose.hang) {
        const lim = hangMaxSwing(m), sw = hangSwing(k, hl);
        if (lim != null && sw > lim + 0.5)   // swung into the palm: past here it tips with the claw (armgeo.py check)
          items.push({ margin: lim - sw, label: "held bottle swings " + sw.toFixed(0) + " deg in the jaws (palm at " + lim.toFixed(0) + ")", d: lim - sw, kind: "self", links: ["held bottle"] });
        hl = hangLocal(k, hl);
      }
      if (hl) {
        const wr = k.frames.wrist_roll || k.last, p = apply(wr, hl[0]), q = apply(wr, hl[1]);
        heldAxis = [p, q];
        for (const B of m.body || []) {
          const d = segBoxDist(p, q, B.min, B.max) - r;
          items.push({ margin: d - need, label: "held bottle vs " + B.name, d, kind: "body", links: ["held bottle"], box: B.name });
        }
        if (opts.heldFloor !== false && !pose.touch) {   // "touch": the pose sets the bottle onto the floor on purpose
          const d = Math.min(p[2], q[2]) - r - floorZ;
          items.push({ margin: d - need, label: "held bottle vs floor", d, kind: "body", links: ["held bottle"], box: "floor" });
        }
        for (const [L, a, b2, rr] of caps) {
          if (L.name === "claw" || L.name === "wrist") continue;
          const d = segSegDist(p, q, a, b2) - r - rr;
          items.push({ margin: d - selfNeed, label: "held bottle vs " + L.name, d, kind: "self", links: ["held bottle", L.name] });
        }
      }
    } else if (pose.standing_xy) {
      // the bottle just set down on the floor (floor set-down): links (not claw / wrist, which straddle its top) clear it
      const [x, y] = pose.standing_xy, p = [x, y, floorZ + r], q = [x, y, floorZ + +bt.height_mm - r];
      for (const [L, a, b2, rr] of caps) {
        if (L.name === "claw" || L.name === "wrist" || L.check_body === false) continue;
        const d = segSegDist(p, q, a, b2) - r - rr;
        items.push({ margin: d - selfNeed, label: L.name + " vs the set-down bottle", d, kind: "self", links: [L.name] });
      }
    } else {
      const [x, y] = bt.xy, p = [x, y, floorZ + r], q = [x, y, floorZ + +bt.height_mm - r];
      for (const [L, a, b2, rr] of caps) {
        if (L.name === "claw" || L.check_body === false) continue;
        const d = segSegDist(p, q, a, b2) - r - rr;
        if (d < need) warn.push(L.name + " " + d.toFixed(0) + " mm from the standing bottle");
      }
    }
  }
  for (const j of m.joints) {
    const u = us ? us[j.name] : null;
    if (u == null || !+u) continue;
    const [lo, hi] = limits(m, j);
    if (u < lo || u > hi) items.push({ margin: -999, label: j.name + " " + Math.round(u) + " us outside " + lo + ".." + hi, d: -999, kind: "limit", links: [] });
  }
  items.sort((a, b) => a.margin - b.margin);
  const w = items[0] || { margin: Infinity, d: Infinity, label: "" }, perLink = {};
  for (const it of items) for (const n of it.links) if (perLink[n] == null || it.margin < perLink[n]) perLink[n] = it.margin;
  return { min: w.d, margin: w.margin, worst: w.label, safe: w.margin >= 0, bad: items.filter(it => it.margin < 0), items, perLink, need, warn, heldAxis, points: pts };
}

// ---------- ramps (firmware arm.rs: the straight pulse line from the last pose, timed by an ease-in/out:
// smoothstep 3f^2 - 2f^3 of the time fraction (esp32 config ARM_RAMP, protocol/src/ramp.rs); a joint that was
// limp (0) jumps straight to its target). lerpPose takes the PATH fraction; ease() turns time into path.
// The eased ramp's fastest moment is RAMP_PEAK = 1.5 x the average speed (armgeo.py RAMP_PEAK, same factor).
const RAMP_PEAK = 1.5;
function ease(f) { f = Math.max(0, Math.min(1, f)); return f * f * (3 - 2 * f); }
function lerpPose(a, b, f) {
  const o = {};
  for (const n of Object.keys(b)) {
    const x = a ? +a[n] || 0 : 0, y = +b[n] || 0;
    o[n] = x === 0 || y === 0 ? y : x + (y - x) * Math.max(0, Math.min(1, f));
  }
  return o;
}
// armgeo run_poses(): check the end pose, then the straight pulse ramp from the previous pose (ends excluded).
// prevPose null = from limp (no ramp: the servos jump). Returns the worst item's {min, margin, worst, safe}.
function rampFlags(prevPose, pose) {
  const ph = !!(prevPose && prevPose.held), nh = !!pose.held;
  return { pose: Object.assign({}, pose, { held: ph || nh }), heldFloor: ph && nh };
}
function rampCheck(m, prevPose, pose, steps) {
  steps = steps || 12;
  const end = clearance(m, pose.us, { pose });
  let w = { min: end.min, margin: end.margin, worst: end.worst, safe: end.safe };
  if (!prevPose) return w;
  const fl = rampFlags(prevPose, pose), held = heldBottleLocal(m);
  for (let i = 1; i < steps; i++) {
    const c = clearance(m, lerpPose(prevPose.us, pose.us, i / steps), { pose: fl.pose, heldFloor: fl.heldFloor, heldLocal: held });
    if (c.margin < w.margin) w = { min: c.min, margin: c.margin, worst: c.worst + " (on the way)", safe: false };
  }
  w.safe = w.margin >= 0;
  const sp = peakSpeed(m, prevPose.us, pose.us, pose.duration_ms || 0), max = m.max_deg_per_s == null ? 30 : +m.max_deg_per_s;
  w.speed = sp;
  if (sp.rate > max + 1e-9) { w.safe = false; w.worst = "too fast: " + sp.joint + " peaks at " + sp.rate.toFixed(0) + " deg/s (max " + max + "); " + w.worst; }
  return w;
}
// Fastest joint of the eased ramp at its fastest moment (deg/s), as armgeo.peak_speed(): speed() x RAMP_PEAK.
function peakSpeed(m, a, b, durMs) { const s = speed(m, a, b, durMs); return { rate: s.rate * RAMP_PEAK, joint: s.joint }; }
// Fastest joint of a move, AVERAGE over the ramp (deg/s), as armgeo.speed().
function speed(m, a, b, durMs) {
  let rate = 0, joint = "";
  for (const j of m.joints) {
    if (a[j.name] == null || b[j.name] == null) continue;
    const gain = Math.abs(j.sign == null ? 1 : +j.sign) || 1;  // real degrees: a fitted gain in "sign" counts
    const r = Math.abs(b[j.name] - a[j.name]) * gain / usPerDeg(m) / Math.max(durMs / 1000, 1e-3);
    if (r > rate) { rate = r; joint = j.name; }
  }
  return { rate, joint };
}
// Grab preview: robot.toml [arm] grab_sequence then release_sequence, names resolved in the model's poses.
// Any name missing -> every pose in file order, with a note. Returns {poses (copies with .part), missing, note}.
function grabPlan(m, seqs) {
  const all = m.poses || [], byName = new Map(all.map(p => [p.name, p]));
  const g = seqs && Array.isArray(seqs.grab_sequence) ? seqs.grab_sequence : [];
  const r = seqs && Array.isArray(seqs.release_sequence) ? seqs.release_sequence : [];
  const missing = g.concat(r).filter(n => !byName.has(n));
  if (!g.length || missing.length)
    return { poses: all.map(p => Object.assign({}, p)), missing,
      note: (!seqs ? "robot.toml not readable" : !g.length ? "robot.toml has no [arm] grab_sequence" : "robot.toml names missing from arm_model.json: " + missing.join(", ")) + ": showing all poses instead." };
  return { poses: g.map(n => Object.assign({}, byName.get(n), { part: "grab" })).concat(r.map(n => Object.assign({}, byName.get(n), { part: "release" }))),
    missing: [], note: "Grab: " + g.join(" > ") + " | release: " + (r.join(" > ") || "-") + "." };
}
function poseProblems(m, us) {
  const bad = [];
  for (const j of m.joints) {
    const u = us[j.name];
    if (u == null) { bad.push(j.name + ": no pulse"); continue; }
    if (u === 0) continue;
    const [lo, hi] = limits(m, j);
    if (u < lo || u > hi) bad.push(j.name + " " + u + " us outside " + lo + ".." + hi);
  }
  return bad;
}
// Jaw opening 0 (open) .. 1 (closed) from the gripper pulse; null when unknown.
function jawClosed(m, us) {
  const g = gripperJoint(m);
  if (!g || !us || !+us[g.name]) return null;
  const o = g.open_us == null ? 500 : g.open_us, c = g.closed_us == null ? 1280 : g.closed_us;
  return Math.max(0, Math.min(1, (us[g.name] - o) / (c - o || 1)));
}

// ---------- live signal parsing
// Firmware "pca9685 check: mode1 .. /OE low (on) write errors 0 | ch0 Some(430) want 430 | ..." -> {limp, ch: {n: us}}.
// The ESP32 cuts log text to 120 bytes (protocol LOG_TEXT_LEN), so usually only ch0 arrives: the last
// segment of a cut line is ignored (its number may be cut short).
function parsePcaCheck(text) {
  if (typeof text !== "string" || !text.startsWith("pca9685 check")) return null;
  const segs = text.split(" | "), out = { limp: null, ch: {} };
  if (/\/OE high/.test(segs[0])) out.limp = true; else if (/\/OE low/.test(segs[0])) out.limp = false;
  const cut = text.length >= 118;
  for (let i = 1; i < segs.length; i++) {
    if (cut && i === segs.length - 1) break;
    const mm = /^ch(\d+) (?:Some\((\d+)\)|None) want (\d+)$/.exec(segs[i]);
    if (mm && mm[2] != null) out.ch[+mm[1]] = Math.round(+mm[2] * TICK_US);
  }
  return out;
}

// Where the real arm was last told to be. Fed SSE lines; pose(now) gives the pulses to draw.
// Sources: panel_cmd (arm/servo/stop/grab from any panel browser), arm_trial (POST /arm_trial from
// armtrial.py on the Pi), "pca9685 check" log lines (chip readback, ch0 only in practice),
// telemetry status bit SERVOS_ON (off = limp: STOP, watchdog, ESP32 reset).
class LiveArm {
  constructor(model) { this.m = model; this.reset("nothing known yet"); }
  reset(why) {
    this.from = null; this.to = null; this.t0 = 0; this.dur = 0; this.limp = true; this.why = why;
    this.source = ""; this.step = null; this.prevStep = null; this.lastCmd = -1e9; this.readback = {}; this.lastKnown = this.lastKnown || null; this.say = "";
  }
  names() { return this.m.joints.map(j => j.name); }
  zeros() { const o = {}; for (const n of this.names()) o[n] = 0; return o; }
  pose(now) {
    if (this.limp || !this.to) return { us: null, limp: true, moving: false, f: 1, why: this.why, lastKnown: this.lastKnown };
    const f = this.dur > 0 ? Math.max(0, Math.min(1, (now - this.t0) / this.dur)) : 1;
    const us = lerpPose(this.from, this.to, ease(f));  // eased in time, like the firmware
    const unknown = chainJoints(this.m).filter(j => !us[j.name]).map(j => j.name);
    return { us, limp: false, moving: f < 1, f, unknown, source: this.source + (this.grabNote ? " · " + this.grabNote : ""), step: this.step, prevStep: this.prevStep, say: this.say };
  }
  goLimp(why, now) {
    const p = this.pose(now);
    if (p.us && !p.unknown.length) this.lastKnown = p.us;
    this.limp = true; this.why = why; this.to = this.from = null; this.step = null; this.prevStep = null; this.say = "";
    return true;
  }
  moveTo(target, durMs, source, now) {
    const p = this.pose(now);
    const start = p.us ? p.us : this.zeros();  // from limp every joint jumps (firmware clears all widths first)
    const to = Object.assign(this.zeros(), p.us || {});
    for (const n of this.names()) if (target[n] != null) to[n] = +target[n] || 0;
    this.from = start; this.to = to; this.t0 = now; this.dur = Math.max(0, +durMs || 0);
    this.limp = !Object.values(to).some(x => x); this.why = this.limp ? "every joint set to 0 (limp)" : "";
    this.source = source; this.lastCmd = now;
    return true;
  }
  // Live step = index of the named pose in the model (for the bottle/held flags); null when unknown.
  setStep(name, prev) {
    const i = (this.m.poses || []).findIndex(p => p.name === name);
    this.step = i >= 0 ? i : null; this.prevStep = i >= 0 ? prev : null;
    this.say = i >= 0 ? this.m.poses[i].say || "" : "";
    return true;
  }
  // Returns true when the live picture changed.
  apply(v, now) {
    if (!v || typeof v !== "object") return false;
    const m = this.m;
    if (v.t === "panel_cmd" && v.cmd) {
      const c = v.cmd, err = v.reply && v.reply.t === "error";
      if (c.t === "stop") return this.goLimp("STOP" + (v.by ? " (browser " + v.by + ")" : "") + (err ? ": robotd did not confirm" : ""), now);
      if (err) return false;
      if (c.t === "arm" && Array.isArray(c.us)) { this.step = null; this.prevStep = null; this.say = ""; return this.moveTo(byJoint(m, c.us), c.duration_ms, "panel arm command (" + (v.by || "?") + ")", now); }
      if (c.t === "servo") {
        const j = jointForCh(m, c.ch);
        if (!j) return false;
        const t = {}; t[j.name] = +c.us || 0;
        this.step = null; this.prevStep = null; this.say = "";
        return this.moveTo(t, 0, "panel servo slider ch " + c.ch + " (" + (v.by || "?") + ")", now);
      }
      if (c.t === "grab") { this.grabNote = "grab" + (c.dry ? " (dry)" : "") + " requested by " + (v.by || "?") + ": following robotd's grab steps"; return true; }
      return false;
    }
    if (v.t === "arm_trial") {
      if (!v.us_by_joint || v.name === "limp") return this.goLimp("armtrial: limp (STOP)", now);
      const prev = this.limp ? null : this.step;
      this.moveTo(v.us_by_joint, v.duration_ms, "armtrial step " + v.step + " " + (v.name || ""), now);
      this.prevStep = prev; this.step = v.step; this.say = v.say || "";
      return true;
    }
    if (v.t === "panel_note" && typeof v.msg === "string" && v.msg.startsWith("stop sent")) return this.goLimp(v.msg, now);
    // robotd grab macro (runctl.rs): {"t":"grab","state":"step","step":i,"of":n,"pose":name,"us":[by channel],"duration_ms","dry"}
    if (v.t === "grab") {
      const tag = "grab" + (v.dry ? " (dry)" : "");
      if (v.state === "step" && Array.isArray(v.us)) {
        const prev = this.limp ? null : this.step;
        this.moveTo(byJoint(m, v.us), v.duration_ms, tag + " step " + v.step + "/" + v.of + " " + (v.pose || ""), now);
        this.lastGrabAt = now; return this.setStep(v.pose, prev);
      }
      if (v.state === "started") { this.grabNote = tag + " started"; return true; }
      if (v.state === "done") { this.grabNote = tag + " done"; return true; }
      if (v.state === "failed") { this.grabNote = tag + " FAILED: " + (v.reason || "?"); return true; }
      return false;
    }
    // runner log "arm pose NAME [ch0, .., ch5] (grab step i/n, ramp D ms, ...)": also wake/stow poses that
    // have no grab event. Skipped right after a grab event (same move).
    if (v.t === "run_log" && typeof v.text === "string") {
      const mm = /^arm pose (.+?) \[(\d+(?:, \d+){5})\](.*)$/.exec(v.text);
      if (!mm || (/\(grab step/.test(mm[3]) && now - (this.lastGrabAt || -1e9) < 1500)) return false;
      const ramp = /ramp (\d+) ms/.exec(mm[3]), prev = this.limp ? null : this.step;
      this.moveTo(byJoint(m, mm[2].split(", ").map(Number)), ramp ? +ramp[1] : 0, "run: arm pose " + mm[1] + (ramp ? "" : " (ramp time not logged)"), now);
      return this.setStep(mm[1], prev);
    }
    if (v.t === "ack" && (v.cmd === "arm" || v.cmd === "servo") && v.result && v.result !== "Ok" && !this.limp)
      return this.goLimp("ESP32 refused the last " + v.cmd + " command (" + v.result + "): position unknown", now);
    if (v.t === "log" && typeof v.text === "string" && v.text.startsWith("grab step ")) {
      // fallback shape: "grab step <name> ...": pulses from the model's pose of that name
      const name = v.text.slice(10).split(/\s+/)[0], p = (m.poses || []).find(q => q.name === name);
      if (!p || now - (this.lastGrabAt || -1e9) < 1500) return false;
      const prev = this.limp ? null : this.step;
      this.moveTo(p.us, p.duration_ms, "grab step " + name + " (log)", now);
      return this.setStep(name, prev);
    }
    if (v.t === "log") {
      const r = parsePcaCheck(v.text);
      if (!r) return false;
      if (r.limp === true) return this.goLimp("ESP32 readback: /OE high (servos limp)", now);
      let ch = false;
      for (const [c, us] of Object.entries(r.ch)) {
        const j = jointForCh(m, +c);
        if (!j) continue;
        this.readback[j.name] = { us, at: now };
        // The check runs after the ramp ends: snap that joint to what the chip really holds.
        if (this.to && !this.limp) { this.to[j.name] = us; if (this.from) this.from[j.name] = us; ch = true; }
      }
      return ch || Object.keys(r.ch).length > 0;
    }
    const st = v.t === "telemetry" && v.data ? v.data.status : v.t === "status" && v.telemetry ? v.telemetry.status : null;
    if (st != null && !(st & SERVOS_ON) && !this.limp && now - this.lastCmd > 700)
      return this.goLimp("ESP32 reports servos off (STOP, watchdog or reset)", now);
    return false;
  }
}

const API = { grabPlan, speed, peakSpeed, ease, RAMP_PEAK, fk, clearance, segBoxDist, segSegDist, pointBoxDist, rampCheck, rampFlags, heldBottleLocal, hangMaxSwing, hangSwing, hangLocal, lerpPose, poseProblems, byJoint, byChannel, jointDeg, limits,
  chainJoints, gripperJoint, jawClosed, parsePcaCheck, LiveArm, rot, TICK_US, SERVOS_ON };
if (typeof module !== "undefined") module.exports = API; else window.ArmSim = API;
})();
