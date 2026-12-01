"use strict";
// node --test: Arm tab maths (armsim.js) on test_arm_model.json = a copy of the REAL config/arm_model.json
// (pi/panel/gen_arm_fixtures.py). Points are hand-computed from the model's numbers; parity with armgeo.py's
// fk() for every pose is in test_arm_parity.cjs.
const test = require("node:test");
const assert = require("node:assert");
const fs = require("node:fs");
const path = require("node:path");
const A = require("./armsim.js");
const M = JSON.parse(fs.readFileSync(path.join(__dirname, "test_arm_model.json"), "utf8"));
const near = (a, b, eps = 0.05) => assert.ok(Math.abs(a - b) <= eps, a + " !~ " + b);
const nearV = (a, b, eps) => { assert.strictEqual(a.length, 3); a.forEach((x, i) => near(x, b[i], eps)); };
const READY = { base: 2100, shoulder: 1350, elbow: 1930, wrist: 1500, wrist_roll: 850, gripper: 500 };
const P = (o) => Object.assign({}, READY, o);
const pose = n => M.poses.find(p => p.name === n);
const idx = n => M.poses.findIndex(p => p.name === n);
const DEG = Math.PI / 180, UPD = 11.111;
// model geometry (cad-file + fit 2026-11-25): waist at (9.5, 106.25, 39); shoulder +(-3.5, 1.5, 109.25); upper arm 103;
// forearm 123.4 (fit); cranked wrist: roll axis 27 mm behind the pitch axis, roll horn 55.7 along it; tip 117, grip 77.9 (fit).
// Fitted gains ride in "sign": |sign| = 11.111 / real us-per-deg (shoulder 10.1, elbow 7.28, wrist 8.79).
const SH = [6, 107.75, 148.25];
const J = Object.fromEntries(M.joints.map(x => [x.name, x]));
const ZERO = Object.fromEntries(M.joints.map(x => [x.name, x.zero_us]));
const Z = (o) => Object.assign({}, ZERO, o);
const usFor = (n, deg) => J[n].zero_us + deg * UPD / J[n].sign;  // pulse for a real joint angle
// READY's base 2100 is the old straight-ahead zero (live tests replay that logged pulse); the hand-computed FK and
// clearance points below assume the arm faces straight ahead, so they use the model's base zero instead.
const AHEAD = P({ base: ZERO.base });
const PA = (o) => Object.assign({}, AHEAD, o);

test("model = the fitted robot (zeros, signs + gains, channels)", () => {
  const j = J;
  assert.deepStrictEqual([j.shoulder.zero_us, j.elbow.zero_us, j.wrist.zero_us], [1332.5, 2025, 1485.1]);
  // direction: shoulder/wrist higher = back, elbow higher = forward; gain = 11.111 / |sign| us per real deg
  assert.deepStrictEqual([j.shoulder, j.elbow, j.wrist].map(x => Math.sign(x.sign)), [-1, 1, -1]);
  [10.1, 7.28, 8.79].forEach((g, i) => near(UPD / Math.abs([j.shoulder, j.elbow, j.wrist][i].sign), g, 0.01));
  assert.deepStrictEqual(M.joints.map(x => x.name + ":" + x.ch), ["base:0", "shoulder:1", "elbow:2", "wrist:4", "wrist_roll:3", "gripper:5"]);
  assert.deepStrictEqual(j.wrist.origin, [0, 0, 123.4]);
  assert.deepStrictEqual(M.grip_point.origin, [0, 0, 77.9]);
});
test("FK: zeros = arm straight up (deck 39 + 109.25 + 103 + 123.4, cranked wrist 27 back + 55.7 up)", () => {
  const k = A.fk(M, ZERO).points;
  nearV(k.base, [9.5, 106.25, 39]);
  nearV(k.shoulder, SH);
  nearV(k.elbow, [6, 107.75, 251.25]);
  nearV(k.wrist, [6, 107.75, 374.65]);
  nearV(k.wrist_roll, [6, 80.75, 430.35]);
  nearV(k.tip, [6, 80.75, 547.35]);
  nearV(k.grip_point, [6, 80.75, 508.25]);
  // the model's ready pose (1350/2040/1500, forearm upright in the fitted model): tip as armgeo's check says
  nearV(A.fk(M, pose("ready").us).points.tip, pose("ready").check.tip, 0.06);
});
test("FK: shoulder 400 = upper arm forward (+y), 92.3 deg from up (10.1 us/deg; owner: about level)", () => {
  const deg = (J.shoulder.zero_us - 400) / (UPD / Math.abs(J.shoulder.sign)), a = deg * DEG, k = A.fk(M, PA({ shoulder: 400 })).points;
  near(deg, 92.3, 0.05);
  near(A.fk(M, PA({ shoulder: 400 })).deg.shoulder, deg, 1e-9);
  nearV(k.elbow, [6, SH[1] + 103 * Math.sin(a), SH[2] + 103 * Math.cos(a)]);
  assert.ok(A.fk(M, PA({ shoulder: 1600 })).points.elbow[1] < SH[1] - 30, "higher = leans back");
});
test("FK: base +500 us = 45 deg to the left (+z right-hand)", () => {
  const a = A.fk(M, PA({ shoulder: 400 })).deg.shoulder * DEG, s = Math.SQRT1_2, k = A.fk(M, PA({ base: ZERO.base + 500, shoulder: 400 })).points;
  const sh = [9.5 + s * (-3.5) - s * 1.5, 106.25 + s * (-3.5) + s * 1.5, 148.25];
  nearV(k.shoulder, sh);
  nearV(k.elbow, [sh[0] - s * 103 * Math.sin(a), sh[1] + s * 103 * Math.sin(a), sh[2] + 103 * Math.cos(a)]);
});
test("FK: elbow +655 us (7.28 us/deg) = forearm folds 90 deg FORWARD (level, +y)", () => {
  const u = usFor("elbow", 90);
  near(u - J.elbow.zero_us, 655, 0.5);
  const k = A.fk(M, Z({ elbow: u })).points;
  nearV(k.wrist, [6, 107.75 + 123.4, 251.25]);
});
test("FK: wrist -791 us (8.79 us/deg) = claw tips 90 deg forward (cranked wrist: roll axis 27 below, 55.7 ahead)", () => {
  const u = usFor("wrist", 90);
  near(J.wrist.zero_us - u, 791, 0.5);
  const k = A.fk(M, Z({ wrist: u })).points;
  nearV(k.wrist_roll, [6, 107.75 + 55.7, 374.65 + 27]);
  nearV(k.tip, [6, 107.75 + 55.7 + 117, 374.65 + 27]);
});
test("FK: roll turns the jaws, not the tip (tip on the roll axis)", () => {
  const a = A.fk(M, pose("bottle_reach").us), b = A.fk(M, Object.assign({}, pose("bottle_reach").us, { wrist_roll: 1200 }));
  nearV(a.points.tip, b.points.tip, 1e-6);
  near(b.deg.wrist_roll, 350 / UPD, 1e-6);
});
test("segment vs box / segment vs segment distances (signed inside, like armgeo)", () => {
  near(A.segBoxDist([0, 0, 100], [0, 0, 200], [-10, -10, 0], [10, 10, 50]), 50, 1e-6);
  near(A.segBoxDist([-100, 0, 30], [100, 0, 30], [20, -5, 0], [40, 5, 10]), 20, 1e-6);
  near(A.segBoxDist([50, 50, 0], [50, -50, 0], [-10, -10, -10], [10, 10, 10]), 40, 1e-6);
  near(A.segBoxDist([20, -100, 20], [20, 100, 20], [-10, -10, -10], [10, 10, 10]), Math.sqrt(200), 1e-6);
  near(A.pointBoxDist([0, 0, 7], [-10, -10, -10], [10, 10, 10]), -3, 1e-9);  // inside: minus the depth
  near(A.segBoxDist([-50, 0, 0], [50, 0, 0], [-10, -10, -10], [10, 10, 10]), -10, 1e-6);  // straight through the centre
  near(A.segSegDist([0, 0, 0], [10, 0, 0], [5, 5, 3], [5, -5, 3]), 3, 1e-9);
  near(A.segSegDist([0, 0, 0], [10, 0, 0], [12, 0, 0], [20, 0, 0]), 2, 1e-9);
  near(A.segSegDist([0, 0, 0], [0, 0, 0], [3, 4, 0], [3, 4, 0]), 5, 1e-9);
});
test("clearance: ready is safe; check_body/check_floor false honoured; self pairs skip neighbours", () => {
  const c = A.clearance(M, AHEAD);
  assert.ok(c.safe, c.min + " " + c.worst);
  assert.ok(A.clearance(M, READY).safe, "the logged ready pulses (base 2100) are safe too");
  assert.ok(!c.items.some(q => q.links.includes("turret") && q.kind === "body"));
  // upper arm (x 6, y 107.75, z 148.25..251.25, r 24) vs battery hatch (x -58..58, y 10.3..61, z 45..133.2): straight above-front
  const q = c.items.find(p => p.label === "upper_arm vs battery hatch");
  near(q.d, Math.hypot(107.75 - 61, 148.25 - 133.2) - 24, 1e-4);
  // forearm vs claw: own pair clearance 0 (self_pair_clearance); neighbours never checked
  const s = c.items.find(p => p.label === "forearm vs claw");
  near(s.margin, s.d, 1e-9);
  assert.ok(!c.items.some(p => p.label === "upper_arm vs forearm" || p.label === "forearm vs wrist" || p.label === "wrist vs claw"));
});
// The real model keeps the shoulder within ~27 deg of upright (min_us 1050 since 2026-11-25): a copy with the old
// shoulder range still lets these tests fold the arm to the floor.
const MW = JSON.parse(JSON.stringify(M));
MW.joints.find(j => j.name === "shoulder").min_us = 400;
const M0 = M;
test("clearance: forearm folded straight down from a forward shoulder hits the floor; pulse limits are worst (-999)", () => {
  assert.strictEqual(A.clearance(M0, P({ shoulder: 400 })).worst, "shoulder 400 us outside 1050..1600");
  const M = MW;
  const us = P({ shoulder: 400, elbow: 2930 }), k = A.fk(M, us).points, c = A.clearance(M, us);
  const el = M.joints.find(j => j.name === "elbow");
  assert.strictEqual(c.worst, "elbow 2930 us outside " + el.min_us + ".." + el.max_us);
  assert.strictEqual(c.min, -999); assert.strictEqual(c.safe, false);
  // claw: 28 round at the roll servo, floor_tip_radius_mm (8) at the finger tips (armgeo.py check, same rule)
  const claw = M.links.find(l => l.name === "claw");
  near(c.items.find(p => p.label === "claw vs floor").d, Math.min(k.wrist_roll[2] - 28, k.tip[2] - claw.floor_tip_radius_mm), 1e-6);
  assert.ok(k.tip[2] < 0, "tip below the floor");
  assert.ok(c.perLink.claw < 0);
});
test("held bottle rides in the jaws (grab_pose frame); standing bottle only warns", () => {
  const lift = pose("bottle_lift"), grab = pose(M.bottle.grab_pose);
  const g = A.clearance(M, grab.us, { pose: Object.assign({}, grab, { held: true }) });
  const [bx, by] = M.bottle.xy, br = M.bottle.radius_mm, s = +M.bottle.stand_mm || 0;   // on the stand (raised pick)
  nearV(g.heldAxis[0], [bx, by, s + br], 1e-6); nearV(g.heldAxis[1], [bx, by, s + M.bottle.height_mm - br], 1e-6);
  const c = A.clearance(M, lift.us, { pose: lift });
  assert.ok(c.heldAxis[0][2] > br + M.plan.lift_mm - 1, "lifted about plan.lift_mm (40 mm)");
  assert.ok(c.items.some(p => p.label === "held bottle vs floor"));
  assert.ok(!A.clearance(M, lift.us, { pose: lift, heldFloor: false }).items.some(p => p.label === "held bottle vs floor"));
  assert.strictEqual(A.clearance(M, lift.us).heldAxis, null);  // no pose flags: no bottle
  assert.deepStrictEqual(A.rampFlags(grab, lift), { pose: Object.assign({}, lift, { held: true }), heldFloor: false });
});
test("floor set-down: hang = bottle plumb under the grip point; touch skips its floor check; open guards the set-down bottle", () => {
  const tip = pose("bottle_floor_tip"), touch = pose("bottle_floor_touch"), open = pose("bottle_floor_open");
  assert.ok(tip.hang && tip.held && touch.touch && open.standing_xy, "flags written by armplan.py");
  const c = A.clearance(M, tip.us, { pose: tip }), [p, q] = c.heldAxis, g = A.fk(M, tip.us).points.grip_point;
  near(p[0], q[0], 1e-6); near(p[1], q[1], 1e-6); near(p[0], g[0], 1e-6); near(p[1], g[1], 1e-6);   // plumb, through the grip
  assert.ok(p[2] < g[2] && q[2] > g[2]);
  const rigid = A.clearance(M, tip.us, { pose: Object.assign({}, tip, { hang: false }) }).heldAxis;
  assert.ok(Math.abs(rigid[0][1] - rigid[1][1]) > 10, "rigid bottle tips with the claw");
  // swung past the palm (armgeo.hang_max_swing_deg: CAD palm ~23 mm behind the bottle -> ~16 deg): unsafe
  near(A.hangMaxSwing(M), 16.2, 0.5);
  const far = Object.assign({}, tip.us, { wrist: tip.us.wrist - 250 });
  const cf = A.clearance(M, far, { pose: tip });
  assert.ok(!cf.safe && /swings \d+ deg in the jaws/.test(cf.worst), cf.worst);
  const ct = A.clearance(M, touch.us, { pose: touch });
  assert.ok(!ct.items.some(i => i.label === "held bottle vs floor") && ct.safe, ct.worst);
  assert.ok(A.clearance(M, open.us, { pose: open }).items.some(i => / vs the set-down bottle$/.test(i.label)));
});
test("ramps: straight pulse line (lerpPose takes the path fraction), limp joints jump (firmware arm.rs); ramp check = end pose + ramp", () => {
  const a = { base: 2000, shoulder: 0 }, b = { base: 2200, shoulder: 1800 };
  assert.deepStrictEqual(A.lerpPose(a, b, 0.5), { base: 2100, shoulder: 1800 });
  assert.deepStrictEqual(A.lerpPose(a, { base: 0, shoulder: 1800 }, 0.5), { base: 0, shoulder: 1800 });
  assert.deepStrictEqual(A.lerpPose(null, b, 0), b);
  const ps = M.poses;
  assert.strictEqual(A.rampCheck(M, null, ps[0]).safe, true);
  // same verdict as armgeo.py's check (poses it marks UNSAFE, e.g. shoulder below min_us, are unsafe here too)
  for (let i = 1; i < ps.length; i++) assert.strictEqual(A.rampCheck(M, ps[i - 1], ps[i]).safe, !(ps[i].check && ps[i].check.safe === false), ps[i].name);
  const low = A.rampCheck(MW, ps[0], { name: "too_low", us: P({ shoulder: 400, elbow: 2600 }), duration_ms: 3000 });
  assert.strictEqual(low.safe, false); assert.match(low.worst, /vs floor/);
  assert.deepStrictEqual(A.poseProblems(M, P({ base: 2800 })), ["base 2800 us outside 1900..2300"]);
});
test("channel map: robotd arm list is by channel (wrist pitch = ch4, roll = ch3)", () => {
  const j = A.byJoint(M, [2100, 1350, 1930, 850, 1500, 500]);
  assert.strictEqual(j.wrist, 1500); assert.strictEqual(j.wrist_roll, 850);
  const u = pose("bottle_reach").us;
  assert.deepStrictEqual(A.byChannel(M, u), [u.base, u.shoulder, u.elbow, u.wrist_roll, u.wrist, u.gripper]);
});
test("jaws: 500 open, 1250 closed, unknown when limp", () => {
  assert.strictEqual(A.jawClosed(M, { gripper: 500 }), 0);
  assert.strictEqual(A.jawClosed(M, { gripper: 1250 }), 1);
  assert.strictEqual(A.jawClosed(M, { gripper: 0 }), null);
});
test("PCA9685 readback line: 120-byte cut keeps only complete channels", () => {
  const full = "pca9685 check: mode1 Some(20) prescale Some(121) (want 121) /OE low (on) write errors 0 | ch0 Some(430) want 430 | ch1 Some(307) want 307 | ch2 Some(395) want 395";
  const cut = full.slice(0, 120);
  const r = A.parsePcaCheck(cut);
  assert.strictEqual(r.limp, false);
  assert.deepStrictEqual(r.ch, { 0: Math.round(430 * 19988 / 4096) });
  const short = "pca9685 check: mode1 Some(20) prescale Some(121) (want 121) /OE high (limp) write errors 0 | ch5 None want 102";
  assert.deepStrictEqual(A.parsePcaCheck(short), { limp: true, ch: {} });
  assert.strictEqual(A.parsePcaCheck("tof: ok"), null);
});
test("live: armtrial steps ramp; first move from limp jumps; STOP -> limp", () => {
  const L = new A.LiveArm(M);
  assert.strictEqual(L.pose(0).limp, true);
  L.apply({ t: "arm_trial", step: 0, name: "ready", us_by_joint: READY, duration_ms: 3000 }, 1000);
  let p = L.pose(1000);
  assert.strictEqual(p.limp, false); assert.strictEqual(p.us.shoulder, 1350);  // jumped (servos had no position)
  L.apply({ t: "arm_trial", step: 7, name: "dry_reach", us_by_joint: pose("dry_reach").us, duration_ms: 1600 }, 10000);
  p = L.pose(10800);
  const R2 = pose("dry_reach").us;
  assert.strictEqual(p.moving, true); assert.strictEqual(p.us.elbow, (1930 + R2.elbow) / 2); assert.strictEqual(p.step, 7);
  assert.strictEqual(L.pose(11600).us.wrist, R2.wrist);
  L.apply({ t: "panel_cmd", by: "ab12cd", cmd: { t: "stop" }, reply: {} }, 14000);
  p = L.pose(14000);
  assert.strictEqual(p.limp, true); assert.match(p.why, /STOP/); assert.strictEqual(p.lastKnown.elbow, R2.elbow);
});
test("live: panel arm/servo commands by channel; refused ones ignored; grab request noted", () => {
  const L = new A.LiveArm(M);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "arm", us: [2100, 1350, 1930, 850, 1500, 500], duration_ms: 0 }, reply: { t: "queued" } }, 0);
  assert.deepStrictEqual(L.pose(0).us, READY);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "arm", us: [2300, 1350, 1930, 850, 1500, 500], duration_ms: 1000 }, reply: { t: "error", msg: "view only" } }, 10);
  assert.strictEqual(L.pose(2000).us.base, 2100);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "servo", ch: 4, us: 2000 }, reply: { t: "queued" } }, 3000);
  assert.strictEqual(L.pose(3000).us.wrist, 2000); assert.strictEqual(L.pose(3000).us.wrist_roll, 850);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "servo", ch: 3, us: 1000 }, reply: { t: "queued" } }, 3050);
  assert.strictEqual(L.pose(3050).us.wrist_roll, 1000); assert.strictEqual(L.pose(3050).us.wrist, 2000);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "servo", ch: 1, us: 0 }, reply: { t: "queued" } }, 3100);
  assert.deepStrictEqual(L.pose(3100).unknown, ["shoulder"]);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "grab" }, reply: { t: "queued" } }, 3200);
  assert.strictEqual(L.pose(3200).us.wrist, 2000);  // a grab request alone moves nothing: robotd's grab steps do
  assert.match(L.pose(3200).source, /grab requested/);
});
test("live: servos-off telemetry -> limp, but not right after a command; readback snaps ch0", () => {
  const L = new A.LiveArm(M);
  L.apply({ t: "arm_trial", step: 0, name: "ready", us_by_joint: READY, duration_ms: 0 }, 1000);
  assert.strictEqual(L.apply({ t: "telemetry", data: { status: 0 } }, 1300), false);  // ESP32 not yet enabled
  L.apply({ t: "log", text: "pca9685 check: mode1 Some(20) prescale Some(121) (want 121) /OE low (on) write errors 0 | ch0 Some(431) want 430 | ch1 Some(3" }, 1400);
  assert.strictEqual(L.pose(1400).us.base, Math.round(431 * 19988 / 4096));
  assert.ok(L.readback.base);
  assert.strictEqual(L.apply({ t: "telemetry", data: { status: 8 } }, 2500), false);
  assert.strictEqual(L.apply({ t: "status", telemetry: { status: 1 } }, 2600), true);
  assert.strictEqual(L.pose(2600).limp, true);
  L.apply({ t: "arm_trial", step: 0, name: "ready", us_by_joint: READY, duration_ms: 0 }, 3000);
  L.apply({ t: "arm_trial", step: null, name: "limp", us_by_joint: null, duration_ms: 0 }, 3100);
  assert.strictEqual(L.pose(3100).limp, true);
  L.apply({ t: "arm_trial", step: 0, name: "ready", us_by_joint: READY, duration_ms: 0 }, 4000);
  L.apply({ t: "panel_note", msg: "stop sent: driver's page closed" }, 4100);
  assert.strictEqual(L.pose(4100).limp, true);
  L.apply({ t: "arm_trial", step: 0, name: "ready", us_by_joint: READY, duration_ms: 0 }, 5000);
  assert.strictEqual(L.apply({ t: "ack", cmd: "arm", seq: 3, result: "Ok" }, 5100), false);
  assert.strictEqual(L.apply({ t: "ack", cmd: "arm", seq: 4, result: "Refused" }, 5200), true);
  assert.match(L.pose(5200).why, /refused/);
});
test("grab preview: robot.toml sequences resolved in the model, else all poses", () => {
  const ok = A.grabPlan(M, { grab_sequence: ["bottle_reach", "bottle_close", "bottle_lift"], release_sequence: ["bottle_open"] });
  assert.deepStrictEqual(ok.poses.map(p => p.part + ":" + p.name), ["grab:bottle_reach", "grab:bottle_close", "grab:bottle_lift", "release:bottle_open"]);
  assert.deepStrictEqual(ok.missing, []);
  assert.strictEqual(M.poses[2].part, undefined);  // copies, the model is untouched
  const bad = A.grabPlan(M, { grab_sequence: ["open", "bottle_reach"], release_sequence: ["release"] });
  assert.deepStrictEqual(bad.missing, ["open", "release"]);
  assert.strictEqual(bad.poses.length, M.poses.length); assert.match(bad.note, /open, release/);
  assert.strictEqual(A.grabPlan(M, null).poses.length, M.poses.length);
  assert.strictEqual(A.grabPlan(M, { grab_sequence: [] }).poses.length, M.poses.length);
});
test("ramp speed: real degrees (fitted gain in sign), faster than max_deg_per_s (model 60) is unsafe, like armgeo", () => {
  const sp = A.speed(M, READY, P({ shoulder: 1350 + 30 * UPD / Math.abs(J.shoulder.sign) }), 1000);  // ~303 us at 10.1 us/deg = 30 deg in 1 s
  near(sp.rate, 30, 0.01); assert.strictEqual(sp.joint, "shoulder");
  near(A.speed(M, READY, P({ elbow: 1930 + 30 * UPD / J.elbow.sign }), 1000).rate, 30, 1e-9);  // ~218 us at 7.28 us/deg
  const rest = pose("ready").us;  // only the wrist moves: 500 us / 8.79 = 57 deg in 0.5 s
  const fast = A.rampCheck(M, pose("ready"), { name: "tip", us: Object.assign({}, rest, { wrist: rest.wrist + 500 }), duration_ms: 500 });
  assert.strictEqual(fast.safe, false); assert.match(fast.worst, /too fast: wrist peaks at 171 deg\/s \(max 60\)/);  // 114 average x 1.5
  // the model's own timing, grab order rest -> rise -> reach
  assert.strictEqual(A.rampCheck(M, pose("dry_ready"), pose("dry_rise")).safe, true);
  assert.strictEqual(A.rampCheck(M, pose("dry_rise"), pose("dry_reach")).safe, true);
});
test("eased ramp: smoothstep like the firmware (ends exact, monotonic, symmetric), checks use the 1.5 x peak", () => {
  assert.strictEqual(A.RAMP_PEAK, 1.5);
  assert.strictEqual(A.ease(0), 0); assert.strictEqual(A.ease(1), 1); assert.strictEqual(A.ease(0.5), 0.5);
  assert.strictEqual(A.ease(-1), 0); assert.strictEqual(A.ease(2), 1);
  let prev = 0;
  for (let i = 1; i <= 100; i++) {
    const f = A.ease(i / 100);
    assert.ok(f >= prev, "monotonic at " + i); prev = f;
    near(f + A.ease(1 - i / 100), 1, 1e-12);  // point-symmetric about the middle
  }
  near((A.ease(0.501) - A.ease(0.499)) / 0.002, 1.5, 1e-4);  // peak slope 1.5 at the middle, ~0 at the ends
  assert.ok(A.ease(0.01) < 0.001);
  // peakSpeed = speed x 1.5; a move at 45 deg/s average (peak 67.5) is too fast for max 60, 39 (58.5) is fine
  const rest = pose("ready").us, deg = 45 * UPD / Math.abs(J.wrist.sign);
  const avg = A.speed(M, rest, Object.assign({}, rest, { wrist: rest.wrist + deg }), 1000), pk = A.peakSpeed(M, rest, Object.assign({}, rest, { wrist: rest.wrist + deg }), 1000);
  near(avg.rate, 45, 1e-9); near(pk.rate, 67.5, 1e-9); assert.strictEqual(pk.joint, "wrist");
  const go = (d) => A.rampCheck(M, pose("ready"), { name: "t", us: Object.assign({}, rest, { wrist: rest.wrist + d * UPD / Math.abs(J.wrist.sign) }), duration_ms: 1000 });
  assert.match(go(45).worst, /too fast: wrist peaks at 6[78] deg\/s/);
  assert.ok(!/too fast/.test(go(39).worst));
  // the live arm follows the eased timing: a quarter of the time = 15.6 % of the way
  const L = new A.LiveArm(M);
  L.moveTo(rest, 0, "t", 0);
  L.moveTo(Object.assign({}, rest, { wrist: rest.wrist + 400 }), 1000, "t", 0);
  near(L.pose(250).us.wrist, rest.wrist + 400 * 0.15625, 1e-9);
  near(L.pose(500).us.wrist, rest.wrist + 200, 1e-9);
  assert.strictEqual(L.pose(1000).us.wrist, rest.wrist + 400);
});
test("live: robotd grab steps (dry) are followed, pose name gives the step and held flags", () => {
  const L = new A.LiveArm(M);
  L.apply({ t: "panel_cmd", by: "x", cmd: { t: "grab", dry: true }, reply: { t: "queued" } }, 0);
  assert.strictEqual(L.pose(0).limp, true);  // nothing moved yet
  L.apply({ t: "grab", state: "started", dry: true }, 10);
  L.apply({ t: "grab", state: "step", step: 1, of: 3, pose: "dry_reach", us: [2100, 1360, 2490, 850, 634, 500], duration_ms: 1600, dry: true }, 100);
  let p = L.pose(100);
  assert.strictEqual(p.us.wrist, 634); assert.strictEqual(p.us.wrist_roll, 850); assert.strictEqual(p.step, idx("dry_reach"));
  assert.match(p.source, /grab \(dry\) step 1\/3 dry_reach/);
  L.apply({ t: "grab", state: "step", step: 2, of: 3, pose: "dry_close", us: [2100, 1225, 2547, 850, 635, 1280], duration_ms: 2000, dry: true }, 3000);
  // the runner's own log line for the same move is skipped (no double ramp)
  assert.strictEqual(L.apply({ t: "run_log", level: "info", text: "arm pose dry_close [2100, 1225, 2547, 850, 635, 1280] (grab step 2/3, ramp 2000 ms, wait 300 ms, DRY)" }, 3010), false);
  p = L.pose(4000);
  assert.strictEqual(p.us.gripper, 890); assert.strictEqual(p.prevStep, idx("dry_reach")); assert.strictEqual(p.step, idx("dry_close"));
  L.apply({ t: "grab", state: "done", dry: true }, 6000);
  assert.match(L.pose(6000).source, /grab \(dry\) done/);
});
test("live: runner 'arm pose' log lines (wake / stow, no grab event) and the 'grab step <name>' fallback", () => {
  const L = new A.LiveArm(M);
  L.apply({ t: "run_log", level: "info", text: "arm pose wake gripper [0, 0, 0, 0, 0, 500]" }, 0);
  assert.deepStrictEqual(L.pose(0).unknown, ["base", "shoulder", "elbow", "wrist", "wrist_roll"]);
  L.apply({ t: "run_log", level: "info", text: "arm pose bottle_lift [2100, 1320, 2547, 850, 709, 1280] (grab step 6/6, ramp 3000 ms, wait 300 ms)" }, 100);
  assert.strictEqual(L.pose(100).step, idx("bottle_lift")); assert.strictEqual(L.pose(1600).us.wrist, 709);
  const K = new A.LiveArm(M);
  K.apply({ t: "log", level: "info", text: "grab step dry_reach starting" }, 0);
  assert.strictEqual(K.pose(0).us.elbow, pose("dry_reach").us.elbow); assert.strictEqual(K.pose(0).step, idx("dry_reach"));
  assert.strictEqual(K.apply({ t: "log", text: "grab step nosuchpose" }, 10), false);
});
test("armsim.js never sends commands; arm.js sends only teach_* (Teach mode) and /arm_teach posts", () => {
  const sim = fs.readFileSync(path.join(__dirname, "armsim.js"), "utf8");
  assert.doesNotMatch(sim, /G5\.api|\bapi\(|["'\x60]\/api|\/api\/|method:\s*["']POST/, "armsim.js");
  const s = fs.readFileSync(path.join(__dirname, "arm.js"), "utf8");
  // one G5.api call site (sendCmd), fed only by ArmTeach.planJoint / planPose (teach_joint / teach_pose)
  assert.strictEqual((s.match(/G5\.api\(/g) || []).length, 1, "arm.js: G5.api call sites");
  assert.match(s, /async function sendCmd\(cmd, quiet\) \{\n\s*const j = await G5\.api\(cmd, quiet\);/);
  for (const m of s.matchAll(/sendCmd\(([^,)]+)/g)) assert.match(m[1], /^(p|r)\.cmd$|^cmd$/, "sendCmd argument " + m[1]);
  // no robotd command literals and no raw /api path
  assert.doesNotMatch(s, /\bt:\s*["'](arm|servo|grab|motors|drive|leg)["']/, "arm.js: robotd command literal");
  assert.doesNotMatch(s, /["'\x60]\/api/, "arm.js: /api path");
  // the only POSTs are the saved-positions endpoints
  const posts = [...s.matchAll(/postJson\(["'\x60]([^"'\x60]+)/g)].map(m => m[1]);
  assert.ok(posts.length >= 2);
  for (const p of posts) assert.ok(p === "/arm_teach" || p === "/arm_teach/delete", "POST " + p);
  assert.strictEqual((s.match(/method:\s*["']POST/g) || []).length, 1, "arm.js: one POST helper (postJson)");
});
