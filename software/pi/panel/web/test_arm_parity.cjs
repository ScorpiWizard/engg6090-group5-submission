"use strict";
// node --test: the Arm tab's FK (armsim.js) against armgeo.py's fk() on the REAL arm model.
// Fixtures: test_arm_model.json (copy of config/arm_model.json) + test_arm_parity.json (armgeo points per pose),
// both made by pi/panel/gen_arm_fixtures.py. Re-run it when config/arm_model.json changes.
const test = require("node:test");
const assert = require("node:assert");
const crypto = require("node:crypto");
const fs = require("node:fs");
const path = require("node:path");
const A = require("./armsim.js");
const M = JSON.parse(fs.readFileSync(path.join(__dirname, "test_arm_model.json"), "utf8"));
const E = JSON.parse(fs.readFileSync(path.join(__dirname, "test_arm_parity.json"), "utf8"));
const MAX_ERR_MM = 0.5;

test("parity: every pose, every joint point + tip + grip point within 0.5 mm of armgeo.py", () => {
  assert.strictEqual(E.poses.length, M.poses.length);
  assert.ok(E.poses.length > 0);
  let worst = 0, where = "";
  for (const e of E.poses) {
    const k = A.fk(M, e.us).points;
    assert.deepStrictEqual(Object.keys(k).sort(), Object.keys(e.points).sort(), e.name);
    for (const [n, want] of Object.entries(e.points)) {
      const got = k[n], d = Math.hypot(got[0] - want[0], got[1] - want[1], got[2] - want[2]);
      if (d > worst) { worst = d; where = e.name + "/" + n; }
      assert.ok(d < MAX_ERR_MM, e.name + " " + n + ": js " + got + " vs armgeo " + want + " (" + d.toFixed(3) + " mm)");
    }
    const deg = A.fk(M, e.us).deg;
    for (const [n, a] of Object.entries(e.angles)) assert.ok(Math.abs(deg[n] - a) < 0.01, e.name + " " + n + " angle");
  }
  console.log("# parity max error " + worst.toExponential(2) + " mm (" + where + ") over " + E.poses.length + " poses");
});

test("parity fixtures are from the current config/arm_model.json", t => {
  const real = path.join(__dirname, "..", "..", "..", "config", "arm_model.json");
  if (!fs.existsSync(real)) return t.skip("no config/arm_model.json next to the panel");
  const sha = crypto.createHash("sha1").update(fs.readFileSync(real)).digest("hex");
  assert.strictEqual(sha, E.model_sha1, "config/arm_model.json changed since the fixtures were made: run python3 pi/panel/gen_arm_fixtures.py");
});

// The robot as measured (team notes, 2026-11-25): directions the drawing must show, read from the model.
const pose = n => M.poses.find(p => p.name === n).us;
const pts = us => A.fk(M, us).points;
const zero = n => M.joints.find(j => j.name === n).zero_us;
const zeros = () => Object.fromEntries(M.joints.map(j => [j.name, j.zero_us]));
test("measured directions: zeros = straight up, ready (rest) never up; shoulder 400 = forward ~level, higher = back", () => {
  const r = pts(zeros());
  for (const n of ["shoulder", "elbow", "wrist"]) { assert.ok(Math.abs(r[n][1] - r.shoulder[1]) < 1e-6, n + " above the shoulder"); }
  assert.ok(r.tip[2] > 500 && Math.abs(r.tip[1] - r.shoulder[1]) < 30, "claw up (wrist_roll offset only): " + r.tip);
  // 2026-11-26: the arm never points straight up; ready = the team's balanced rest (upper arm back, claw down)
  const rr = pts(pose("ready"));
  assert.ok(rr.elbow[1] < rr.shoulder[1] - 20, "ready: upper arm leans back: " + rr.elbow);
  // 2026-11-27 (owner: the arm hit walls; ready retracted behind the nose = the owner's taught "bottle actuale rest postion" shape):
  // forearm upright, claw level forward, tip ~400 up. Still not straight up: upper arm back, claw not pointing up.
  assert.ok(rr.tip[2] <= rr.wrist_roll[2] + 20 && rr.tip[2] < r.tip[2] - 100, "ready: claw not up: " + rr.tip);
  assert.ok(Math.max(rr.tip[1], rr.grip_point[1]) < 215, "ready: claw behind the nose (y 215): " + rr.tip);
  // directions from the joint zeros (one joint moved at a time)
  const fwd = pts(Object.assign(zeros(), { shoulder: 400 }));
  const up = fwd.elbow[2] - fwd.shoulder[2], out = fwd.elbow[1] - fwd.shoulder[1];
  assert.ok(out > 95 && Math.abs(up) < 15, "shoulder 400: upper arm forward and about level, got +y " + out.toFixed(1) + " +z " + up.toFixed(1));
  const back = pts(Object.assign(zeros(), { shoulder: 1600 }));
  assert.ok(back.elbow[1] < back.shoulder[1] - 20, "shoulder 1600 leans back (-y)");
});
test("measured directions: elbow higher = folds forward; wrist lower = claw tips forward", () => {
  const z = zeros(), r = pts(z);
  assert.strictEqual(zero("elbow"), 2025);
  const e = pts(Object.assign({}, z, { elbow: 2300 }));
  assert.ok(e.wrist[1] > r.wrist[1] + 30, "elbow 2300 folds the forearm forward");
  const w = pts(Object.assign({}, z, { wrist: 1000 }));
  assert.ok(w.tip[1] > r.tip[1] + 30, "wrist 1000 tips the claw forward");
  const forearm = Math.hypot(...M.joints.find(j => j.name === "wrist").origin);
  for (const us of [z, pose("ready")]) {  // forearm length holds at any pose
    const k = pts(us);
    assert.ok(Math.abs(Math.hypot(...k.wrist.map((x, i) => x - k.elbow[i])) - forearm) < 1e-6);
  }
});
test("reach / grab / carry poses: claw in FRONT of the robot and above the floor", () => {
  for (const p of M.poses) {
    const k = pts(p.us);
    assert.ok(k.tip[2] > 0 && k.grip_point[2] > 0, p.name + " above the floor");
    if (p.name === "bottle_carry")
      assert.ok(k.grip_point[1] < 215, p.name + " carry: grip point behind the nose (2026-11-27: arm hit walls): " + k.grip_point);
    else if (/reach|lower|close|lift|carry|set_down|open|back_off/.test(p.name) && p.name.startsWith("bottle_"))
      assert.ok(k.grip_point[1] > 250, p.name + " grip point ahead (+y): " + k.grip_point);
  }
  const g = pts(pose(M.bottle.grab_pose)).grip_point;
  assert.ok(Math.abs(g[1] - M.bottle.xy[1]) < 25, "grip point at the bottle (y " + g[1].toFixed(1) + " vs " + M.bottle.xy[1] + ")");
});
test("channels: robotd lists are by channel (ch3 = wrist roll, ch4 = wrist pitch) and slider ranges = model limits", () => {
  const byCh = A.byChannel(M, pose("ready"));
  for (const j of M.joints) assert.strictEqual(byCh[j.ch], pose("ready")[j.name], j.name);
  assert.strictEqual(M.joints.find(j => j.ch === 3).name, "wrist_roll");
  assert.strictEqual(M.joints.find(j => j.ch === 4).name, "wrist");
  for (const j of M.joints) assert.deepStrictEqual(A.limits(M, j), [Math.max(400, j.min_us), Math.min(2700, j.max_us)], j.name);
});
