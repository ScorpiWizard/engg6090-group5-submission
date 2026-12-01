"use strict";
// node --test: Arm tab Teach mode logic (armteach.js) on test_arm_model.json (a copy of the real arm model).
const test = require("node:test");
const assert = require("node:assert");
const fs = require("node:fs");
const path = require("node:path");
const T = require("./armteach.js");
const M = JSON.parse(fs.readFileSync(path.join(__dirname, "test_arm_model.json"), "utf8"));
const ON6 = ["on", "on", "on", "on", "on", "on"];
// ready by channel: base 2100, shoulder 1350, elbow 1930, wrist_roll(ch3) 850, wrist(ch4) 1500, gripper 500
const READY = [2100, 1350, 1930, 850, 1500, 500];
const st = (state, us, extra) => Object.assign({ t: "arm_state", state, us, last_us: us.map(x => x || null), moving_until: null, why: "", ts: 100 }, extra || {});
const tr = (state, us, extra) => T.track(null, st(state, us, extra), 0);
const maxRate = (from, to, ms) => Math.max(...from.map((a, i) => a && to[i] ? Math.abs(to[i] - a) : 0)) / T.usPerDeg(M) / (ms / 1000);

test("rows: base, shoulder, elbow, wrist pitch, wrist roll, gripper with model limits", () => {
  const r = T.rows(M);
  assert.deepStrictEqual(r.map(x => x.name), ["base", "shoulder", "elbow", "wrist", "wrist_roll", "gripper"]);
  assert.deepStrictEqual(r.map(x => x.ch), [0, 1, 2, 4, 3, 5]);
  assert.deepStrictEqual(r.map(x => x.label), ["Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper"]);
  const sh = r[1];
  assert.deepStrictEqual([sh.lo, sh.hi], [1050, 1600]);
  const g = M.joints.find(j => j.name === "gripper");  // limits follow config/arm_model.json (re-tuned often)
  assert.deepStrictEqual([r[5].lo, r[5].hi], [g.min_us, g.max_us]);
});

test("speed rule: 30 deg/s = 333.3 us/s, at least 200 ms, at most 65535 ms", () => {
  assert.ok(Math.abs(T.usPerS(M) - 333.33) < 0.01);
  assert.strictEqual(T.minDuration(M, READY, READY), 200);
  const to = READY.slice(); to[1] = 1050;  // shoulder 300 us = 27 deg -> 0.9 s
  const ms = T.minDuration(M, READY, to);
  assert.strictEqual(ms, 901);
  assert.ok(maxRate(READY, to, ms) <= 30 + 1e-9);
  assert.strictEqual(T.minDuration(M, [400, 0, 0, 0, 0, 0], [2700, 0, 0, 0, 0, 0]), 6901);
  assert.strictEqual(T.minDuration({ us_per_deg: 0.01 }, [400, 0, 0, 0, 0, 0], [2700, 0, 0, 0, 0, 0]), 65535);
  // a channel limp at either end does not count (it jumps / stays limp)
  assert.strictEqual(T.minDuration(M, [0, 1350, 0, 0, 0, 0], [2300, 1350, 0, 0, 0, 0]), 200);
});

test("ramp estimate: eased (smoothstep, like the firmware) from the estimated position to the new target over moving_until - ts", () => {
  const a = T.track(null, st(ON6, READY), 0);
  assert.strictEqual(T.estimate(a, 1, 0), 1350);
  const us2 = READY.slice(); us2[1] = 1050;
  const b = T.track(a, st(ON6, us2, { ts: 200, moving_until: 201 }), 1000);  // 1 s ramp from t=1000 ms
  assert.strictEqual(T.estimate(b, 1, 1000), 1350);
  assert.strictEqual(T.estimate(b, 1, 1500), 1200);
  assert.strictEqual(T.estimate(b, 1, 3000), 1050);
  assert.strictEqual(T.estimate(b, 0, 1500), 2100);  // unchanged channel holds
  assert.ok(T.moving(b, 1500) && !T.moving(b, 2500));
  // a later arm_state with the same targets keeps the running ramp
  const c = T.track(b, st(ON6, us2, { ts: 200.5, moving_until: 201, why: "telemetry" }), 1500);
  assert.strictEqual(T.estimate(c, 1, 1750), 1350 - 300 * 0.84375);  // 3/4 of the time = smoothstep(0.75) of the way
  assert.strictEqual(T.estimate(b, 1, 1250), 1350 - 300 * 0.15625);  // 1/4 of the time: slow start
  // interrupted mid-ramp: the new ramp starts where the old one was
  const us3 = READY.slice(); us3[1] = 1350;
  const d = T.track(b, st(ON6, us3, { ts: 300, moving_until: 300.5 }), 1500);
  assert.strictEqual(T.estimate(d, 1, 1500), 1200);
  // limp channels are 0; waking jumps (no ramp)
  const e = T.track(null, st(["limp", "on", "on", "on", "on", "on"], [0, 1350, 1930, 850, 1500, 500]), 0);
  assert.strictEqual(T.estimate(e, 0, 0), 0);
  const f = T.track(e, st(ON6, READY, { ts: 1, moving_until: 2 }), 10);
  assert.strictEqual(T.estimate(f, 0, 10), 2100);
});

test("teach_joint: never a pulse for a limp joint without wake", () => {
  const t = tr(["limp", "on", "on", "on", "on", "on"], [0, 1350, 1930, 850, 1500, 500]);
  for (const us of [1900, 2100, 2300]) {
    const r = T.planJoint(M, t, "base", us);
    assert.ok(r.error && !r.cmd, "refused without wake");
    assert.match(r.error, /Base is limp: press Wake \(it jumps to \d+ at full speed\)/);
  }
  const w = T.planJoint(M, t, "base", 2100, { wake: true });
  assert.deepStrictEqual(w.cmd, { t: "teach_joint", ch: 0, us: 2100, wake: true });
  // every planned teach_joint for a limp channel carries wake: true
  for (const name of ["base", "shoulder", "elbow", "wrist", "wrist_roll", "gripper"]) {
    const allLimp = tr(["limp", "limp", "limp", "limp", "limp", "limp"], [0, 0, 0, 0, 0, 0]);
    const row = T.rowByName(M, name);
    for (const wake of [false, true, undefined]) {
      const r = T.planJoint(M, allLimp, name, row.lo, { wake });
      if (r.cmd && r.cmd.us) assert.strictEqual(r.cmd.wake, true, name);
      if (!wake) assert.ok(r.error, name + " refused");
    }
  }
});

test("teach_joint: powered move at <= 30 deg/s, limp and range checks, unknown refused", () => {
  const t = tr(ON6, READY);
  const r = T.planJoint(M, t, "shoulder", 1050, { nowMs: 0 });
  assert.deepStrictEqual(r.cmd, { t: "teach_joint", ch: 1, us: 1050, duration_ms: 901 });
  const to = READY.slice(); to[1] = 1050;
  assert.ok(maxRate(READY, to, r.cmd.duration_ms) <= 30 + 1e-9);
  assert.strictEqual(T.planJoint(M, t, "wrist", 1510, { nowMs: 0 }).cmd.duration_ms, 200);
  assert.strictEqual(T.planJoint(M, t, "wrist", 1510).cmd.ch, 4);
  assert.deepStrictEqual(T.planJoint(M, t, "elbow", 0).cmd, { t: "teach_joint", ch: 2, us: 0 });
  assert.match(T.planJoint(M, t, "shoulder", 1000).error, /outside 1050\.\.1600/);
  const g = M.joints.find(j => j.name === "gripper");
  assert.strictEqual(T.planJoint(M, t, "gripper", g.max_us + 100).error, "Gripper: " + (g.max_us + 100) + " us is outside " + g.min_us + ".." + g.max_us);
  const u = tr(["unknown", "on", "on", "on", "on", "on"], READY, { why: "robotd reconnected" });
  assert.match(T.planJoint(M, u, "shoulder", 1300).error, /arm state unknown \(robotd reconnected\): press STOP/);
  assert.match(T.planJoint(M, u, "shoulder", 0).error, /unknown/);
  assert.match(T.planJoint(M, null, "shoulder", 1300).error, /unknown/);
});

test("teach_pose (Go to): all six on, limits, duration by the speed rule", () => {
  const t = tr(ON6, READY);
  const target = [2100, 1050, 2650, 850, 1250, 500];
  const r = T.planPose(M, t, target, 0);
  assert.strictEqual(r.cmd.t, "teach_pose");
  assert.deepStrictEqual(r.cmd.us, target);
  assert.ok(maxRate(READY, target, r.ms) <= 30 + 1e-9);
  assert.strictEqual(r.ms, Math.ceil(720 / T.usPerS(M) * 1000));  // elbow 1930 -> 2650 is the longest
  const l = tr(["on", "on", "limp", "on", "limp", "on"], [2100, 1350, 0, 850, 0, 500]);
  assert.match(T.planPose(M, l, target, 0).error, /wake Elbow, Wrist pitch first/);
  assert.strictEqual(T.goToReason(M, t), "");
  assert.match(T.planPose(M, t, [2100, 900, 1930, 850, 1500, 500], 0).error, /Shoulder: 900/);
  assert.match(T.planPose(M, t, [2100, 1350, 1930, 850, 0, 500], 0).error, /Wrist pitch: 0/);
});

test("save reason: needs all six ON and a good name", () => {
  assert.strictEqual(T.saveReason(M, tr(ON6, READY), "reach"), "");
  assert.strictEqual(T.saveReason(M, tr(ON6, READY)), "");
  assert.match(T.saveReason(M, tr(["on", "limp", "on", "on", "on", "limp"], [2100, 0, 1930, 850, 1500, 0]), "x"), /wake all six joints first: Shoulder, Gripper limp/);
  assert.match(T.saveReason(M, null, "x"), /unknown/);
  assert.match(T.saveReason(M, tr(ON6, READY), ""), /type a name/);
  assert.match(T.saveReason(M, tr(ON6, READY), "bad<name>"), /name:/);
  assert.match(T.saveReason(M, tr(ON6, READY), "x".repeat(41)), /name:/);
  for (const n of T.QUICK_NAMES) assert.ok(T.NAME_RE.test(n), n);
});

test("gripper: small nudge steps (+-10/+-25), keys capped at 25, warning above 1200 us", () => {
  assert.deepStrictEqual(T.nudgeSteps("gripper"), [-25, -10, 10, 25]);
  assert.deepStrictEqual(T.nudgeSteps("shoulder"), [-50, -10, 10, 50]);
  assert.strictEqual(T.stepFor("gripper", 50), 25); assert.strictEqual(T.stepFor("gripper", -50), -25);
  assert.strictEqual(T.stepFor("gripper", 10), 10); assert.strictEqual(T.stepFor("elbow", -50), -50);
  assert.strictEqual(T.gripWarn("gripper", 1200), ""); assert.match(T.gripWarn("gripper", 1210), /stall/);
  assert.strictEqual(T.gripWarn("elbow", 2500), "");
});
test("nudge clamps at the model limits", () => {
  const sh = T.rowByName(M, "shoulder");
  assert.strictEqual(T.nudge(1350, 10, sh.lo, sh.hi), 1360);
  assert.strictEqual(T.nudge(1350, -50, sh.lo, sh.hi), 1300);
  assert.strictEqual(T.nudge(1590, 50, sh.lo, sh.hi), 1600);
  assert.strictEqual(T.nudge(1060, -50, sh.lo, sh.hi), 1050);
  const g = T.rowByName(M, "gripper");
  assert.strictEqual(g.hi, 1250);  // owner: never past 1250
  assert.strictEqual(T.nudge(1230, 50, g.lo, g.hi), 1250);
});

test("wake value: last_us, else ready pose, else zero/open; clamped", () => {
  const t = T.track(null, st(["limp", "limp", "limp", "limp", "limp", "limp"], [0, 0, 0, 0, 0, 0], { last_us: [2000, 1100, null, null, null, null] }), 0);
  assert.strictEqual(T.wakeDefault(M, "base", t), 2000);
  assert.strictEqual(T.wakeDefault(M, "shoulder", t), 1100);
  assert.strictEqual(T.wakeDefault(M, "elbow", t), M.poses.find(p => p.name === "ready").us.elbow);  // ready pose (the owner's balanced rest)
  assert.strictEqual(T.wakeDefault(M, "elbow", t), 2050); // ready retracted 2026-11-27 (was 2700)
  assert.strictEqual(T.wakeDefault(M, "gripper", null), 775);  // ready pose (rest grip 775)
  const noPoses = Object.assign({}, M, { poses: [] });
  assert.strictEqual(T.wakeDefault(noPoses, "gripper", null), 500);  // no poses: zero/open
  assert.strictEqual(T.wakeDefault(noPoses, "wrist", null), 1485);  // zero_us 1485.1, whole us
  const t2 = T.track(null, st(["limp", "limp", "limp", "limp", "limp", "limp"], [0, 0, 0, 0, 0, 0], { last_us: [null, 655, null, null, null, null] }), 0);
  assert.strictEqual(T.wakeDefault(M, "shoulder", t2), 1050);  // old value below today's limit
});

test("wake order: robot.toml wake_order, else shoulder, elbow, wrist, wrist_roll, base, gripper", () => {
  assert.deepStrictEqual(T.wakeOrder(M, null), ["shoulder", "elbow", "wrist", "wrist_roll", "base", "gripper"]);
  assert.deepStrictEqual(T.wakeOrder(M, { wake_order: [] }), ["shoulder", "elbow", "wrist", "wrist_roll", "base", "gripper"]);
  assert.deepStrictEqual(T.wakeOrder(M, { wake_order: ["gripper", "wrist_roll", "wrist", "elbow", "shoulder", "base"] }), ["gripper", "wrist_roll", "wrist", "elbow", "shoulder", "base"]);
  assert.deepStrictEqual(T.wakeOrder(M, { wake_order: ["gripper", "nose"] }), ["gripper", "base", "shoulder", "elbow", "wrist", "wrist_roll"]);
});

test("keys: arrows/1-6 select, Left/Right nudge 10 (Shift 50), ignored while typing, never wake", () => {
  const k = (key, o) => T.keyAction(Object.assign({ key, target: { tagName: "BODY" } }, o || {}));
  assert.deepStrictEqual(k("ArrowUp"), { kind: "select", step: -1 });
  assert.deepStrictEqual(k("ArrowDown"), { kind: "select", step: 1 });
  assert.deepStrictEqual(k("ArrowLeft"), { kind: "nudge", delta: -10 });
  assert.deepStrictEqual(k("ArrowRight", { shiftKey: true }), { kind: "nudge", delta: 50 });
  assert.deepStrictEqual(k("ArrowLeft", { shiftKey: true }), { kind: "nudge", delta: -50 });
  assert.deepStrictEqual(k("1"), { kind: "pick", index: 0 });
  assert.deepStrictEqual(k("6"), { kind: "pick", index: 5 });
  for (const key of ["7", "0", "w", "W", "Enter", " ", "Escape", "Tab"]) assert.strictEqual(k(key), null, key);
  assert.strictEqual(k("ArrowLeft", { metaKey: true }), null);
  assert.strictEqual(k("1", { ctrlKey: true }), null);
  // typing in a text field: ignored; a focused slider or button: still ours (the page stops the slider moving)
  for (const target of [{ tagName: "INPUT", type: "text" }, { tagName: "INPUT", type: "number" }, { tagName: "INPUT" }, { tagName: "TEXTAREA" }, { tagName: "SELECT" }, { tagName: "DIV", isContentEditable: true }])
    for (const key of ["ArrowLeft", "ArrowUp", "3"]) assert.strictEqual(T.keyAction({ key, target }), null, JSON.stringify(target) + key);
  assert.deepStrictEqual(T.keyAction({ key: "ArrowRight", target: { tagName: "INPUT", type: "range" } }), { kind: "nudge", delta: 10 });
  assert.deepStrictEqual(T.keyAction({ key: "2", target: { tagName: "BUTTON" } }), { kind: "pick", index: 1 });
  // no key maps to anything but select / pick / nudge
  for (let c = 32; c < 127; c++) { const a = k(String.fromCharCode(c)); if (a) assert.ok(["pick"].includes(a.kind)); }
});

test("pulses text in row order", () => {
  assert.strictEqual(T.pulsesText(M, READY), "B 2100 · S 1350 · E 1930 · WP 1500 · WR 850 · G 500");
  assert.strictEqual(T.secs(901), "0.9 s");
});
