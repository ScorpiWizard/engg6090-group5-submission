// node --test pi/panel/web/test_drive.cjs
"use strict";
const test = require("node:test");
const assert = require("node:assert/strict");
const D = require("./drive.js");

test("deadzone + expo", () => {
  assert.equal(D.deadzone(0.1), 0);
  assert.equal(D.deadzone(-0.12), 0);
  assert.equal(D.deadzone(1), 1);
  assert.equal(D.deadzone(-1), -1);
  assert.ok(Math.abs(D.deadzone(0.56) - 0.5) < 1e-9);
  assert.equal(D.expo(0.5), 0.25);
  assert.equal(D.expo(-0.5), -0.25);
  assert.equal(D.expo(0.5, 0), 0.5);
  assert.ok(Math.abs(D.expo(0.5, 0.5) - 0.375) < 1e-9);
  assert.equal(D.shapeAxis(0.05), 0);
  assert.equal(D.shapeAxis(1.3), 1);          // clamped
  assert.ok(Math.abs(D.shapeAxis(-0.56) + 0.25) < 1e-9);
});

test("keyboard -> (fwd, turn), + turn = left", () => {
  assert.deepEqual(D.keysToInput(new Set(["f"])), { fwd: 1, turn: 0 });
  assert.deepEqual(D.keysToInput(new Set(["b"])), { fwd: -1, turn: 0 });
  assert.deepEqual(D.keysToInput(new Set(["l"])), { fwd: 0, turn: 1 });     // spin in place: full rate
  assert.deepEqual(D.keysToInput(new Set(["r"])), { fwd: 0, turn: -1 });
  assert.deepEqual(D.keysToInput(new Set(["f", "b", "l", "r"])), { fwd: 0, turn: 0 });
  assert.deepEqual(D.keysToInput(new Set()), { fwd: 0, turn: 0 });
});

test("keyboard combos: arcs, car-like reverse, cancels, Shift slow", () => {
  assert.equal(D.ARC_TURN, 0.5);
  assert.equal(D.SLOW_SCALE, 0.4);
  const k = a => D.keysToInput(new Set(a));
  assert.deepEqual(k(["f", "l"]), { fwd: 1, turn: 0.5 });     // W+A: forward arc left
  assert.deepEqual(k(["f", "r"]), { fwd: 1, turn: -0.5 });    // W+D: forward arc right
  assert.deepEqual(k(["b", "l"]), { fwd: -1, turn: -0.5 });   // S+A: back toward the left rear (w < 0, like a car)
  assert.deepEqual(k(["b", "r"]), { fwd: -1, turn: 0.5 });    // S+D: back toward the right rear
  assert.deepEqual(k(["f", "b"]), { fwd: 0, turn: 0 });       // W+S cancel
  assert.deepEqual(k(["l", "r"]), { fwd: 0, turn: 0 });       // A+D cancel
  assert.deepEqual(k(["f", "l", "r"]), { fwd: 1, turn: 0 });  // A+D cancel, W still drives
  assert.deepEqual(k(["f", "b", "l"]), { fwd: 0, turn: 1 });  // W+S cancel, A spins at the full rate
  assert.deepEqual(D.keysToInput(["f", "l"]), { fwd: 1, turn: 0.5 });   // array form too
  assert.deepEqual(D.keysToInput(new Set(["f", "l"]), true), { fwd: 0.4, turn: 0.2 });
  assert.deepEqual(D.keysToInput(new Set(["l"]), true), { fwd: 0, turn: 0.4 });
  // Reverse arc geometry: v < 0 and w < 0 -> heading turns right, so the robot moves back and to its LEFT.
  let x = 0, y = 0, th = Math.PI / 2;                          // facing +y; robot's left = -x
  const vw = D.inputToVW(k(["b", "l"]), 200, 90);
  for (let i = 0; i < 10; i++) { th += vw.w * Math.PI / 180 * 0.1; x += vw.v * Math.cos(th) * 0.1; y += vw.v * Math.sin(th) * 0.1; }
  assert.ok(y < 0 && x < 0, "S+A ends behind and to the left: " + x.toFixed(1) + ", " + y.toFixed(1));
  // Arc radius at the default sliders (200 mm/s, 90 deg/s): v / w = 200 / (45 deg/s in rad) ~ 255 mm.
  const a = D.inputToVW(k(["f", "l"]), 200, 90);
  assert.equal(a.v, 200); assert.equal(a.w, 45);
  assert.ok(Math.abs(a.v / (a.w * Math.PI / 180) - 254.6) < 0.1);
});

test("ramps per axis: adding a turn while driving keeps the speed", () => {
  const dt = 0.1, k = keys => D.keysToInput(new Set(keys)), tgt = keys => D.inputToVW(k(keys), 200, 90);
  const step = (cur, keys) => { const i = k(keys); return D.rampVW(cur, tgt(keys), dt, !!(i.fwd && i.turn)); };
  let cur = { v: 0, w: 0 };
  for (let i = 0; i < 4; i++) cur = step(cur, ["f"]);
  assert.deepEqual(cur, { v: 200, w: 0 });                   // W held 0.4 s: full speed
  cur = step(cur, ["f", "l"]);                                // press A
  assert.equal(cur.v, 200);                                   // speed not dropped
  assert.equal(cur.w, 36);                                    // steering eases in at 360 deg/s^2
  cur = step(cur, ["f", "l"]);
  assert.deepEqual(cur, { v: 200, w: 45 });
  cur = step(cur, ["f"]);                                     // release A: steering re-centres in one tick, speed kept
  assert.deepEqual(cur, { v: 200, w: 0 });
  cur = step(cur, ["f", "r"]);                                // W+D
  assert.deepEqual(cur, { v: 200, w: -36 });
  cur = step(cur, ["f", "b", "r"]);                           // add S: v brakes, D spins at the full rate
  assert.deepEqual(cur, { v: 50, w: -72 });
  cur = step(cur, []);                                        // all released: glide to 0
  assert.deepEqual(cur, { v: 0, w: 0 });
  assert.deepEqual(D.driveMsg(D.inputToVW(D.keysToInput(new Set(["f", "l"]), true), 200, 90)), { t: "drive", v_mm_s: 80, w_dps: 18 });
});

test("stick -> (v, w): stick up = forward, stick right = negative w", () => {
  const i = D.padToInput([0, -1, 1, 0]);      // left stick up, right stick right
  assert.equal(i.fwd, 1); assert.equal(i.turn, -1);
  const vw = D.inputToVW(i, 200, 90);
  assert.equal(vw.v, 200); assert.equal(vw.w, -90);
  const l = D.padToInput([0, 0, -1, 0]);      // right stick left
  assert.equal(D.inputToVW(l, 200, 90).w, 90);
  const two = D.padToInput([1, 0]);           // 2-axis pad: turn from axes[0]
  assert.equal(two.turn, -1);
  assert.deepEqual(D.padToInput([0.05, 0.1, -0.11, 0]), { fwd: 0, turn: 0 });
  assert.deepEqual(D.inputToVW({ fwd: 1, turn: 1 }, 300, 120, 0.5), { v: 150, w: 60 });
  assert.deepEqual(D.driveMsg({ v: 119.6, w: -30.2 }), { t: "drive", v_mm_s: 120, w_dps: -30 });
  assert.deepEqual(D.driveMsg({ v: -0.2, w: 0 }), { t: "drive", v_mm_s: 0, w_dps: 0 });
});

test("ramp: rate-limited up; no brake given = instant to zero / down / reverse", () => {
  assert.equal(D.rampStep(0, 300, 600, 0.1), 60);
  assert.equal(D.rampStep(60, 300, 600, 0.1), 120);
  assert.equal(D.rampStep(290, 300, 600, 0.1), 300);
  assert.equal(D.rampStep(300, 0, 600, 0.1), 0);
  assert.equal(D.rampStep(300, 100, 600, 0.1), 100);
  assert.equal(D.rampStep(300, -300, 600, 0.1), -60);   // reverse: via 0 at once
  assert.equal(D.rampStep(-100, -300, 600, 0.1), -160);
  assert.equal(D.rampStep(0, 0, 600, 0.1, 1500), 0);
});

test("brake: letting go glides to 0, slowing and reversing brake through 0", () => {
  assert.equal(D.BRAKE_V, 1500); assert.equal(D.BRAKE_W, 1200);
  assert.equal(D.rampStep(300, 0, 600, 0.1, 1500), 150);      // let go: 1500 mm/s^2
  assert.equal(D.rampStep(150, 0, 600, 0.1, 1500), 0);
  assert.equal(D.rampStep(300, 100, 600, 0.1, 1500), 150);    // slow down (Shift, link half)
  assert.equal(D.rampStep(150, 100, 600, 0.1, 1500), 100);
  assert.equal(D.rampStep(300, -300, 600, 0.1, 1500), 150);   // reverse: brake first ...
  assert.equal(D.rampStep(100, -300, 600, 0.1, 1500), -60);   // ... through 0, then throttle the other way
  assert.equal(D.rampStep(-300, 0, 600, 0.1, 1500), -150);    // negative side too
  assert.ok(Math.abs(D.rampStep(1000, 0, 600, 0.1, 1500) - 666.667) < 0.01);   // fast: brake harder
  let v = 1000, n = 0;
  while (v !== 0 && n < 20) { v = D.rampStep(v, 0, 600, 0.1, 1500); n++; }
  assert.ok(n <= 5, "1000 mm/s stops within 0.5 s, took " + n + " ticks");
  const r = D.rampVW({ v: 0, w: 0 }, { v: 200, w: -90 }, 0.1);
  assert.equal(r.v, 60); assert.equal(r.w, -36);
  let c = D.rampVW({ v: 200, w: 90 }, { v: 0, w: 0 }, 0.1);   // let go of everything
  assert.deepEqual(c, { v: 50, w: 0 });
  assert.deepEqual(D.rampVW(c, { v: 0, w: 0 }, 0.1), { v: 0, w: 0 });
});

test("car arcs: fixed radius while speeding up, braking and reversing", () => {
  const dt = 0.1, tgt = keys => D.inputToVW(D.keysToInput(new Set(keys)), 200, 90);
  const R = 200 / 45;                                          // mm/s per deg/s at the default sliders
  let cur = { v: 0, w: 0 };
  for (const vExp of [60, 120, 180, 200]) {                    // W+A from a standstill
    cur = D.rampVW(cur, tgt(["f", "l"]), dt, true);
    assert.equal(cur.v, vExp);
    assert.ok(Math.abs(cur.v / cur.w - R) < 1e-9, "radius kept at v " + cur.v + ": w " + cur.w);
  }
  assert.deepEqual(cur, { v: 200, w: 45 });
  for (let i = 0; i < 3; i++) {                                // switch to S+A while rolling forward
    cur = D.rampVW(cur, tgt(["b", "l"]), dt, true);
    assert.ok(Math.abs(cur.v / cur.w - R) < 1e-9, "same curve while braking and backing: " + cur.v + " / " + cur.w);
  }
  assert.ok(cur.v < 0 && cur.w < 0, "now backing toward the left rear");
  let s = { v: 0, w: 0 };                                       // S+A from a standstill
  s = D.rampVW(s, tgt(["b", "l"]), dt, true);
  assert.deepEqual(s, { v: -60, w: -13.5 });
});

test("motors fallback: mixing like the old page, configurable duty cap", () => {
  assert.equal(D.dutyPct(200), 20);
  assert.equal(D.dutyPct(600), 60);
  assert.equal(D.dutyPct(1000), 100);        // default cap 100 % (no 60 % cap any more)
  assert.equal(D.dutyPct(2000), 100);
  assert.equal(D.dutyPct(1000, 60), 60);     // motor_cap 6000 -> 60 %
  assert.equal(D.dutyPct(200, 10), 10);
  assert.deepEqual(D.motorsMix(1, 0, 200), { t: "motors", left: 2000, right: 2000 });
  // turn right (turn = -1) -> left wheel faster, like the old page's "r" key
  assert.deepEqual(D.motorsMix(0, -1, 200), { t: "motors", left: 2000, right: -2000 });
  assert.deepEqual(D.motorsMix(1, 1, 200), { t: "motors", left: 0, right: 2000 });
  assert.deepEqual(D.motorsMix(1, -1, 2000), { t: "motors", left: 10000, right: 0 });
  assert.deepEqual(D.motorsMix(1, -1, 2000, 60), { t: "motors", left: 6000, right: 0 });
  assert.deepEqual(D.motorsFromVW({ v: 1000, w: 0 }, 1000, 360, 80), { t: "motors", left: 8000, right: 8000 });
  assert.deepEqual(D.motorsFromVW({ v: 100, w: 0 }, 200, 90), { t: "motors", left: 1000, right: 1000 });
  assert.deepEqual(D.wheelMsg("L+", 25), { t: "motors", left: 2500, right: 0 });
  assert.deepEqual(D.wheelMsg("R-", 20, 0.5), { t: "motors", left: 0, right: -1000 });
  assert.deepEqual(D.wheelMsg("L-", 100), { t: "motors", left: -10000, right: 0 });
  assert.deepEqual(D.wheelMsg("R+", 100, 1, 60), { t: "motors", left: 0, right: 6000 });
  assert.equal(D.needsMotors(1), true);
  assert.equal(D.needsMotors(2), false);
  assert.equal(D.needsMotors(null), false);
  assert.equal(D.isNoDriveError({ t: "error", msg: "unknown command drive" }), true);
  assert.equal(D.isNoDriveError({ t: "error", msg: "ESP32 firmware built without motion" }), true);
  assert.equal(D.isNoDriveError({ t: "error", msg: "view only" }), false);
  assert.equal(D.isNoDriveError({ t: "sent" }), false);
  assert.equal(D.isNoDriveError({ t: "error", msg: 'unknown t "drive"' }), true);
  assert.equal(D.isNoDriveError({ t: "error", msg: "ESP32 link down: unknown port" }), false);
  assert.match(D.grabErrorText('unknown t "grab"'), /no grab command yet/);
});

test("caps from the panel SSE object", () => {
  assert.deepEqual(D.capsFromPanel(null), { motorPct: 100, v: 1000, w: 360, pct: 100 });
  assert.deepEqual(D.capsFromPanel({ t: "panel", motor_cap: 6000, drive_cap: [600, 180], max_speed_pct: 60 }),
    { motorPct: 60, v: 600, w: 180, pct: 60 });
  const prev = D.capsFromPanel({ motor_cap: 8000 });
  assert.equal(prev.motorPct, 80);
  assert.deepEqual(D.capsFromPanel({ driver: "x" }, prev), prev);           // no cap fields: keep
  assert.deepEqual(D.capsFromPanel({ motor_cap: "x", drive_cap: [null, 90] }, prev), { motorPct: 80, v: 1000, w: 90, pct: 100 });
  assert.equal(D.capsFromPanel({ motor_cap: 50000 }).motorPct, 100);        // never above 100 %
});

test("link clamp: ok / half / stop", () => {
  assert.equal(D.linkDecision(null, 0, "wait"), "wait");
  assert.equal(D.linkDecision(40, 0, "wait"), "ok");
  assert.equal(D.linkDecision(260, 0, "ok"), "half");
  assert.equal(D.linkDecision(40, 2, "ok"), "half");
  assert.equal(D.linkDecision(40, 3, "half"), "stop");
  assert.equal(D.linkDecision(510, 0, "ok"), "stop");
  assert.equal(D.linkDecision(300, 0, "stop"), "stop");   // stays stopped until a clean ping
  assert.equal(D.linkDecision(40, 1, "stop"), "stop");
  assert.equal(D.linkDecision(40, 0, "stop"), "ok");
  assert.equal(D.linkScale("ok"), 1);
  assert.equal(D.linkScale("half"), 0.5);
  assert.equal(D.linkScale("stop"), 0);
  assert.equal(D.linkScale("wait"), 0);
});

test("leg builders produce exactly the contract JSON", () => {
  assert.deepEqual(D.followWallLeg(50001, 250, 200), {
    t: "leg", id: 50001, kind: "follow_wall", side: "auto", setpoint_mm: 0,
    stop: { type: "front_wall", mm: 250 }, speed_mm_s: 200, timeout_ms: 15000, max_dist_mm: 3000 });
  assert.equal(JSON.stringify(D.followWallLeg(50001, 250, 200)),
    '{"t":"leg","id":50001,"kind":"follow_wall","side":"auto","setpoint_mm":0,"stop":{"type":"front_wall","mm":250},"speed_mm_s":200,"timeout_ms":15000,"max_dist_mm":3000}');
  assert.equal(JSON.stringify(D.straightLeg(50003, 300, 200)),
    '{"t":"leg","id":50003,"kind":"straight","stop":{"type":"distance","mm":300},"speed_mm_s":200,"timeout_ms":10000,"max_dist_mm":500}');
  assert.equal(D.straightLeg(50004, 1000, 150).max_dist_mm, 1200);
  for (const deg of [90, -90, 180])
    assert.deepEqual(D.turnLeg(50002, deg), { t: "leg", id: 50002, kind: "turn", turn_deg: deg, speed_mm_s: 150, timeout_ms: 6000, max_dist_mm: 0 });
  assert.equal(D.nextLegId(50000), 50001);
  assert.equal(D.nextLegId(50001), 50002);
  assert.equal(D.nextLegId(65534), 50001);   // wraps below 65535
  assert.equal(D.nextLegId(0), 50001);
});

test("helpers: send text, typing targets, grab errors", () => {
  assert.equal(D.describeSend({ t: "drive", v_mm_s: 120, w_dps: -30 }), "drive v 120 w -30");
  assert.equal(D.describeSend(null), "nothing");
  assert.equal(D.isTypingTarget({ tagName: "INPUT", type: "text" }), true);
  assert.equal(D.isTypingTarget({ tagName: "INPUT", type: "number" }), true);
  assert.equal(D.isTypingTarget({ tagName: "INPUT", type: "range" }), false);
  assert.equal(D.isTypingTarget({ tagName: "BUTTON" }), false);
  assert.match(D.grabErrorText("arm unavailable: PCA9685 missing"), /servo board/);
  assert.match(D.grabErrorText("view only"), /view only/);
});

test("caps text shows the server's effective cap and its source", () => {
  assert.equal(D.capsText(D.capsFromPanel(null)), "cap 100 %: 1000 mm/s, 360 deg/s, motors 100 %");
  const c = D.capsFromPanel({ motor_cap: 10000, drive_cap: [1000, 360], max_speed_pct: 100, cap_source: "default" });
  assert.equal(c.source, "default");
  assert.equal(D.capsText(c), "cap 100 % (default): 1000 mm/s, 360 deg/s, motors 100 %");
  const h = D.capsFromPanel({ motor_cap: 6250, drive_cap: [500, 180], max_speed_pct: 50, cap_source: "robot.toml" });
  assert.equal(D.capsText(h), "cap 50 % (robot.toml): 500 mm/s, 180 deg/s, motors 62.5 %");
  assert.equal(D.capsFromPanel({ max_speed_pct: 80 }, h).source, "robot.toml");   // kept from prev
  assert.equal(D.capsFromPanel({ cap_source: 5 }).source, undefined);             // non-string ignored
});

test("gamepad stall: frozen timestamp for > 300 ms while held", () => {
  assert.equal(D.PAD_STALL_MS, 300);
  assert.equal(D.padStalled(1234.5, 1000, 1200), false);
  assert.equal(D.padStalled(1234.5, 1000, 1300), false);      // exactly 300: not yet
  assert.equal(D.padStalled(1234.5, 1000, 1301), true);
  assert.equal(D.padStalled(1234.5, 1000, 1500, 500), false);  // custom window
  assert.equal(D.padStalled(0, 1000, 9000), false);            // no timestamp support: never stalled
  assert.equal(D.padStalled(undefined, 1000, 9000), false);
  assert.equal(D.padStalled(NaN, 1000, 9000), false);
  assert.equal(D.padStalled(55, undefined, 9000), false);
});

test("stale keys: only the newest key auto-repeats, so only it is timed", () => {
  assert.equal(D.KEY_STALE_MS, 600);
  assert.equal(D.KEY_FIRST_REPEAT_MS, 2000);
  // single key: 2 s grace before its first auto-repeat (slow "Delay until repeat"), then 600 ms
  let tr = D.keyTracker();
  assert.equal(D.keyDown(tr, "ArrowUp", 1000), true);
  assert.deepEqual(D.keyStale(tr, 3000), []);
  assert.deepEqual(D.keyStale(tr, 3001), ["ArrowUp"]);
  assert.equal(D.keyDown(tr, "ArrowUp", 2500, true), false);   // first auto-repeat after 1.5 s
  assert.deepEqual(D.keyStale(tr, 3100), []);                  // exactly 600: still held
  assert.deepEqual(D.keyStale(tr, 3101), ["ArrowUp"]);
  assert.deepEqual(D.keyStale(tr, 2600, 50), ["ArrowUp"]);     // custom window
  assert.deepEqual(D.keyStale(D.keyTracker(), 5000), []);
  tr = D.keyTracker(); D.keyDown(tr, "KeyW", NaN);
  assert.deepEqual(D.keyStale(tr, 5000), ["KeyW"]);            // bad time: drop
  // the bug seen on the robot: W held, A pressed -> the OS repeats only A; W must stay held
  tr = D.keyTracker();
  D.keyDown(tr, "KeyW", 0); for (let t = 500; t <= 1000; t += 33) D.keyDown(tr, "KeyW", t, true);
  assert.equal(D.keyDown(tr, "KeyA", 1000), true);
  for (let t = 1500; t <= 3000; t += 33) D.keyDown(tr, "KeyA", t, true);   // only A repeats
  assert.deepEqual(D.keyExpire(tr, 3500), []);
  assert.deepEqual([...tr.held].sort(), ["KeyA", "KeyW"]);
  assert.deepEqual(D.keysToInput(new Set([...tr.held].map(c => ({ KeyW: "f", KeyA: "l" })[c]))), { fwd: 1, turn: 0.5 });
  // release A: W gets no more repeats, yet it is still held (only its keyup ends it)
  assert.equal(D.keyUp(tr, "KeyA"), true);
  assert.deepEqual(D.keyExpire(tr, 60000), []);
  assert.deepEqual([...tr.held], ["KeyW"]);
  assert.equal(D.keyUp(tr, "KeyW"), true);
  assert.equal(D.keyUp(tr, "KeyW"), false);
  assert.equal(tr.held.size, 0); assert.equal(tr.untimed, false);
  // lost keyup of the newest key: it goes silent -> ALL held keys are dropped (safe side)
  tr = D.keyTracker();
  D.keyDown(tr, "KeyW", 0); D.keyDown(tr, "KeyA", 100); D.keyDown(tr, "KeyA", 700, true);
  assert.deepEqual(D.keyExpire(tr, 1300), []);
  assert.deepEqual(D.keyExpire(tr, 1301).sort(), ["KeyA", "KeyW"]);
  assert.equal(tr.held.size, 0); assert.equal(tr.untimed, false);
  // ... but if a dropped key's keyup arrives later, it WAS held: repeat is off here -> stop timing
  assert.equal(D.keyUp(tr, "KeyW"), false);
  assert.equal(tr.untimed, true);
  D.keyDown(tr, "KeyS", 0);
  assert.deepEqual(D.keyExpire(tr, 99999), []);
  // a repeat for a dropped key (repeat delay longer than 2 s) also turns the timer off
  tr = D.keyTracker();
  D.keyDown(tr, "KeyW", 0);
  assert.deepEqual(D.keyExpire(tr, 2001), ["KeyW"]);
  assert.equal(D.keyDown(tr, "KeyW", 2100, true), true);
  assert.equal(tr.untimed, true);
  // a fresh press of a dropped key (lost keyup, pressed again) does not
  tr = D.keyTracker();
  D.keyDown(tr, "KeyW", 0); D.keyExpire(tr, 2001);
  D.keyDown(tr, "KeyW", 5000, false); D.keyUp(tr, "KeyW");
  assert.equal(tr.untimed, false);
  // another key (Shift) pressed: the repeat moves to it -> stop timing; the next drive keydown re-arms
  tr = D.keyTracker();
  D.keyDown(tr, "KeyW", 0); D.keyOther(tr);
  assert.deepEqual(D.keyStale(tr, 9000), []);
  D.keyDown(tr, "KeyW", 9000, true);
  assert.deepEqual(D.keyStale(tr, 9601), ["KeyW"]);
  D.keyClear(tr);
  assert.equal(tr.held.size, 0); assert.equal(tr.owner, null);
  assert.equal(D.isMetaKey({ code: "MetaLeft", key: "Meta" }), true);
  assert.equal(D.isMetaKey({ code: "MetaRight" }), true);
  assert.equal(D.isMetaKey({ code: "OSLeft", key: "Meta" }), true);
  assert.equal(D.isMetaKey({ code: "ArrowUp", key: "ArrowUp" }), false);
  assert.equal(D.isMetaKey(null), false);
});

test("run-active refusal is recognised (robotd and panel wording)", () => {
  const D = require("./drive.js");
  const m = "a run is active (started by browser ab12cd): drive/motors/leg refused; STOP always works";
  assert.strictEqual(D.runActiveRefusal({ t: "error", msg: m }), m);
  assert.strictEqual(D.runActiveRefusal({ t: "error", msg: "view only: another browser is driving" }), null);
  assert.strictEqual(D.runActiveRefusal({ t: "sent" }), null);
});

test("Back 150 and Scan aim legs + leg_done text", () => {
  const D = require("./drive.js");
  assert.deepStrictEqual(D.reverseLeg(5, 150), { t: "leg", id: 5, kind: "reverse", mm: 150, speed_mm_s: 100 });
  assert.deepStrictEqual(D.scanAimLeg(6), { t: "leg", id: 6, kind: "scan_aim", half_width_deg: 12, max_range_mm: 800 });
  assert.match(D.legDoneText("reverse", { result: "Done", dist_mm: -148, ms: 1600 }), /backed 148 mm/);
  assert.match(D.legDoneText("scan_aim", { result: "SensorLost", dist_mm: 0, ms: 900 }), /nothing found/);
  assert.match(D.legDoneText("scan_aim", { result: "Refused", ms: 0 }), /remove ToF film \+ set tof\.range_trusted = 1/);
  assert.match(D.legDoneText("scan_aim", { result: "Done", yaw_deg: -4.25, ms: 1200 }), /aimed -4\.3 deg/);
  assert.match(D.legDoneText(undefined, { result: "Done", dist_mm: 300, yaw_deg: 0.5, ms: 2000 }), /300 mm, 0\.5 deg/);
});


// ---------------------------------------------------------------- Drive tab arm buttons (Rest / Pick up / Let go)
const SIM = require("./armsim.js");
const MODEL = require("../../../config/arm_model.json");
const SEQS = { grab_sequence: ["bottle_close", "bottle_lift", "bottle_carry"], dry_grab_sequence: ["dry_ready", "dry_carry"],
  release_sequence: ["bottle_lower_carry", "bottle_set_down", "bottle_open", "bottle_back_off", "bottle_rise_end", "bottle_ready_end"] };
const chOf = name => D.usByChannel(MODEL, D.modelPose(MODEL, name).us);
const armSt = (us, state, moving) => ({ t: "arm_state", state: state || ["on", "on", "on", "on", "on", "on"], us, moving_until: moving || null, ts: 1000 });
const ctx = o => Object.assign({ phase: "rest", sse: true, model: MODEL, driving: false, grab: false, release: false, run: false, sim: SIM }, o);

test("arm buttons: exactly Rest (ready), Pick up bottle, Let go bottle, Drop on floor", () => {
  assert.deepEqual(D.ARM_BUTTONS.map(b => b.id), ["rest", "pick", "drop", "floor"]);
  assert.deepEqual(D.ARM_BUTTONS.filter(b => b.kind === "pose").map(b => b.pose), ["ready"]);   // the only pose button
  assert.equal(D.ARM_BUTTONS.find(b => b.id === "floor").label, "Drop on floor");
  assert.deepEqual(D.armCmd("drop"), { t: "release" });
  assert.deepEqual(D.armCmd("floor"), { t: "release", where: "floor" });
  assert.deepEqual(D.armCmd("floor", true), { t: "release", where: "floor" });   // dry is the server's call (carry pose + last grab)
  assert.deepEqual(D.armCmd("pick"), { t: "grab" });
  assert.deepEqual(D.armCmd("pick", true), { t: "grab", dry: true });
  assert.equal(D.armCmd("rest"), null);   // Rest = a teach_pose planned by ArmTeach.planPose
});

test("no pose button points straight up; a straight-up pose is detected", () => {
  for (const b of D.ARM_BUTTONS.filter(b => b.pose)) assert.equal(D.pointsStraightUp(SIM, MODEL, D.modelPose(MODEL, b.pose).us), false, b.pose);
  for (const n of SEQS.release_sequence.concat(SEQS.grab_sequence, ["bottle_ready", "bottle_rise", "bottle_reach"]))
    assert.equal(D.pointsStraightUp(SIM, MODEL, D.modelPose(MODEL, n).us), false, n);
  const zero = {}; for (const j of MODEL.joints) zero[j.name] = j.zero_us;   // every joint at its zero = the arm straight up
  assert.equal(D.pointsStraightUp(SIM, MODEL, zero), true);
  // a model whose "ready" is straight up: the Rest button refuses it
  const bad = JSON.parse(JSON.stringify(MODEL)); bad.poses.find(p => p.name === "ready").us = zero;
  const r = D.armButtonState(ctx({ model: bad, phase: "other" })).rest;
  assert.equal(r.enabled, false); assert.match(r.why, /straight up/);
});

test("armPhase from the panel arm_state", () => {
  assert.equal(D.armPhase(MODEL, SEQS, null), "unknown");
  assert.equal(D.armPhase(MODEL, SEQS, armSt([0, 0, 0, 0, 0, 0], ["limp", "limp", "limp", "limp", "limp", "limp"])), "limp");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("ready"), ["on", "on", "limp", "on", "on", "on"])), "partial");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("ready"), ["on", "unknown", "on", "on", "on", "on"])), "unknown");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("ready"))), "rest");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_carry"))), "holding");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_carry").map(x => x + 10))), "holding");    // within 15 us
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_carry").map(x => x + 30))), "other");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_reach"))), "other");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_carry"), null, 2000), 1999), "moving");
  assert.equal(D.armPhase(MODEL, SEQS, armSt(chOf("bottle_carry"), null, 2000), 2001), "holding"); // ramp over
});

test("Let go bottle: only while holding, never during a grab, a let go, a run or driving", () => {
  assert.equal(D.armButtonState(ctx({ phase: "holding" })).drop.enabled, true);
  for (const phase of ["rest", "other", "limp", "partial", "unknown", "moving"]) {
    const d = D.armButtonState(ctx({ phase })).drop;
    assert.equal(d.enabled, false, phase);
  }
  assert.match(D.armButtonState(ctx({ phase: "rest" })).drop.why, /nothing to let go/);
  for (const o of [{ grab: true }, { release: true }, { run: true }, { driving: true }, { sse: false }])
    assert.equal(D.armButtonState(ctx(Object.assign({ phase: "holding" }, o))).drop.enabled, false, JSON.stringify(o));
});

test("Drop on floor: the same rules as Let go bottle (only while holding, never while busy)", () => {
  assert.deepEqual(D.armButtonState(ctx({ phase: "holding" })).floor, { enabled: true, why: "" });
  for (const phase of ["rest", "other", "limp", "partial", "unknown", "moving"]) {
    const b = D.armButtonState(ctx({ phase }));
    assert.equal(b.floor.enabled, false, phase);
    assert.equal(b.floor.enabled, b.drop.enabled, phase);
  }
  assert.match(D.armButtonState(ctx({ phase: "rest" })).floor.why, /nothing to drop: Pick up bottle first/);
  assert.match(D.armButtonState(ctx({ phase: "moving" })).floor.why, /arm is moving/);
  for (const o of [{ grab: true }, { release: true }, { release: "stand" }, { release: "floor" }, { run: true }, { driving: true }, { sse: false }]) {
    const b = D.armButtonState(ctx(Object.assign({ phase: "holding" }, o)));
    assert.equal(b.floor.enabled, false, JSON.stringify(o));
    assert.equal(b.drop.enabled, false, JSON.stringify(o));
    assert.equal(b.floor.why, b.drop.why, JSON.stringify(o));
  }
  assert.match(D.armButtonState(ctx({ phase: "holding", release: "floor" })).drop.why, /Drop on floor is running/);
  assert.match(D.armButtonState(ctx({ phase: "holding", release: true })).floor.why, /Let go bottle is running/);
  assert.match(D.armButtonState(ctx({ phase: "holding", grab: true })).floor.why, /Pick up bottle is running/);
  assert.match(D.armButtonState(ctx({ phase: "holding", driving: true })).floor.why, /drive keys/);
  // while a floor drop runs, Pick up and Rest stay off too
  const f = D.armButtonState(ctx({ phase: "other", release: "floor" }));
  assert.equal(f.pick.enabled || f.rest.enabled, false);
});

test("Drop on floor: the real floor poses (robot.toml floor_release_sequence + dry twins) exist and never point straight up", () => {
  const fs = require("fs"), path = require("path");
  const toml = fs.readFileSync(path.join(__dirname, "../../../config/robot.toml"), "utf8");
  const m = toml.match(/^floor_release_sequence\s*=\s*(\[[^\]]*\])/m);
  assert.ok(m, "robot.toml [arm] floor_release_sequence");
  const names = JSON.parse(m[1]);
  assert.deepEqual(names, ["bottle_floor_lower", "bottle_floor_drop_open", "bottle_floor_drop_rise", "bottle_floor_drop_ready_end"]);
  for (const n of names.concat(names.map(n => n.replace("bottle_", "dry_")))) {
    assert.ok(D.modelPose(MODEL, n), n);
    assert.equal(D.pointsStraightUp(SIM, MODEL, D.modelPose(MODEL, n).us), false, n);
  }
});

test("Pick up bottle and Rest: refused while holding a bottle or busy; Rest wakes a limp arm", () => {
  const h = D.armButtonState(ctx({ phase: "holding" }));
  assert.equal(h.pick.enabled, false); assert.match(h.pick.why, /Let go first/);
  assert.equal(h.rest.enabled, false); assert.match(h.rest.why, /Let go first/);
  assert.equal(D.armButtonState(ctx({ phase: "limp" })).pick.enabled, true);   // robotd wakes the arm itself
  const lr = D.armButtonState(ctx({ phase: "limp" })).rest;
  assert.equal(lr.enabled, true); assert.equal(lr.wake, true);
  assert.equal(D.armButtonState(ctx({ phase: "other" })).rest.wake, false);
  assert.equal(D.armButtonState(ctx({ phase: "rest" })).rest.enabled, false);   // already resting
  assert.equal(D.armButtonState(ctx({ phase: "unknown" })).rest.enabled, false);
  for (const o of [{ grab: true }, { release: true }, { run: true }, { driving: true }]) {
    const b = D.armButtonState(ctx(Object.assign({ phase: "other" }, o)));
    assert.equal(b.pick.enabled || b.rest.enabled, false, JSON.stringify(o));
  }
});

test("Drive speed drawer: Slow / Normal / Fast presets, anything else is Custom", () => {
  assert.deepEqual(Object.keys(D.SPEED_PRESETS), ["slow", "normal", "fast"]);
  assert.deepEqual(D.SPEED_PRESETS.normal, { v: 200, w: 90 });           // the old slider defaults
  assert.ok(D.SPEED_PRESETS.slow.v < D.SPEED_PRESETS.normal.v && D.SPEED_PRESETS.normal.v < D.SPEED_PRESETS.fast.v);
  for (const k of ["slow", "normal", "fast"]) assert.equal(D.speedPresetOf(D.SPEED_PRESETS[k].v, D.SPEED_PRESETS[k].w), k);
  assert.equal(D.speedPresetOf(250, 90), "custom");
  assert.equal(D.SPEED_LABEL.custom, "Custom");
});
