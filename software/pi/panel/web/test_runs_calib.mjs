// node --test pi/panel/web/test_runs_calib.mjs
import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import vm from "node:vm";
import path from "node:path";
import { fileURLToPath } from "node:url";

const dir = path.dirname(fileURLToPath(import.meta.url));
function load(name) {
  const src = fs.readFileSync(path.join(dir, name), "utf8");
  const mod = { exports: {} };
  vm.runInThisContext("(function (module) {" + src + "\n})", { filename: name })(mod);
  return mod.exports;
}
const R = load("runs.js");
const K = load("calib.js");
const near = (a, b, eps = 1e-6) => assert.ok(Math.abs(a - b) <= eps, a + " !~ " + b);

// ---------------- calib
test("flatten nested and already-flat keys", () => {
  assert.deepEqual(K.flatten({ drive: { track_width_mm: 245, enc: { sign: -1 } }, "speed.kp": 0.5, arr: [1, 2] }),
    { "drive.track_width_mm": 245, "drive.enc.sign": -1, "speed.kp": 0.5, arr: [1, 2] });
  assert.deepEqual(K.flatten(null), {});
});

test("diff vs baseline: changed / new / same / missing, float tol, bool", () => {
  const live = { drive: { track_width_mm: 245 + 1e-12, wheel_diameter_left_mm: 66 }, safety: { too_close_enable: false, new_key: 3 },
    camera: { name: "imx708" } };
  const base = { "drive.track_width_mm": 245, "drive.wheel_diameter_left_mm": 65, "safety.too_close_enable": true,
    "camera.name": "imx708", "arm.tuck": [1, 2] };
  const rows = K.diffParams(live, base);
  const st = Object.fromEntries(rows.map((r) => [r.key, r.status]));
  assert.equal(st["drive.track_width_mm"], "same");
  assert.equal(st["drive.wheel_diameter_left_mm"], "changed");
  assert.equal(st["safety.too_close_enable"], "changed");
  assert.equal(st["safety.new_key"], "new");
  assert.equal(st["camera.name"], "same");
  assert.equal(st["arm.tuck"], "missing");
  assert.equal(rows.find((r) => r.key === "drive.wheel_diameter_left_mm").base, 65);
  assert.deepEqual(K.countStatus(rows), { same: 2, changed: 2, new: 1, missing: 1 });
  // keys sorted, sections
  assert.deepEqual(rows.map((r) => r.key), rows.map((r) => r.key).slice().sort());
  assert.equal(rows[0].section, "arm");
  // no baseline: everything "same", nothing missing
  assert.ok(K.diffParams(live, null).every((r) => r.status === "same"));
});

test("valuesEqual tolerance and types", () => {
  assert.ok(K.valuesEqual(0.1, Math.fround(0.1)));  // f32 round trip counts as same
  assert.ok(!K.valuesEqual(0.1, 0.1 + 1e-5));
  assert.ok(K.valuesEqual(1e6, 1e6 + 0.5));          // relative for big numbers
  assert.ok(!K.valuesEqual(245, 245.01));
  assert.ok(!K.valuesEqual(true, 1));
  assert.ok(K.valuesEqual(true, true));
  assert.ok(!K.valuesEqual(true, false));
  assert.ok(K.valuesEqual([1, 2], [1, 2]));
});

test("parseEdit, filter, errors", () => {
  assert.deepEqual(K.parseEdit("number", " 12.5 "), { ok: true, value: 12.5 });
  assert.equal(K.parseEdit("number", "").ok, false);
  assert.equal(K.parseEdit("number", "abc").ok, false);
  assert.deepEqual(K.parseEdit("bool", true), { ok: true, value: true });
  assert.equal(K.parseEdit("string", "x").ok, false);
  const rows = K.diffParams({ a: { x: 1, y: 2 } }, { "a.x": 1, "a.y": 3 });
  assert.equal(K.filterRows(rows, "", true).length, 1);
  assert.equal(K.filterRows(rows, "A.X", false).length, 1);
  assert.match(K.errorText({ t: "error", msg: "view only: another client is driving" }), /^View only/);
  assert.equal(K.errorText({ t: "params", values: {} }), null);
  assert.equal(K.replyText({ t: "params_saved", path: "/opt/g5/config/robot.toml", backup: "robot.toml.bak-1" }), "file /opt/g5/config/robot.toml, backup robot.toml.bak-1");
});

// ---------------- runs
test("size and duration formatting", () => {
  assert.equal(R.fmtSize(512), "512 B");
  assert.equal(R.fmtSize(2048), "2.0 KB");
  assert.equal(R.fmtSize(5 * 1048576), "5.0 MB");
  assert.equal(R.fmtSize(undefined), "");
  assert.equal(R.fmtDuration(12.34), "12.3 s");
  assert.equal(R.fmtDuration(125), "2 m 05 s");
});

test("run list: runs or list key, newest first, tolerant", () => {
  const a = R.parseRunList({ t: "runs", runs: [{ id: "r1", start: "2026-11-24T10:00:00" }, { id: "r2", start: "2026-11-24T11:00:00" }, { mode: "x" }] });
  assert.deepEqual(a.map((r) => r.id), ["r2", "r1"]);
  const b = R.parseRunList({ list: [{ id: 3 }, { id: 5 }] });
  assert.deepEqual(b.map((r) => r.id), ["5", "3"]);
  assert.deepEqual(R.parseRunList({ t: "error" }), []);
});

test("events parsing: telemetry nested and flat, legs, states, strings", () => {
  const P = R.parseEvents([
    { t: "run_state", ts: 100, state: "waiting_light" },
    { t: "telemetry", ts: 100.5, wall: "x", data: { enc: [0, 0], tof_mm: [300, null, 250], yaw_cdeg: 0 } },
    JSON.stringify({ t: "telemetry", ts: 101, enc: [10, 12], tof_mm: [310, 900, null] }),
    { t: "leg_done", ts: 101.5, id: 2, result: "Done", dist_mm: 400 },
    { t: "run_state", ts: 102, state: "running" },
    "not json",
    { t: "cmd", ts: 103 },
  ]);
  assert.equal(P.tel.length, 2);
  assert.equal(P.t0, 100);
  near(P.tel[0].t, 0.5);
  assert.deepEqual(P.tel[0].enc, [0, 0]);
  assert.deepEqual(P.tel[1].enc, [10, 12]);           // flat fields
  assert.deepEqual(P.tel[0].tof, [300, null, 250]);
  assert.equal(P.tel[1].yaw, null);
  assert.equal(P.legs[0].result, "Done");
  near(P.legs[0].t, 1.5);
  assert.equal(P.states.length, 2);
  assert.equal(P.bad, 1);
  near(P.tEnd, 3);
  assert.deepEqual(R.waitSpans(P.states, P.tEnd), [{ t0: 0, t1: 2 }]);
  assert.deepEqual(R.waitSpans([{ t: 1, state: "waiting_light" }], 5), [{ t0: 1, t1: 5 }]);
});

const geo = { cprL: 1000, cprR: 1000, diaL: 100 / Math.PI, diaR: 100 / Math.PI, track: 200, signL: 1, signR: 1 };  // 1000 counts = 100 mm

test("dead reckoning: straight line", () => {
  const tel = [0, 1, 2, 3].map((i) => ({ t: i, enc: [i * 1000, i * 1000], yaw: null }));
  const { pts } = R.deadReckon(tel, geo);
  near(pts[3].y, 300); near(pts[3].x, 0); near(pts[3].th, 0);
});

test("dead reckoning: pure rotation via yaw", () => {
  const tel = [0, 1, 2].map((i) => ({ t: i, enc: [-i * 500, i * 500], yaw: i * 4500 }));   // +90 deg CCW total
  const { pts, usedYaw } = R.deadReckon(tel, geo);
  assert.ok(usedYaw);
  near(pts[2].x, 0); near(pts[2].y, 0); near(pts[2].th, Math.PI / 2);
  // yaw offset at start is removed (+Y forward at start)
  const t2 = [{ t: 0, enc: [0, 0], yaw: 9000 }, { t: 1, enc: [1000, 1000], yaw: 9000 }];
  const r2 = R.deadReckon(t2, geo);
  near(r2.pts[1].y, 100); near(r2.pts[1].x, 0);
});

test("dead reckoning: heading from encoders, left turn is + and goes to -X", () => {
  // right wheel faster -> CCW (left) turn
  const tel = [];
  for (let i = 0; i <= 20; i++) tel.push({ t: i, enc: [i * 500, i * 1500], yaw: null });
  const { pts, usedYaw } = R.deadReckon(tel, geo);
  assert.ok(!usedYaw);
  const last = pts[pts.length - 1];
  assert.ok(last.th > 0, "heading positive (CCW)");
  near(last.th, 20 * (150 - 50) / 200);
  assert.ok(pts[2].x < 0, "first part of a left turn moves to -X");
  // encoder sign flips direction
  const neg = R.deadReckon([{ t: 0, enc: [0, 0], yaw: null }, { t: 1, enc: [-1000, -1000], yaw: null }], Object.assign({}, geo, { signL: -1, signR: -1 }));
  near(neg.pts[1].y, 100);
});

test("geometry: live params, then meta (toml text), then defaults", () => {
  const g1 = R.pickGeometry({ drive: { counts_per_rev_left: 1200, counts_per_rev_right: 1210, wheel_diameter_left_mm: 64, wheel_diameter_right_mm: 64.5, track_width_mm: 240, encoder_sign_left: -1 } }, null);
  assert.equal(g1.cprR, 1210); assert.equal(g1.track, 240); assert.equal(g1.signL, -1); assert.equal(g1.signR, 1);
  assert.deepEqual(g1.defaults, []);
  const toml = "[drive]\ntrack_width_mm = 250.5  # mm | CAD\ncounts_per_rev_left = 1_400\n[tof.left]\noffset_mm = -3\n";
  assert.deepEqual(R.tomlFlat(toml), { "drive.track_width_mm": 250.5, "drive.counts_per_rev_left": 1400, "tof.left.offset_mm": -3 });
  const g2 = R.pickGeometry(null, { robot_toml: toml });
  assert.equal(g2.track, 250.5); assert.equal(g2.from.track, "run meta");
  assert.ok(g2.defaults.includes("diaL")); assert.match(g2.label, /default geometry/);
  const g3 = R.pickGeometry(null, null);
  assert.equal(g3.diaL, 65); assert.equal(g3.track, 245); assert.equal(g3.cprL, 1400); assert.match(g3.label, /^\(default geometry\)$/);
});

test("ToF series keeps nulls as gaps", () => {
  const P = R.parseEvents([
    { t: "telemetry", ts: 0, data: { tof_mm: [100, null, 300] } },
    { t: "telemetry", ts: 1, data: { tof_mm: [null, 200, 310] } },
    { t: "telemetry", ts: 2, data: {} },
  ]);
  const T = R.tofSeries(P.tel);
  assert.deepEqual(T.left, [100, null, null]);
  assert.deepEqual(T.front, [null, 200, null]);
  assert.deepEqual(T.right, [300, 310, null]);
  assert.deepEqual(T.t, [0, 1, 2]);
  assert.equal(T.max, 310); assert.ok(T.any);
  assert.ok(!R.tofSeries([]).any);
});

test("short 'tel' type and unknown-t errors", () => {
  const P = R.parseEvents([{ t: "tel", ts: 1, data: { enc: [1, 2] } }]);
  assert.equal(P.tel.length, 1);
  assert.match(K.errorText({ t: "error", msg: 'unknown t "params"' }), /does not support/);
  assert.match(K.errorText({ t: "error", msg: "unknown command params" }), /does not support/);
});

test("nearestIndex and niceStep", () => {
  assert.equal(R.nearestIndex([0, 1, 2, 3], 1.6), 2);
  assert.equal(R.nearestIndex([0, 1, 2, 3], -5), 0);
  assert.equal(R.nearestIndex([0, 1, 2, 3], 99), 3);
  assert.equal(R.nearestIndex([], 1), -1);
  assert.equal(R.niceStep(37), 50);
  assert.equal(R.niceStep(0.13), 0.2);
});
