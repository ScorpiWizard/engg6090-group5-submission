"use strict";
// node --test: Run tab pure helpers (score timer, pause reason).
const test = require("node:test");
const assert = require("node:assert");
const { runTimers, pauseReason, pausedAction, bannerText } = require("./run.js");

test("score time runs through pauses, driving time does not", () => {
  const v = { state: "paused", scored_s: 10, elapsed_s: 6, red_wait_s: 2, message: "ESP32 reset: paused; Resume calibrates the gyro and continues" };
  assert.deepStrictEqual(runTimers(v, 1.5), { scored: 11.5, elapsed: 6, red: 2 });
  assert.deepStrictEqual(runTimers({ ...v, state: "running" }, 1.5), { scored: 11.5, elapsed: 7.5, red: 2 });
});
test("red wait: score time and driving time hold, red wait runs", () => {
  assert.deepStrictEqual(runTimers({ state: "waiting_light", scored_s: 10, elapsed_s: 6, red_wait_s: 2 }, 1), { scored: 10, elapsed: 6, red: 3 });
});
test("finished runs do not count on", () => {
  assert.deepStrictEqual(runTimers({ state: "done", scored_s: 40, elapsed_s: 30, red_wait_s: 5 }, 9), { scored: 40, elapsed: 30, red: 5 });
});
test("old robotd without scored_s", () => {
  assert.strictEqual(runTimers({ state: "running", elapsed_s: 3 }, 1).scored, null);
});
test("pause reason shown only while paused", () => {
  assert.strictEqual(pauseReason({ state: "paused", message: "arm lost mid-grab: stopped, run paused" }), "arm lost mid-grab: stopped, run paused");
  assert.strictEqual(pauseReason({ state: "paused" }), "paused");
  assert.strictEqual(pauseReason({ state: "running", message: "x" }), null);
});
test("assisted 'press Next' pause: banner button sends next, other pauses resume", () => {
  assert.strictEqual(pausedAction({ state: "paused", message: "press Next: in3" }), "next");
  assert.strictEqual(pausedAction({ state: "paused", message: "ESP32 reset: paused" }), "resume");
  assert.strictEqual(pausedAction({ state: "running", message: "press Next: in3" }), "resume");
  assert.strictEqual(pausedAction(null), "resume");
});
test("red-light banner says 'red light' once", () => {
  assert.strictEqual(bannerText({ state: "waiting_light", message: "red light: waiting for green" }, null), "WAITING LIGHT: red light: waiting for green");
  assert.strictEqual(bannerText({ state: "waiting_light", message: "red light during in3: aborting the leg, waiting for green" }, null), "WAITING LIGHT: red light during in3: aborting the leg, waiting for green");
  assert.strictEqual(bannerText({ state: "waiting_light" }, null), "WAITING LIGHT: red light");
  assert.strictEqual(bannerText({ state: "running", message: "leg in3" }, null), "RUNNING: leg in3");
  assert.strictEqual(bannerText({ state: "paused", message: "press Next: in3" }, "press Next: in3"), "PAUSED");
  assert.strictEqual(bannerText({}, null), "?");
});
