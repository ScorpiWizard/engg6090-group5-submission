// node --test pi/panel/web/test_colour.cjs
"use strict";
// Test tab: robotd's classified colour state beside the raw counts (point 5).
const test = require("node:test");
const assert = require("node:assert/strict");
const { colourLightText } = require("./test.js");

test("classified state and conf shown", () => {
  assert.equal(colourLightText({ state: "red", conf: 0.8 }), "reads red (0.80)");
  assert.equal(colourLightText({ state: "green", conf: 1 }), "reads green (1.00)");
  assert.equal(colourLightText({ state: "none", conf: 0.4 }), "reads none (0.40)");
  assert.equal(colourLightText({ state: "sat", conf: 1 }), "reads SATURATED (1.00)");
});
test("extra keys and a wrapped object are fine", () => {
  assert.equal(colourLightText({ state: "red", conf: 0.6, votes: 3, extra: "x" }), "reads red (0.60)");
  assert.equal(colourLightText({ data: { state: "green", conf: 0.6 }, age_ms: 40 }), "reads green (0.60)");
  assert.equal(colourLightText({ state: "red" }), "reads red");
});
test("nothing extra when null or absent (older robotd)", () => {
  assert.equal(colourLightText(null), "");
  assert.equal(colourLightText(undefined), "");
  assert.equal(colourLightText({}), "");
  assert.equal(colourLightText("red"), "");
});
