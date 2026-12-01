"use strict";
// node --test: Pi + link tab "Turn off Pi" flow (confirm, refused during a run, force).
const test = require("node:test");
const assert = require("node:assert");
const { turnOffPi } = require("./status.js");

function fake(replies, answers) {
  const sent = [], asked = [];
  return {
    sent, asked,
    ask: t => { asked.push(t); return answers.shift(); },
    send: async o => { sent.push(o); return replies.shift(); },
  };
}

test("cancel at the confirm sends nothing", async () => {
  const f = fake([], [false]);
  assert.strictEqual(await turnOffPi(f.ask, f.send), "");
  assert.deepStrictEqual(f.sent, []);
  assert.match(f.asked[0], /Turn off the Pi\? The arm goes limp\./);
});
test("confirm sends shutdown and shows the wait message", async () => {
  const f = fake([{ t: "shutdown", ok: true, msg: "Pi shutting down, wait ~20 s before unplugging" }], [true]);
  assert.match(await turnOffPi(f.ask, f.send), /wait ~20 s/);
  assert.deepStrictEqual(f.sent, [{ t: "shutdown" }]);
});
test("run active: asks again, then sends force", async () => {
  const f = fake([{ t: "error", run_active: true, msg: "a auto run is active (running)" }, { t: "shutdown", ok: true, msg: "ok" }], [true, true]);
  assert.strictEqual(await turnOffPi(f.ask, f.send), "ok");
  assert.deepStrictEqual(f.sent, [{ t: "shutdown" }, { t: "shutdown", force: true }]);
  assert.match(f.asked[1], /run is active/);
});
test("run active and the second confirm is cancelled: no force sent", async () => {
  const f = fake([{ t: "error", run_active: true, msg: "a run is active" }], [true, false]);
  assert.match(await turnOffPi(f.ask, f.send), /^not turned off/);
  assert.deepStrictEqual(f.sent, [{ t: "shutdown" }]);
});
test("other errors are shown, never retried with force", async () => {
  const f = fake([{ t: "error", msg: "view only: another browser is driving" }], [true]);
  assert.strictEqual(await turnOffPi(f.ask, f.send), "not turned off: view only: another browser is driving");
  assert.strictEqual(f.sent.length, 1);
});
