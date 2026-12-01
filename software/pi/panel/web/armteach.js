"use strict";
// armteach.js: pure logic for the Arm tab's Teach mode (no DOM). Loaded by the page (window.ArmTeach) and by
// node tests (module.exports). Contract: pi/panel/README.md "Arm teach". The panel server owns the arm state
// (GET /arm_teach, SSE arm_state); this file only plans the next command and explains refusals.
// Speed rule (same as g5panel.py): at most RATE_DEG_S on any joint, at least 200 ms, at most 65535 ms.
// RATE_DEG_S is the AVERAGE over the ramp: the firmware eases in and out (smoothstep), so a joint peaks at
// 1.5 x that = 45 deg/s, still under the model's max_deg_per_s (60).
(function () {
const RATE_DEG_S = 30;
const MIN_MS = 200, MAX_MS = 65535;
const ORDER = ["base", "shoulder", "elbow", "wrist", "wrist_roll", "gripper"];
const LABEL = { base: "Base", shoulder: "Shoulder", elbow: "Elbow", wrist: "Wrist pitch", wrist_roll: "Wrist roll", gripper: "Gripper" };
const SHORT = { base: "B", shoulder: "S", elbow: "E", wrist: "WP", wrist_roll: "WR", gripper: "G" };
const DEFAULT_WAKE_ORDER = ["shoulder", "elbow", "wrist", "wrist_roll", "base", "gripper"];
const QUICK_NAMES = ["ready", "reach", "lower", "close", "lift", "carry", "set down", "open", "back off"];
const NAME_RE = /^[A-Za-z0-9 _.,:;()+-]{1,40}$/;

const usPerDeg = m => (m && +m.us_per_deg) || 11.111;
const usPerS = m => RATE_DEG_S * usPerDeg(m);
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
const label = name => LABEL[name] || name;

// Joint limits from the model (min_us/max_us inside pulse_limits).
function limits(m, j) {
  const pl = (m && m.pulse_limits) || [400, 2700];
  return [Math.max(pl[0], j.min_us == null ? pl[0] : +j.min_us), Math.min(pl[1], j.max_us == null ? pl[1] : +j.max_us)];
}
// The six rows in display order: base, shoulder, elbow, wrist pitch, wrist roll, gripper (others after).
function rows(m) {
  const js = (m && m.joints) || [];
  const named = ORDER.map(n => js.find(j => j.name === n)).filter(Boolean);
  const rest = js.filter(j => !ORDER.includes(j.name) && j.ch >= 0 && j.ch < 6);
  return named.concat(rest).map(j => { const [lo, hi] = limits(m, j); return { name: j.name, label: label(j.name), ch: j.ch, lo, hi, joint: j }; });
}
const rowByName = (m, name) => rows(m).find(r => r.name === name) || null;

// ---------- arm state from the server, plus a client-side ramp estimate
// st = {"t":"arm_state","state":[6],"us":[6],"last_us":[6|null],"moving_until":s|null,"why","ts":s}.
// The ramp of a channel restarts only when its target or power changes; it runs from where we estimate
// the joint is now to the new target, over moving_until - ts (the server's own ramp time).
function track(prev, st, nowMs) {
  if (!st || !Array.isArray(st.state) || !Array.isArray(st.us)) return prev || null;
  const dur = st.moving_until && st.ts ? Math.max(0, (st.moving_until - st.ts) * 1000) : 0;
  const out = { state: st.state.slice(0, 6), us: st.us.slice(0, 6).map(x => +x || 0), last_us: (st.last_us || []).slice(0, 6), why: st.why || "", ramp: [], at: nowMs };
  for (let ch = 0; ch < 6; ch++) {
    const to = out.us[ch];
    if (prev && prev.state[ch] === out.state[ch] && prev.us[ch] === to && prev.ramp[ch]) { out.ramp[ch] = prev.ramp[ch]; continue; }
    const from = prev && prev.state[ch] === "on" && out.state[ch] === "on" ? estimate(prev, ch, nowMs) : to;
    out.ramp[ch] = { from, to, t0: nowMs, dur: from === to ? 0 : dur };
  }
  return out;
}
// Where channel ch is now (us), by the last ramp. 0 when it is not powered.
function estimate(tr, ch, nowMs) {
  if (!tr || tr.state[ch] !== "on") return 0;
  const r = tr.ramp[ch];
  if (!r || !(r.dur > 0)) return tr.us[ch];
  const f = clamp((nowMs - r.t0) / r.dur, 0, 1);
  return r.from + (r.to - r.from) * f * f * (3 - 2 * f);  // smoothstep in time, like the firmware ramp
}
function moving(tr, nowMs) {
  if (!tr) return false;
  return tr.ramp.some(r => r && r.dur > 0 && nowMs - r.t0 < r.dur);
}
// Shortest ramp (ms) that keeps every joint at or under RATE_DEG_S: channels that are 0 at either end
// are ignored (a woken joint jumps, a limp one stays limp).
function minDuration(m, fromUs, toUs) {
  let worst = 0;
  for (let ch = 0; ch < 6; ch++) {
    const a = +fromUs[ch] || 0, b = +toUs[ch] || 0;
    if (a && b) worst = Math.max(worst, Math.abs(b - a));
  }
  return Math.round(clamp(Math.ceil(worst / usPerS(m) * 1000), MIN_MS, MAX_MS));
}
const statesOf = tr => tr ? tr.state : ["unknown", "unknown", "unknown", "unknown", "unknown", "unknown"];
function namesWhere(m, tr, pred) { return rows(m).filter(r => pred(statesOf(tr)[r.ch])).map(r => r.name); }
function unknownMsg(tr) {
  return "arm state unknown (" + ((tr && tr.why) || "no arm state from the panel yet") + "): press STOP (limp) first, then wake joints one by one";
}
const anyUnknown = tr => statesOf(tr).some(s => s !== "on" && s !== "limp");

// ---------- commands
// teach_joint for one joint. Returns {cmd} or {error}. NEVER a pulse for a limp joint without wake: true.
function planJoint(m, tr, name, us, opts) {
  opts = opts || {};
  const r = rowByName(m, name);
  if (!r) return { error: "no joint " + name + " in the arm model" };
  if (anyUnknown(tr)) return { error: unknownMsg(tr) };
  us = Math.round(+us || 0);
  if (us === 0) return { cmd: { t: "teach_joint", ch: r.ch, us: 0 } };
  if (us < r.lo || us > r.hi) return { error: r.label + ": " + us + " us is outside " + r.lo + ".." + r.hi };
  if (tr.state[r.ch] === "limp") {
    if (!opts.wake) return { error: r.label + " is limp: press Wake (it jumps to " + us + " at full speed)" };
    return { cmd: { t: "teach_joint", ch: r.ch, us, wake: true } };
  }
  const now = opts.nowMs || 0, from = [], to = [];
  for (let ch = 0; ch < 6; ch++) { from[ch] = estimate(tr, ch, now); to[ch] = ch === r.ch ? us : (tr.state[ch] === "on" ? tr.us[ch] : 0); }
  return { cmd: { t: "teach_joint", ch: r.ch, us, duration_ms: minDuration(m, from, to) } };
}
// Why "Go to" is not possible now ("" = it is).
function goToReason(m, tr) {
  if (anyUnknown(tr)) return "arm state unknown: press LIMP ALL, then wake the joints";
  const limp = namesWhere(m, tr, s => s !== "on");
  return limp.length ? "wake " + limp.map(label).join(", ") + " first" : "";
}
// teach_pose to a saved position (us by channel). Returns {cmd, ms} or {error}.
function planPose(m, tr, usByCh, nowMs) {
  const why = goToReason(m, tr);
  if (why) return { error: why };
  if (!Array.isArray(usByCh) || usByCh.length < 6) return { error: "position has no 6 pulses" };
  const to = usByCh.slice(0, 6).map(x => Math.round(+x || 0));
  for (const r of rows(m)) if (!(to[r.ch] >= r.lo && to[r.ch] <= r.hi)) return { error: r.label + ": " + to[r.ch] + " us is outside " + r.lo + ".." + r.hi };
  const from = [0, 1, 2, 3, 4, 5].map(ch => estimate(tr, ch, nowMs || 0));
  const ms = minDuration(m, from, to);
  return { cmd: { t: "teach_pose", us: to, duration_ms: ms }, ms };
}
// Why Save is not possible now ("" = it is).
function saveReason(m, tr, name) {
  if (anyUnknown(tr)) return "arm state unknown: press LIMP ALL, then wake all six joints";
  const limp = namesWhere(m, tr, s => s !== "on");
  if (limp.length) return "wake all six joints first: " + limp.map(label).join(", ") + " limp";
  if (name != null && !NAME_RE.test(name)) return name ? "name: 1-40 letters, digits, space or _.,:;()+-" : "type a name or tap a chip";
  return "";
}

// ---------- slider values
function nudge(us, delta, lo, hi) { return clamp(Math.round((+us || 0) + delta), lo, hi); }
// Nudge buttons per joint. The gripper gets small steps (owner: find the "jaws just meet" value; past it the servo stalls hot).
const GRIP_STEP_MAX = 25, GRIP_WARN_US = 1200;
function nudgeSteps(name) { return name === "gripper" ? [-GRIP_STEP_MAX, -10, 10, GRIP_STEP_MAX] : [-50, -10, 10, 50]; }
// A key nudge (+-10, Shift +-50) limited to the joint's biggest button step.
function stepFor(name, delta) { const s = nudgeSteps(name), max = s[s.length - 1]; return Math.sign(delta) * Math.min(Math.abs(delta), max); }
// Warning text for the gripper above GRIP_WARN_US ("" otherwise).
function gripWarn(name, us) { return name === "gripper" && us > GRIP_WARN_US ? "above " + GRIP_WARN_US + ": jaws may stall (servo gets hot)" : ""; }
// Default "wake at" value: last pulse the panel sent (kept after limp), else the model's ready pose, else zero/open.
function wakeDefault(m, name, tr) {
  const r = rowByName(m, name);
  if (!r) return 0;
  const last = tr && tr.last_us ? +tr.last_us[r.ch] : 0;
  const ready = ((m.poses || []).find(p => p.name === "ready") || {}).us || {};
  const v = last || +ready[name] || +r.joint.zero_us || +r.joint.open_us || Math.round((r.lo + r.hi) / 2);
  return clamp(Math.round(v), r.lo, r.hi);
}
// Wake-all order: robot.toml [arm] wake_order (GET /arm_sequences) if it names joints we have, else the default.
function wakeOrder(m, seqs) {
  const have = rows(m).map(r => r.name);
  const want = seqs && Array.isArray(seqs.wake_order) && seqs.wake_order.length ? seqs.wake_order : DEFAULT_WAKE_ORDER;
  const out = want.filter(n => have.includes(n));
  for (const n of have) if (!out.includes(n)) out.push(n);
  return out;
}

// ---------- keyboard
// True when the key goes to a text field (core.js rule: text/number inputs, textareas; plus selects).
function isTyping(target) {
  if (!target) return false;
  const tag = target.tagName;
  if (tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable) return true;
  return tag === "INPUT" && !["range", "checkbox", "radio", "button", "submit"].includes(String(target.type || "text").toLowerCase());
}
// Key -> {kind: "select", step: -1|1} | {kind: "pick", index: 0..5} | {kind: "nudge", delta}. null = not ours.
// Never a wake: waking is a button press only.
function keyAction(e) {
  if (!e || e.ctrlKey || e.metaKey || e.altKey || isTyping(e.target)) return null;
  switch (e.key) {
    case "ArrowUp": return { kind: "select", step: -1 };
    case "ArrowDown": return { kind: "select", step: 1 };
    case "ArrowLeft": return { kind: "nudge", delta: e.shiftKey ? -50 : -10 };
    case "ArrowRight": return { kind: "nudge", delta: e.shiftKey ? 50 : 10 };
  }
  if (!e.shiftKey && /^[1-6]$/.test(e.key || "")) return { kind: "pick", index: +e.key - 1 };
  return null;
}

// ---------- text
function pulsesText(m, us) {
  return rows(m).map(r => SHORT[r.name] ? SHORT[r.name] + " " + (us[r.ch] || 0) : r.name + " " + (us[r.ch] || 0)).join(" · ");
}
const secs = ms => (ms / 1000).toFixed(ms < 10000 ? 1 : 0) + " s";

const API = { RATE_DEG_S, MIN_MS, MAX_MS, ORDER, LABEL, QUICK_NAMES, DEFAULT_WAKE_ORDER, NAME_RE, usPerDeg, usPerS, limits, rows, rowByName, label,
  track, estimate, moving, minDuration, planJoint, planPose, goToReason, saveReason, nudge, nudgeSteps, stepFor, gripWarn, GRIP_WARN_US, wakeDefault, wakeOrder, isTyping, keyAction, pulsesText, secs, unknownMsg };
if (typeof module !== "undefined") module.exports = API; else window.ArmTeach = API;
})();
