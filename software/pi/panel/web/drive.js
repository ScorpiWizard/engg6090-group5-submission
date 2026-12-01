// G5 panel: Drive tab (#tab-drive). Keyboard / pointer pad / gamepad teleop, link watch,
// interlock switches, Pick up bottle, Record, assisted leg helpers.
// Everything lives inside one top-level name (G5Drive) so it cannot clash with the other
// classic <script defer> modules that share the page's global scope.
// Pure logic first (exported for node tests); DOM code only when document exists.
"use strict";
const G5Drive = (function () {
  "use strict";

  // ---------------------------------------------------------------- pure logic
  const RAMP_V = 600;      // mm/s^2: max rise rate of |v| (throttle)
  const RAMP_W = 360;      // deg/s^2: max rise rate of |w| (steering in)
  const BRAKE_V = 1500;    // mm/s^2: slowing down / letting go / reversing (200 mm/s -> 0 in 0.13 s, ~13 mm)
  const BRAKE_W = 1200;    // deg/s^2: steering back to centre (90 deg/s -> 0 in 0.08 s)
  const BRAKE_MAX_S = 0.3; // at high speed brake harder: rate >= |v| / 0.3 s (1000 mm/s -> 0 in ~0.5 s)
  const DEADZONE = 0.12;
  const LEG_ID_FIRST = 50001, LEG_ID_LAST = 65534;
  const NO_DRIVE_RE = /unknown|unsupported|not supported|built without|no motion/i;

  const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
  const sgn = x => (x > 0 ? 1 : x < 0 ? -1 : 0);

  // Deadzone, then rescale so the output still reaches 1 at full deflection.
  function deadzone(x, dz) {
    if (dz === undefined) dz = DEADZONE;
    const a = Math.abs(x);
    if (!(a > dz)) return 0;
    return sgn(x) * clamp((a - dz) / (1 - dz), 0, 1);
  }
  // Expo: amount 0 = linear, 1 = sign(x)*x^2 (default).
  function expo(x, amount) {
    if (amount === undefined) amount = 1;
    const a = Math.abs(x);
    return sgn(x) * ((1 - amount) * a + amount * a * a);
  }
  function shapeAxis(x, dz, amount) { return expo(deadzone(clamp(+x || 0, -1, 1), dz), amount); }

  // Keys held ("f","b","l","r") -> {fwd, turn} in -1..1, turn + = left (CCW). Keys combine:
  //   W+A / W+D = forward arc, S+A / S+D = reverse arc, W+S and A+D cancel each other.
  //   A or D alone = spin in place at the full Turn rate; in an arc the turn is ARC_TURN of it (softer).
  //   Reversing steers like a car: S+A backs toward the robot's left rear (nose swings right, w < 0).
  //   slow (Shift held) scales both by SLOW_SCALE.
  const ARC_TURN = 0.5;
  const SLOW_SCALE = 0.4;
  function keysToInput(held, slow) {
    const h = k => (held.has ? held.has(k) : held.indexOf(k) >= 0) ? 1 : 0;
    const fwd = h("f") - h("b"), lr = h("l") - h("r");
    const turn = fwd && lr ? lr * ARC_TURN * sgn(fwd) : lr;
    const k = slow ? SLOW_SCALE : 1;
    return { fwd: fwd * k, turn: turn * k };
  }
  // Standard-mapping gamepad axes -> {fwd, turn}. Left stick Y forward, right stick X turn
  // (axes[0] when the pad has fewer than 3 axes). Stick RIGHT gives NEGATIVE turn (+ = left).
  function padToInput(axes, dz, amount) {
    const ax = axes || [];
    const tx = ax.length >= 3 ? ax[2] : ax[0];
    return { fwd: shapeAxis(-(ax[1] || 0), dz, amount), turn: shapeAxis(-(tx || 0), dz, amount) };
  }
  // {fwd, turn} in -1..1 -> target {v (mm/s), w (deg/s)}; scale = link clamp (1, 0.5 or 0).
  function inputToVW(inp, vmax, wmax, scale) {
    if (scale === undefined) scale = 1;
    return { v: clamp(inp.fwd, -1, 1) * vmax * scale, w: clamp(inp.turn, -1, 1) * wmax * scale };
  }
  // One axis, one tick. Speeding up: at most rate. Slowing down, letting go or reversing: brake at
  // max(brake, |cur| / BRAKE_MAX_S) through 0, then speed up the other way (rest of the same tick).
  // brake undefined = slow down / stop / reverse at once (no glide).
  function rampStep(cur, target, rate, dt, brake) {
    dt = Math.max(0, dt);
    if (cur !== 0 && (sgn(cur) !== sgn(target) || Math.abs(target) < Math.abs(cur))) {
      const goal = sgn(cur) === sgn(target) ? target : 0;
      const down = brake === undefined ? Infinity : Math.max(brake, Math.abs(cur) / BRAKE_MAX_S) * dt;
      if (Math.abs(cur - goal) > down) return cur - sgn(cur) * down;
      cur = goal;
      if (cur === target) return target;
    }
    const step = rate * dt;
    return Math.abs(target - cur) <= step ? target : cur + sgn(target - cur) * step;
  }
  // Both axes, one tick, with braking (letting go glides to 0 in a fraction of a second).
  // arc (keys W+A etc.): steer like a car, at a fixed curvature: w = target.w * v / target.v, so the
  // path radius stays the same while speed builds up or brakes (no spin at the start of an arc).
  function rampVW(cur, target, dt, arc) {
    const v = rampStep(cur.v, target.v, RAMP_V, dt, BRAKE_V);
    const wt = arc && target.v ? target.w * clamp(v / target.v, -1, 1) : target.w;
    return { v, w: rampStep(cur.w, wt, RAMP_W, dt, BRAKE_W) };
  }
  // The wire command (ints).
  function driveMsg(vw) { return { t: "drive", v_mm_s: Math.round(vw.v) || 0, w_dps: Math.round(vw.w) || 0 }; }

  // Caps from the panel server's "panel" SSE object (motor_cap 10000 = 100 %, drive_cap [v_mm_s, w_dps],
  // max_speed_pct). Missing or bad fields keep the defaults. Used for slider maxima and the motors duty cap.
  const DEFAULT_CAPS = { motorPct: 100, v: 1000, w: 360, pct: 100 };
  function capsFromPanel(o, prev) {
    const c = Object.assign({}, prev || DEFAULT_CAPS);
    if (!o) return c;
    const num = x => typeof x === "number" && isFinite(x);
    if (num(o.motor_cap)) c.motorPct = clamp(o.motor_cap / 100, 1, 100);
    if (Array.isArray(o.drive_cap)) {
      if (num(o.drive_cap[0])) c.v = clamp(Math.round(o.drive_cap[0]), 50, 5000);
      if (num(o.drive_cap[1])) c.w = clamp(Math.round(o.drive_cap[1]), 30, 1440);
    }
    if (num(o.max_speed_pct)) c.pct = clamp(o.max_speed_pct, 1, 100);
    if (typeof o.cap_source === "string" && o.cap_source) c.source = o.cap_source.slice(0, 40);
    return c;
  }
  // Caps line for the Drive tab, e.g. "cap 100 % (default): 1000 mm/s, 360 deg/s, motors 100 %".
  function capsText(c) {
    const r = x => Math.round(x * 10) / 10;
    return "cap " + r(c.pct) + " %" + (c.source ? " (" + c.source + ")" : "") + ": " + c.v + " mm/s, " + c.w + " deg/s, motors " + r(c.motorPct) + " %";
  }
  // Motors fallback. duty % = min(cap %, vmax/10) (200 mm/s -> 20 %); cap % = motor_cap/100 (default 100).
  function dutyPct(vmax, capPct) {
    if (capPct === undefined) capPct = DEFAULT_CAPS.motorPct;
    return Math.min(capPct, Math.max(0, vmax) / 10);
  }
  // Mixed like the old page: left = f + t_right, right = f - t_right, t_right = -turn.
  function motorsMix(fwd, turn, vmax, capPct) {
    const d = dutyPct(vmax, capPct) * 100, tr = -turn;
    return { t: "motors", left: Math.round(clamp(fwd + tr, -1, 1) * d) || 0, right: Math.round(clamp(fwd - tr, -1, 1) * d) || 0 };
  }
  // Ramped/scaled v,w back to fractions, then mixed (so ramp and link clamp also apply in motors mode).
  function motorsFromVW(vw, vmax, wmax, capPct) {
    return motorsMix(vmax ? vw.v / vmax : 0, wmax ? vw.w / wmax : 0, vmax, capPct);
  }
  // One-wheel test buttons: "L+","L-","R+","R-" -> raw motors at duty % (duty slider), capped at cap %.
  function wheelMsg(wheel, duty, scale, capPct) {
    if (scale === undefined) scale = 1;
    if (capPct === undefined) capPct = DEFAULT_CAPS.motorPct;
    const d = Math.round(clamp(duty, 0, capPct) * 100 * scale) * (wheel[1] === "+" ? 1 : -1) || 0;
    return wheel[0] === "L" ? { t: "motors", left: d, right: 0 } : { t: "motors", left: 0, right: d };
  }
  // True when robotd cannot take {"t":"drive"} and the page must use raw motors.
  function needsMotors(robotdApi) { return typeof robotdApi === "number" && robotdApi < 2; }
  // robotd/panel refusal while an auto/assisted run started by another client is going.
  function runActiveRefusal(reply) {
    if (!reply || reply.t !== "error") return null;
    const m = String(reply.msg || "");
    return /a run is active/i.test(m) ? m : null;
  }
  function isNoDriveError(reply) {
    const m = String((reply && reply.msg) || "");
    // "ESP32 link down: ..." is a link problem, not a missing command: no fallback for it.
    return !!reply && reply.t === "error" && !/link down/i.test(m) && NO_DRIVE_RE.test(m);
  }

  // Link watch. rtt = last good RTT in ms (null = none yet), missed = timeouts in a row,
  // prev = last decision. Returns "wait" | "ok" | "half" | "stop".
  // After "stop" it needs one clean ping (<= 250 ms) before driving again.
  function linkDecision(rtt, missed, prev) {
    if (missed >= 3) return "stop";
    if (rtt === null || rtt === undefined) return missed > 0 ? (missed >= 2 ? "stop" : "wait") : "wait";
    if (rtt > 500) return "stop";
    if (prev === "stop" && (missed > 0 || rtt > 250)) return "stop";
    if (missed >= 2 || rtt > 250) return "half";
    return "ok";
  }
  // Gamepad freeze (M6): a pad that stops reporting keeps its last state and the same p.timestamp.
  // lastTs = last timestamp seen, lastChangeAt = when it last changed (same clock as now).
  // A pad without a usable timestamp (0 / missing) is never called stalled.
  const PAD_STALL_MS = 300;
  function padStalled(lastTs, lastChangeAt, now, ms) {
    if (ms === undefined) ms = PAD_STALL_MS;
    if (typeof lastTs !== "number" || !isFinite(lastTs) || lastTs <= 0) return false;
    if (typeof lastChangeAt !== "number" || !isFinite(lastChangeAt)) return false;
    return now - lastChangeAt > ms;
  }
  // Held drive keys + stuck-key guard (M7). The OS auto-repeats only the NEWEST held key: holding W and
  // pressing A stops W's repeats, and releasing A does not restart them. So only the newest key (the
  // "owner") can be timed: owner silent for more than ms with no keyup = its keyup was lost -> drop ALL
  // held keys. Once the owner is released (or another key is pressed) nothing repeats any more, and the
  // keys still held stay held until their keyup, Cmd, blur, hidden tab or STOP.
  // Before its first auto-repeat a key gets KEY_FIRST_REPEAT_MS (the slowest macOS "Delay until repeat"
  // is 1.8 s), after that KEY_STALE_MS. If a dropped key turns out to be still held (a keyup or a
  // repeat for it arrives later), this computer's repeat is off or slower: stop timing for the session.
  const KEY_STALE_MS = 600;
  const KEY_FIRST_REPEAT_MS = 2000;
  function keyTracker() { return { held: new Set(), owner: null, ownerAt: 0, repeated: false, dropped: new Set(), untimed: false }; }
  // keydown (first press or auto-repeat). True if the key was not held before.
  function keyDown(tr, code, t, isRepeat) {
    const fresh = !tr.held.has(code);
    if (isRepeat && fresh && tr.dropped.has(code)) tr.untimed = true;
    tr.dropped.delete(code);
    tr.held.add(code); tr.owner = code; tr.ownerAt = t; tr.repeated = !fresh;
    return fresh;
  }
  // keyup. True if the key was held.
  function keyUp(tr, code) {
    if (tr.owner === code) tr.owner = null;
    if (!tr.held.has(code) && tr.dropped.has(code)) tr.untimed = true;
    tr.dropped.delete(code);
    return tr.held.delete(code);
  }
  // Some other key went down (Shift, a letter): the OS repeat moves to it, so stop timing.
  function keyOther(tr) { tr.owner = null; }
  function keyClear(tr) { tr.held.clear(); tr.owner = null; }
  // Codes to treat as released now: all held keys if the owner went silent, else none.
  function keyStale(tr, now, ms) {
    if (ms === undefined) ms = tr.repeated ? KEY_STALE_MS : KEY_FIRST_REPEAT_MS;
    if (tr.untimed || tr.owner === null || !tr.held.has(tr.owner) || now - tr.ownerAt <= ms) return [];
    return Array.from(tr.held);
  }
  // Drop the stale keys (remembered, to learn from a late keyup or repeat). Returns them.
  function keyExpire(tr, now) {
    const gone = keyStale(tr, now);
    for (const c of gone) tr.dropped.add(c);
    if (gone.length) keyClear(tr);
    return gone;
  }
  function isMetaKey(e) { return !!e && (e.code === "MetaLeft" || e.code === "MetaRight" || e.key === "Meta"); }
  function linkScale(decision) { return decision === "ok" ? 1 : decision === "half" ? 0.5 : 0; }

  // Leg helpers.
  function nextLegId(id) { const n = (id | 0) + 1; return n < LEG_ID_FIRST || n > LEG_ID_LAST ? LEG_ID_FIRST : n; }
  function followWallLeg(id, frontMm, vmax) {
    return { t: "leg", id: id, kind: "follow_wall", side: "auto", setpoint_mm: 0,
      stop: { type: "front_wall", mm: Math.round(frontMm) }, speed_mm_s: Math.round(vmax),
      timeout_ms: 15000, max_dist_mm: 3000 };
  }
  function straightLeg(id, mm, vmax) {
    const d = Math.round(mm);
    return { t: "leg", id: id, kind: "straight", stop: { type: "distance", mm: d }, speed_mm_s: Math.round(vmax),
      timeout_ms: 10000, max_dist_mm: d + 200 };
  }
  function reverseLeg(id, mm) {
    return { t: "leg", id: id, kind: "reverse", mm: Math.round(mm), speed_mm_s: 100 };
  }
  function scanAimLeg(id) {
    return { t: "leg", id: id, kind: "scan_aim", half_width_deg: 12, max_range_mm: 800 };
  }
  // Plain words for a leg_done of one of our helper legs.
  function legDoneText(kind, o) {
    const res = String(o.result);
    if (kind === "scan_aim" && /SensorLost/i.test(res)) return "nothing found within 800 mm (" + res + ")";
    if (kind === "scan_aim" && /Refused/i.test(res)) return "refused: remove ToF film + set tof.range_trusted = 1 (" + res + ")";
    const yaw = typeof o.yaw_deg === "number" ? o.yaw_deg.toFixed(1) : o.yaw_deg;
    if (kind === "scan_aim") return res + ", aimed " + yaw + " deg, " + o.ms + " ms";
    if (kind === "reverse") return res + ", backed " + Math.abs(+o.dist_mm || 0) + " mm, " + o.ms + " ms";
    return res + ", " + o.dist_mm + " mm, " + yaw + " deg, " + o.ms + " ms";
  }
  function turnLeg(id, deg) {
    return { t: "leg", id: id, kind: "turn", turn_deg: deg, speed_mm_s: 150, timeout_ms: 6000, max_dist_mm: 0 };
  }

  // Human text for what is going out.
  function describeSend(msg) {
    if (!msg) return "nothing";
    if (msg.t === "drive") return "drive v " + msg.v_mm_s + " w " + msg.w_dps;
    if (msg.t === "motors") return "motors L " + msg.left + " R " + msg.right;
    return JSON.stringify(msg);
  }
  // Is the key event aimed at a text field? (range/checkbox/button do not count)
  function isTypingTarget(t) {
    if (!t) return false;
    if (t.isContentEditable) return true;
    const tag = String(t.tagName || "").toUpperCase();
    if (tag === "TEXTAREA" || tag === "SELECT") return true;
    if (tag !== "INPUT") return false;
    const ty = String(t.type || "text").toLowerCase();
    return ["range", "checkbox", "radio", "button", "submit", "reset", "color"].indexOf(ty) < 0;
  }
  // Grab error -> clear words.
  function grabErrorText(msg) {
    const m = String(msg || "");
    if (/unknown t\b/i.test(m)) return "This robotd has no grab command yet (" + m + ").";
    if (/pca9685|servo driver|servo|arm/i.test(m) && /unavail|missing|not found|dead|built without|no arm|refus/i.test(m))
      return "Arm not available: the servo board (PCA9685) is missing or the firmware has no arm. (" + m + ")";
    if (/view only|403/i.test(m)) return "Another browser is driving: this page is view only.";
    if (/down|not reachable|link/i.test(m)) return "Robot not reachable: " + m;
    return "Grab refused: " + m;
  }


  // ---------------------------------------------------------------- Drive tab arm buttons (pure)
  // 2026-11-26: the Drive tab shows exactly four arm controls: Rest (the balanced "ready" pose),
  // Pick up bottle (robotd grab macro), Let go bottle (panel release macro, g5panel.py {"t":"release"}: onto the
  // stand) and Drop on floor (the same macro with {"where":"floor"}: robot.toml [arm] floor_release_sequence).
  // Rule: the arm NEVER points straight up, so no button may send such a pose (pointsStraightUp).
  const ARM_BUTTONS = [
    { id: "rest", label: "Rest", kind: "pose", pose: "ready" },
    { id: "pick", label: "Pick up bottle", kind: "grab" },
    { id: "drop", label: "Let go bottle", kind: "release" },
    { id: "floor", label: "Drop on floor", kind: "release", where: "floor" },
  ];
  const HOLD_TOL_US = 15;      // same tolerance as the server's release check
  const UP_DEG = 20;           // upper arm AND forearm both within this of vertical = straight up
  function modelPose(m, name) { return ((m && m.poses) || []).find(p => p.name === name) || null; }
  // {joint: us} -> [6] by PCA channel (joint.ch); missing = 0.
  function usByChannel(m, usByJoint) {
    const out = [0, 0, 0, 0, 0, 0];
    for (const j of (m && m.joints) || []) if (j.ch >= 0 && j.ch < 6) out[j.ch] = Math.round(+((usByJoint || {})[j.name]) || 0);
    return out;
  }
  function usByJointName(m, usByCh) {
    const out = {};
    for (const j of (m && m.joints) || []) if (j.ch >= 0 && j.ch < 6) out[j.name] = +(usByCh || [])[j.ch] || 0;
    return out;
  }
  function sameUs(a, b, tol) {
    if (tol === undefined) tol = HOLD_TOL_US;
    if (!a || !b) return false;
    for (let ch = 0; ch < 6; ch++) if (!(+a[ch] > 0 && +b[ch] > 0) || Math.abs(+a[ch] - +b[ch]) > tol) return false;
    return true;
  }
  // The pose the arm holds the bottle in after Pick up bottle (last of grab_sequence; dry run: last of dry_grab_sequence).
  function carryPoseNames(seqs) {
    const last = a => Array.isArray(a) && a.length ? a[a.length - 1] : null;
    return [last(seqs && seqs.grab_sequence) || "bottle_carry", last(seqs && seqs.dry_grab_sequence)].filter(Boolean);
  }
  // Straight up = upper arm and forearm both within UP_DEG of vertical (pointing up). sim = ArmSim (fk).
  function pointsStraightUp(sim, m, usByJoint) {
    const p = sim.fk(m, usByJoint).points;
    const up = (a, b) => { if (!a || !b) return false; const v = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], n = Math.hypot(v[0], v[1], v[2]);
      return n > 0 && Math.acos(Math.max(-1, Math.min(1, v[2] / n))) * 180 / Math.PI < UP_DEG; };
    return up(p.shoulder, p.elbow) && up(p.elbow, p.wrist);
  }
  // Arm phase from the panel's arm_state ({state[6], us[6], moving_until, ts}).
  // "unknown" | "limp" (all limp) | "partial" (some limp) | "moving" | "holding" | "rest" | "other"
  function armPhase(m, seqs, st, wallS) {
    if (!st || !Array.isArray(st.state) || st.state.length < 6) return "unknown";
    const s = st.state.slice(0, 6);
    if (s.some(x => x !== "on" && x !== "limp")) return "unknown";
    if (s.every(x => x === "limp")) return "limp";
    if (s.some(x => x === "limp")) return "partial";
    if (st.moving_until && (wallS === undefined ? true : st.moving_until > wallS)) return "moving";
    for (const n of carryPoseNames(seqs)) { const p = modelPose(m, n); if (p && sameUs(st.us, usByChannel(m, p.us))) return "holding"; }
    const r = modelPose(m, "ready");
    if (r && sameUs(st.us, usByChannel(m, r.us), 3)) return "rest";
    return "other";
  }
  // Enabled/why for the four buttons. c = {phase, sse, model, driving, grab, release, run, sim}
  // release = false, or which release runs (true / "stand" = Let go, "floor" = Drop on floor).
  // run = an auto/assisted run from someone else is going. Rest is refused for a straight-up "ready".
  function armButtonState(c) {
    const off = why => ({ enabled: false, why });
    const common = !c.sse ? "page not connected" : c.run ? "a run is active" : c.grab ? "Pick up bottle is running" :
      c.release ? (c.release === "floor" ? "Drop on floor is running" : "Let go bottle is running") : c.driving ? "let go of the drive keys first" : "";
    const out = {};
    // Pick up bottle: robotd wakes the arm itself; refused while a bottle is held (let go first).
    out.pick = common ? off(common) : c.phase === "holding" ? off("holding a bottle: Let go first") :
      c.phase === "moving" ? off("arm is moving") : { enabled: true, why: "" };
    out.drop = common ? off(common) : c.phase === "holding" ? { enabled: true, why: "" } :
      c.phase === "moving" ? off("arm is moving") : off("nothing to let go: Pick up bottle first");
    out.floor = common ? off(common) : c.phase === "holding" ? { enabled: true, why: "" } :   // same rules as Let go
      c.phase === "moving" ? off("arm is moving") : off("nothing to drop: Pick up bottle first");
    let rest;
    const ready = modelPose(c.model, "ready");
    if (!c.model) rest = off("arm model not loaded");
    else if (!ready) rest = off("arm model has no ready pose");
    else if (c.sim && pointsStraightUp(c.sim, c.model, ready.us)) rest = off("ready pose points straight up: refused (fix config/arm_model.json)");
    else if (common) rest = off(common);
    else if (c.phase === "unknown") rest = off("arm state unknown: press STOP (arm goes limp), then Rest");
    else if (c.phase === "holding") rest = off("holding a bottle: Let go first");
    else if (c.phase === "moving") rest = off("arm is moving");
    else if (c.phase === "rest") rest = { enabled: false, why: "arm is resting", done: true };
    else rest = { enabled: true, why: "", wake: c.phase === "limp" || c.phase === "partial" };
    out.rest = rest;
    return out;
  }
  // What the Pick up / Let go / Drop on floor buttons send (Rest sends a teach_pose to "ready", planned by ArmTeach.planPose).
  function armCmd(id, dry) {
    if (id === "pick") return dry ? { t: "grab", dry: true } : { t: "grab" };
    if (id === "drop") return { t: "release" };
    if (id === "floor") return { t: "release", where: "floor" };
    return null;
  }
  // Drive speed presets for the Drive tab's small "Drive speed" drawer (they set the Advanced Speed + Turn sliders).
  const SPEED_PRESETS = { slow: { v: 120, w: 60 }, normal: { v: 200, w: 90 }, fast: { v: 400, w: 150 } };
  const SPEED_LABEL = { slow: "Slow", normal: "Normal", fast: "Fast", custom: "Custom" };
  function speedPresetOf(v, w) {
    for (const k of Object.keys(SPEED_PRESETS)) if (SPEED_PRESETS[k].v === Math.round(v) && SPEED_PRESETS[k].w === Math.round(w)) return k;
    return "custom";
  }
  // Plain words for the arm light.
  function armLightText(phase) {
    return { unknown: ["arm ?", "warn"], limp: ["arm limp", ""], partial: ["arm part limp", "warn"], moving: ["arm moving", "warn"],
      holding: ["holding bottle", "ok"], rest: ["arm resting", "ok"], other: ["arm on", ""] }[phase] || ["arm ?", "warn"];
  }

  const pure = { RAMP_V, RAMP_W, BRAKE_V, BRAKE_W, BRAKE_MAX_S, DEADZONE, LEG_ID_FIRST, deadzone, expo, shapeAxis, keysToInput, padToInput,
    ARC_TURN, SLOW_SCALE, inputToVW, rampStep, rampVW, driveMsg, DEFAULT_CAPS, capsFromPanel, capsText, PAD_STALL_MS, padStalled, KEY_STALE_MS, KEY_FIRST_REPEAT_MS, keyExpire, keyTracker, keyDown, keyUp, keyOther, keyClear, keyStale, isMetaKey, dutyPct, motorsMix, motorsFromVW, wheelMsg, needsMotors,
    isNoDriveError, runActiveRefusal, linkDecision, linkScale, nextLegId, followWallLeg, straightLeg, turnLeg, reverseLeg, scanAimLeg, legDoneText, describeSend, isTypingTarget,
    grabErrorText, ARM_BUTTONS, HOLD_TOL_US, UP_DEG, modelPose, usByChannel, usByJointName, sameUs, carryPoseNames, pointsStraightUp, armPhase,
    armButtonState, armLightText, armCmd, SPEED_PRESETS, SPEED_LABEL, speedPresetOf };

  // ---------------------------------------------------------------- page
  if (typeof document !== "undefined" && typeof window !== "undefined" && window.G5) (function () {
    const G5 = window.G5;
    const root = document.getElementById("tab-drive");
    if (!root) return;
    const css = document.createElement("style");
    css.textContent = [
      // Drive tab = game-pad style HUD: camera on the left, drive pad + 3 arm buttons on the right.
      // Everything advanced (speed sliders, readouts, one-wheel, safety switches, assisted moves, record,
      // gamepad) sits in the collapsed "Advanced" box below, unchanged.
      "#tab-drive.on{display:flex;flex-direction:column;gap:10px}",
      ".drv-hud{display:grid;flex:1 0 auto;min-height:480px;gap:12px;grid-template-columns:minmax(0,1.55fr) minmax(300px,1fr)}",
      "@media (max-width:900px){.drv-hud{grid-template-columns:minmax(0,1fr);flex:none}}",
      ".drv-cam{position:relative;min-height:260px;background:#07090c;border:1px solid var(--line);border-radius:16px;overflow:hidden;display:flex;align-items:center;justify-content:center}",
      ".drv-cam img{width:100%;height:100%;object-fit:contain;display:block}",
      ".drv-cam img:not([src]){display:none}",
      ".drv-cam-off{color:var(--dim);text-align:center;padding:20px;font-size:15px}",
      ".drv-lights{position:absolute;left:10px;top:10px;right:10px;display:flex;flex-wrap:wrap;gap:6px;pointer-events:none}",
      ".drv-lt{display:inline-flex;align-items:center;gap:6px;padding:4px 10px 4px 8px;border-radius:999px;background:rgba(15,18,22,.82);border:1px solid #2f3742;font-size:13px;font-weight:600;color:#c9d1d9;backdrop-filter:blur(3px)}",
      ".drv-lt i{width:10px;height:10px;border-radius:50%;background:#59616c;flex:none}",
      ".drv-lt.ok i{background:var(--ok);box-shadow:0 0 8px var(--ok)}.drv-lt.warn i{background:var(--warn);box-shadow:0 0 8px var(--warn)}.drv-lt.bad i{background:var(--bad);box-shadow:0 0 8px var(--bad)}",
      ".drv-cam-tools{position:absolute;right:10px;bottom:10px;display:flex;gap:6px}",
      ".drv-cam-tools button{background:rgba(15,18,22,.82);font-size:12px;padding:4px 10px;border-radius:999px}",
      ".drv-side{display:flex;flex-direction:column;gap:12px;min-width:0;min-height:0}",
      ".drv-card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:12px 14px;transition:box-shadow .3s,border-color .3s}",
      ".drv-card h2{display:flex;align-items:center;gap:8px;margin:0 0 10px}",
      ".drv-card h2 small{margin-left:auto;font-weight:400}",
      ".drv-dpad{display:grid;grid-template-columns:repeat(3,76px);grid-template-rows:repeat(2,64px);gap:8px;justify-content:center}",
      ".drv-dpad button{font-size:24px;border-radius:14px;background:#252c36;border:1px solid #3a4350;box-shadow:0 3px 0 #10141a}",
      ".drv-dpad button:active,.drv-dpad button.held{transform:translateY(2px);box-shadow:0 1px 0 #10141a;background:var(--acc);border-color:var(--acc)}",
      ".drv-keys{text-align:center;color:var(--dim);font-size:12px;margin-top:8px}",
      ".drv-keys kbd{display:inline-block;min-width:20px;padding:1px 5px;border:1px solid #3a4350;border-bottom-width:2px;border-radius:5px;background:#11151a;color:#c9d1d9;font:11px ui-monospace,Menlo,monospace}",
      ".drv-speed{margin-top:8px;font-size:13px}.drv-speed>summary{color:var(--dim);text-align:center;list-style-position:inside}.drv-speed>summary b{color:#c9d1d9}",
      ".drv-chips{display:flex;gap:6px;justify-content:center;margin:8px 0 4px}.drv-chips button{min-width:72px;border-radius:999px;padding:5px 12px}",
      ".drv-chips button.on{background:var(--acc);border-color:var(--acc);color:#fff;font-weight:700}",
      ".drv-speed small{display:block;text-align:center}",
      ".drv-arm-btns{display:grid;grid-template-columns:1fr 1fr;gap:10px}",
      ".drv-big{min-height:64px;font-size:17px;font-weight:700;border-radius:14px;border:1px solid;box-shadow:0 3px 0 #0b0e12;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px;line-height:1.15}",
      ".drv-big small{font-size:11px;font-weight:500;color:inherit;opacity:.8}",
      ".drv-big:active:not(:disabled){transform:translateY(2px);box-shadow:0 1px 0 #0b0e12}",
      "#drv-arm-pick{background:#1d4f2e;border-color:#2f8a4c;color:#d4f7de}#drv-arm-pick:hover:not(:disabled){background:#236138}",
      "#drv-arm-drop{background:#5a4513;border-color:#9b7720;color:#ffe9b8}#drv-arm-drop:hover:not(:disabled){background:#6b5318}",
      "#drv-arm-floor{grid-column:2;grid-row:2;background:#3b2d57;border-color:#6f56a3;color:#e7ddff}#drv-arm-floor:hover:not(:disabled){background:#463569}",
      "#drv-arm-rest{grid-column:1;grid-row:2;min-height:46px;font-size:15px;background:#22344f;border-color:#3d5f91;color:#d6e4ff}#drv-arm-rest:hover:not(:disabled){background:#2a4063}",
      ".drv-arm-st{margin-top:10px;min-height:20px;font-size:13px;color:#c9d1d9}",
      ".drv-dots{display:flex;gap:5px;margin-top:6px;min-height:10px}",
      ".drv-dots i{width:10px;height:10px;border-radius:50%;background:#2f3742}.drv-dots i.on{background:var(--acc)}.drv-dots i.done{background:var(--ok)}",
      ".drv-card.drv-win{border-color:var(--ok);box-shadow:0 0 0 2px rgba(63,185,80,.35),0 0 28px rgba(63,185,80,.35)}",
      ".drv-card.drv-fail{border-color:var(--bad);box-shadow:0 0 0 2px rgba(248,81,73,.3)}",
      ".drv-toast{position:absolute;left:50%;top:44%;transform:translate(-50%,-50%) scale(.9);padding:12px 26px;border-radius:16px;background:rgba(31,77,43,.92);color:#d4f7de;font-size:26px;font-weight:800;opacity:0;transition:opacity .25s,transform .25s;pointer-events:none}",
      ".drv-toast.show{opacity:1;transform:translate(-50%,-50%) scale(1)}.drv-toast.bad{background:rgba(92,29,27,.92);color:#ffc9c5}",
      ".drv-foot{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:auto}",
      ".drv-foot button{font-size:12px;padding:5px 10px}",
      ".drv-foot .drv-sp{flex:1}",
      "#drv-adv{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:6px 12px;flex:none}",
      "#drv-adv>summary{color:var(--dim);font-weight:600;padding:4px 0}",
      "#drv-adv[open]>summary{margin-bottom:8px}",
      ".drv-grid{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(320px,1fr))}",
      ".drv-grid section{background:#181c22}",
      ".drv-grid small{display:block;margin:2px 0}.drv-grid .row small,.drv-grid h2 small,.drv-grid summary small{display:inline}",
      ".drv-sliders .row input[type=range]{flex:1 1 80px;min-width:80px}",
      ".drv-h2{margin-top:10px}",
      ".drv-banner{background:var(--bad,#f85149);color:#fff;font-weight:bold;padding:8px 12px;border-radius:8px;transition:opacity .8s;flex:none}",
      ".drv-banner.drv-fade{opacity:0}",
      ".drv-send{font-family:ui-monospace,Menlo,monospace}",
      ".drv-bar{display:inline-block;width:120px;height:8px;background:var(--line,#2c333d);border-radius:4px;position:relative;vertical-align:middle}",
      ".drv-bar i{position:absolute;top:0;bottom:0;background:var(--acc,#4c8dff);border-radius:4px}",
      ".drv-why{color:var(--bad,#f85149)}",
      "#tab-drive label{margin-right:12px}",
      "@media (prefers-reduced-motion:reduce){.drv-card,.drv-toast{transition:none}}"
    ].join("\n");
    document.head.appendChild(css);

    root.innerHTML = [
      '<div class="drv-banner" id="drv-banner" hidden></div>',
      '<div class="drv-hud">',
      '<div class="drv-cam" id="drv-cam">',
      '  <img id="drv-cam-img" alt="robot camera">',
      '  <div class="drv-cam-off" id="drv-cam-off">camera off</div>',
      '  <div class="drv-lights">',
      '    <span class="drv-lt" id="drv-lt-robot"><i></i><b>robot ?</b></span>',
      '    <span class="drv-lt" id="drv-lt-link"><i></i><b>link ?</b></span>',
      '    <span class="drv-lt" id="drv-lt-arm"><i></i><b>arm ?</b></span>',
      '    <span class="drv-lt" id="drv-lt-front" title="front distance sensor"><i></i><b>front -</b></span>',
      '  </div>',
      '  <div class="drv-toast" id="drv-toast"></div>',
      '  <div class="drv-cam-tools"><button id="drv-cam-btn" title="Camera on / off (the Pi uses less power with it off)">camera off</button></div>',
      '</div>',
      '<div class="drv-side">',
      '  <div class="note" id="drv-note" hidden></div>',
      '  <div class="note" id="drv-mode-note" hidden></div>',
      '  <div class="drv-card" id="drv-card-drive">',
      '    <h2>Drive <small>hold to move</small></h2>',
      '    <div class="drv-dpad">',
      '      <span></span><button data-drv-dir="f" title="forward">&#9650;</button><span></span>',
      '      <button data-drv-dir="l" title="turn left">&#9664;</button><button data-drv-dir="b" title="back">&#9660;</button><button data-drv-dir="r" title="turn right">&#9654;</button>',
      '    </div>',
      '    <div class="drv-keys"><kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> or arrows · <kbd>Shift</kbd> slow · <kbd>Space</kbd> STOP</div>',
      '    <details class="drv-speed" id="drv-speed"><summary>Drive speed: <b id="drv-speed-v">Normal</b></summary>',
      '      <div class="drv-chips"><button data-drv-speed="slow">Slow</button><button data-drv-speed="normal">Normal</button><button data-drv-speed="fast">Fast</button></div>',
      '      <small id="drv-speed-why">Fine tuning: Speed and Turn sliders in Advanced.</small>',
      '    </details>',
      '  </div>',
      '  <div class="drv-card" id="drv-card-arm">',
      '    <h2>Arm <small id="drv-arm-hint"></small></h2>',
      '    <div class="drv-arm-btns">',
      '      <button class="drv-big" id="drv-arm-pick" title="Drive up to the bottle first. Grabs it and lifts it into the carry pose.">Pick up bottle<small>grab + lift</small></button>',
      '      <button class="drv-big" id="drv-arm-drop" title="Puts the held bottle down in front of the robot, opens the jaws and goes back to Rest.">Let go bottle<small>set down + open</small></button>',
      '      <button class="drv-big" id="drv-arm-floor" title="Lowers the held bottle to the floor in front of the robot (no stand), opens the jaws and goes back to Rest.">Drop on floor<small>lower to the floor + open</small></button>',
      '      <button class="drv-big" id="drv-arm-rest" title="The balanced rest pose (arm folded back over the robot). Slow move.">Rest pose</button>',
      '    </div>',
      '    <div class="drv-dots" id="drv-dots"></div>',
      '    <div class="drv-arm-st" id="drv-grab-st">-</div>',
      '  </div>',
      '  <div class="drv-foot">',
      '    <button id="drv-grab-dry" title="The same arm steps in place, no bottle needed, the wheels never move">Practice grab (no bottle)</button>',
      '    <span class="drv-sp"></span>',
      '    <button id="drv-off" class="danger" title="Stops the robot (servos limp), then shuts the Pi down">Turn off Pi</button>',
      '  </div>',
      '</div>',
      '</div>',
      '<details id="drv-adv"><summary>Advanced: speed + turn sliders, readouts, safety switches, assisted moves, record, gamepad</summary>',
      '<div class="drv-grid">',
      '<section>',
      '  <h2>Drive settings</h2>',
      '  <div class="row">Link <span class="pill" id="drv-link">link: measuring</span> <span id="drv-link-why" class="drv-why"></span></div>',
      '  <div class="drv-sliders">',
      '  <div class="row">Speed <input type="range" id="drv-vmax" min="50" max="1000" step="10" value="200"> <span id="drv-vmax-v">200 mm/s</span></div>',
      '  <div class="row">Turn <input type="range" id="drv-wmax" min="30" max="360" step="5" value="90"> <span id="drv-wmax-v">90 deg/s</span></div>',
      '  <div class="kv"><b>target</b><span id="drv-target">v 0 w 0</span><b>wheel speed</b><span id="drv-wheels">-</span><b>yaw</b><span id="drv-yaw">-</span></div>',
      '  </div>',
      '  <div class="row"><small>Sending: <span class="drv-send" id="drv-cmd">nothing</span></small></div>',
      '  <div class="row"><small>One wheel (hold, raw motors):</small>',
      '    <button data-drv-wheel="L+">Left fwd</button><button data-drv-wheel="L-">Left back</button>',
      '    <button data-drv-wheel="R+">Right fwd</button><button data-drv-wheel="R-">Right back</button></div>',
      '  <div class="row">Wheel duty <input type="range" id="drv-duty" min="5" max="100" value="25"> <span id="drv-duty-v">25 %</span> <small id="drv-caps">caps: waiting for panel</small></div>',
      '  <details><summary><small>How keys and braking feel</small></summary>',
      '  <small>Feel: throttle 600 mm/s², steering in 360 deg/s²; letting go brakes smoothly (1500 mm/s²: 200 mm/s stops in ~0.15 s). STOP, Space/Esc, leaving the window or tab, a bad link and Cmd still stop at once. w + = left.</small>',
      '  <small>Keys combine like a car: W+A / W+D steer an arc (fixed radius, about Speed / (half the Turn rate), so it curves smoothly from a standstill; A or D alone spins at the full rate). S+A / S+D reverse like a car: S+A backs toward the left rear. W+S or A+D cancel. Hold Shift for 40 % speed and turn.</small>',
      '  </details>',
      '</section>',
      '<section>',
      '  <h2>Safety switches</h2>',
      '  <div class="row"><label><input type="checkbox" id="drv-il-red"> Red light auto-stop</label>',
      '    <label><input type="checkbox" id="drv-il-close"> Too-close stop</label></div>',
      '  <div class="row"><small>Link loss stop is always on. State: <span id="drv-il-state">unknown</span></small></div>',
      '  <h2 class="drv-h2">Pick up bottle notes</h2>',
      '  <small>While a grab or a let go runs, drive input is ignored. STOP still works, but STOP limps the arm (it drops the bottle).</small>',
      '  <small>Practice grab: the same arm steps and timing in place, no bottle needed, the wheels never move (watch it in the Arm tab).</small>',
      '</section>',
      '<section>',
      '  <h2>Assisted moves <small>one leg at a time; drive input aborts a leg</small></h2>',
      '  <div class="row"><button id="drv-leg-wall">Follow wall to next turn</button> stop at front wall <input type="number" id="drv-leg-front" min="80" max="1000" value="250"> mm</div>',
      '  <div class="row"><button data-drv-turn="90">Turn left 90</button><button data-drv-turn="-90">Turn right 90</button><button data-drv-turn="180">Turn 180</button>',
      '    <button id="drv-leg-abort">Abort leg</button></div>',
      '  <div class="row"><button id="drv-leg-straight">Straight</button> distance <input type="number" id="drv-leg-dist" min="20" max="3000" value="300"> mm <small>(gyro heading hold)</small></div>',
      '  <div class="row"><button id="drv-leg-back">Back 150</button> <button id="drv-leg-scan">Scan aim</button> <small>(back up 150 mm; sweep +-12 deg on the front ToF and turn to the closest object within 800 mm)</small></div>',
      '  <div class="row"><small>Leg: <span id="drv-leg-st">none</span></small></div>',
      '  <small>Helpers are off while you are driving. Follow-wall speed = the Speed slider.</small>',
      '</section>',
      '<section>',
      '  <h2>Record</h2>',
      '  <div class="row"><input type="text" id="drv-rec-label" placeholder="label (optional)"> <button id="drv-rec">Start recording</button> <span class="pill" id="drv-rec-st">not recording</span></div>',
      '  <small>Every drive session is recorded for learning. The label helps find it later in Runs.</small>',
      '</section>',
      '<section>',
      '  <h2>Gamepad <small>standard mapping · RB = deadman · B / Start = STOP</small></h2>',
      '  <div class="kv"><b>pad</b><span id="drv-pad-name">none (press a button on the pad)</span>',
      '    <b>deadman (RB)</b><span id="drv-pad-dm">-</span>',
      '    <b>forward</b><span><span class="drv-bar"><i id="drv-bar-f"></i></span> <span id="drv-pad-f">0.00</span></span>',
      '    <b>turn</b><span><span class="drv-bar"><i id="drv-bar-t"></i></span> <span id="drv-pad-t">0.00</span></span></div>',
      '  <div class="row">Expo <input type="range" id="drv-expo" min="0" max="100" value="100"> <span id="drv-expo-v">1.00</span> <small>0 = linear, 1 = x²</small></div>',
      '  <small>Nothing is sent unless RB is held. After a STOP, release RB and press it again.</small>',
      '</section>',
      '</div>',
      '</details>'
    ].join("\n");

    const $ = id => document.getElementById(id);
    const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

    // ---- state
    const held = new Set();          // "f","b","l","r" from the on-screen pad buttons
    const KEYS = { ArrowUp: "f", KeyW: "f", ArrowDown: "b", KeyS: "b", ArrowLeft: "l", KeyA: "l", ArrowRight: "r", KeyD: "r" };
    const kt = keyTracker();         // held drive key codes + the newest one (the only key the OS auto-repeats)
    let slow = false;                // Shift held: keys at SLOW_SCALE
    let untimedLogged = false;
    let wheel = null;                // one-wheel button held
    let pad = { idx: null, name: "", dm: false, needRelease: false, inp: { fwd: 0, turn: 0 }, stopBtn: false, ts: 0, tsAt: 0, stalled: false };
    let cur = { v: 0, w: 0 };        // ramped, what was last sent
    let lastTick = now();
    let wasSending = false;          // a non-zero command went out since the last zero
    let motorsMode = false;          // robotd has no drive: raw motors this page session
    let link = { rtt: null, missed: 0, hist: [], dec: "wait", seq: 0 };
    let grab = { active: false, until: 0 };
    let release = { active: false, until: 0, of: 0, where: "stand" };   // Let go / Drop on floor (panel release macro) running
    let leg = { id: LEG_ID_FIRST - 1, mine: new Map(), kind: new Map(), active: null };
    let recording = null;
    let lastSendText = "";

    let caps = capsFromPanel(null);
    const vmax = () => clamp(+$("drv-vmax").value || 200, 50, caps.v);
    const wmax = () => clamp(+$("drv-wmax").value || 90, 30, caps.w);
    const duty = () => clamp(+$("drv-duty").value || 25, 0, caps.motorPct);
    const expoAmt = () => clamp((+$("drv-expo").value || 0) / 100, 0, 1);
    const tabOn = () => G5.activeTab() === "drive";
    const visible = () => !document.hidden;

    $("drv-vmax").oninput = () => { $("drv-vmax-v").textContent = vmax() + " mm/s"; showSpeed(); };
    $("drv-wmax").oninput = () => { $("drv-wmax-v").textContent = wmax() + " deg/s"; showSpeed(); };
    // Drive speed drawer: Slow / Normal / Fast set the Speed + Turn sliders (capped by the server caps); kept per browser.
    function showSpeed() {
      const p = speedPresetOf(+$("drv-vmax").value, +$("drv-wmax").value);
      $("drv-speed-v").textContent = SPEED_LABEL[p] + (p === "custom" ? " (" + vmax() + " mm/s)" : "");
      root.querySelectorAll("[data-drv-speed]").forEach(b => b.classList.toggle("on", b.dataset.drvSpeed === p));
    }
    function setSpeed(name) {
      const p = SPEED_PRESETS[name]; if (!p) return;
      $("drv-vmax").value = String(p.v); $("drv-wmax").value = String(p.w);   // the range max (server cap) clamps
      $("drv-vmax").oninput(); $("drv-wmax").oninput();
      try { localStorage.g5drvspeed = name; } catch (e) { /* private mode */ }
    }
    root.querySelectorAll("[data-drv-speed]").forEach(b => { b.onclick = () => setSpeed(b.dataset.drvSpeed); });
    { let s = "normal"; try { s = localStorage.g5drvspeed || "normal"; } catch (e) { /* private mode */ } setSpeed(SPEED_PRESETS[s] ? s : "normal"); }
    $("drv-duty").oninput = () => { $("drv-duty-v").textContent = duty() + " %"; };
    // Slider maxima follow the server caps; values (default 200 mm/s, 90 deg/s, 25 %) stay unless above the cap.
    function applyCaps(o) {
      caps = capsFromPanel(o, caps);
      const set = (id, max, min) => { const el = $(id); el.max = String(Math.max(min, max)); if (+el.value > max) el.value = String(max); el.oninput(); };
      set("drv-vmax", caps.v, 50); set("drv-wmax", caps.w, 30); set("drv-duty", Math.floor(caps.motorPct), 5);
      $("drv-caps").textContent = capsText(caps);
    }
    G5.on("panel", o => { if (o && (o.motor_cap !== undefined || o.drive_cap !== undefined || o.max_speed_pct !== undefined || o.cap_source !== undefined)) applyCaps(o); });
    if (G5.state && G5.state.panel) applyCaps(G5.state.panel);
    $("drv-expo").oninput = () => { $("drv-expo-v").textContent = expoAmt().toFixed(2); };

    function setPill(el, text, cls) { el.textContent = text; el.className = "pill" + (cls ? " " + cls : ""); }
    function setSendText(t) { if (t !== lastSendText) { lastSendText = t; $("drv-cmd").textContent = t; } }

    // Current operator input (-1..1). Keys/pad buttons win over the gamepad.
    function heldDirs() {
      const s = new Set(held);
      for (const code of kt.held) if (KEYS[code]) s.add(KEYS[code]);
      return s;
    }
    // Newest key silent (no auto-repeat, no keyup) for KEY_STALE_MS: its keyup was lost -> drop all keys.
    function expireKeys(t) {
      const gone = keyExpire(kt, t);
      if (gone.length) { updateHeldUi(); G5.addLog("drive: key " + gone.join(", ") + " treated as released (no auto-repeat)", "panel"); }
      return gone.length > 0;
    }
    function currentInput() {
      const k = keysToInput(heldDirs(), slow);
      if (k.fwd || k.turn) return { src: "keys", fwd: k.fwd, turn: k.turn, arc: !!(k.fwd && k.turn) };
      if (pad.dm && !pad.needRelease) return { src: "pad", fwd: pad.inp.fwd, turn: pad.inp.turn };
      return { src: "none", fwd: 0, turn: 0 };
    }
    function inputActive() { const i = currentInput(); return !!(wheel || i.fwd || i.turn); }
    // Shift (slow) changed: send the new speed now if keys are driving (slowing down is not ramped).
    function setSlow(on) {
      if (slow === on) return;
      slow = on;
      if (kt.held.size || held.size) tick();
    }

    function updateHeldUi() {
      const dirs = heldDirs();
      root.querySelectorAll("[data-drv-dir]").forEach(b => b.classList.toggle("held", dirs.has(b.dataset.drvDir)));
      root.querySelectorAll("[data-drv-wheel]").forEach(b => b.classList.toggle("held", wheel === b.dataset.drvWheel));
    }
    function updateHelpers() {
      const busy = inputActive() || cur.v !== 0 || cur.w !== 0 || grab.active;
      $("drv-leg-wall").disabled = busy;
      $("drv-leg-straight").disabled = busy;
      $("drv-leg-back").disabled = busy;
      $("drv-leg-scan").disabled = busy;
      root.querySelectorAll("[data-drv-turn]").forEach(b => { b.disabled = busy; });
      $("drv-grab-dry").disabled = inputActive() || grab.active || release.active;
      updateArm();
    }

    function send(msg) {
      G5.api(msg, true).then(reply => {
        if (msg.t === "drive" && !motorsMode && isNoDriveError(reply)) {
          switchToMotors(reply.msg);
        } else if (runActiveRefusal(reply)) {
          runBlock(runActiveRefusal(reply));
        } else if (reply && reply.t === "error" && /view only/i.test(String(reply.msg))) {
          G5.note("drv-note", "View only: another browser holds the driver seat.");
        }
      });
    }
    function switchToMotors(why) {
      if (motorsMode) return;
      motorsMode = true;
      G5.note("drv-mode-note", "robotd has no drive command: using raw motors" + (why ? " (" + why + ")" : "") + ". Duty = Speed/10 %, capped at the motor cap.");
      G5.addLog("drive: robotd has no drive command, falling back to raw motors", "panel");
    }
    function zeroMsg() { return motorsMode ? { t: "motors", left: 0, right: 0 } : { t: "drive", v_mm_s: 0, w_dps: 0 }; }
    function sendZero() { if (wasSending && G5.state.sseUp) send(zeroMsg()); wasSending = false; }

    // ---- the 10 Hz control tick (also called at once on new input)
    function tick() {
      const t = now(), dt = clamp((t - lastTick) / 1000, 0, 0.2); lastTick = t;
      expireKeys(t);
      if (!motorsMode && needsMotors(G5.state.robotdApi)) switchToMotors("robotd API v" + G5.state.robotdApi);
      const inp = currentInput();
      const active = !!(wheel || inp.fwd || inp.turn);
      const gliding = !active && (cur.v !== 0 || cur.w !== 0);   // keys/RB let go: brake to 0 smoothly
      const scale = linkScale(link.dec);
      let why = "";
      if (!active && !gliding) why = "";
      else if (!G5.state.sseUp) why = "page not connected";
      else if (grab.active) why = "grab running: drive input ignored";
      else if (release.active) why = "let go running: drive input ignored";
      else if (!tabOn() || !visible()) why = "Drive tab not active";
      else if (scale === 0) why = link.dec === "wait" ? "measuring link" : "link too poor (" + linkText() + ")";

      if ((!active && !gliding) || why) {
        cur = { v: 0, w: 0 };
        sendZero();
        setSendText(why ? "nothing (" + why + ")" : "nothing");
        $("drv-target").textContent = "v 0 w 0";
        updateHelpers();
        return;
      }
      if (active && leg.active !== null) { send({ t: "leg_abort" }); G5.addLog("drive input: leg " + leg.active + " aborted", "panel"); leg.active = null; }

      let msg;
      if (wheel) {
        cur = { v: 0, w: 0 };
        msg = wheelMsg(wheel, duty(), scale, caps.motorPct);
      } else {
        const target = inputToVW(inp, vmax(), wmax(), scale);
        cur = rampVW(cur, target, dt, !!inp.arc);
        if (gliding && cur.v === 0 && cur.w === 0) {   // glide finished: the usual single drive 0
          sendZero(); setSendText("nothing"); $("drv-target").textContent = "v 0 w 0"; updateHelpers(); return;
        }
        $("drv-target").textContent = "v " + Math.round(target.v) + " w " + Math.round(target.w) + (gliding ? " (letting go: braking)" : "") + (scale < 1 ? " (link: half speed)" : "") + (inp.src === "keys" && slow ? " (Shift: slow)" : "");
        msg = motorsMode ? motorsFromVW(cur, vmax(), wmax(), caps.motorPct) : driveMsg(cur);
      }
      send(msg);
      wasSending = true;
      setSendText(describeSend(msg) + (scale < 1 ? "  (half speed: slow link)" : ""));
      updateHelpers();
    }
    setInterval(tick, 100);

    function clearInput() {
      held.clear(); keyClear(kt); slow = false; wheel = null; cur = { v: 0, w: 0 };
      if (pad.dm) pad.needRelease = true;
      updateHeldUi();
    }

    // ---- STOP hook: clear everything, send nothing (stopNow already sent stop)
    G5.onStop(why => {
      clearInput();
      wasSending = false;
      pad.needRelease = true;
      if (grab.active || release.active) { grab.active = false; release.active = false; $("drv-grab-st").textContent = "stopped (arm limp)"; }
      restSeq++;
      setSendText("nothing (STOP" + (why ? ": " + why : "") + ")");
      updateHelpers();
    });

    // ---- keyboard
    // Cmd (Meta) down or up: drop every held key and the wheel button. macOS sends no keyup
    // for keys released while Cmd is held, so they would otherwise stick.
    function dropKeys(why) {
      slow = false;
      if (!kt.held.size && !held.size && !wheel) return;
      keyClear(kt); held.clear(); wheel = null; cur = { v: 0, w: 0 };   // Cmd: zero at once, no glide
      updateHeldUi(); tick();
      if (why) G5.addLog("drive: held keys cleared (" + why + ")", "panel");
    }
    document.addEventListener("keydown", e => {
      if (isMetaKey(e)) { dropKeys("Cmd pressed"); return; }
      const d = KEYS[e.code];
      if (!d) {
        keyOther(kt);                  // the OS repeat moves to this key: stop timing the drive keys
        if (e.code === "ShiftLeft" || e.code === "ShiftRight") setSlow(true);
        return;
      }
      if (!tabOn() || isTypingTarget(e.target) || e.metaKey || e.ctrlKey || e.altKey) return;
      e.preventDefault();
      const fresh = keyDown(kt, e.code, now(), e.repeat);   // first press and every auto-repeat refresh the time
      if (kt.untimed && !untimedLogged) { untimedLogged = true; G5.addLog("drive: key auto-repeat is off or slow here: lost-keyup timer off (Cmd, blur and STOP still clear keys)", "panel"); }
      setSlow(!!e.shiftKey);
      if (fresh) { updateHeldUi(); tick(); }
    });
    document.addEventListener("keyup", e => {
      if (isMetaKey(e)) { dropKeys("Cmd released"); return; }
      if (e.code === "ShiftLeft" || e.code === "ShiftRight") { setSlow(false); return; }
      if (KEYS[e.code] && keyUp(kt, e.code)) { updateHeldUi(); tick(); }
      if (kt.untimed && !untimedLogged) { untimedLogged = true; G5.addLog("drive: key auto-repeat is off or slow here: lost-keyup timer off (Cmd, blur and STOP still clear keys)", "panel"); }
    });

    // ---- pointer hold buttons
    function holdable(el, on, off) {
      el.addEventListener("pointerdown", e => { e.preventDefault(); try { el.setPointerCapture(e.pointerId); } catch (_) {} on(); updateHeldUi(); tick(); });
      for (const ev of ["pointerup", "pointercancel", "lostpointercapture"])
        el.addEventListener(ev, () => { off(); updateHeldUi(); tick(); });
    }
    root.querySelectorAll("[data-drv-dir]").forEach(b => holdable(b, () => held.add(b.dataset.drvDir), () => held.delete(b.dataset.drvDir)));
    root.querySelectorAll("[data-drv-wheel]").forEach(b => holdable(b, () => { wheel = b.dataset.drvWheel; },
      () => { if (wheel === b.dataset.drvWheel) wheel = null; }));

    // ---- focus / visibility / tab
    // Blur: STOP if driving; always forget held keys (no keyup arrives while another window has focus).
    window.addEventListener("blur", () => {
      if (inputActive()) G5.stopNow("window lost focus");
      keyClear(kt); slow = false; held.clear(); wheel = null; cur = { v: 0, w: 0 }; updateHeldUi(); tick();
    });
    document.addEventListener("visibilitychange", () => {
      if (document.hidden && inputActive()) G5.stopNow("tab hidden");
      if (!document.hidden && tabOn()) { startPad(); startPing(); }
    });
    G5.onTab("drive", on => {
      if (on) { startPad(); startPing(); queryIl(); }
      else {
        if (inputActive() || wasSending) { clearInput(); tick(); }
        pad.dm = false; pad.inp = { fwd: 0, turn: 0 };
      }
    });

    // ---- gamepad (polled in requestAnimationFrame while the tab is shown and the page visible)
    let rafOn = false;
    function pickPad() {
      const list = navigator.getGamepads ? navigator.getGamepads() : [];
      for (const p of list) if (p && p.connected !== false && p.mapping === "standard") return p;
      return null;
    }
    function padFrame() {
      if (!tabOn() || !visible()) { rafOn = false; pad.dm = false; pad.inp = { fwd: 0, turn: 0 }; return; }
      const p = pickPad();
      if (!p) {
        if (pad.idx !== null) { pad.idx = null; $("drv-pad-name").textContent = "none (press a button on the pad)"; }
        pad.dm = false; pad.inp = { fwd: 0, turn: 0 };
      } else {
        if (pad.idx !== p.index || pad.name !== p.id) { pad.idx = p.index; pad.name = p.id; $("drv-pad-name").textContent = p.id; }
        const b = i => !!(p.buttons[i] && p.buttons[i].pressed);
        const stopBtn = b(1) || b(9);
        if (stopBtn && !pad.stopBtn) G5.stopNow("gamepad");
        pad.stopBtn = stopBtn;
        const dm = b(5);
        const tNow = now();
        if (p.timestamp !== pad.ts) { pad.ts = p.timestamp; pad.tsAt = tNow; pad.stalled = false; }
        if (!dm) pad.needRelease = false;
        const was = pad.dm && !pad.needRelease;
        if (dm && !pad.stalled && padStalled(pad.ts, pad.tsAt, tNow, PAD_STALL_MS)) {
          // Frozen pad (Bluetooth stall): its last state would drive forever. Treat RB as released.
          pad.stalled = true; pad.needRelease = true; cur = { v: 0, w: 0 };   // no glide on a frozen pad
          G5.addLog("gamepad stalled (no report for " + PAD_STALL_MS + " ms): drive zeroed, release RB", "error");
        }
        pad.dm = dm;
        pad.inp = dm && !pad.needRelease ? padToInput(p.axes, DEADZONE, expoAmt()) : { fwd: 0, turn: 0 };
        const raw = padToInput(p.axes, DEADZONE, expoAmt());
        $("drv-pad-dm").textContent = pad.stalled && dm ? "gamepad stalled: release RB" :
          dm ? (pad.needRelease ? "held (release and press again)" : "HELD: driving") : "released: nothing sent";
        showBar("f", raw.fwd); showBar("t", raw.turn);
        const live = dm && !pad.needRelease;
        if (live !== was) tick();
      }
      requestAnimationFrame(padFrame);
    }
    function showBar(k, x) {
      $("drv-pad-" + k).textContent = x.toFixed(2);
      const bar = $("drv-bar-" + k);
      bar.style.left = (50 + Math.min(0, x) * 50) + "%"; bar.style.width = Math.abs(x) * 50 + "%";
    }
    function startPad() { if (!rafOn && tabOn() && visible()) { rafOn = true; requestAnimationFrame(padFrame); } }
    window.addEventListener("gamepadconnected", e => { G5.addLog("gamepad connected: " + e.gamepad.id + (e.gamepad.mapping === "standard" ? "" : " (not standard mapping: ignored)"), "panel"); startPad(); });
    window.addEventListener("gamepaddisconnected", e => {
      G5.addLog("gamepad disconnected: " + e.gamepad.id, "error");
      if (pad.idx === null || pad.idx === e.gamepad.index) {
        pad.idx = null; pad.dm = false; pad.inp = { fwd: 0, turn: 0 };
        $("drv-pad-name").textContent = "none (disconnected)";
        G5.stopNow("gamepad disconnected");
      }
    });

    // ---- link watch: GET /ping every 500 ms while the tab is shown
    let pingTimer = null;
    function linkText() {
      const mx = link.hist.length ? Math.max.apply(null, link.hist) : null;
      return (link.rtt === null ? "-" : Math.round(link.rtt) + " ms") + (mx === null ? "" : " (max " + Math.round(mx) + ")") + (link.missed ? ", " + link.missed + " missed" : "");
    }
    function updateLink() {
      const prev = link.dec;
      link.dec = linkDecision(link.rtt, link.missed, prev);
      const cls = { ok: "ok", half: "warn", stop: "bad", wait: "" }[link.dec];
      setPill($("drv-link"), "link " + linkText(), cls);
      lt("drv-lt-link", { ok: "Wi-Fi good", half: "Wi-Fi slow: half speed", stop: "Wi-Fi too slow: no driving", wait: "Wi-Fi ..." }[link.dec], cls);
      $("drv-link-why").textContent = link.dec === "half" ? "slow link: half speed" :
        link.dec === "stop" ? "link too poor: driving refused until a clean ping (<= 250 ms)" : link.dec === "wait" ? "measuring" : "";
      if (link.dec !== prev && (link.dec === "stop" || prev === "stop")) G5.addLog("drive link: " + link.dec + " (" + linkText() + ")", link.dec === "stop" ? "error" : "panel");
      if (link.dec === "stop" && prev !== "stop") tick();  // send the zero now
    }
    function ping() {
      if (!tabOn() || !visible()) { clearInterval(pingTimer); pingTimer = null; return; }
      const seq = ++link.seq, t0 = now();
      let done = false;
      const to = setTimeout(() => { if (done) return; done = true; link.missed++; updateLink(); }, 400);
      G5.get("/ping").then(r => {
        if (done) return;
        done = true; clearTimeout(to);
        if (!r || r.t === "error") { link.missed++; updateLink(); return; }
        link.rtt = now() - t0; link.missed = 0;
        link.hist.push(link.rtt); if (link.hist.length > 10) link.hist.shift();
        updateLink();
      });
      return seq;
    }
    function startPing() {
      if (pingTimer || !tabOn() || !visible()) return;
      link = { rtt: null, missed: 0, hist: [], dec: "wait", seq: link.seq };
      updateLink();
      ping(); pingTimer = setInterval(ping, 500);
    }

    // ---- interlocks
    let il = { red_light: null, too_close: null };
    function showIl() {
      if (il.red_light !== null) $("drv-il-red").checked = !!il.red_light;
      if (il.too_close !== null) $("drv-il-close").checked = !!il.too_close;
      $("drv-il-state").textContent = il.red_light === null ? "unknown" :
        "red light " + (il.red_light ? "on" : "off") + ", too close " + (il.too_close ? "on" : "off") +
        (typeof il.link_loss === "boolean" ? ", link loss " + (il.link_loss ? "on" : "OFF") : "");
    }
    function onIl(o) {
      if (!o || o.t !== "interlocks") return;
      if (typeof o.red_light === "boolean") il.red_light = o.red_light;
      if (typeof o.too_close === "boolean") il.too_close = o.too_close;
      if (typeof o.link_loss === "boolean") il.link_loss = o.link_loss;
      showIl();
    }
    G5.on("interlocks", onIl);
    function queryIl() { G5.api({ t: "interlocks" }, true).then(onIl); }
    function setIl() {
      const msg = { t: "interlocks", red_light: $("drv-il-red").checked, too_close: $("drv-il-close").checked };
      G5.api(msg).then(r => { if (r && r.t === "error") { showIl(); G5.note("drv-note", "Safety switch not changed: " + r.msg); } else onIl(r); /* {t:"sent"}: state arrives as a pushed interlocks */ });
    }
    $("drv-il-red").onchange = setIl; $("drv-il-close").onchange = setIl;

    let bannerT = null;
    // Stays up (no fade) until the run ends: driving is refused, so say why, big.
    function runBlock(msg) {
      const b = $("drv-banner");
      clearTimeout(bannerT);
      b.textContent = "RUN ACTIVE: " + msg; b.hidden = false; b.classList.remove("drv-fade"); b.dataset.run = "1";
      G5.note("drv-note", msg);
    }
    G5.on("run_state", v => {
      const b = $("drv-banner");
      if (b.dataset.run && ["idle", "done", "failed", "stopped"].includes(v.state)) { b.hidden = true; delete b.dataset.run; G5.note("drv-note", ""); }
    });
    G5.on("interlock", o => {
      const what = (o.what === "red_light" ? "RED LIGHT: forward drive blocked" : o.what === "too_close" ? "TOO CLOSE: stopped" : "INTERLOCK: " + o.what) + (o.action ? " (" + o.action + ")" : "");
      const b = $("drv-banner");
      b.textContent = what; b.hidden = false; b.classList.remove("drv-fade");
      clearTimeout(bannerT);
      bannerT = setTimeout(() => { b.classList.add("drv-fade"); bannerT = setTimeout(() => { b.hidden = true; }, 800); }, 3000);
      G5.addLog("interlock " + JSON.stringify(o), "fault");
    });

    // ---- grab
    function grabDone(text) { grab.active = false; $("drv-grab-st").textContent = text; updateHelpers(); }
    function sendGrab(dry) {
      if (!G5.state.sseUp) { $("drv-grab-st").textContent = "page not connected"; return; }
      if (inputActive()) return;
      $("drv-grab-st").textContent = dry ? "sending dry run..." : "sending...";
      G5.api(armCmd("pick", dry)).then(r => {
        if (runActiveRefusal(r)) runBlock(runActiveRefusal(r));
        if (!r || r.t === "error") { grabDone(grabErrorText(r && r.msg)); return; }
        grab.active = true; grab.until = now() + 60000;
        $("drv-grab-st").textContent = (dry ? "queued: dry run" : "queued: grabbing") + " (drive locked, STOP still works)";
        updateHelpers();
      });
    }
    $("drv-arm-pick").onclick = () => sendGrab(false);
    $("drv-grab-dry").onclick = () => sendGrab(true);
    setInterval(() => { if (grab.active && now() > grab.until) grabDone("no end report after 60 s: drive unlocked"); }, 1000);
    G5.on("run_state", o => {
      if (!grab.active) return;
      if (o.state === "grabbing" || o.state === "approach_bottle") $("drv-grab-st").textContent = o.state.replace("_", " ") + "...";
      else if (["idle", "done", "failed"].indexOf(o.state) >= 0) grabDone("grab " + (o.state === "failed" ? "failed" : "finished") + " (" + o.state + ")");
    });
    function grabText(o) {
      const s = o.text || o.msg || o.cmd || "";
      return /grab|bottle/i.test(String(s)) ? String(s) : "";
    }
    G5.on("log", o => {
      const s = grabText(o); if (!s) return;
      if (grab.active && /done|ok|fail|abort|error|refus|lost/i.test(s)) grabDone(s);
      else if (grab.active) $("drv-grab-st").textContent = s;
    });
    // robotd push: {t:"grab", state:"started"|"done"|"failed", reason}
    G5.on("grab", o => {
      if (!o) return;
      const why = o.reason ? ": " + o.reason : "";
      if (o.state === "started") {
        grab.active = true; grab.until = now() + 60000; lastGrabDry = !!o.dry; setDots(0, 0);
        $("drv-grab-st").textContent = (o.dry ? "practice" : "grab") + " started (drive locked, STOP still works)"; updateHelpers();
      } else if (o.state === "step") {
        grab.active = true; grab.until = now() + 60000;
        $("drv-grab-st").textContent = (o.dry ? "practice " : "") + "step " + (o.step | 0) + "/" + (o.of || "?") + ": " + poseWords(o.pose);   // robotd steps are 1-based
        if (o.of) setDots(o.step | 0, o.of);
        return;
      } else if (o.state === "done") { lastGrabDry = !!o.dry; grabDone((o.dry ? "practice done" : "got the bottle") + why); const b = $("drv-dots"); if (b.childElementCount) setDots(0, b.childElementCount, true); flash(o.dry ? "Practice done" : "Got it!", true); }
      else if (o.state === "failed") { grabDone("grab failed" + why); flash("Missed", false); }
      G5.addLog("grab " + (o.state || "?") + why, o.state === "failed" ? "error" : "panel");
    });
    G5.on("ack", o => { const s = grabText(o); if (s && grab.active) $("drv-grab-st").textContent = "ack: " + s; });

    // ---- record
    function showRec(o) {
      if (!o || typeof o.on !== "boolean") return;
      recording = o.on;
      setPill($("drv-rec-st"), o.on ? "RECORDING" + (o.id ? " " + o.id : o.label ? " " + o.label : "") : "not recording", o.on ? "warn" : "");
      $("drv-rec").textContent = o.on ? "Stop recording" : "Start recording";
    }
    $("drv-rec").onclick = () => {
      const on = !recording;
      const msg = { t: "record", on: on, label: $("drv-rec-label").value.trim() };
      G5.api(msg).then(r => {
        if (runActiveRefusal(r)) runBlock(runActiveRefusal(r));
        if (!r || r.t === "error") { const m = r ? String(r.msg) : "no reply"; G5.note("drv-note", /unknown t\b/i.test(m) ? "This robotd has no record command yet (" + m + ")." : "Record: " + m); return; }
        if (r.t === "record") showRec(r); else showRec({ on: on, label: msg.label });
      });
    };
    G5.on("record", showRec);

    // ---- legs
    function sendLeg(msg, label) {
      if (!G5.state.sseUp) { $("drv-leg-st").textContent = "page not connected"; return; }
      if (inputActive()) return;
      if (linkScale(link.dec) === 0) { $("drv-leg-st").textContent = "link too poor: not sent"; return; }
      leg.mine.set(msg.id, label);
      leg.kind.set(msg.id, msg.kind);
      if (leg.mine.size > 20) { const k = leg.mine.keys().next().value; leg.mine.delete(k); leg.kind.delete(k); }
      $("drv-leg-st").textContent = label + " (id " + msg.id + "): sending...";
      G5.api(msg).then(r => {
        if (runActiveRefusal(r)) runBlock(runActiveRefusal(r));
        if (!r || r.t === "error") { leg.mine.delete(msg.id); $("drv-leg-st").textContent = label + ": refused: " + (r ? r.msg : "no reply"); return; }
        leg.active = msg.id;
        $("drv-leg-st").textContent = label + " (id " + msg.id + "): running";
      });
    }
    $("drv-leg-wall").onclick = () => {
      leg.id = nextLegId(leg.id);
      const front = clamp(+$("drv-leg-front").value || 250, 80, 1000);
      sendLeg(followWallLeg(leg.id, front, vmax()), "follow wall to " + front + " mm");
    };
    $("drv-leg-back").onclick = () => { leg.id = nextLegId(leg.id); sendLeg(reverseLeg(leg.id, 150), "back 150 mm"); };
    $("drv-leg-scan").onclick = () => { leg.id = nextLegId(leg.id); sendLeg(scanAimLeg(leg.id), "scan aim"); };
    $("drv-leg-straight").onclick = () => {
      leg.id = nextLegId(leg.id);
      const mm = clamp(Math.round(+$("drv-leg-dist").value || 300), 20, 3000);
      sendLeg(straightLeg(leg.id, mm, vmax()), "straight " + mm + " mm");
    };
    root.querySelectorAll("[data-drv-turn]").forEach(b => {
      b.onclick = () => { leg.id = nextLegId(leg.id); const d = +b.dataset.drvTurn; sendLeg(turnLeg(leg.id, d), "turn " + d); };
    });
    $("drv-leg-abort").onclick = () => { send({ t: "leg_abort" }); $("drv-leg-st").textContent = "abort sent"; };
    G5.on("leg_done", o => {
      if (!leg.mine.has(o.id)) return;
      const label = leg.mine.get(o.id), kind = leg.kind.get(o.id); leg.mine.delete(o.id); leg.kind.delete(o.id);
      if (leg.active === o.id) leg.active = null;
      $("drv-leg-st").textContent = label + " (id " + o.id + "): " + legDoneText(kind, o);
      updateHelpers();
    });

    // ---- telemetry readout (cheap)
    G5.on("telemetry", o => {
      if (!tabOn()) return;
      const d = o.data || {};
      if (Array.isArray(d.wheel_mm_s)) $("drv-wheels").textContent = "L " + d.wheel_mm_s[0] + "  R " + d.wheel_mm_s[1] + " mm/s";
      $("drv-yaw").textContent = typeof d.yaw_cdeg === "number" ? (d.yaw_cdeg / 100).toFixed(1) + " deg" : "-";
      frontLight(d);
    });


    // ---- HUD: status lights, live camera, the four arm buttons (Rest / Pick up bottle / Let go bottle / Drop on floor)
    let armModel = null, armSeqs = null, armSt = null, armTr = null, armPh = "unknown", lastGrabDry = false, restSeq = 0;
    const WAKE_MS = 800;   // robot.toml [arm] wake_ms: pause between joints when waking a limp arm
    const sim = () => window.ArmSim || null, teach = () => window.ArmTeach || null;
    const wallS = () => Date.now() / 1000;
    const pause = ms => new Promise(r => setTimeout(r, ms));
    function lt(id, text, cls) { const e = $(id); if (!e) return; e.className = "drv-lt" + (cls ? " " + cls : ""); e.lastChild.textContent = text; }
    function armMsg(text, bad) { const e = $("drv-grab-st"); e.textContent = text; e.style.color = bad ? "#ff9a94" : ""; }
    const poseWords = n => String(n || "").replace(/^(bottle|dry)_/, "").replace(/_/g, " ");
    function setDots(k, n, allDone) {
      const box = $("drv-dots"); n = Math.max(0, Math.min(20, n | 0));
      if (box.childElementCount !== n) { box.textContent = ""; for (let i = 0; i < n; i++) box.appendChild(document.createElement("i")); }
      Array.from(box.children).forEach((d, i) => { d.className = allDone || i < k - 1 ? "done" : i === k - 1 ? "on" : ""; });
    }
    let flashT = null;
    function flash(text, ok) {
      const t = $("drv-toast"), card = $("drv-card-arm");
      clearTimeout(flashT);
      t.textContent = text; t.className = "drv-toast show" + (ok ? "" : " bad");
      card.classList.toggle("drv-win", !!ok); card.classList.toggle("drv-fail", !ok);
      flashT = setTimeout(() => { t.className = "drv-toast" + (ok ? "" : " bad"); card.classList.remove("drv-win", "drv-fail"); }, 1800);
    }
    ["drv-arm-pick", "drv-arm-drop", "drv-arm-floor", "drv-arm-rest"].forEach(id => { $(id).dataset.tip = $(id).title; });

    function runOther() {
      const r = G5.state.run;
      return !!(r && r.mode && r.mode !== "manual" && ["idle", "done", "failed", "stopped"].indexOf(r.state) < 0);
    }
    function updateArm() {
      armPh = armPhase(armModel, armSeqs, armSt, wallS());
      const b = armButtonState({ phase: armPh, sse: G5.state.sseUp, model: armModel, driving: inputActive(), grab: grab.active,
        release: release.active ? release.where || "stand" : false, run: runOther(), sim: sim() });
      [["pick", "drv-arm-pick"], ["drop", "drv-arm-drop"], ["floor", "drv-arm-floor"], ["rest", "drv-arm-rest"]].forEach(([k, id]) => {
        const el = $(id); el.disabled = !b[k].enabled; el.title = b[k].why ? b[k].why : el.dataset.tip;
      });
      $("drv-arm-rest").textContent = b.rest.wake ? "Wake arm to Rest pose" : b.rest.done ? "Resting" : "Rest pose";
      const lit = armLightText(armPh);
      lt("drv-lt-arm", armPh === "holding" && lastGrabDry ? "carry pose (practice)" : lit[0], lit[1]);
      $("drv-arm-hint").textContent = grab.active || release.active ? "working..." : armPh === "holding" ? "holding: Let go or Drop on floor when ready" :
        armPh === "limp" ? "arm limp (Pick up wakes it)" : "";
    }
    function onArmSt(st) { armSt = st; const T = teach(); if (T) armTr = T.track(armTr, st, now()); updateArm(); }
    G5.on("arm_state", onArmSt);
    setInterval(() => { if (armSt && armSt.moving_until) updateArm(); }, 500);   // ramp over: moving -> rest / holding
    async function loadArm() {
      const [m, s, t] = await Promise.all([G5.get("/arm_model.json"), G5.get("/arm_sequences"), G5.get("/arm_teach")]);
      if (m && Array.isArray(m.poses)) armModel = m;
      if (s && s.t !== "error") armSeqs = s;
      if (t && t.state) onArmSt(t.state); else updateArm();
    }

    async function goPose(target, label) {
      const T = teach();
      const p = T.planPose(armModel, armTr, target, now());
      if (p.error) { armMsg(label + ": " + p.error, true); return; }
      armMsg("moving to " + label + " (" + T.secs(p.ms) + ")");
      const j = await G5.api(p.cmd);
      if (j && j.arm_state) onArmSt(j.arm_state);
      if (!j || j.t === "error") armMsg(label + " refused: " + (j ? j.msg : "no reply"), true);
    }
    // Rest = config/arm_model.json "ready" (the owner's balanced pose). Never a straight-up pose (checked again here).
    $("drv-arm-rest").onclick = async () => {
      const T = teach(), S = sim();
      if (!T || !S || !armModel) { armMsg("arm model not loaded yet", true); return; }
      const ready = modelPose(armModel, "ready");
      if (!ready || pointsStraightUp(S, armModel, ready.us)) { armMsg("refused: no safe ready pose in the arm model", true); return; }
      const target = usByChannel(armModel, ready.us);
      if (armPh === "limp" || armPh === "partial") {
        if (!confirm("Wake the arm into the Rest pose?\n\nThe joints switch on one at a time (light joints first) and each one JUMPS to Rest at full speed. Keep hands and the bottle clear.")) return;
        const id = ++restSeq;
        let n = 0;
        for (const name of T.wakeOrder(armModel, armSeqs)) {
          const r = T.rowByName(armModel, name);
          if (restSeq !== id) return;
          if (!r || (armSt && armSt.state[r.ch] === "on")) continue;
          if (n++) { await pause(WAKE_MS); if (restSeq !== id) return; }
          armMsg("waking " + r.label + " ...");
          const j = await G5.api({ t: "teach_joint", ch: r.ch, us: target[r.ch], wake: true });
          if (j && j.arm_state) onArmSt(j.arm_state);
          if (!j || j.t === "error") { armMsg("wake stopped: " + (j ? j.msg : "no reply"), true); return; }
        }
        if (restSeq !== id) return;
        if (armSt && sameUs(armSt.us, target, 3)) { armMsg("arm resting"); updateArm(); return; }
      }
      await goPose(target, "Rest");
    };

    // Let go bottle / Drop on floor: panel macro (g5panel.py {"t":"release"[, "where":"floor"]}): robot.toml [arm]
    // release_sequence (onto the stand) or floor_release_sequence (to the floor), both from the carry pose.
    const releaseName = where => where === "floor" ? "Drop on floor" : "Let go";
    function startRelease(id) {
      if (!G5.state.sseUp) { armMsg("page not connected", true); return; }
      if (inputActive()) return;
      const cmd = armCmd(id), where = cmd.where || "stand", name = releaseName(where);
      armMsg(where === "floor" ? "dropping on the floor ..." : "letting go ...");
      G5.api(cmd).then(r => {
        if (runActiveRefusal(r)) runBlock(runActiveRefusal(r));
        if (!r || r.t === "error") { armMsg(name + " refused: " + (r ? r.msg : "no reply"), true); return; }
        release.active = true; release.until = now() + 60000; release.of = Array.isArray(r.steps) ? r.steps.length : 0;
        release.where = r.where || where;
        setDots(0, release.of);
        armMsg((where === "floor" ? "dropping on the floor" : "letting go") + " (drive locked, STOP still works)");
        updateHelpers();
      });
    }
    $("drv-arm-drop").onclick = () => startRelease("drop");
    $("drv-arm-floor").onclick = () => startRelease("floor");
    G5.on("release", o => {
      if (!o) return;
      const of = o.of || release.of;
      if (o.where) release.where = o.where;
      const name = releaseName(release.where);
      if (o.state === "started") { release.active = true; release.until = now() + 60000; release.of = of; setDots(0, of); }
      else if (o.state === "step") {
        release.active = true; release.until = now() + 60000; release.of = of;
        setDots(o.step | 0, of); armMsg(name.toLowerCase() + " " + (o.step | 0) + "/" + of + ": " + poseWords(o.pose));
      } else if (o.state === "done") {
        release.active = false; setDots(of, of, true);
        armMsg(release.where === "floor" ? "bottle on the floor, arm resting" : "bottle down, arm resting");
        flash(o.dry ? "Practice done" : "Bottle down!", true);
        G5.addLog(name.toLowerCase() + " done", "panel");
      } else if (o.state === "failed") {
        release.active = false; armMsg(name + " stopped: " + (o.reason || "?"), true); flash(name + " stopped", false);
        G5.addLog(name.toLowerCase() + " failed: " + (o.reason || "?"), "error");
      }
      updateHelpers();
    });
    setInterval(() => { if (release.active && now() > release.until) { release.active = false; armMsg(releaseName(release.where).toLowerCase() + ": no end report after 60 s", true); updateHelpers(); } }, 1000);

    // ---- camera: the MJPEG stream only while this tab is shown, the page visible and the camera switched on
    let camOn = false;
    const camWanted = () => { try { return localStorage.g5drvcam !== "0"; } catch (e) { return true; } };
    function camSet() {
      const want = tabOn() && !document.hidden && camWanted(), img = $("drv-cam-img"), off = $("drv-cam-off");
      $("drv-cam-btn").textContent = camWanted() ? "camera off" : "camera on";
      // already stopped (e.g. after a stream error): still show the off/paused state the button asked for
      if (want === camOn) { if (!want) { off.textContent = camWanted() ? "camera paused" : "camera off"; off.hidden = false; } return; }
      camOn = want;
      if (want) { off.textContent = "camera connecting ..."; off.hidden = false; img.src = "/camera/stream.mjpg?t=" + Date.now(); }
      else { img.removeAttribute("src"); off.textContent = camWanted() ? "camera paused" : "camera off"; off.hidden = false; }
    }
    $("drv-cam-img").onload = () => { if (camOn) $("drv-cam-off").hidden = true; };
    $("drv-cam-img").onerror = async () => {
      if (!camOn) return;
      camOn = false; $("drv-cam-img").removeAttribute("src");
      const r = await G5.get("/camera/snapshot.jpg");   // JSON error text when the camera service is down
      const off = $("drv-cam-off"); off.hidden = false;
      off.textContent = (r && r.msg ? r.msg : "camera stream failed (is g5-vision running?)") + " · press camera off / on to retry";
    };
    $("drv-cam-btn").onclick = () => { try { localStorage.g5drvcam = camWanted() ? "0" : "1"; } catch (e) { /* private mode */ } camSet(); };
    G5.onTab("drive", () => camSet());
    document.addEventListener("visibilitychange", () => camSet());

    // ---- lights: robot (page + robotd + ESP32 link), Wi-Fi (link watch), arm, front distance
    function robotLight() {
      const s = G5.state, link = s.status && s.status.link;
      if (!s.sseUp) lt("drv-lt-robot", "page offline", "bad");
      else if (s.robotd !== "up") lt("drv-lt-robot", "robot software down", "bad");
      else if (link && link !== "up") lt("drv-lt-robot", "ESP32 link " + link, "bad");
      else if (!link) lt("drv-lt-robot", "robot ...", "warn");
      else lt("drv-lt-robot", "robot ready", "ok");
    }
    setInterval(() => { if (tabOn()) { robotLight(); updateArm(); } }, 1000);
    function frontLight(d) {
      const f = Array.isArray(d.tof_mm) ? d.tof_mm[1] : null;
      if (typeof f !== "number") { lt("drv-lt-front", "front -", ""); return; }
      if (f >= 2000) { lt("drv-lt-front", "front clear", ""); return; }
      lt("drv-lt-front", "front " + Math.round(f / 10) + " cm", f < 150 ? "warn" : "");
    }

    // ---- Turn off Pi (team's flow in status.js; this button only calls it)
    $("drv-off").onclick = async () => {
      if (typeof G5.turnOffPi === "function") { const m = await G5.turnOffPi(); if (m) G5.note("drv-note", m); return; }
      const b = document.getElementById("st-off");
      if (b) b.click(); else G5.note("drv-note", "Turn off Pi is not in this panel version (Pi + link tab).");
    };

    // ---- load: the interlocks query + arm model / sequences / state (GETs only; nothing moves)
    queryIl();
    loadArm();
    showIl(); updateHelpers(); robotLight(); camSet();
    if (tabOn()) { startPad(); startPing(); }
  })();

  return pure;
})();
if (typeof module !== "undefined" && module.exports) module.exports = G5Drive;
