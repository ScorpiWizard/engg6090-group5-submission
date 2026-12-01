"use strict";
// arm.js: Arm tab. A 3D simulation of the 6-servo arm from config/arm_model.json (GET /arm_model.json).
//  - Plan (SIM ONLY): the trial poses with their "say" text, or the grab preview (robot.toml [arm]
//    grab_sequence + release_sequence, GET /arm_sequences), Play / Step / Back animate the ramp between
//    poses (straight pulse line, eased in and out like the firmware), sliders try a pose by hand.
//  - Live: where the real arm was told to be (panel arm/servo commands, armtrial.py steps via POST
//    /arm_trial, the ESP32's PCA9685 readback), drawn solid; the plan arm is a faint ghost.
//  - Teach (default mode): one screen to pose the REAL arm joint by joint and save positions. It sends only
//    teach_joint / teach_pose (POST /api; the panel turns them into one ramped robotd "arm" command at
//    <= 30 deg/s and refuses a limp joint unless it is woken on purpose) and POST /arm_teach(/delete).
// Plan mode sends nothing to the robot. Maths: armsim.js (FK, clearance, live) and armteach.js (teach rules), node-tested.
(function () {
if (typeof module !== "undefined") { module.exports = {}; return; }
const A = window.ArmSim;
const $ = id => document.getElementById(id);
const { esc } = G5;
const tab = $("tab-arm");
if (!tab || !A) return;
tab.innerHTML = `<div class="arm-top wide">
  <div class="arm-seg" role="group" aria-label="Arm tab mode"><button data-mode="teach">Teach</button><button data-mode="plan">Plan (sim)</button></div>
  <span class="tv-status" id="tv-status">-</span>
  <span class="tv-msg" id="tv-msg" role="status"></span>
  <button id="tv-stop" class="tv-stop" title="Same as the big STOP: everything limp (Space / Esc)">LIMP ALL (STOP)</button>
</div>
<div id="arm-teach" class="wide tv" hidden>
  <div class="tv-col tv-left">
    <div class="tv-cam"><img id="tv-cam-img" alt="camera"><div class="tv-cam-note" id="tv-cam-note">camera off</div>
      <label class="tv-cam-on"><input type="checkbox" id="tv-cam-on" checked> camera</label></div>
    <div class="tv-sim" id="tv-sim"></div>
    <div class="tv-legend"><span style="color:#4c8dff">&#9632;</span> arm (last command) &nbsp; <span style="color:#c9d1d9">&#9633;</span> sliders / wake-at</div>
  </div>
  <div class="tv-col tv-mid">
    <div class="tv-wakebar"><button id="tv-wakeall">Wake all (one at a time)</button>
      <span class="tv-warn" id="tv-warn">Wake jumps at full speed: set the slider close to where the joint is now.</span></div>
    <div class="tv-joints" id="tv-joints"></div>
  </div>
  <div class="tv-col tv-right">
    <div class="tv-save">
      <div class="tv-h">Save this position</div>
      <input type="text" id="tv-name" maxlength="40" placeholder="name, e.g. reach" autocomplete="off">
      <div class="tv-chips" id="tv-chips"></div>
      <input type="text" id="tv-note" maxlength="200" placeholder="note (optional)" autocomplete="off">
      <button id="tv-save" class="tv-savebtn">Save</button>
      <div class="tv-why" id="tv-save-why"></div>
    </div>
    <div class="tv-list">
      <div class="tv-h">Saved positions <small id="tv-count"></small></div>
      <div class="tv-why" id="tv-go-why"></div>
      <div class="tv-pos" id="tv-pos"></div>
    </div>
  </div>
</div>
<div id="arm-planview" class="wide armplan" hidden>
<section class="wide">
  <h2>Arm <small>Plan is simulation only: nothing here moves the arm</small></h2>
  <div class="row">
    <button data-view="3d">3D</button><button data-view="side">Side</button><button data-view="top">Top</button><button data-view="front">Front</button>
    <label><input type="checkbox" id="arm-show-live" checked> live arm</label>
    <label><input type="checkbox" id="arm-show-plan" checked> plan arm (ghost)</label>
    <label><input type="checkbox" id="arm-show-bottle" checked> bottle</label>
    <small>drag = turn · wheel = zoom · shift-drag = move · double-click = reset</small>
  </div>
  <div id="arm-viewhome"><div id="arm-viewbox">
  <div class="banner bad" id="arm-warn" hidden></div>
  <canvas id="arm-cv"></canvas>
  </div></div>
  <div class="row" id="arm-legend"><small><span style="color:#4c8dff">&#9632;</span> live arm (solid) &nbsp; <span style="color:#c9d1d9">&#9633;</span> plan arm (ghost) &nbsp; <span style="color:#f85149">&#9632;</span> closer than the clearance to the robot or floor</small></div>
</section>
<div class="armplan-side">
<section>
  <h2>Plan <small>sim only</small> <button id="arm-reload" style="float:right">Reload model</button></h2>
  <div class="note" id="arm-model-note" hidden></div>
  <div><small id="arm-src">loading arm_model.json ...</small></div>
  <div class="row">show <select id="arm-plan"><option value="all">all poses (trial)</option><option value="grab">grab sequence (robot.toml)</option></select></div>
  <div class="note" id="arm-seq-note" hidden></div>
  <div class="banner warn" id="arm-say" style="min-height:2.4em">-</div>
  <div class="row"><button id="arm-back">&#9664; Back</button><button id="arm-play" class="primary">Play</button><button id="arm-step">Step &#9654;</button><button id="arm-reset">To start</button>
    speed <select id="arm-speed"><option value="0.5">x0.5</option><option value="1" selected>x1</option><option value="2">x2</option><option value="4">x4</option></select></div>
  <table id="arm-poses"><thead><tr><th>#</th><th>step</th><th>s</th><th>ramp check (here)</th><th>armgeo.py</th></tr></thead><tbody></tbody></table>
</section>
<section>
  <h2>Try a pose <small>sliders move the SIM arm only</small></h2>
  <div id="arm-sliders"></div>
  <div class="kv"><b>claw tip</b><span id="arm-tip">-</span><b>grip point</b><span id="arm-grip">-</span><b>min clearance</b><span id="arm-clr">-</span></div>
  <div class="row"><button id="arm-copy">Show pose JSON</button></div>
  <input type="text" id="arm-json" readonly hidden style="width:100%">
</section>
<section>
  <h2>Live <small>where the real arm was told to be</small></h2>
  <div class="banner warn" id="arm-live-banner">LIMP / unknown</div>
  <div class="kv">
    <b>source</b><span id="arm-live-src">-</span>
    <b>step</b><span id="arm-live-step">-</span>
    <b>pulses</b><span id="arm-live-us">-</span>
    <b>chip readback</b><span id="arm-live-rb">-</span>
    <b>claw tip</b><span id="arm-live-tip">-</span>
    <b>min clearance</b><span id="arm-live-clr">-</span>
  </div>
  <div class="note" style="color:var(--dim)">Fed by: arm/servo commands sent from any panel page, armtrial.py steps (POST /arm_trial on the Pi),
  the ESP32's PCA9685 readback (only ch0 fits in its 120-byte log line), and the servos-on bit in telemetry (off = limp).
  Commands other robotd clients send without telling the panel are NOT seen.</div>
</section>
</div>
</div>`;

// ---------------------------------------------------------------- state
let model = null, modelErr = "", live = null, active = false, dirty = true, needFit = false;
// The model file is re-solved often (zeros, signs, poses): the tab re-reads it every MODEL_POLL_MS while open
// (ETag, 304 when unchanged) and right after each armtrial step, so a page left open never draws an old arm.
const MODEL_POLL_MS = 2000;
let modelEtag = "", modelAt = 0, modelChecking = false, modelLoads = 0;
const liveBuf = [];  // live lines seen before (or while) the model loads, replayed into a new LiveArm
let planUs = null, planStep = 0, anim = null, playing = false, checks = [], plist = [], seqs = null;
const view = { az: -50 * Math.PI / 180, el: 22 * Math.PI / 180, zoom: 0, pan: [0, 0], name: "3d" };
const PRESET = { "3d": [-50, 22], side: [0, 0], top: [-90, 90], front: [90, 0] };
const now = () => performance.now();
const fmt = (p, d = 0) => p ? p.map(x => x.toFixed(d)).join(", ") : "-";
const deg = x => (x >= 0 ? "+" : "") + x.toFixed(1) + "°";

// ---------------------------------------------------------------- model
// Re-read the model if the file changed (quiet when it did not). force = the Reload button.
async function checkModel(force) {
  if (modelChecking) return;
  modelChecking = true;
  try { await loadModel(force); } finally { modelChecking = false; modelAt = now(); }
}
async function loadModel(force) {
  if (!model) $("arm-src").textContent = "loading arm_model.json ...";
  let j, src = "", etag = "";
  try {
    const r = await fetch("/arm_model.json", { cache: "no-store", headers: !force && modelEtag ? { "If-None-Match": modelEtag } : {} });
    if (r.status === 304) return;
    src = r.headers.get("X-G5-Arm-Model") || "";
    etag = r.headers.get("ETag") || "";
    j = await r.json();
  } catch (e) {
    if (model) return;  // keep drawing the model we have; the next poll tries again
    j = { t: "error", msg: "panel not reachable: " + e };
  }
  if (!force && model && etag && etag === modelEtag) return;
  const probs = j && j.t === "error" ? [j.msg] : validate(j);
  if (probs.length) {
    modelErr = probs.join("; "); model = null;
    G5.note("arm-model-note", "No usable arm model: " + modelErr);
    $("arm-src").textContent = "no model";
    dirty = true; return;
  }
  G5.note("arm-model-note", j._note ? "Model note: " + j._note : "");
  const reloaded = !!model;
  model = j; modelErr = ""; modelEtag = etag; modelLoads++;
  $("arm-src").textContent = "model: " + (src || "arm_model.json") + (reloaded ? " · RELOADED (file changed) " : " · read ") + new Date().toLocaleTimeString() +
    " · " + modelFacts(model) + " · clearance " + (model.clearance_mm == null ? 15 : model.clearance_mm) + " mm";
  live = new A.LiveArm(model);
  for (const [v, t] of liveBuf) live.apply(v, t);
  if (!view.zoom) fit();
  try { seqs = await (await fetch("/arm_sequences", { cache: "no-store" })).json(); } catch (e) { seqs = { t: "error", msg: String(e) }; }
  buildSliders(); setPlan(); buildTeach(); dirty = true;
}
// The plan list: every pose (trial order) or the grab preview. Ramp checks follow the list order.
function setPlan() {
  const want = $("arm-plan").value;
  let note = "";
  if (want === "grab") {
    const r = A.grabPlan(model, seqs && seqs.t !== "error" ? seqs : null);
    plist = r.poses; note = r.note + (seqs && seqs.source ? " (" + seqs.source + ")" : "") + " Sim only: robotd also wakes limp joints one by one first ([arm] wake_order), not shown here.";
  } else plist = model.poses || [];
  G5.note("arm-seq-note", note);
  planUs = plist.length ? Object.assign({}, plist[0].us) : neutral();
  planStep = 0; anim = null; playing = false;
  checks = plist.map((p, i) => ({ bad: A.poseProblems(model, p.us), r: A.rampCheck(model, i ? plist[i - 1] : null, p) }));
  buildPoses(); syncSliders(); dirty = true;
}
$("arm-plan").onchange = () => { if (model) setPlan(); };
function validate(m) {
  const out = [];
  if (!m || typeof m !== "object") return ["not a JSON object"];
  if (!Array.isArray(m.joints) || !m.joints.length) return ["no joints"];
  for (const j of A.chainJoints(m)) {
    if (!Array.isArray(j.origin) || j.origin.length !== 3) out.push(j.name + ": origin [x,y,z] missing");
    if (!Array.isArray(j.axis) || j.axis.length !== 3) out.push(j.name + ": axis missing");
    if (typeof j.zero_us !== "number") out.push(j.name + ": zero_us missing");
  }
  for (const p of m.poses || []) if (!p.us || typeof p.us !== "object") out.push("pose " + p.name + ": us missing");
  return out;
}
// One line of the facts that change when the model is re-solved, so the user can see which model is drawn.
function modelFacts(m) {
  const jm = {}; for (const j of m.joints) jm[j.name] = j;
  const z = n => jm[n] && jm[n].zero_us != null ? n + " zero " + jm[n].zero_us : "";
  const fore = jm.wrist && jm.wrist.origin ? "forearm " + Math.round(Math.hypot(...jm.wrist.origin)) + " mm" : "";
  return [z("shoulder"), z("elbow"), z("wrist"), fore, (m.poses || []).length + " poses"].filter(Boolean).join(", ");
}
function neutral() { const o = {}; for (const j of model.joints) o[j.name] = j.zero_us || j.open_us || 1500; return o; }

// ---------------------------------------------------------------- plan
function buildPoses() {
  const tb = $("arm-poses").tBodies[0]; tb.textContent = "";
  plist.forEach((p, i) => {
    const tr = tb.insertRow(); tr.style.cursor = "pointer"; tr.dataset.i = i;
    const c = checks[i], ok = c.r.safe && !c.bad.length;
    const geoOk = p.check && p.check.safe !== false;
    const geo = p.check ? (p.check.min_clearance_mm != null ? (+p.check.min_clearance_mm).toFixed(1) + " mm" : "") + (p.check.worst ? " " + p.check.worst : "") : "-";
    tr.innerHTML = "<td>" + i + "</td><td>" + (p.part ? "<small>" + esc(p.part) + "</small> " : "") + "<b>" + esc(p.name) + "</b>" + (p.bottle ? " <small>[bottle]</small>" : "") + "<br><small>" + esc(p.say || "") + "</small></td><td>" +
      ((p.duration_ms || 0) / 1000).toFixed(1) + "</td><td style=\"color:" + (ok ? "var(--ok)" : "var(--bad)") + "\">" +
      (ok ? "SAFE " : "UNSAFE ") + c.r.min.toFixed(1) + " mm<br><small>" + esc(c.bad.length ? c.bad.join("; ") : c.r.worst + (i ? "" : " (from limp: servos jump)")) + "</small></td><td" +
      (p.check ? " style='color:" + (geoOk ? "var(--ok)" : "var(--bad)") + "'" : "") + "><small>" + esc(geo) + "</small></td>";
    tr.onclick = () => { playing = false; goStep(i); };
  });
  markRow();
}
function markRow() {
  [...$("arm-poses").tBodies[0].rows].forEach(r => { r.style.background = +r.dataset.i === planStep ? "#26303c" : ""; });
  const p = plist[planStep];
  $("arm-say").textContent = p ? "Step " + planStep + " · " + (p.part ? p.part + " · " : "") + p.name + ": " + (p.say || "") : (planStep === -1 ? "Hand pose (sliders)" : "-");
  $("arm-play").textContent = playing ? "Pause" : "Play";
}
function goStep(i) {
  if (!model || i < 0 || i >= plist.length) { playing = false; markRow(); return; }
  const p = plist[i], sp = +$("arm-speed").value || 1;
  anim = { from: Object.assign({}, planUs), to: Object.assign({}, p.us), t0: now(), dur: (p.duration_ms || 0) / sp, i, fromStep: planStep };
  planStep = i; markRow(); dirty = true;
}
function tickPlan(t) {
  if (!anim) return;
  const f = anim.dur > 0 ? Math.min(1, (t - anim.t0) / anim.dur) : 1;
  planUs = A.lerpPose(anim.from, anim.to, A.ease(f));  // eased in time, like the firmware ramp
  syncSliders();
  if (f >= 1) {
    anim = null;
    if (playing) { if (planStep + 1 < plist.length) setTimeout(() => { if (playing) goStep(planStep + 1); }, 400); else { playing = false; markRow(); } }
  }
}
$("arm-step").onclick = () => { playing = false; if (model) goStep(planStep < 0 ? 0 : planStep + 1); };
$("arm-back").onclick = () => { playing = false; if (model) goStep(planStep - 1); };
$("arm-reset").onclick = () => { playing = false; anim = null; if (model && plist.length) { planUs = Object.assign({}, plist[0].us); planStep = 0; syncSliders(); markRow(); dirty = true; } };
$("arm-play").onclick = () => {
  if (!model || !plist.length) return;
  playing = !playing;
  if (playing && !anim) goStep(planStep + 1 < plist.length && planStep >= 0 ? planStep + 1 : 0);
  if (!playing) anim = null;
  markRow();
};
$("arm-reload").onclick = () => checkModel(true);

// ---------------------------------------------------------------- sliders (sim only)
const sliders = {};
function buildSliders() {
  const box = $("arm-sliders"); box.textContent = "";
  for (const j of model.joints) {
    const [lo, hi] = A.limits(model, j);
    const row = document.createElement("div"); row.className = "servo"; row.style.gridTemplateColumns = "78px 1fr 118px";
    row.innerHTML = "<span>" + esc(j.name) + "</span><input type=\"range\" min=\"" + lo + "\" max=\"" + hi + "\" step=\"5\"><span></span>";
    const [, sl, lab] = row.children;
    sl.oninput = () => { anim = null; playing = false; planStep = -1; planUs[j.name] = +sl.value; markRow(); label(j, lab, +sl.value); dirty = true; };
    sliders[j.name] = { sl, lab, j };
    box.appendChild(row);
  }
  syncSliders();
}
function label(j, lab, us) {
  if (j.name === "gripper" || j.zero_us == null) {
    const f = A.jawClosed(model, { [j.name]: us });
    lab.textContent = us + " us " + (f == null ? "" : f < 0.05 ? "open" : f > 0.95 ? "closed" : Math.round(f * 100) + "% closed");
  } else lab.textContent = us + " us " + deg(A.jointDeg(model, j, us));
}
function syncSliders() {
  if (!planUs) return;
  for (const n of Object.keys(sliders)) { const s = sliders[n], v = Math.round(planUs[n] || 0); if (+s.sl.value !== v) s.sl.value = v; label(s.j, s.lab, v); }
}
$("arm-copy").onclick = () => {
  if (!planUs) return;
  const o = {}; for (const j of model.joints) o[j.name] = Math.round(planUs[j.name] || 0);
  const e = $("arm-json"); e.hidden = false; e.value = JSON.stringify({ us: o }); e.select();
};

// ---------------------------------------------------------------- live feed (read only)
function onLive(v) {
  if (v.t === "log" && !/^(pca9685 check|grab step )/.test(String(v.text || ""))) return;
  if (v.t === "run_log" && !String(v.text || "").startsWith("arm pose ")) return;
  const t = now();
  liveBuf.push([v, t]); if (liveBuf.length > 200) liveBuf.splice(0, liveBuf.length - 200);
  if (live && live.apply(v, t)) dirty = true;
}
for (const t of ["panel_cmd", "arm_trial", "panel_note", "log", "ack", "grab", "run_log"]) G5.on(t, onLive);
// telemetry/status only matter for the servos-on bit: not buffered (they come all the time)
for (const t of ["telemetry", "status"]) G5.on(t, v => { if (live && live.apply(v, now())) dirty = true; });
G5.onStop(why => { if (live) { live.goLimp("STOP pressed on this page (" + why + ")", now()); dirty = true; } teachStopped(); });
G5.on("arm_trial", () => { if (active || model) checkModel(false); });  // armtrial may have just copied a new model
G5.on("arm_trial", v => G5.addLog("arm trial: step " + v.step + " " + (v.name || "") + (v.say ? " — " + v.say : ""), "panel"));

// ---------------------------------------------------------------- 3D view
const cv = $("arm-cv"), ctx = cv.getContext("2d");
let W = 0, H = 0;
function basis() {
  const ca = Math.cos(view.az), sa = Math.sin(view.az), ce = Math.cos(view.el), se = Math.sin(view.el);
  const e = [ce * ca, ce * sa, se], r = [-sa, ca, 0];
  const u = [e[1] * r[2] - e[2] * r[1], e[2] * r[0] - e[0] * r[2], e[0] * r[1] - e[1] * r[0]];
  return { e, r, u };
}
function center() {
  const b = model && A.chainJoints(model)[0];
  const o = b ? b.origin : [0, 100, 0];
  return [o[0], o[1] + 120, 240];  // ready (claw tip ~550 mm up) to the floor fits the default zoom
}
function fit() { view.zoom = Math.max(0.2, Math.min(W || 800, H || 480) / 820); view.pan = [0, 0]; }
function setView(name) {
  const [a, e] = PRESET[name]; view.az = a * Math.PI / 180; view.el = e * Math.PI / 180; view.name = name; fit();
  tab.querySelectorAll("[data-view]").forEach(b => b.classList.toggle("primary", b.dataset.view === name));
  dirty = true;
}
tab.querySelectorAll("[data-view]").forEach(b => b.onclick = () => setView(b.dataset.view));
for (const id of ["arm-show-live", "arm-show-plan", "arm-show-bottle"]) $(id).onchange = () => { dirty = true; };
let drag = null;
cv.addEventListener("pointerdown", e => { drag = { x: e.clientX, y: e.clientY, pan: e.shiftKey }; cv.setPointerCapture(e.pointerId); cv.style.cursor = "grabbing"; });
cv.addEventListener("pointermove", e => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) { view.pan[0] += dx; view.pan[1] += dy; }
  else { view.az -= dx * 0.008; view.el = Math.max(-0.2, Math.min(Math.PI / 2, view.el + dy * 0.008)); view.name = ""; }
  dirty = true;
});
const endDrag = () => { drag = null; cv.style.cursor = "grab"; };
cv.addEventListener("pointerup", endDrag); cv.addEventListener("pointercancel", endDrag);
cv.addEventListener("wheel", e => { e.preventDefault(); view.zoom *= Math.exp(-e.deltaY * 0.0015); view.zoom = Math.max(0.05, Math.min(20, view.zoom)); dirty = true; }, { passive: false });
cv.addEventListener("dblclick", () => setView(mode === "teach" ? "side" : "3d"));

function resize() {
  const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
  if (!w || !h) return false;
  if (w !== W || h !== H || cv.width !== Math.round(w * dpr)) {
    const first = !W; W = w; H = h; cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0); if (first) fit();
  }
  return true;
}
function projector() {
  const B = basis(), C = center();
  return p => { const q = [p[0] - C[0], p[1] - C[1], p[2] - C[2]];
    return [W / 2 + view.pan[0] + (q[0] * B.r[0] + q[1] * B.r[1] + q[2] * B.r[2]) * view.zoom,
            H / 2 + view.pan[1] - (q[0] * B.u[0] + q[1] * B.u[1] + q[2] * B.u[2]) * view.zoom,
            q[0] * B.e[0] + q[1] * B.e[1] + q[2] * B.e[2]]; };
}
function hull(pts) {
  const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}
function poly(pts, fill, stroke, lw) {
  ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.closePath();
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw || 1; ctx.stroke(); }
}
// One arm (live or plan) as depth-sorted draw items.
// Bottle/held flags for a clearance check: the step's pose, or the ramp between two steps (armgeo rules).
function stepOpts(ps, from, to) {
  ps = ps || [];
  if (to == null || !ps[to]) return {};
  return from == null || !ps[from] ? { pose: ps[to] } : A.rampFlags(ps[from], ps[to]);
}
function planOpts() { return anim ? stepOpts(plist, anim.fromStep >= 0 ? anim.fromStep : null, anim.i) : planStep >= 0 ? stepOpts(plist, null, planStep) : {}; }
function liveOpts(lp) { return lp.step == null ? {} : stepOpts(model.poses, lp.moving ? lp.prevStep : null, lp.step); }
function badText(who, it) { return who + ": " + it.label + (it.kind === "limit" ? "" : " " + it.d.toFixed(1) + " mm (needs " + (it.d - it.margin).toFixed(0) + ")"); }
function armItems(P, us, style, clr) {
  const items = [], k = A.fk(model, us), pts = k.points;
  for (const L of model.links || []) {
    const a = pts[L.from], b = pts[L.to];
    if (!a || !b) continue;
    const pa = P(a), pb = P(b), bad = clr.perLink[L.name] != null && clr.perLink[L.name] < 0;
    items.push({ z: (pa[2] + pb[2]) / 2, draw() {
      ctx.lineCap = "round"; ctx.lineWidth = Math.max(3, 2 * (+L.radius_mm || 8) * view.zoom);
      ctx.strokeStyle = bad ? style.bad : style.link;
      ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke();
      if (style.edge) { ctx.lineWidth = 1; ctx.strokeStyle = style.edge; ctx.stroke(); }
    } });
  }
  for (const j of A.chainJoints(model)) {
    const pj = P(pts[j.name]);
    items.push({ z: pj[2] + 0.1, draw() { ctx.fillStyle = style.joint; ctx.beginPath(); ctx.arc(pj[0], pj[1], Math.max(2.5, 7 * view.zoom), 0, 7); ctx.fill(); } });
  }
  // jaws: two fingers in the wrist-roll frame's x direction, ending at the claw tip
  const g = A.gripperJoint(model) || {}, f = A.jawClosed(model, us);
  const R = k.last.R, p0 = k.last.p, tipO = (model.tip && model.tip.origin) || [0, 0, 100];
  const open = g.open_gap_mm == null ? 80 : +g.open_gap_mm, closed = g.closed_gap_mm == null ? 10 : +g.closed_gap_mm, fl = g.finger_mm == null ? 70 : +g.finger_mm;
  const gap = f == null ? (open + closed) / 2 : open * (1 - f) + closed * f;
  const tl = Math.hypot(...tipO) || 1, ax = tipO.map(x => x / tl);
  const at = (s, along) => { const o = [s * gap / 2, 0, 0].map((x, i) => x + ax[i] * along); return [0, 1, 2].map(i => p0[i] + R[i][0] * o[0] + R[i][1] * o[1] + R[i][2] * o[2]); };
  for (const s of [-1, 1]) {
    const a = P(at(s, tl - fl)), b = P(at(s, tl));
    items.push({ z: (a[2] + b[2]) / 2 + 0.2, draw() {
      ctx.lineCap = "round"; ctx.lineWidth = Math.max(2, 9 * view.zoom); ctx.strokeStyle = f == null ? "#8b95a3" : style.jaw;
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    } });
  }
  if (clr.heldAxis && $("arm-show-bottle").checked) {  // held bottle: a capsule in the jaws
    const a = P(clr.heldAxis[0]), b = P(clr.heldAxis[1]), r = +model.bottle.radius_mm || 30, bad = clr.perLink["held bottle"] < 0;
    items.push({ z: (a[2] + b[2]) / 2, draw() {
      ctx.lineCap = "round"; ctx.lineWidth = Math.max(3, 2 * r * view.zoom);
      ctx.strokeStyle = bad ? "rgba(248,81,73,0.35)" : style.ghost ? "rgba(80,170,255,0.22)" : "rgba(80,170,255,0.35)";
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    } });
  }
  return { items, k };
}
function bottleItem(P, c, r, h, z0) {
  const top = [], bot = [];
  for (let i = 0; i < 24; i++) { const a = i / 24 * 2 * Math.PI; bot.push(P([c[0] + r * Math.cos(a), c[1] + r * Math.sin(a), z0])); top.push(P([c[0] + r * Math.cos(a), c[1] + r * Math.sin(a), z0 + h])); }
  const z = P([c[0], c[1], z0 + h / 2])[2];
  return { z, draw() { poly(hull(top.concat(bot)), "rgba(80,170,255,0.16)", "rgba(120,190,255,0.7)", 1); poly(top, null, "rgba(120,190,255,0.7)", 1); } };
}
function draw() {
  if (!resize()) return;
  if (needFit) { needFit = false; fit(); }
  ctx.clearRect(0, 0, W, H);
  if (!model) { ctx.fillStyle = "#8b95a3"; ctx.font = "14px system-ui"; ctx.fillText(modelErr ? "No arm model: " + modelErr : "loading arm model ...", 14, 24); return; }
  const P = projector(), t = now();
  // floor grid (always behind)
  ctx.lineWidth = 1;
  for (let x = -300; x <= 300; x += 50) { const a = P([x, -200, 0]), b = P([x, 650, 0]); ctx.strokeStyle = x === 0 ? "#3a4656" : "#1f252d"; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  for (let y = -200; y <= 650; y += 50) { const a = P([-300, y, 0]), b = P([300, y, 0]); ctx.strokeStyle = y === 0 ? "#3a4656" : "#1f252d"; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  const o = P([0, 0, 0]);
  for (const [v, c, n] of [[[60, 0, 0], "#f85149", "x"], [[0, 60, 0], "#3fb950", "y"], [[0, 0, 60], "#4c8dff", "z"]]) {
    const q = P(v); ctx.strokeStyle = c; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(q[0], q[1]); ctx.stroke(); ctx.fillStyle = c; ctx.font = "11px system-ui"; ctx.fillText(n, q[0] + 3, q[1] - 3);
  }
  const items = [], warn = [];
  // live arm + plan arm clearances
  const showLive = $("arm-show-live").checked, showPlan = $("arm-show-plan").checked;
  const lp = live ? live.pose(t) : { limp: true };
  let liveClr = null, planClr = null, liveK = null, planK = null;
  const badBoxes = new Set();
  const teaching = mode === "teach", gUs = teaching ? teachGhost() : planUs;
  if (gUs && (showPlan || teaching)) {
    planClr = A.clearance(model, gUs, teaching ? {} : planOpts());
    const r = armItems(P, gUs, { link: "rgba(201,209,217,0.20)", bad: "rgba(248,81,73,0.45)", joint: "rgba(201,209,217,0.45)", jaw: "rgba(201,209,217,0.5)", edge: "rgba(201,209,217,0.55)", ghost: true }, planClr);
    items.push(...r.items); planK = r.k;
    for (const q of planClr.bad) { if (q.box) badBoxes.add(q.box); warn.push(badText(teaching ? "SLIDERS" : "PLAN", q)); }
  }
  if (lp.us && !lp.unknown.length) {
    liveClr = A.clearance(model, lp.us, liveOpts(lp));
    if (showLive) {
      const r = armItems(P, lp.us, { link: "#4c8dff", bad: "#f85149", joint: "#e4e8ee", jaw: "#9ec2ff" }, liveClr);
      items.push(...r.items); liveK = r.k;
    } else liveK = A.fk(model, lp.us);
    for (const q of liveClr.bad) { if (q.box) badBoxes.add(q.box); warn.unshift(badText("LIVE", q)); }
  } else if (lp.lastKnown && showLive) {
    const k = A.fk(model, lp.lastKnown);
    for (const L of model.links || []) {
      const a = k.points[L.from], b = k.points[L.to]; if (!a || !b) continue;
      const pa = P(a), pb = P(b);
      items.push({ z: (pa[2] + pb[2]) / 2, draw() { ctx.setLineDash([6, 6]); ctx.lineWidth = 2; ctx.strokeStyle = "#d29922"; ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke(); ctx.setLineDash([]); } });
    }
  }
  // robot body boxes
  for (const B of model.body || []) {
    const [x0, y0, z0] = B.min, [x1, y1, z1] = B.max;
    const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]].map(P);
    const bad = badBoxes.has(B.name);
    for (const f of [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]) {
      const pts = f.map(i => v[i]);
      items.push({ z: pts.reduce((s, p) => s + p[2], 0) / 4 - 0.5, draw() { poly(pts, bad ? "rgba(248,81,73,0.13)" : "rgba(140,150,165,0.10)", bad ? "#f85149" : "#4a5462", 1); } });
    }
    const top = P([(x0 + x1) / 2, (y0 + y1) / 2, z1]);
    if (mode !== "teach" || bad) items.push({ z: top[2] - 0.4, draw() { ctx.fillStyle = bad ? "#ff9a94" : "#6e7886"; ctx.font = "10px system-ui"; ctx.fillText(B.name, top[0] - 12, top[1]); } });  // teach: small view, names only when hit
  }
  // standing bottle at bottle.xy, unless an arm holds it (a step with "held": true draws it in the jaws)
  if (model.bottle && $("arm-show-bottle").checked && !(liveClr && liveClr.heldAxis) && !(planClr && planClr.heldAxis)) {
    const bt = model.bottle;
    items.push(bottleItem(P, bt.xy || [0, 400], +bt.radius_mm || 33, +bt.height_mm || 200, +model.floor_z || 0));
  }
  items.sort((a, b) => a.z - b.z);
  for (const it of items) it.draw();
  // overlay text
  ctx.fillStyle = "#8b95a3"; ctx.font = "12px system-ui";
  ctx.fillText((view.name || "free") + " view · grid 50 mm · " + (view.zoom * 100).toFixed(0) + " px/m", 10, H - 10);
  if (liveClr) ctx.fillText("live min clearance " + liveClr.min.toFixed(1) + " mm (" + liveClr.worst + ")", 10, 18);
  else ctx.fillText("live: " + (lp.limp ? "LIMP / unknown" : "partly unknown (" + (lp.unknown || []).join(", ") + ")"), 10, 18);
  if (planClr) ctx.fillText((teaching ? "sliders" : "plan") + " min clearance " + planClr.min.toFixed(1) + " mm (" + planClr.worst + ")", 10, 34);
  const wb = $("arm-warn"); wb.hidden = !warn.length; wb.textContent = warn.slice(0, 4).join("  ·  ") + (warn.length > 4 ? "  (+" + (warn.length - 4) + " more)" : "");
  // readouts
  if (planK) { $("arm-tip").textContent = fmt(planK.points.tip) + " mm"; $("arm-grip").textContent = fmt(planK.points.grip_point) + " mm"; }
  if (planClr) { const e = $("arm-clr"); e.textContent = planClr.min.toFixed(1) + " mm · " + planClr.worst; e.style.color = planClr.bad.length ? "var(--bad)" : "var(--ok)"; }
  liveText(lp, liveClr, liveK);
}
function liveText(lp, clr, k) {
  const b = $("arm-live-banner");
  if (lp.limp) { b.className = "banner warn"; b.textContent = "LIMP / unknown: " + (lp.why || "nothing known"); }
  else if (lp.unknown.length) { b.className = "banner warn"; b.textContent = "Partly unknown: " + lp.unknown.join(", ") + " limp or never set"; }
  else if (clr && clr.bad.length) { b.className = "banner bad"; b.textContent = (lp.moving ? "MOVING " : "HOLDING ") + "— TOO CLOSE: " + clr.worst + " " + clr.min.toFixed(1) + " mm"; }
  else { b.className = "banner ok"; b.textContent = lp.moving ? "MOVING " + Math.round(lp.f * 100) + " %" : "HOLDING (last command reached)"; }
  $("arm-live-src").textContent = lp.limp ? "-" : lp.source || "-";
  $("arm-live-step").textContent = lp.step == null ? "-" : lp.step + (live && model.poses && model.poses[lp.step] ? " " + model.poses[lp.step].name : "") + (lp.say ? " — " + lp.say : "");
  $("arm-live-us").textContent = lp.us ? model.joints.map(j => j.name + " " + (lp.us[j.name] ? Math.round(lp.us[j.name]) : "limp")).join(" · ") : "-";
  const rb = live ? Object.entries(live.readback) : [];
  $("arm-live-rb").textContent = rb.length ? rb.map(([n, r]) => n + " " + r.us + " us (" + Math.round((now() - r.at) / 1000) + " s ago)").join(" · ") : "none yet";
  $("arm-live-tip").textContent = k ? fmt(k.points.tip) + " mm" : "-";
  const c = $("arm-live-clr"); c.textContent = clr ? clr.min.toFixed(1) + " mm · " + clr.worst : "-"; c.style.color = clr ? (clr.bad.length ? "var(--bad)" : "var(--ok)") : "";
}

// ---------------------------------------------------------------- mode switch (Teach / Plan)
const T = window.ArmTeach;
let mode = (function () { try { return localStorage.g5armMode === "plan" ? "plan" : "teach"; } catch (e) { return "teach"; } })();
let planView = null;
function setMode(m) {
  mode = m === "plan" ? "plan" : "teach";
  try { localStorage.g5armMode = mode; } catch (e) { /* private mode */ }
  tab.querySelectorAll("[data-mode]").forEach(b => { const on = b.dataset.mode === mode; b.classList.toggle("on", on); b.setAttribute("aria-pressed", String(on)); });
  $("arm-teach").hidden = mode !== "teach"; $("arm-planview").hidden = mode !== "plan"; $("tv-stop").hidden = mode !== "teach";
  const box = $("arm-viewbox");
  if (mode === "teach") {
    if (!planView) planView = { az: view.az, el: view.el, zoom: view.zoom, pan: view.pan.slice(), name: view.name };
    $("tv-sim").appendChild(box); setView("side"); needFit = true; fitTeach();
    if (active) loadPositions();
  } else {
    $("arm-viewhome").appendChild(box); needFit = true; fitTeach();
    if (planView) { Object.assign(view, planView); planView = null; }
    tab.querySelectorAll("[data-view]").forEach(b => b.classList.toggle("primary", b.dataset.view === view.name));
    if (wakeRun % 2) wakeRun++;  // leaving Teach stops a Wake all
  }
  camSet(); dirty = true;
}
tab.querySelectorAll("[data-mode]").forEach(b => b.onclick = () => setMode(b.dataset.mode));
// The teach view fills the window below its own top edge (header + tabs + mode bar), so it never scrolls.
function fitTeach() {
  for (const id of ["arm-teach", "arm-planview"]) {
    const el = $(id);
    if (el.hidden) continue;
    const top = el.getBoundingClientRect().top + window.scrollY;
    el.style.setProperty("--tv-top", Math.round(top) + "px");
  }
}

// ---------------------------------------------------------------- teach: state from the panel server
// tr = ArmTeach.track() of the server's arm_state (per channel on / limp / unknown + commanded pulse + ramp).
let tr = null, positions = [], posErr = "", selected = 0, wakeRun = 0;
const wakeAt = {};                 // joint -> pulse a limp joint will wake at (set by its slider / nudges)
const queue = new Map();           // joint -> latest pulse to send (slider drag, nudges)
let inflight = null, lastSendAt = 0, pumpTimer = 0;
const tj = {};                     // joint -> row elements
const nowMs = () => Date.now();
const canControl = () => G5.isDriver() || !G5.state.driver;
function onArmState(st) {
  const prev = tr;
  tr = T.track(tr, st, nowMs());
  if (model) for (const r of T.rows(model)) if (tr.state[r.ch] !== "on" && (!prev || prev.state[r.ch] === "on")) delete wakeAt[r.name];  // fresh default (last_us)
  dirty = true; updateTeach();
}
G5.on("arm_state", onArmState);
G5.on("arm_teach_changed", () => { if (active && mode === "teach") loadPositions(); else positionsStale = true; });
let positionsStale = true;
function wakeOf(name) { if (wakeAt[name] == null) wakeAt[name] = T.wakeDefault(model, name, tr); return wakeAt[name]; }
function stateOf(r) { return tr ? tr.state[r.ch] : "unknown"; }
// The pulse a powered joint is heading for: queued, being sent, else what the panel last commanded.
function targetOf(r) {
  if (queue.has(r.name)) return queue.get(r.name);
  if (inflight && inflight.name === r.name) return inflight.us;
  return tr ? tr.us[r.ch] : 0;
}
// Ghost arm: the sliders (powered joints) and the wake-at values (limp joints).
function teachGhost() {
  if (!model) return null;
  const o = {};
  for (const r of T.rows(model)) o[r.name] = stateOf(r) === "on" ? targetOf(r) : wakeOf(r.name);
  return o;
}
function msg(text, kind) {
  const e = $("tv-msg");
  e.textContent = text || ""; e.title = text || "";
  e.className = "tv-msg " + (text ? kind || "bad" : "");
}

// ---------------------------------------------------------------- teach: commands
async function postJson(path, body) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json", "X-G5-Client": G5.CID }, body: JSON.stringify(body) });
    const j = await r.json().catch(() => ({ t: "error", msg: path + ": HTTP " + r.status }));
    if (!r.ok && j.t !== "error") return { t: "error", msg: path + ": HTTP " + r.status };
    return j;
  } catch (e) { return { t: "error", msg: "panel not reachable: " + e }; }
}
// One teach command; true when the panel accepted it. quiet = slider drags (not every step in the log).
async function sendCmd(cmd, quiet) {
  const j = await G5.api(cmd, quiet);
  if (j.arm_state) onArmState(j.arm_state);
  if (j.t === "error") { msg(j.msg); return false; }
  return true;
}
async function sendJoint(name, us, wake, quiet) {
  const p = T.planJoint(model, tr, name, us, { wake, nowMs: nowMs() });
  if (p.error) { msg(p.error); return false; }
  const ok = await sendCmd(p.cmd, quiet);
  if (ok && !quiet) msg("");
  return ok;
}
// Slider drags and nudges of powered joints: latest value only, one request at a time, at most every 200 ms.
function queueMove(name, us) { queue.set(name, us); pump(); updateTeach(); }
function pump() {
  if (inflight || !queue.size) return;
  const wait = lastSendAt + 200 - nowMs();
  if (wait > 0) { if (!pumpTimer) pumpTimer = setTimeout(() => { pumpTimer = 0; pump(); }, wait); return; }
  const [name, us] = queue.entries().next().value;
  queue.delete(name);
  inflight = { name, us }; lastSendAt = nowMs();
  sendJoint(name, us, false, true).then(ok => { if (ok) msg(""); }).finally(() => { inflight = null; pump(); updateTeach(); });
}
function nudgeJoint(r, delta) {
  if (!canControl()) return;
  if (stateOf(r) === "on") queueMove(r.name, T.nudge(targetOf(r), delta, r.lo, r.hi));
  else { wakeAt[r.name] = T.nudge(wakeOf(r.name), delta, r.lo, r.hi); dirty = true; updateTeach(); }
}
async function wakeJoint(r) {
  if (!canControl()) return;
  queue.delete(r.name);
  await sendJoint(r.name, wakeOf(r.name), true);
}
async function limpJoint(r) {
  if (!canControl()) return;
  queue.delete(r.name);
  await sendJoint(r.name, 0, false);
}
// Wake every limp joint, one at a time (robot.toml wake_order), 700 ms apart. Stops on STOP or a refusal.
async function wakeAll() {
  if (wakeRun % 2) { wakeRun++; msg("Wake all stopped.", "info"); updateTeach(); return; }  // odd = running: this press cancels
  const id = ++wakeRun;
  const order = T.wakeOrder(model, seqs && seqs.t !== "error" ? seqs : null);
  let n = 0;
  updateTeach();
  for (const name of order) {
    if (wakeRun !== id || mode !== "teach") return;
    const r = T.rowByName(model, name);
    if (!r || (tr && tr.state[r.ch] === "on")) continue;
    if (n) { await new Promise(res => setTimeout(res, 700)); if (wakeRun !== id) return; }
    n++;
    msg("Waking " + r.label + " at " + wakeOf(name) + " ...", "info");
    if (!(await sendJoint(name, wakeOf(name), true))) { wakeRun++; updateTeach(); return; }
  }
  if (wakeRun === id) { wakeRun++; msg(n ? "All joints are on." : "All joints were already on.", "ok"); updateTeach(); }
}
function teachStopped() { queue.clear(); if (wakeRun % 2) wakeRun++; }
async function goTo(p) {
  if (!canControl()) return;
  const r = T.planPose(model, tr, p.us, nowMs());
  if (r.error) { msg(r.error); return; }
  queue.clear();
  if (await sendCmd(r.cmd)) msg("Going to " + p.name + " (" + T.secs(r.ms) + ")", "ok");
}
async function savePos() {
  const name = $("tv-name").value.trim(), why = T.saveReason(model, tr, name);
  if (why) { msg(why); return; }
  const j = await postJson("/arm_teach", { name, note: $("tv-note").value.trim() });
  if (j.t === "error") { msg(j.msg); return; }
  const p = j.position || {};
  msg("Saved \"" + (p.name || name) + "\": " + (p.us ? T.pulsesText(model, p.us) : ""), "ok");
  $("tv-name").value = ""; $("tv-note").value = "";
  loadPositions();
}
async function delPos(p) {
  if (!confirm("Delete saved position \"" + p.name + "\" (" + timeOf(p) + ")?")) return;
  const j = await postJson("/arm_teach/delete", { id: p.id });
  if (j.t === "error") { msg(j.msg); return; }
  msg("Deleted \"" + p.name + "\".", "info");
  loadPositions();
}
async function loadPositions() {
  positionsStale = false;
  const j = await G5.get("/arm_teach");
  if (j.t === "error" || !Array.isArray(j.positions)) { posErr = j.msg || "the panel has no saved positions list (old g5panel.py?)"; positions = []; }
  else { positions = j.positions; posErr = ""; if (j.state) onArmState(j.state); $("tv-pos").title = j.file || ""; }
  renderPositions();
}
const timeOf = p => typeof p.ts === "string" && p.ts.length >= 16 ? p.ts.slice(11, 16) : "";

// ---------------------------------------------------------------- teach: view
function jawText(us) {
  const f = A.jawClosed(model, { gripper: us });
  return f == null ? "" : f < 0.05 ? "open" : f > 0.95 ? "closed" : Math.round(f * 100) + "% closed";
}
function angleText(r, us) {
  if (!us) return "";
  return r.name === "gripper" || r.joint.zero_us == null ? jawText(us) : deg(A.jointDeg(model, r.joint, us));
}
function buildTeach() {
  const box = $("tv-joints"); box.textContent = "";
  for (const k of Object.keys(tj)) delete tj[k];
  T.rows(model).forEach((r, i) => {
    const st = T.nudgeSteps(r.name);
    const row = document.createElement("div"); row.className = "tj"; row.dataset.i = i;
    row.innerHTML = '<div class="tj-head"><span class="tj-name">' + esc(r.label) + '</span><span class="tj-ch">ch ' + r.ch + '</span>' +
      '<span class="tj-badge">?</span><span class="tj-us">-</span><span class="tj-sub"></span></div>' +
      '<div class="tj-ctl"><button data-d="' + st[0] + '">&minus;' + -st[0] + '</button><button data-d="' + st[1] + '">&minus;' + -st[1] + '</button>' +
      '<span class="tj-lim">' + r.lo + '</span><input type="range" min="' + r.lo + '" max="' + r.hi + '" step="5" aria-label="' + esc(r.label) + ' pulse">' +
      '<span class="tj-lim">' + r.hi + '</span><button data-d="' + st[2] + '">+' + st[2] + '</button><button data-d="' + st[3] + '">+' + st[3] + '</button>' +
      '<button class="tj-wake">Wake</button><button class="tj-limp">Limp</button></div>';
    const q = sel => row.querySelector(sel);
    const e = { row, r, badge: q(".tj-badge"), us: q(".tj-us"), sub: q(".tj-sub"), sl: q("input"), wake: q(".tj-wake"), limp: q(".tj-limp"), nudges: [...row.querySelectorAll("[data-d]")], drag: false };
    row.addEventListener("pointerdown", () => select(i));
    e.nudges.forEach(b => b.onclick = () => nudgeJoint(r, +b.dataset.d));
    e.wake.onclick = () => wakeJoint(r);
    e.limp.onclick = () => limpJoint(r);
    e.sl.oninput = () => {
      e.drag = true;
      const v = +e.sl.value;
      if (stateOf(r) === "on") queueMove(r.name, v); else { wakeAt[r.name] = v; dirty = true; updateTeach(); }
    };
    e.sl.onchange = () => { e.drag = false; if (stateOf(r) === "on") queueMove(r.name, +e.sl.value); };
    e.sl.addEventListener("pointerup", () => { e.drag = false; });
    tj[r.name] = e;
    box.appendChild(row);
  });
  const chips = $("tv-chips");
  if (!chips.children.length) for (const n of T.QUICK_NAMES) {
    const b = document.createElement("button"); b.textContent = n; b.className = "tv-chip";
    b.onclick = () => { $("tv-name").value = n; updateTeach(); $("tv-note").focus(); };
    chips.appendChild(b);
  }
  updateTeach(); renderPositions();
}
function select(i) {
  const n = Object.keys(tj).length;
  if (!n) return;
  selected = Math.max(0, Math.min(n - 1, i));
  for (const e of Object.values(tj)) e.row.classList.toggle("sel", +e.row.dataset.i === selected);
}
function updateTeach() {
  if (!model || mode !== "teach") return;
  const ctl = canControl(), unknown = !tr || tr.state.some(x => x !== "on" && x !== "limp");
  for (const e of Object.values(tj)) {
    const r = e.r, s = stateOf(r), on = s === "on";
    e.row.classList.toggle("sel", +e.row.dataset.i === selected);
    e.row.dataset.state = s;
    e.badge.textContent = on ? "ON" : s === "limp" ? "LIMP" : "UNKNOWN";
    e.badge.className = "tj-badge " + (on ? "on" : s === "limp" ? "limp" : "unknown");
    const v = on ? targetOf(r) : wakeOf(r.name);
    e.us.textContent = v ? String(Math.round(v)) : "-";
    e.us.classList.toggle("dim", !on);
    const gw = T.gripWarn(r.name, v);
    e.sub.textContent = (on ? "us  " + angleText(r, v) : (s === "limp" ? "will wake at " + v + " us  " + angleText(r, v) : "press LIMP ALL first")) + (gw ? "  ⚠ " + gw : "");
    e.sub.classList.toggle("tj-hot", !!gw);
    if (!e.drag && !queue.has(r.name) && !(inflight && inflight.name === r.name) && v && +e.sl.value !== Math.round(v)) e.sl.value = Math.round(v);
    e.wake.textContent = on ? "Wake" : "Wake at " + v;
    e.wake.disabled = !ctl || on || unknown;
    e.limp.disabled = !ctl || !on || unknown;
    e.sl.disabled = !ctl || unknown;
    e.nudges.forEach(b => { b.disabled = !ctl || unknown; });
  }
  const wl = $("tv-warn"), wtxt = unknown ? "Arm state unknown (" + ((tr && tr.why) || "no news from the panel yet") + "). Press LIMP ALL (STOP), then wake joints one by one." :
    "Wake jumps at full speed: set the slider close to where the joint is now.";
  if (wl.textContent !== wtxt) wl.textContent = wtxt;
  wl.classList.toggle("bad", unknown);
  const running = wakeRun % 2 === 1;
  const wa = $("tv-wakeall");
  wa.textContent = running ? "Stop waking" : "Wake all (one at a time)";
  wa.disabled = !ctl || unknown || (!running && tr && tr.state.every(x => x === "on"));
  // save + go to
  const why = T.saveReason(model, tr, $("tv-name").value.trim());
  $("tv-save").disabled = !ctl || !!why;
  $("tv-save-why").textContent = !ctl ? "view only" : why;
  const gw = T.goToReason(model, tr);
  $("tv-go-why").textContent = posErr || (positions.length && gw ? "Go to: " + gw : "");
  for (const g of goBtns) {
    const p = gw ? null : T.planPose(model, tr, g.p.us, nowMs());
    g.b.disabled = !ctl || !!gw || !p || !!p.error;
    g.b.textContent = p && p.ms ? "Go to · " + T.secs(p.ms) : "Go to";
    g.b.title = gw || (p && p.error) || "ramps every joint at up to " + T.RATE_DEG_S + " deg/s";
  }
  goDel.forEach(b => { b.disabled = !ctl; });
  // status line
  const st = G5.state, srv = st.telemetry ? (st.telemetry.status & 8 ? "servos ON" : "servos off") : "servos ?";
  const who = G5.isDriver() ? "You drive" : st.driver ? "View only: another browser drives. Press Take control (top right)" : "Seat free: your first button takes it";
  const stEl = $("tv-status");
  const text = who + " · robotd " + (st.robotd || "?") + " · " + srv + (unknown && tr ? " · arm state unknown: " + (tr.why || "?") : "");
  if (stEl.textContent !== text) stEl.textContent = text;
  stEl.className = "tv-status " + (!ctl ? "warn" : st.robotd !== "up" ? "bad" : "");
}
let goBtns = [], goDel = [];
function renderPositions() {
  const box = $("tv-pos"); box.textContent = ""; goBtns = []; goDel = [];
  $("tv-count").textContent = positions.length ? "(" + positions.length + ", newest first)" : "";
  if (!positions.length) { const d = document.createElement("div"); d.className = "tv-empty"; d.textContent = posErr ? "" : "Nothing saved yet."; box.appendChild(d); }
  for (const p of positions.slice().reverse()) {
    const d = document.createElement("div"); d.className = "tv-p";
    d.innerHTML = '<div class="tv-p-top"><b>' + esc(p.name) + '</b><small>' + esc(timeOf(p)) + '</small></div>' +
      '<div class="tv-p-us">' + esc(model && Array.isArray(p.us) ? T.pulsesText(model, p.us) : "") + '</div>' +
      (p.note ? '<div class="tv-p-note">' + esc(p.note) + '</div>' : "") +
      '<div class="tv-p-btns"><button class="tv-go">Go to</button><button class="tv-del">Delete</button></div>';
    const go = d.querySelector(".tv-go"), del = d.querySelector(".tv-del");
    go.onclick = () => goTo(p); del.onclick = () => delPos(p);
    goBtns.push({ b: go, p }); goDel.push(del);
    box.appendChild(d);
  }
  updateTeach();
}
$("tv-stop").addEventListener("pointerdown", e => { e.preventDefault(); G5.stopNow("teach view"); });
$("tv-wakeall").onclick = wakeAll;
$("tv-save").onclick = savePos;
$("tv-name").oninput = updateTeach;
$("tv-name").onkeydown = e => { if (e.key === "Enter") savePos(); };
G5.on("panel", () => updateTeach());
// Keyboard (Teach mode on the Arm tab, not while typing): Up/Down or 1-6 pick a joint, Left/Right = -/+10 us,
// Shift = 50. Capture phase so a focused slider does not also move. Space / Esc stay STOP (core.js).
document.addEventListener("keydown", e => {
  if (G5.activeTab() !== "arm" || mode !== "teach" || !model) return;
  const a = T.keyAction(e);
  if (!a) return;
  e.preventDefault();
  const rs = T.rows(model);
  if (a.kind === "select") select(selected + a.step);
  else if (a.kind === "pick") select(a.index);
  else if (a.kind === "nudge" && rs[selected]) nudgeJoint(rs[selected], T.stepFor(rs[selected].name, a.delta));
}, true);

// ---------------------------------------------------------------- teach: camera (only while visible)
let camOn = false;
function camSet() {
  const img = $("tv-cam-img");
  const on = active && mode === "teach" && !document.hidden && $("tv-cam-on").checked;
  // already off (e.g. after a stream error): still show "camera off" when unticked
  if (on === camOn) { if (!on) { $("tv-cam-note").textContent = "camera off"; $("tv-cam-note").hidden = false; } return; }
  camOn = on;
  if (on) { $("tv-cam-note").textContent = "camera connecting ..."; $("tv-cam-note").hidden = false; img.src = "/camera/stream.mjpg?t=" + Date.now(); }
  else { img.removeAttribute("src"); img.classList.remove("live"); $("tv-cam-note").textContent = "camera off"; $("tv-cam-note").hidden = false; }
}
$("tv-cam-img").onload = () => { if (camOn) { $("tv-cam-note").hidden = true; $("tv-cam-img").classList.add("live"); } };
$("tv-cam-img").onerror = async () => {
  if (!camOn) return;
  camOn = false; $("tv-cam-img").classList.remove("live");
  const r = await G5.get("/camera/snapshot.jpg");  // JSON error text when the camera service is down
  $("tv-cam-note").hidden = false;
  $("tv-cam-note").textContent = r && r.msg ? r.msg : "camera stream failed (is g5-vision running? just pi-vision on)";
};
$("tv-cam-on").onchange = camSet;
document.addEventListener("visibilitychange", camSet);

// ---------------------------------------------------------------- loop (only while the tab is open)
let raf = 0, lastText = 0, lastTeach = 0;
function frame() {
  raf = 0;
  if (!active) return;
  const t = now();
  if (t - modelAt > MODEL_POLL_MS) { modelAt = t; checkModel(false); }
  tickPlan(t);
  const lp = live ? live.pose(t) : null;
  if (dirty || anim || (lp && lp.moving) || t - lastText > 1000) { dirty = false; lastText = t; draw(); }
  if (mode === "teach" && t - lastTeach > 500) { lastTeach = t; updateTeach(); }
  raf = requestAnimationFrame(frame);
}
G5.onTab("arm", on => {
  active = on;
  if (on) { checkModel(false); dirty = true; if (!raf) raf = requestAnimationFrame(frame); fitTeach(); if (mode === "teach") loadPositions(); }
  camSet();
});
window.addEventListener("resize", () => { dirty = true; fitTeach(); needFit = true; });
setView("3d");
setMode(mode);
})();
