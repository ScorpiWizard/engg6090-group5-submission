"use strict";
// run.js: Run tab. Start a maze run (auto / assisted / manual), pause, resume, stop; live run_state; leg results.
(function () {
// Pure: the timers shown, from the last run_state + seconds since it arrived.
// scored_s (wall - red wait) runs on through pauses; elapsed_s (driving) does not.
function runTimers(v, dt) {
  const st = v.state || "idle";
  const over = ["idle", "done", "failed", "stopped"].includes(st);
  const scored = v.scored_s == null ? null : +v.scored_s + (over || st === "waiting_light" ? 0 : dt);
  const elapsed = v.elapsed_s == null ? null : +v.elapsed_s + (over || st === "paused" || st === "waiting_light" ? 0 : dt);
  const red = v.red_wait_s == null ? null : +v.red_wait_s + (st === "waiting_light" ? dt : 0);
  return { scored, elapsed, red };
}
// Pure: the pause reason to show big (null when not paused).
function pauseReason(v) {
  if (!v || v.state !== "paused") return null;
  return v.message || "paused";
}
// Pure: which command the big paused-banner button sends. Assisted runs wait with "press Next: <step>"
// and only Cmd Next moves them on (Resume does not); every other pause takes Resume.
// Banner text: STATE plus robotd's message. A red-light wait says "red light" once, even when
// robotd's message already starts with it ("red light: waiting for green").
function bannerText(v, why) {
  const st = (v && v.state) || "?";
  const msg = v && v.message && !why ? String(v.message) : "";
  let t = st.replace("_", " ").toUpperCase();
  if (st === "waiting_light" && !/^red light\b/i.test(msg)) t += ": red light";
  return msg ? t + ": " + msg : t;
}
function pausedAction(v) {
  return v && v.state === "paused" && /^press Next/.test(v.message || "") ? "next" : "resume";
}
if (typeof module !== "undefined") { module.exports = { runTimers, pauseReason, pausedAction, bannerText }; return; }
const $ = id => document.getElementById(id);
const { api, note, esc } = G5;
$("tab-run").innerHTML = `
<section>
  <h2>Start a run</h2>
  <div class="row">Mode <select id="run-mode"><option value="auto">auto (robot drives the route)</option><option value="assisted">assisted (you drive, robot helps)</option><option value="manual">manual (you drive)</option></select></div>
  <div class="row">Route <input type="text" id="run-route" value="default"> Label <input type="text" id="run-label" placeholder="optional, e.g. trial 3"></div>
  <div class="row"><button id="run-start" class="primary">Start run</button><button id="run-pause">Pause</button><button id="run-resume">Resume</button><button id="run-next" title="assisted mode: do the next step (N)">Next</button><button id="run-stop">Stop run</button></div>
  <div class="note" id="run-note" hidden></div>
  <small>Every run is recorded (Runs tab). Big STOP (Space) stops the motors, the leg and the run, and limps the servos.</small>
</section>
<section>
  <h2>Live</h2>
  <div class="banner" id="run-banner">idle</div>
  <div class="banner bad" id="run-paused" hidden style="font-size:1.3em"><span id="run-paused-why"></span> <button id="run-paused-resume" class="primary">Resume</button></div>
  <div style="display:flex;align-items:baseline;gap:14px;margin:6px 0">
    <span title="what the lab scores: wall time since start minus red-light wait" style="font-size:2.6em;font-weight:bold;font-variant-numeric:tabular-nums" id="run-scored">-</span>
    <small>score time<br>driving <span id="run-elapsed">-</span></small>
  </div>
  <div class="kv big">
    <b>leg</b><span id="run-leg">-</span>
    <b>red-light wait</b><span id="run-red">-</span>
  </div>
  <div class="kv"><b>mode</b><span id="run-m">-</span><b>run id</b><span id="run-id">-</span><b>traffic light</b><span id="run-light">-</span><b>bottle</b><span id="run-bottle">-</span></div>
</section>
<section class="wide fill">
  <h2>Legs done <small>newest first</small> <button id="run-clear">Clear</button></h2>
  <div class="scroll"><table id="run-legs"><thead><tr><th>time</th><th>id</th><th>result</th><th>distance</th><th>yaw</th><th>duration</th></tr></thead><tbody></tbody></table></div>
</section>`;

const STATE_CLS = { idle: "", done: "ok", failed: "bad", running: "warn", paused: "warn", waiting_light: "bad", approach_bottle: "warn", grabbing: "warn", returning: "warn" };
let last = null, lastAt = 0;
async function cmd(obj) { const j = await api(obj); note("run-note", j.t === "error" ? j.msg : ""); return j; }
$("run-start").onclick = () => {
  const mode = $("run-mode").value;
  if (mode === "auto" && !confirm("Start an AUTO run? The robot will drive on its own. Keep a hand near STOP (Space).")) return;
  $("run-legs").tBodies[0].textContent = "";
  cmd({ t: "run", cmd: "start", mode, route: $("run-route").value.trim() || "default", label: $("run-label").value.trim() });
};
$("run-pause").onclick = () => cmd({ t: "run", cmd: "pause" });
$("run-resume").onclick = () => cmd({ t: "run", cmd: "resume" });
$("run-next").onclick = () => cmd({ t: "run", cmd: "next" });
$("run-paused-resume").onclick = () => cmd({ t: "run", cmd: pausedAction(last) });
// N = Next while the Run tab is shown (assisted mode), not while typing in a field.
document.addEventListener("keydown", e => {
  if (e.key !== "n" && e.key !== "N") return;
  if (e.target && /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)) return;
  if ($("tab-run").offsetParent === null || !last || pausedAction(last) !== "next") return;
  e.preventDefault(); cmd({ t: "run", cmd: "next" });
});
$("run-stop").onclick = () => cmd({ t: "run", cmd: "stop" });
$("run-clear").onclick = () => { $("run-legs").tBodies[0].textContent = ""; };

function fmtS(s) { if (s == null || isNaN(s)) return "-"; s = +s; const m = Math.floor(s / 60); return (m ? m + " min " : "") + (s - m * 60).toFixed(1) + " s"; }
function render() {
  const v = last; if (!v) return;
  const b = $("run-banner");
  b.className = "banner " + (STATE_CLS[v.state] || "");
  const live = v.state && !["idle", "done", "failed", "stopped"].includes(v.state);
  const tm = runTimers(v, (performance.now() - lastAt) / 1000);
  $("run-leg").textContent = v.leg || "-";
  $("run-scored").textContent = tm.scored == null ? (tm.elapsed == null ? "-" : fmtS(tm.elapsed)) : fmtS(tm.scored);
  $("run-elapsed").textContent = tm.elapsed == null ? "-" : fmtS(tm.elapsed);
  $("run-red").textContent = tm.red == null ? "-" : fmtS(tm.red);
  const why = pauseReason(v);
  $("run-paused").hidden = !why;
  $("run-paused-why").textContent = why ? "PAUSED: " + why : "";
  $("run-paused-resume").textContent = pausedAction(v) === "next" ? "Next" : "Resume";
  b.textContent = bannerText(v, why);
  $("run-m").textContent = v.mode || "-"; $("run-id").textContent = v.run_id || "-";
  $("run-start").disabled = !!live;
}
G5.on("run_leg", v => { if (last) { last = Object.assign({}, last, { leg: v.name || v.id }); render(); } });
G5.on("run_finished", v => { note("run-note", "run finished: " + v.result + (v.reason ? " (" + v.reason + ")" : "")); });
G5.on("run_state", v => { last = v; lastAt = performance.now(); render(); });
setInterval(render, 200);
G5.on("leg_done", v => {
  const tr = $("run-legs").tBodies[0].insertRow(0);
  tr.innerHTML = "<td>" + G5.fmtTime().slice(0, 8) + "</td><td>" + esc(v.id) + "</td><td>" + esc(v.result) + "</td><td>" + esc(v.dist_mm) + " mm</td><td>" + esc(v.yaw_deg) + " deg</td><td>" + esc(v.ms) + " ms</td>";
  if (v.result !== "Done") tr.style.color = "var(--bad)";
  const rows = $("run-legs").tBodies[0].rows; while (rows.length > 60) rows[rows.length - 1].remove();
});
G5.on("status", s => {
  const age = d => d && d.age_ms != null ? " (" + Math.round(d.age_ms) + " ms" + (d.stale ? ", stale" : "") + ")" : "";
  const l = s.light && (s.light.data || s.light), bt = s.bottle && (s.bottle.data || s.bottle);
  $("run-light").textContent = l ? (l.state || "?") + age(s.light) : (s.vision_on ? "no reading" : "vision off");
  $("run-bottle").textContent = bt ? (bt.found ? "found" + ((bt.axle_bearing_deg ?? bt.bearing_deg) != null ? " at " + (bt.axle_bearing_deg ?? bt.bearing_deg) + " deg" : "") : "not found") + age(s.bottle) : "-";
  if (s.run_state && (!last || s.run_state.state !== last.state)) { last = s.run_state; lastAt = performance.now(); render(); }
});
})();
