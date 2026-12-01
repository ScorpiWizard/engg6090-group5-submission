"use strict";
// status.js: "Pi + link" tab (Pi power, ESP32 link, params state) and Camera tab (MJPEG only while viewed).
(function () {
// Pure: Turn off Pi flow. ask(text) -> bool (confirm), send(obj) -> reply. Returns the text to show
// ("" = cancelled). A run in progress: the server refuses (run_active), we ask again, then send force.
async function turnOffPi(ask, send) {
  if (!ask("Turn off the Pi? The arm goes limp.")) return "";
  let j = await send({ t: "shutdown" });
  if (j.t === "error" && j.run_active) {
    if (!ask(j.msg + "\n\nStop the run and turn off the Pi anyway? The arm goes limp.")) return "not turned off: " + j.msg;
    j = await send({ t: "shutdown", force: true });
  }
  return j.t === "error" ? "not turned off: " + j.msg : (j.msg || "Pi shutting down, wait ~20 s before unplugging");
}
if (typeof module !== "undefined") { module.exports = { turnOffPi }; return; }
const $ = id => document.getElementById(id);
const { get, esc } = G5;
$("tab-status").innerHTML = `
<section>
  <h2>Pi power <small>vcgencmd, every 3 s while this tab is open</small></h2>
  <div class="banner" id="st-pw-banner">-</div>
  <div class="kv" id="st-pw"></div>
  <small>Under-voltage "ever" stays set until the Pi reboots. Live alarm = in0_lcrit_alarm.</small>
</section>
<section>
  <h2>Power off</h2>
  <div class="row"><button id="st-off" class="danger" title="Stops the robot (servos limp), then shuts the Pi down">Turn off Pi</button></div>
  <div class="banner warn" id="st-off-note" hidden></div>
  <small>Stops motors and the run, limps the servos (the arm drops), then shuts the Pi down. Unplug only after ~20 s.</small>
</section>
<section>
  <h2>Link + params</h2>
  <div class="kv" id="st-link"></div>
</section>`;
$("tab-camera").innerHTML = `
<section class="wide fill">
  <h2>Camera <small>the camera runs only while this tab is open (power)</small></h2>
  <div class="row"><label><input type="checkbox" id="cam-on" checked> live view</label>
    <button id="cam-snap">Snapshot</button> <a id="cam-dl" hidden download>save snapshot</a> <span id="cam-state" class="pill">off</span></div>
  <div class="note" id="cam-note" hidden></div>
  <div class="cam-imgs"><img id="cam-img" alt="camera">
  <img id="cam-snapimg" alt="" hidden></div>
</section>`;

// ---------- power
function kv(el, rows) { el.innerHTML = rows.map(([k, v, cls]) => "<b>" + esc(k) + "</b><span" + (cls ? ' style="color:var(--' + cls + ')"' : "") + ">" + esc(v) + "</span>").join(""); }
async function power() {
  const p = await get("/power");
  const b = $("st-pw-banner");
  if (p.t === "error" || !p.available) {
    b.textContent = p.t === "error" ? p.msg : (p.why || "not available"); b.className = "banner warn"; kv($("st-pw"), []); return;
  }
  const now = p.under_voltage_now || p.lcrit_alarm;
  b.textContent = now ? "UNDER-VOLTAGE NOW" : p.under_voltage_ever ? "OK now (under-voltage happened since boot)" : "power OK";
  b.className = "banner " + (now ? "bad" : p.under_voltage_ever ? "warn" : "ok");
  kv($("st-pw"), [
    ["under-voltage now", p.under_voltage_now ? "YES" : "no", p.under_voltage_now ? "bad" : ""],
    ["live alarm (lcrit)", p.lcrit_alarm == null ? "?" : p.lcrit_alarm ? "ON" : "off", p.lcrit_alarm ? "bad" : ""],
    ["under-voltage ever", p.under_voltage_ever ? "yes" : "no", p.under_voltage_ever ? "warn" : ""],
    ["throttled now / ever", (p.throttled_now ? "YES" : "no") + " / " + (p.throttled_ever ? "yes" : "no")],
    ["get_throttled", (p.throttled || "?") + (p.flags && p.flags.length ? " (" + p.flags.join(", ") + ")" : "")],
    ["temperature", p.temp_c == null ? "?" : p.temp_c.toFixed(1) + " C", p.temp_c > 75 ? "bad" : ""],
    ["ARM clock", p.arm_mhz == null ? "?" : p.arm_mhz + " MHz"],
    ["core voltage", p.core_v == null ? "?" : p.core_v.toFixed(3) + " V"],
  ].concat(p.error ? [["error", p.error, "bad"]] : []));
}
let pwTimer = null;
G5.onTab("status", on => { clearInterval(pwTimer); pwTimer = null; if (on) { power(); renderLink(); pwTimer = setInterval(power, 3000); } });

// ---------- power off
function offNote(text, bad) { const n = $("st-off-note"); n.hidden = !text; n.textContent = text || ""; n.className = "banner " + (bad ? "bad" : "warn"); }
// G5.turnOffPi(): the same flow for other tabs (Drive tab button); returns the text shown ("" = cancelled).
G5.turnOffPi = async () => {
  const msg = await turnOffPi(t => confirm(t), obj => G5.api(obj));
  if (msg) offNote(msg, msg.startsWith("not turned off"));
  return msg;
};
$("st-off").onclick = () => G5.turnOffPi();
function shuttingDown(msg) {
  $("st-off").disabled = true;
  offNote(msg || "Pi shutting down, wait ~20 s before unplugging");
  let b = $("off-banner");
  if (!b) { b = document.createElement("div"); b.id = "off-banner"; b.className = "banner warn"; b.style.margin = "6px 12px"; document.querySelector("#tabbar").before(b); }
  b.textContent = (msg || "Pi shutting down, wait ~20 s before unplugging") + " (this page stops updating)";
}
G5.on("shutting_down", v => { G5.addLog("panel: " + v.msg + " (by " + v.by + ")", "panel"); shuttingDown(v.msg); });
G5.on("panel", v => { if (v.shutting_down) shuttingDown(); });

// ---------- link + params
const yesno = (x, good) => x == null ? "?" : x ? (good === false ? "YES" : "yes") : "no";
function renderLink() {
  const s = G5.state.status || {}, d = G5.state.telemetry || {}, bits = d.status | 0, f = G5.state.features;
  const motion = f != null && ((f >>> 10) & 1);
  kv($("st-link"), [
    ["panel event stream", G5.state.sseUp ? "live" : "down", G5.state.sseUp ? "" : "bad"],
    ["robotd", G5.state.robotd + (G5.state.robotdApi != null ? " (local API v" + G5.state.robotdApi + ")" : ""), G5.state.robotd === "up" ? "" : "bad"],
    ["ESP32 link", s.link || "?", s.link === "up" ? "" : "bad"],
    ["protocol match", yesno(s.proto_ok), s.proto_ok ? "" : "warn"],
    ["firmware", s.esp_fw || "?"],
    ["features", G5.decodeFeatures(f)],
    ["motion logic (legs, drive)", f == null ? "?" : motion ? "built in" : "NOT in this firmware", motion ? "" : "warn"],
    ["params pushed (params_ok)", s.params_ok == null ? "? (robotd does not report it)" : s.params_ok ? "yes" : "NO", s.params_ok === false ? "bad" : ""],
    ["ESP32 on default params", d.status == null ? "?" : (bits & 128) ? "YES (no SetParam since boot)" : "no", (bits & 128) ? "warn" : ""],
    ["unsaved live param edits", s.params_dirty == null ? "?" : s.params_dirty ? "yes" : "no", s.params_dirty ? "warn" : ""],
    ["IMU", d.status == null ? "?" : (bits & 64) ? "ok" : "no gyro data", (bits & 64) ? "" : "warn"],
    ["too-close veto", (bits & 32) ? "HOLDING" : "-", (bits & 32) ? "bad" : ""],
    ["frames rx / tx / bad", [s.rx_frames, s.tx_frames, s.bad_frames].map(x => x == null ? "?" : x).join(" / ")],
    ["telemetry age", s.telemetry_age_ms == null ? "?" : s.telemetry_age_ms + " ms"],
    ["vision", s.vision_on ? "on" : "off" + (s.vision_lost ? " (lost)" : "")],
    ["browsers / clients", s.clients == null ? "?" : s.clients],
  ]);
}
G5.on("status", () => { if (G5.activeTab() === "status") renderLink(); });

// ---------- camera: <img src=stream> only while the tab is visible and live view is ticked
let camOn = false;
function camSet(on) {
  const img = $("cam-img");
  on = on && $("cam-on").checked && !document.hidden;
  if (on === camOn) return;
  camOn = on;
  if (on) { G5.note("cam-note", ""); img.src = "/camera/stream.mjpg?t=" + Date.now(); pillCam("connecting", "warn"); }
  else { img.removeAttribute("src"); img.src = ""; pillCam("off", ""); }
}
function pillCam(t, cls) { const p = $("cam-state"); p.textContent = t; p.className = "pill " + (cls || ""); }
$("cam-img").onload = () => { if (camOn) pillCam("live", "ok"); };
$("cam-img").onerror = async () => {
  if (!camOn) return;
  camOn = false; pillCam("error", "bad");
  const r = await get("/camera/snapshot.jpg");  // JSON error text when the camera service is down
  G5.note("cam-note", r && r.msg ? r.msg : "camera stream failed (is g5-vision running? just pi-vision on)");
};
$("cam-on").onchange = () => camSet(G5.activeTab() === "camera");
G5.onTab("camera", on => camSet(on));
document.addEventListener("visibilitychange", () => camSet(G5.activeTab() === "camera"));
$("cam-snap").onclick = async () => {
  try {
    const r = await fetch("/camera/snapshot.jpg?t=" + Date.now(), { cache: "no-store" });
    if (!r.ok) { const j = await r.json().catch(() => ({ msg: "HTTP " + r.status })); G5.note("cam-note", j.msg); return; }
    const url = URL.createObjectURL(await r.blob());
    const si = $("cam-snapimg"); si.src = url; si.hidden = false;
    const a = $("cam-dl"); a.href = url; a.download = "g5-snapshot-" + new Date().toISOString().replace(/[:.]/g, "-") + ".jpg"; a.hidden = false;
    G5.note("cam-note", "");
  } catch (e) { G5.note("cam-note", "snapshot failed: " + e); }
};
})();
