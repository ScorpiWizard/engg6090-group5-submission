"use strict";
// test.js: Test tab (encoders, sensors, I2C scan, servos, probe firmware). Moved from the old one-page panel.
(function () {
// Pure: robotd's debounced colour-sensor state (status "colour_light", point 5)
// as short text. "" when null or absent (no sensor reading, or a robotd older than the classifier).
function colourLightText(cl) {
  if (!cl || typeof cl !== "object") return "";
  const d = cl.data && typeof cl.data === "object" ? cl.data : cl;
  if (typeof d.state !== "string") return "";
  const conf = Number(d.conf);
  return "reads " + (d.state === "sat" ? "SATURATED" : d.state) + (Number.isFinite(conf) ? " (" + conf.toFixed(2) + ")" : "");
}
if (typeof module !== "undefined") { module.exports = { colourLightText }; return; }
const $ = id => document.getElementById(id);
const { api, note, addLog } = G5;
$("tab-test").innerHTML = `<section>
  <h2>Encoders</h2>
  <div class="note">If a wheel counts the wrong way, flip drive.encoder_sign_* / drive.motor_sign_* (Calibration tab, live; then Save).</div>
  <div class="kv big"><b>left</b><span id="enc-l">-</span><b>right</b><span id="enc-r">-</span></div>
  <div class="kv"><b>left rate</b><span id="rate-l">-</span><b>right rate</b><span id="rate-r">-</span><b>motor duty</b><span id="mduty">-</span></div>
  <div class="row"><button data-cmd="reset_encoders" data-note="enc-note">Reset encoders</button></div>
  <div class="note" id="enc-note" hidden></div>
  <h2>Sensors</h2>
  <div class="tof"><div><small>ToF left</small><div class="big" id="tof-0">-</div></div><div><small>front</small><div class="big" id="tof-1">-</div></div><div><small>right</small><div class="big" id="tof-2">-</div></div></div>
  <div class="row"><span>Colour</span><span id="swatch" style="display:inline-block;width:22px;height:22px;border-radius:5px;background:#000;border:1px solid #444"></span><span id="rgbc">-</span><b id="colour-light"></b></div>
  <div class="row"><span>Battery</span><b id="batt">-</b></div>
  <div class="row"><button data-cmd="request_sensors" data-note="sens-note">Request sensors</button><button data-cmd="i2c_scan" data-note="sens-note">I2C scan</button>
    Telemetry Hz <input type="number" id="hz" min="0" max="100" value="20"><button id="hz-set">Set</button> <small>0 = on request</small></div>
  <div class="note" id="sens-note" hidden></div>
  <table id="i2c" hidden><thead><tr><th>bus</th><th>mux ch</th><th>addresses</th><th>age</th></tr></thead><tbody></tbody></table>
</section>
<section>
  <h2>Servos <small>send on release · unset = limp · STOP also limps them</small></h2>
  <div class="note" id="servo-note" hidden></div>
  <div id="servos"></div>
  <div class="row"><button id="limp-all">Limp all</button> <button id="arm-send">Send set ones as arm pose</button> <input type="number" id="arm-ms" value="1000" min="0" max="65535"> ms</div>
  <div class="row">Channel <input type="number" id="free-ch" min="0" max="15" value="6"> us <input type="number" id="free-us" min="0" max="2700" value="1500"> <button id="free-send">Send</button> <button id="free-limp">Limp</button></div>
</section>
<section>
  <h2>Probe <small>probe firmware only</small></h2>
  <div class="row"><button data-probe='{"cmd":"levels"}'>levels</button><button data-probe='{"cmd":"lowtest"}'>lowtest</button>
    <button data-probe='{"cmd":"i2c_pairs","all":false}'>i2c</button><button data-probe='{"cmd":"i2c_pairs","all":true}'>i2c --all</button></div>
  <div class="row">mux sda <input type="number" id="mux-sda" value="46"> scl <input type="number" id="mux-scl" value="8"> <button id="mux">mux</button></div>
  <div class="row">watch <input type="number" id="watch-ms" value="2000" min="1" max="60000"> ms <label><input type="checkbox" id="watch-pu"> pull-up</label> <button id="watch">watch</button></div>
  <div class="row">motor_pulse gpio <input type="number" id="mp-gpio" value="11" min="0" max="48">
    duty <input type="number" id="mp-duty" value="20" min="1" max="40">% ms <input type="number" id="mp-ms" value="200" min="1" max="500"> <button id="mp">pulse</button></div>
  <div class="row"><small>Motor pins: left wheel 13/14 (MDD3A M2), right wheel 11/12 (M1). Wheels off the ground. Max 40 %, 500 ms.</small></div>
  <div class="row"><button class="gp" data-g="11">11</button><button class="gp" data-g="12">12</button><button class="gp" data-g="13">13</button><button class="gp" data-g="14">14</button><small>sets gpio</small></div>
</section>
`;
let prevTelem = null, rate = [0, 0];
async function apiNote(obj, id) { const j = await api(obj); note(id, j.t === "error" ? j.msg : ""); return j; }
document.querySelectorAll("#tab-test [data-cmd]").forEach(b => b.onclick = () => apiNote({ t: b.dataset.cmd }, b.dataset.note));
{
  const row = document.createElement("div"); row.className = "row";
  row.innerHTML = '<button id="t-zero">Zero heading</button><button id="t-gcal">Gyro calibrate (keep the robot still, 2 s)</button><button id="t-getp">Ask ESP32 for its params</button>';
  $("sens-note").before(row);
  $("t-zero").onclick = () => apiNote({ t: "zero_heading" }, "sens-note");
  $("t-gcal").onclick = () => apiNote({ t: "gyro_calibrate", ms: 2000 }, "sens-note");
  $("t-getp").onclick = () => apiNote({ t: "get_params" }, "sens-note");
}
$("hz-set").onclick = () => apiNote({ t: "config", telemetry_hz: +$("hz").value }, "sens-note");
const SERVO_MISSING = "servo driver not found (PCA9685 at 0x40 not answering: check its GND, 3.3 V VCC, SDA, SCL)";
const i2cSeen = new Map();
function renderI2c() {
  const tb = $("i2c").tBodies[0]; tb.textContent = ""; $("i2c").hidden = i2cSeen.size === 0;
  for (const [, v] of [...i2cSeen.entries()].sort()) {
    const tr = tb.insertRow();
    for (const x of [v.bus, v.mux_ch == null ? "-" : v.mux_ch, (v.hex || (v.addrs || []).map(a => "0x" + a.toString(16))).join(" ") || "(none)", Math.round((Date.now() - v.at) / 1000) + " s"]) tr.insertCell().textContent = x;
  }
}
// ---------- servos (6 arm channels + one free channel). Nothing sent until you release a slider.
const servoSet = new Array(6).fill(0);
for (let ch = 0; ch < 6; ch++) {
  const row = document.createElement("div"); row.className = "servo";
  row.innerHTML = '<span>ch ' + ch + '</span><input type="range" min="400" max="2700" step="10" value="1500"><span class="unset">limp</span><button>limp</button>';
  const [, sl, lab, btn] = row.children;
  sl.oninput = () => { lab.textContent = sl.value; lab.className = ""; };
  sl.onchange = () => { servoSet[ch] = +sl.value; apiNote({ t: "servo", ch: ch, us: +sl.value }, "servo-note"); };
  btn.onclick = () => { servoSet[ch] = 0; lab.textContent = "limp"; lab.className = "unset"; apiNote({ t: "servo", ch: ch, us: 0 }, "servo-note"); };
  $("servos").appendChild(row);
}
// Joint names next to the channel numbers (config/arm_model.json "ch"; wrist roll = ch 3, wrist pitch = ch 4). Labels only.
fetch("/arm_model.json", { cache: "no-store" }).then(r => r.ok ? r.json() : null).then(m => {
  if (!m || !Array.isArray(m.joints)) return;
  const rows = $("servos").children;
  for (const j of m.joints) if (j.ch >= 0 && j.ch < 6 && rows[j.ch]) {
    rows[j.ch].children[0].textContent = "ch " + j.ch + " " + String(j.name).replace("wrist_roll", "w.roll").replace(/^wrist$/, "w.pitch");
    rows[j.ch].style.gridTemplateColumns = "96px 1fr 64px 46px";
  }
}).catch(() => {});
$("limp-all").onclick = async () => {
  document.querySelectorAll(".servo").forEach(r => { r.children[2].textContent = "limp"; r.children[2].className = "unset"; });
  servoSet.fill(0);
  for (let ch = 0; ch < 16; ch++) { const j = await api({ t: "servo", ch: ch, us: 0 }, true); if (j.t === "error") { note("servo-note", j.msg); break; } }
  addLog("limp all: sent us=0 to ch 0-15", "panel");
};
$("arm-send").onclick = () => apiNote({ t: "arm", us: servoSet.slice(), duration_ms: +$("arm-ms").value }, "servo-note");
$("free-send").onclick = () => apiNote({ t: "servo", ch: +$("free-ch").value, us: +$("free-us").value }, "servo-note");
$("free-limp").onclick = () => apiNote({ t: "servo", ch: +$("free-ch").value, us: 0 }, "servo-note");

// ---------- probe
document.querySelectorAll("[data-probe]").forEach(b => b.onclick = () => api(Object.assign({ t: "probe" }, JSON.parse(b.dataset.probe))));
$("mux").onclick = () => api({ t: "probe", cmd: "mux", sda: +$("mux-sda").value, scl: +$("mux-scl").value });
$("watch").onclick = () => api({ t: "probe", cmd: "watch", ms: +$("watch-ms").value, pull_up: $("watch-pu").checked });
$("mp").onclick = () => api({ t: "probe", cmd: "motor_pulse", gpio: +$("mp-gpio").value, duty_pct: Math.min(40, +$("mp-duty").value), ms: Math.min(500, +$("mp-ms").value) });
document.querySelectorAll(".gp").forEach(b => b.onclick = () => { $("mp-gpio").value = b.dataset.g; });


G5.on("telemetry", v => {
  const d = v.data; if (!d) return;
  const now = performance.now();
  if (prevTelem) {
    const dt = (now - prevTelem.at) / 1000;
    if (dt > 0.005) for (const i of [0, 1]) { const r = (d.enc[i] - prevTelem.enc[i]) / dt; rate[i] = rate[i] * 0.6 + r * 0.4; }
  }
  prevTelem = { at: now, enc: d.enc.slice() };
  show(d);
});
G5.on("status", v => {
  if (v.telemetry && !prevTelem) show(v.telemetry);
  const t = colourLightText(v.colour_light), el = $("colour-light");
  el.textContent = t; el.style.color = /red|SATURATED/.test(t) ? "var(--bad)" : t.includes("green") ? "var(--ok)" : "";
});
function show(d) {
  $("enc-l").textContent = d.enc[0]; $("enc-r").textContent = d.enc[1];
  $("rate-l").textContent = rate[0].toFixed(0) + " counts/s"; $("rate-r").textContent = rate[1].toFixed(0) + " counts/s";
  $("mduty").textContent = "L " + d.motors[0] + "  R " + d.motors[1];
  for (let i = 0; i < 3; i++) $("tof-" + i).textContent = d.tof_mm[i] == null ? "-" : d.tof_mm[i] + " mm";
  if (d.colour) {
    const c = d.colour, m = Math.max(c.r, c.g, c.b, 1);
    $("rgbc").textContent = "R " + c.r + " G " + c.g + " B " + c.b + " C " + c.c;
    $("swatch").style.background = "rgb(" + [c.r, c.g, c.b].map(x => Math.round(255 * x / m)).join(",") + ")";
  } else $("rgbc").textContent = "-";
  $("batt").textContent = d.battery_mv == null ? "-" : (d.battery_mv / 1000).toFixed(2) + " V";
}
G5.on("fault", v => { if (v.code === "ServoDriverInit") note("servo-note", SERVO_MISSING); });
G5.on("ack", v => {
  const servo = v.cmd === "servo" || v.cmd === "arm";
  if (servo && v.result === "Refused") { note("servo-note", SERVO_MISSING); addLog("servo/arm refused: " + SERVO_MISSING, "error"); }
  else if (servo && v.result === "Ok") note("servo-note", "");
});
G5.on("i2c_scan", v => {
  i2cSeen.set(v.bus + "/" + (v.mux_ch == null ? "-" : v.mux_ch), Object.assign({ at: Date.now() }, v)); renderI2c();
  addLog("i2c_scan bus " + v.bus + (v.mux_ch == null ? "" : " mux ch " + v.mux_ch) + ": " + ((v.hex || []).join(" ") || "(none)"));
});
})();
