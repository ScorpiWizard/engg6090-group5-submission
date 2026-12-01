"use strict";
// core.js: shared page core (header pills, STOP, tabs, SSE, log, api). Every tab module uses window.G5.
(function () {
const $ = id => document.getElementById(id);
const rid = () => Math.random().toString(36).slice(2, 12);
// CID = this page load (not stored: a duplicated tab gets its own id, audit L2). It is also the
// tab id for the one-stream-per-browser leader election below (audit M4).
const CID = (window.crypto && crypto.randomUUID ? crypto.randomUUID().replace(/-/g, "").slice(0, 16) : rid() + rid());
const TAB = CID;
// Commands the server lets a viewer send (mirror of g5panel.py VIEWER_OK); anything else needs the seat.
const VIEWER = new Set(["status", "stop", "leg_abort", "runs", "params", "get_params"]);
const isViewerCmd = o => VIEWER.has(o.t) || (o.t === "run" && o.cmd === "stop") || (o.t === "interlocks" && Object.keys(o).length === 1);
const FEAT = ["LINK", "DRIVE", "ENCODERS", "I2C", "TOF", "COLOUR", "ARM", "STATUS_LED", "IMU", "PROBE", "MOTION"];
FEAT[31] = "BRINGUP";
const handlers = new Map(), stopHooks = [], tabHooks = new Map();
let logLines = [], lastErr = "", lastTelemAt = 0, current = null;
const state = { sseUp: false, driver: null, myTag: null, robotd: "down", robotdApi: null, status: null, telemetry: null, features: null, run: null };

function pill(id, text, cls) { const e = $(id); if (e) { e.textContent = text; e.title = text; e.className = "pill " + (cls || ""); } }
function fmtTime() { const d = new Date(); return d.toTimeString().slice(0, 8) + "." + String(d.getMilliseconds()).padStart(3, "0"); }
function esc(s) { return String(s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c])); }

// ---------- log: a drawer (closed by default) + a one-line ticker in the tab bar + an error count on the Log button
let logDirty = false, errCount = 0, tickAt = 0, tickErr = false;
const logOpen = () => !$("logbox").hidden;
function addLog(text, cls) {
  const line = { text: fmtTime() + "  " + text, cls: cls || "" };
  logLines.push(line);
  if (logLines.length > 300) logLines.splice(0, logLines.length - 300);
  ticker(line);
  const bad = line.cls === "error" || line.cls === "fault";
  if (bad && !logOpen()) { errCount++; showErrs(); }
  if (!logOpen()) logDirty = true;
  else if (!$("pause").checked) renderLog();
}
// Ticker: newest line, but an error stays up for 8 s unless a newer error replaces it. Telemetry lines never show.
function ticker(l) {
  if (l.text.includes('{"t":"telemetry"')) return;
  const bad = l.cls === "error" || l.cls === "fault", now = Date.now();
  if (!bad && tickErr && now - tickAt < 8000) return;
  const t = $("ticker"); if (!t) return;
  t.textContent = l.text; t.title = l.text + "\n(click to open the log)"; t.className = l.cls;
  tickAt = now; tickErr = bad;
}
function showErrs() { const e = $("log-errs"); if (e) { e.hidden = !errCount; e.textContent = errCount > 99 ? "99+" : String(errCount); } }
function setLogOpen(open) {
  $("logbox").hidden = !open;
  $("log-btn").classList.toggle("on", open);
  try { localStorage.g5log = open ? "1" : ""; } catch (e) { /* private mode */ }
  if (open) { errCount = 0; showErrs(); logDirty = false; renderLog(); const b = $("log"); b.scrollTop = b.scrollHeight; }
}
$("log-btn").onclick = () => setLogOpen(!logOpen());
$("log-close").onclick = () => setLogOpen(false);
$("ticker").onclick = () => setLogOpen(true);
$("pills-btn").onclick = () => { const h = document.querySelector("header"); h.classList.toggle("more"); $("pills-btn").textContent = h.classList.contains("more") ? "less" : "more"; };
function renderLog() {
  if (!logOpen()) { logDirty = true; return; }
  const f = $("filter").value.toLowerCase(), box = $("log");
  const atEnd = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
  box.textContent = "";
  for (const l of logLines) {
    if (f && !l.text.toLowerCase().includes(f)) continue;
    const d = document.createElement("div"); d.textContent = l.text; d.className = l.cls; box.appendChild(d);
  }
  if (atEnd) box.scrollTop = box.scrollHeight;
}
$("filter").oninput = renderLog; $("pause").onchange = renderLog;
$("clear").onclick = () => { logLines = []; renderLog(); };

// ---------- commands
let lastMotionAt = 0;
async function api(obj, quiet) {
  let j;
  if ((obj.t === "drive" && (obj.v_mm_s || obj.w_dps)) || (obj.t === "motors" && (obj.left || obj.right))) lastMotionAt = Date.now();
  if (!isViewerCmd(obj)) takeLead();  // the driving tab holds the stream, so closing it stops the robot
  try {
    const r = await fetch("/api", { method: "POST", headers: { "Content-Type": "application/json", "X-G5-Client": CID }, body: JSON.stringify(obj) });
    j = await r.json();
  } catch (e) { j = { t: "error", msg: "panel not reachable: " + e }; }
  if (j.t === "error") {
    const m = obj.t + ": " + j.msg;
    if (!quiet || m !== lastErr) addLog("ERROR " + m, "error");
    lastErr = m;
  } else if (!quiet) { lastErr = ""; addLog("> " + JSON.stringify(obj) + "  -> " + JSON.stringify(j).slice(0, 400), "cmd"); }
  else lastErr = "";
  return j;
}
async function get(path) {
  try {
    const r = await fetch(path, { headers: { "X-G5-Client": CID }, cache: "no-store" });
    const j = await r.json();
    return j;
  } catch (e) { return { t: "error", msg: "GET " + path + " failed: " + e }; }
}
// STOP: POST /api/stop (server sends stop + run stop on its own robotd connection; served even
// when the panel is at its connection limit). Not confirmed within 1 s -> red banner.
let stopSeq = 0;
function stopNow(why) {
  for (const fn of stopHooks) { try { fn(why); } catch (e) { console.error(e); } }
  const seq = ++stopSeq;
  let done = false;
  const warn = setTimeout(() => { if (!done && seq === stopSeq) stopBanner("STOP NOT CONFIRMED: this page cannot reach the panel. Use the robot's power switch or another device."); }, 1000);
  fetch("/api/stop", { method: "POST", headers: { "X-G5-Client": CID }, keepalive: true })
    .then(r => r.json()).then(j => {
      done = true; clearTimeout(warn);
      if (j.t === "error") { stopBanner("STOP failed: " + j.msg); addLog("ERROR stop: " + j.msg, "error"); }
      else if (seq === stopSeq) stopBanner("");
    })
    .catch(e => { done = true; clearTimeout(warn); stopBanner("STOP NOT SENT: panel not reachable (" + e + ")"); });
  if (why) addLog("STOP (" + why + ")", "panel");
}
function stopBanner(text) {
  let b = $("stop-banner");
  if (!b) { b = document.createElement("div"); b.id = "stop-banner"; b.className = "banner bad"; b.style.margin = "6px 12px"; document.querySelector("#tabbar").before(b); }
  b.hidden = !text; b.textContent = text || "";
}
function note(id, text) { const e = $(id); if (e) { e.hidden = !text; e.textContent = text || ""; } }
$("stop").addEventListener("pointerdown", e => { e.preventDefault(); stopNow("button"); });
$("claim").onclick = async () => {
  takeLead();
  const r = await fetch("/api/claim", { method: "POST", headers: { "Content-Type": "application/json", "X-G5-Client": CID }, body: "{}" });
  const j = await r.json(); if (j.you) state.myTag = j.you; setDriver(j.driver);
  if (!j.driving) addLog("another browser is driving (seat frees when it closes or idles 15 s)", "panel");
};
const typing = e => (e.target.tagName === "INPUT" && (e.target.type === "text" || e.target.type === "number")) || e.target.tagName === "TEXTAREA";
document.addEventListener("keydown", e => {
  // Esc always stops. Space stops unless you are typing in a text field (audit L5).
  if (e.code === "Escape" || (e.code === "Space" && !typing(e))) { e.preventDefault(); stopNow("key"); }
});

// ---------- tabs
function showTab(name) {
  if (name === current) return;
  const prev = current; current = name;
  document.querySelectorAll("#tabbar button[data-tab]").forEach(b => b.classList.toggle("on", b.dataset.tab === name));
  document.querySelectorAll(".tab").forEach(t => t.classList.toggle("on", t.id === "tab-" + name));
  if (prev) for (const fn of tabHooks.get(prev) || []) fn(false);
  for (const fn of tabHooks.get(name) || []) fn(true);
  try { localStorage.g5tab = name; } catch (e) { /* private mode */ }
  if (location.hash !== "#" + name) history.replaceState(null, "", "#" + name);
}
document.querySelectorAll("#tabbar button[data-tab]").forEach(b => b.onclick = () => showTab(b.dataset.tab));

// ---------- incoming
function on(t, fn) { if (!handlers.has(t)) handlers.set(t, []); handlers.get(t).push(fn); }
function setDriver(d) {
  state.driver = d;
  if (d && d === state.myTag) pill("p-drv", "you drive", "ok");
  else if (d) pill("p-drv", "view only (another browser drives)", "warn");
  else pill("p-drv", "seat free (first command takes it)", "");
}
function decodeFeatures(f) {
  if (f == null) return "?";
  const n = []; for (let i = 0; i < 32; i++) if ((f >>> i) & 1) n.push(FEAT[i] || "bit" + i);
  return "0x" + (f >>> 0).toString(16) + " " + n.join(" ");
}
function onTelemetry(d, fromStatus) {
  state.telemetry = d;
  if (!fromStatus) lastTelemAt = performance.now();
  const s = d.status | 0;
  pill("p-wd", s & 2 ? "WATCHDOG TRIPPED" : "watchdog ok", s & 2 ? "bad" : "ok");
  pill("p-mot", s & 4 ? "MOTORS ON" : "motors off", s & 4 ? "warn" : "");
  pill("p-srv", s & 8 ? "SERVOS ON" : "servos off", s & 8 ? "warn" : "");
}
const CORE_QUIET = new Set(["telemetry", "status", "panel", "hello_ack", "mode", "vision", "run_state", "params", "interlocks"]);
function onLine(v) {
  switch (v.t) {
    case "telemetry": if (v.data) onTelemetry(v.data); if ($("show-telem").checked) addLog(JSON.stringify(v)); break;
    case "status":
      state.status = v;
      pill("p-link", "link: " + v.link, v.link === "up" ? (v.proto_ok ? "ok" : "warn") : "bad");
      pill("p-fw", "fw: " + (v.esp_fw || "?"));
      { const f = v.esp_fw ? v.esp_features : null; if (f !== state.features) { state.features = f; pill("p-feat", "features: " + decodeFeatures(f)); } }
      if (v.telemetry && performance.now() - lastTelemAt > 1500) onTelemetry(v.telemetry, true);
      break;
    case "panel":
      state.panel = v; state.robotd = v.robotd;
      if (v.robotd_api !== undefined && v.robotd_api !== null) state.robotdApi = v.robotd_api;
      pill("p-robotd", "robotd: " + v.robotd + (state.robotdApi != null ? " (api " + state.robotdApi + ")" : ""), v.robotd === "up" ? "ok" : "bad");
      if (v.you) state.myTag = v.you;  // the server's short tag for this page (never the client ID itself)
      setDriver(v.driver); break;
    case "hello_ack": if (typeof v.v === "number") state.robotdApi = v.v; break;
    case "run_state":
      state.run = v;
      pill("p-run", "run: " + v.state + (v.leg ? " " + v.leg : ""), v.state === "failed" ? "bad" : v.state === "idle" || v.state === "done" ? "" : "warn");
      break;
    case "link": pill("p-link", "link: " + v.link, v.link === "up" ? "ok" : "bad"); addLog("link " + v.link, "panel"); break;
    case "log": addLog("[" + v.level + " " + v.t_ms + "] " + v.text, String(v.text).startsWith("fault") ? "fault" : ""); break;
    case "error": addLog("robotd error: " + v.msg, "error"); break;
    case "panel_note": addLog("panel: " + v.msg + (v.reply && v.reply.t === "error" ? " (" + v.reply.msg + ")" : ""), "panel"); break;
    case "panel_cmd": if (v.by !== state.myTag) addLog("[" + v.by + "] > " + JSON.stringify(v.cmd) + " -> " + JSON.stringify(v.reply), "cmd"); break;
    case "fault": addLog("FAULT " + v.code + " detail=" + v.detail + (v.feature ? " feature=" + v.feature : ""), "fault"); break;
    case "ack": addLog("ack " + (v.cmd || "?") + " seq=" + v.seq + " " + v.result, v.result === "Ok" ? "" : "error"); break;
    case "leg_done": addLog("leg_done id=" + v.id + " " + v.result + " dist=" + v.dist_mm + " mm yaw=" + v.yaw_deg + " deg " + v.ms + " ms", v.result === "Done" ? "panel" : "error"); break;
    case "run_log": addLog("run: " + v.text, v.level === "error" || v.level === "warn" ? "error" : "panel"); break;
    case "run_leg": addLog("run leg " + (v.name || v.id), "panel"); break;
    case "run_finished": addLog("RUN FINISHED " + v.result + (v.reason ? " (" + v.reason + ")" : ""), v.result === "done" ? "panel" : "error"); break;
    case "interlock": addLog("INTERLOCK " + (v.what || "?") + " " + JSON.stringify(v), "error"); break;
    default:
      if (!CORE_QUIET.has(v.t) && !handlers.has(v.t)) addLog(JSON.stringify(v));
  }
  for (const fn of (handlers.get(v.t) || []).concat(handlers.get("*") || [])) { try { fn(v); } catch (e) { console.error(e); } }
}
setInterval(() => {
  if (!lastTelemAt) return;
  const age = performance.now() - lastTelemAt;
  pill("p-age", "telemetry " + (age < 10000 ? Math.round(age) + " ms" : Math.round(age / 1000) + " s") + " ago", age < 300 ? "ok" : age < 2000 ? "warn" : "bad");
}, 250);
// ---------- one event stream per browser (audit M4). Browsers allow ~6 connections per host for
// ALL tabs; one EventSource per tab would let 6 tabs starve every command, STOP included. The
// leader tab holds the stream and relays each line to the other tabs over a BroadcastChannel.
const KEEP = ["panel", "status", "run_state", "interlocks", "telemetry"];
const lastOf = {};
let es = null, leader = false, lastHb = 0, bc = null, since = 0;
function setSse(up, why) {
  const was = state.sseUp;
  state.sseUp = up;
  if (up) pill("p-sse", "page: live" + (leader ? "" : " (via other tab)"), "ok");
  else {
    pill("p-sse", "page: " + (why || "reconnecting"), "bad");
    if (was) { addLog("event stream dropped", "error"); for (const fn of stopHooks) fn("stream dropped"); }
  }
}
function deliver(v) { if (KEEP.includes(v.t)) lastOf[v.t] = v; onLine(v); }
function openStream() {
  es = new EventSource("/events?client=" + encodeURIComponent(CID));
  es.onopen = () => { setSse(true); relay({ k: "sse", up: true }); };
  es.onmessage = e => {
    let v; try { v = JSON.parse(e.data); } catch (x) { addLog("raw: " + e.data); return; }
    deliver(v); relay({ k: "line", v });
  };
  es.onerror = () => { setSse(false); relay({ k: "sse", up: false }); };
}
function relay(m) { if (bc && leader) { m.tab = TAB; m.since = since; bc.postMessage(m); } }
function becomeLeader() {
  if (leader) return;
  leader = true; since = Date.now(); openStream();
  relay({ k: "hb" });
}
// A tab that sends a driving command takes the stream (newest leader wins; the others resign).
function takeLead() { if (!leader && bc) becomeLeader(); }
function resign() {
  if (!leader) return;
  leader = false;
  if (es) { es.close(); es = null; }
}
function connect() {
  if (!("BroadcastChannel" in window)) { leader = true; openStream(); return; }
  bc = new BroadcastChannel("g5panel");
  bc.onmessage = ev => {
    const m = ev.data || {};
    if (m.tab === TAB) return;
    if (m.k === "bye") { lastHb = 0; setTimeout(() => { if (!lastHb && !leader) becomeLeader(); }, 50 + Math.random() * 250); return; }
    if (m.k === "hello") { if (leader) { relay({ k: "hb" }); relay({ k: "sse", up: state.sseUp }); for (const t of KEEP) if (lastOf[t]) relay({ k: "line", v: lastOf[t] }); } return; }
    if (m.k === "line" || m.k === "hb" || m.k === "sse") {
      lastHb = Date.now();
      if (leader) {  // two leaders: the newest one (the tab that started driving) wins
        if (m.since > since || (m.since === since && m.tab < TAB)) resign(); else { relay({ k: "hb" }); return; }
      }
      if (m.k === "line") deliver(m.v);
      else if (m.k === "sse") setSse(m.up, "other tab reconnecting");
    }
  };
  bc.postMessage({ k: "hello", tab: TAB });
  setTimeout(() => { if (!lastHb) becomeLeader(); }, 600);
  setInterval(() => {
    if (leader) relay({ k: "hb" });
    else if (lastHb && Date.now() - lastHb > 2500) { setSse(false, "taking over the event stream"); becomeLeader(); }
  }, 400);
  // A closing tab: leader hands over at once; a tab that was driving sends a zero (its twin keeps the stream).
  window.addEventListener("pagehide", () => {
    if (Date.now() - lastMotionAt < 1500) {
      for (const body of ['{"t":"drive","v_mm_s":0,"w_dps":0}', '{"t":"motors","left":0,"right":0}'])
        try { fetch("/api", { method: "POST", keepalive: true, headers: { "Content-Type": "application/json", "X-G5-Client": CID }, body }); } catch (e) { /* closing */ }
    }
    if (leader) { resign(); try { bc.postMessage({ k: "bye", tab: TAB }); } catch (e) { /* closing */ } }
  });
}

window.G5 = {
  CID, api, get, on, addLog, note, stopNow, esc, fmtTime, state, decodeFeatures,
  onStop: fn => stopHooks.push(fn),
  onTab: (name, fn) => { if (!tabHooks.has(name)) tabHooks.set(name, []); tabHooks.get(name).push(fn); if (current === name) fn(true); },
  activeTab: () => current,
  isDriver: () => !!state.driver && state.driver === state.myTag,
  isStreamLeader: () => leader,
};
// first tab after every module registered its hooks (modules load after core with defer)
window.addEventListener("DOMContentLoaded", () => {
  const want = (location.hash || "").slice(1) || (function () { try { return localStorage.g5tab; } catch (e) { return null; } })() || "run";
  showTab(document.getElementById("tab-" + want) ? want : "run");
  try { if (localStorage.g5log) setLogOpen(true); } catch (e) { /* private mode */ }
  connect();
});
})();
