"use strict";
// Runs tab: list of recorded runs, download, replay (trajectory + ToF charts).
// Pure logic at the top (exported for node tests); DOM only inside the document guard.
(function () {

  const DEFAULT_GEO = { cprL: 1400, cprR: 1400, diaL: 65, diaR: 65, track: 245, signL: 1, signR: 1 };
  const GEO_KEYS = {
    cprL: ["drive.counts_per_rev_left", "drive.counts_per_rev"],
    cprR: ["drive.counts_per_rev_right", "drive.counts_per_rev"],
    diaL: ["drive.wheel_diameter_left_mm", "drive.wheel_diameter_mm"],
    diaR: ["drive.wheel_diameter_right_mm", "drive.wheel_diameter_mm"],
    track: ["drive.track_width_mm"],
    signL: ["drive.encoder_sign_left"],
    signR: ["drive.encoder_sign_right"],
  };

  function num(v) {
    if (v === null || v === undefined || v === "" || typeof v === "boolean") return null;
    const n = Number(v);
    return Number.isFinite(n) ? n : null;
  }

  function fmtSize(bytes) {
    const b = num(bytes);
    if (b === null || b < 0) return "";
    if (b < 1024) return b + " B";
    if (b < 1024 * 1024) return (b / 1024).toFixed(1) + " KB";
    if (b < 1024 * 1024 * 1024) return (b / 1048576).toFixed(1) + " MB";
    return (b / 1073741824).toFixed(2) + " GB";
  }

  function fmtDuration(s) {
    const v = num(s);
    if (v === null || v < 0) return "";
    if (v < 60) return v.toFixed(1) + " s";
    const m = Math.floor(v / 60), r = Math.round(v - m * 60);
    if (m < 60) return m + " m " + String(r).padStart(2, "0") + " s";
    return Math.floor(m / 60) + " h " + String(m % 60).padStart(2, "0") + " m";
  }

  function startMs(start) {
    if (start === null || start === undefined || start === "") return NaN;
    if (typeof start === "number") return start > 1e11 ? start : start * 1000;  // ms or s epoch
    const p = Date.parse(String(start));
    return Number.isFinite(p) ? p : NaN;
  }

  function fmtStart(start) {
    if (start === null || start === undefined || start === "") return "";
    if (typeof start === "string" && /^\d{4}-\d\d-\d\dT/.test(start)) return start.replace("T", " ").slice(0, 19);
    const ms = startMs(start);
    if (!Number.isFinite(ms)) return String(start);
    const d = new Date(ms), p = (n) => String(n).padStart(2, "0");
    return d.getFullYear() + "-" + p(d.getMonth() + 1) + "-" + p(d.getDate()) + " " + p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
  }

  // robotd {"t":"runs","runs":[...]} (or "list", or a bare array) -> runs, newest first.
  function parseRunList(reply) {
    let list = [];
    if (Array.isArray(reply)) list = reply;
    else if (reply && Array.isArray(reply.runs)) list = reply.runs;
    else if (reply && Array.isArray(reply.list)) list = reply.list;
    const runs = list.filter((r) => r && typeof r === "object" && r.id !== undefined && r.id !== null)
      .map((r) => Object.assign({}, r, { id: String(r.id) }));
    runs.sort((a, b) => {
      const ta = startMs(a.start), tb = startMs(b.start);
      const fa = Number.isFinite(ta), fb = Number.isFinite(tb);
      if (fa && fb && ta !== tb) return tb - ta;
      if (fa !== fb) return fa ? -1 : 1;
      return a.id < b.id ? 1 : a.id > b.id ? -1 : 0;
    });
    return runs;
  }

  // Nested objects -> dotted keys; arrays stay values.
  function flattenObj(obj, prefix, out) {
    out = out || {};
    if (!obj || typeof obj !== "object" || Array.isArray(obj)) return out;
    for (const k of Object.keys(obj)) {
      const key = prefix ? prefix + "." + k : k, v = obj[k];
      if (v && typeof v === "object" && !Array.isArray(v)) flattenObj(v, key, out);
      else out[key] = v;
    }
    return out;
  }

  // Tiny TOML reader: [section] headers and key = number|bool|"string" lines (enough for geometry).
  function tomlFlat(text) {
    const out = {};
    let sec = "";
    for (let line of String(text || "").split(/\r?\n/)) {
      let q = null, cut = line.length;
      for (let i = 0; i < line.length; i++) {
        const c = line[i];
        if (q) { if (c === q) q = null; } else if (c === '"' || c === "'") q = c; else if (c === "#") { cut = i; break; }
      }
      line = line.slice(0, cut).trim();
      if (!line) continue;
      let m = /^\[\[\s*([^\]]+?)\s*\]\]$/.exec(line);
      if (m) { sec = null; continue; }               // array of tables: skip
      m = /^\[\s*([^\]]+?)\s*\]$/.exec(line);
      if (m) { sec = m[1].replace(/\s+/g, "").replace(/"/g, ""); continue; }
      if (sec === null) continue;
      m = /^("?)([A-Za-z0-9_.\-]+)\1\s*=\s*(.+)$/.exec(line);
      if (!m) continue;
      const key = (sec ? sec + "." : "") + m[2], raw = m[3].trim();
      let v;
      if (raw === "true" || raw === "false") v = raw === "true";
      else if (/^[+-]?[\d_]*\.?[\d_]+([eE][+-]?\d+)?$/.test(raw)) v = Number(raw.replace(/_/g, ""));
      else if (/^".*"$|^'.*'$/.test(raw)) v = raw.slice(1, -1);
      else v = raw;
      out[key] = v;
    }
    return out;
  }

  // Geometry keys found in a run's meta.json (tolerant about where robotd put them).
  function metaFlat(meta) {
    const out = {};
    if (!meta || typeof meta !== "object") return out;
    const add = (src) => {
      if (!src) return;
      if (typeof src === "string") Object.assign(out, tomlFlat(src));
      else if (typeof src === "object") {
        if (typeof src.text === "string") Object.assign(out, tomlFlat(src.text));
        if (src.values && typeof src.values === "object") Object.assign(out, flattenObj(src.values));
        Object.assign(out, flattenObj(src));
      }
    };
    add(meta.robot_toml); add(meta.robot); add(meta.config); add(meta.params);
    return out;
  }

  // live: params values (flat or nested); meta: meta.json object. -> geometry + where it came from.
  function pickGeometry(live, meta) {
    const sources = [["live params", flattenObj(live || {})], ["run meta", metaFlat(meta)]];
    const geo = { from: {}, defaults: [] };
    for (const f of Object.keys(GEO_KEYS)) {
      let val = null, src = "default";
      for (const [name, flat] of sources) {
        for (const k of GEO_KEYS[f]) {
          const n = num(flat[k]);
          if (n === null) continue;
          if (f.startsWith("sign")) { if (n !== 0) { val = Math.sign(n); break; } }
          else if (n > 0) { val = n; break; }
        }
        if (val !== null) { src = name; break; }
      }
      if (val === null) { val = DEFAULT_GEO[f]; if (!f.startsWith("sign")) geo.defaults.push(f); }
      geo[f] = val; geo.from[f] = src;
    }
    const used = Array.from(new Set(Object.values(geo.from).filter((s) => s !== "default")));
    geo.label = (used.length ? used.join(" + ") : "") + (geo.defaults.length ? (used.length ? " " : "") + "(default geometry" + (used.length ? ": " + geo.defaults.join(", ") : "") + ")" : "");
    return geo;
  }

  function arrN(v, n) {
    if (!Array.isArray(v) || v.length < n) return null;
    return v.slice(0, n).map((x) => num(x));
  }

  function lineTime(o) {
    const ts = num(o.ts);
    if (ts !== null) return ts;
    if (typeof o.wall === "string") { const p = Date.parse(o.wall); if (Number.isFinite(p)) return p / 1000; }
    return null;
  }

  // One events.jsonl object -> normalised telemetry sample, or null.
  function telOf(o) {
    if (!o || typeof o !== "object") return null;
    const isTel = o.t === "telemetry" || o.t === "tel" || (o.t === undefined && (o.enc || o.tof_mm));
    if (!isTel) return null;
    const d = o.data && typeof o.data === "object" ? o.data : o;
    let enc = arrN(d.enc, 2);
    if (enc && (enc[0] === null || enc[1] === null)) enc = null;
    let tof = arrN(d.tof_mm !== undefined ? d.tof_mm : d.tof, 3);
    if (tof) tof = tof.map((v) => (v === null || v < 0 || v > 60000 ? null : v));
    return {
      enc, tof: tof || [null, null, null],
      yaw: num(d.yaw_cdeg), gyro: num(d.gyro_z_cdps),
      wheel: arrN(d.wheel_mm_s, 2), motors: arrN(d.motors, 2),
      battery_mv: num(d.battery_mv), leg_id: num(d.leg_id), leg_phase: num(d.leg_phase),
      status: d.status !== undefined ? d.status : null,
    };
  }

  // events lines (objects or JSON strings) -> {tel, legs, states, t0, tEnd, counts}
  function parseEvents(lines) {
    const out = { tel: [], legs: [], states: [], t0: null, tEnd: 0, total: 0, bad: 0, counts: {} };
    const objs = [];
    let last = null;
    for (let o of Array.isArray(lines) ? lines : []) {
      if (typeof o === "string") { try { o = JSON.parse(o); } catch (e) { out.bad++; continue; } }
      if (!o || typeof o !== "object" || Array.isArray(o)) { out.bad++; continue; }
      let ts = lineTime(o);
      if (ts === null) ts = last;
      if (ts !== null) last = ts;
      objs.push([o, ts]);
    }
    out.total = objs.length;
    for (const [, ts] of objs) if (ts !== null && (out.t0 === null || ts < out.t0)) out.t0 = ts;
    const t0 = out.t0 === null ? 0 : out.t0;
    objs.forEach(([o, ts], i) => {
      const t = ts === null ? i * 0.05 : ts - t0;
      const type = String(o.t === undefined ? "?" : o.t);
      out.counts[type] = (out.counts[type] || 0) + 1;
      if (t > out.tEnd) out.tEnd = t;
      const s = telOf(o);
      if (s) { s.t = t; out.tel.push(s); return; }
      if (o.t === "leg_done") out.legs.push({ t, id: o.id, result: o.result, dist_mm: num(o.dist_mm), yaw_deg: num(o.yaw_deg), ms: num(o.ms) });
      else if (o.t === "run_state") out.states.push({ t, state: o.state, leg: o.leg, elapsed_s: num(o.elapsed_s), red_wait_s: num(o.red_wait_s) });
    });
    const byT = (a, b) => a.t - b.t;
    out.tel.sort(byT); out.legs.sort(byT); out.states.sort(byT);
    return out;
  }

  function wrapPi(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
  }

  // Dead reckoning. Frame: start at (0,0) facing +Y, heading + = CCW (left). One point per sample.
  function deadReckon(tel, geo) {
    geo = Object.assign({}, DEFAULT_GEO, geo || {});
    const pts = [];
    let x = 0, y = 0, th = 0, prev = null, yaw0 = null, usedYaw = false, usedEnc = false, jumps = 0;
    for (const s of tel || []) {
      let dl = 0, dr = 0;
      if (s.enc && prev) {
        const cl = s.enc[0] - prev[0], cr = s.enc[1] - prev[1];
        if (Math.abs(cl) > 10 * geo.cprL || Math.abs(cr) > 10 * geo.cprR) jumps++;   // encoder reset / glitch
        else {
          dl = geo.signL * cl / geo.cprL * Math.PI * geo.diaL;
          dr = geo.signR * cr / geo.cprR * Math.PI * geo.diaR;
        }
      }
      if (s.enc) prev = s.enc;
      let dth;
      if (s.yaw !== null && s.yaw !== undefined) {
        const yr = s.yaw / 100 * Math.PI / 180;
        if (yaw0 === null) yaw0 = yr;
        dth = wrapPi(yr - yaw0 - th);
        usedYaw = true;
      } else {
        dth = (dr - dl) / geo.track;
        if (dl || dr) usedEnc = true;
      }
      const ds = (dl + dr) / 2, thm = th + dth / 2;
      x += -ds * Math.sin(thm);
      y += ds * Math.cos(thm);
      th += dth;
      pts.push({ x, y, th, t: s.t });
    }
    return { pts, usedYaw, usedEncHeading: usedEnc, jumps };
  }

  // ToF lines; null = gap.
  function tofSeries(tel) {
    const out = { t: [], left: [], front: [], right: [], max: 0, any: false };
    for (const s of tel || []) {
      out.t.push(s.t);
      ["left", "front", "right"].forEach((k, i) => {
        const v = s.tof ? s.tof[i] : null;
        out[k].push(v === undefined ? null : v);
        if (v !== null && v !== undefined) { out.any = true; if (v > out.max) out.max = v; }
      });
    }
    return out;
  }

  // run_state -> shaded spans for waiting_light: [{t0,t1}]
  function waitSpans(states, tEnd) {
    const spans = [];
    let open = null;
    for (const s of states || []) {
      if (s.state === "waiting_light") { if (open === null) open = s.t; }
      else if (open !== null) { spans.push({ t0: open, t1: s.t }); open = null; }
    }
    if (open !== null) spans.push({ t0: open, t1: Math.max(open, tEnd || open) });
    return spans;
  }

  // Index of the sample nearest to time t (times sorted ascending).
  function nearestIndex(times, t) {
    const n = times.length;
    if (!n) return -1;
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (times[mid] <= t) lo = mid; else hi = mid; }
    return Math.abs(times[hi] - t) < Math.abs(times[lo] - t) ? hi : lo;
  }

  // Grid step ~ raw, rounded to 1/2/5 x 10^n.
  function niceStep(raw) {
    if (!(raw > 0) || !Number.isFinite(raw)) return 1;
    const p = Math.pow(10, Math.floor(Math.log10(raw))), f = raw / p;
    return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * p;
  }

  const api = { fmtSize, fmtDuration, fmtStart, parseRunList, flattenObj, tomlFlat, metaFlat, pickGeometry,
    telOf, parseEvents, deadReckon, tofSeries, waitSpans, nearestIndex, niceStep, DEFAULT_GEO };
  if (typeof module !== "undefined" && module.exports) module.exports = api;

  if (typeof document === "undefined") return;
  // ------------------------------------------------------------------ DOM
  const G5 = window.G5;
  const root = document.getElementById("tab-runs");
  if (!G5 || !root) return;
  const esc = G5.esc;
  const C = { line: "#2c333d", dim: "#8b95a3", fg: "#e4e8ee", ok: "#3fb950", warn: "#d29922", bad: "#f85149", acc: "#4c8dff", grid: "#232a33" };
  const TOF_COL = { left: C.acc, front: C.ok, right: C.warn };

  const style = document.createElement("style");
  style.textContent =
    "#runs-table td,#runs-table th{padding:3px 8px;text-align:left;white-space:nowrap}" +
    "#runs-table tr.runs-sel td{background:#26303c}" +
    "#runs-table a{color:var(--acc)}" +
    // one screen: list on top (scrolls), then run info + legs | replay plots sized to the space left
    "#tab-runs.on{grid-template-columns:minmax(0,1fr) minmax(0,2fr);grid-template-rows:minmax(120px,22%) minmax(0,1fr);" +
      "grid-template-areas:'list list' 'info replay';align-content:stretch}" +
    "#tab-runs.on:has(#runs-view[hidden]){grid-template-areas:'list list' 'list list'}" +
    ".runs-list{grid-area:list}.runs-info{grid-area:info}.runs-replay{grid-area:replay}" +
    "#runs-view:not([hidden]){display:contents}" +
    "#runs-geo{flex:1 1 0;min-width:0;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}" +
    "#runs-at{grid-template-columns:repeat(4,auto minmax(0,1fr))}" +
    "#runs-plots:not([hidden]){display:flex;flex-direction:column;flex:1 1 0;min-height:0}" +
    ".runs-charts{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));grid-template-rows:minmax(0,1fr);gap:12px;margin:4px 0;flex:1 1 0;min-height:200px}" +
    ".runs-chart{display:flex;flex-direction:column;min-height:0;overflow:hidden}" +
    ".runs-chart canvas{display:block;width:100%;background:#11151a;border-radius:8px;margin-top:4px}" +
    "@media (max-width:760px),(max-height:520px){#tab-runs.on{grid-template-columns:minmax(0,1fr);grid-template-rows:none;grid-template-areas:'list' 'info' 'replay'}" +
      ".runs-charts{flex:none;grid-template-rows:none}.runs-chart{overflow:visible}}" +
    ".runs-legend span{margin-right:10px;font-size:12px}" +
    "#runs-raw{max-height:320px;overflow:auto;background:#0d1014;padding:6px;border-radius:6px;font:12px ui-monospace,Menlo,monospace}" +
    "#runs-scrub{width:100%}" +
    "#runs-legs td,#runs-legs th{padding:2px 8px;text-align:left}";
  document.head.appendChild(style);

  root.innerHTML =
    '<section class="runs-list fill"><h2>Runs</h2>' +
    '<div class="row"><button id="runs-refresh">Refresh</button><small id="runs-info"></small></div>' +
    '<div class="note" id="runs-note" hidden></div>' +
    '<div class="scroll"><table id="runs-table"><thead><tr><th>id</th><th>mode</th><th>label</th><th>start</th>' +
    '<th>duration</th><th>result</th><th>size</th><th></th></tr></thead><tbody></tbody></table></div></section>' +
    '<div id="runs-view" hidden>' +
    '<section class="runs-info fill"><h2>Run <span id="runs-vid"></span></h2>' +
    '<div class="kv kv2" id="runs-meta"></div>' +
    '<details><summary><small>raw meta.json</small></summary><pre id="runs-raw"></pre></details>' +
    '<div id="runs-legwrap" class="scroll" hidden><h2 style="margin-top:10px">Legs</h2><table id="runs-legs"></table></div>' +
    '</section>' +
    '<section class="runs-replay fill"><h2>Replay</h2>' +
    '<div class="note" id="runs-vnote" hidden></div>' +
    '<div class="row"><small id="runs-geo"></small></div>' +
    '<div id="runs-plots" hidden>' +
    '<div class="runs-charts"><div class="runs-chart"><b>Trajectory (mm, dead reckoning)</b>' +
    '<div class="runs-legend"><span style="color:' + C.ok + '">&#9679; start</span><span style="color:' + C.bad + '">&#9632; end</span>' +
    '<span style="color:' + C.warn + '">&#9670; leg done</span><span style="color:#fff">&#9675; scrubber</span></div>' +
    '<canvas id="runs-traj"></canvas></div>' +
    '<div class="runs-chart"><b>ToF (mm) vs time (s)</b><div class="runs-legend">' +
    '<span style="color:' + TOF_COL.left + '">&#9473; left</span><span style="color:' + TOF_COL.front + '">&#9473; front</span>' +
    '<span style="color:' + TOF_COL.right + '">&#9473; right</span><span style="color:' + C.bad + '">&#9608; waiting light</span></div>' +
    '<canvas id="runs-tof"></canvas></div></div>' +
    '<input type="range" id="runs-scrub" min="0" max="0" value="0" step="1">' +
    '<div class="kv kv2" id="runs-at"></div></div>' +
    '</section></div>';

  const $id = (id) => document.getElementById(id);
  const S = { runs: [], loaded: false, view: null, seq: 0 };

  async function refresh() {
    $id("runs-info").textContent = "loading...";
    const r = await G5.api({ t: "runs" }, true);
    S.loaded = true;
    if (!r || r.t === "error") {
      const msg = (r && r.msg) || "no reply";
      G5.note("runs-note", "Could not list runs: " + msg + (/unknown (t\b|command)/i.test(msg) ? " (robotd does not support run listing yet; downloads of known run ids still work)" : ""));
      $id("runs-info").textContent = "";
      return;
    }
    G5.note("runs-note", "");
    S.runs = parseRunList(r);
    $id("runs-info").textContent = S.runs.length + " run" + (S.runs.length === 1 ? "" : "s") + " (" + G5.fmtTime() + ")";
    renderList();
  }

  function renderList() {
    const tb = $id("runs-table").tBodies[0];
    if (!S.runs.length) { tb.innerHTML = '<tr><td colspan="8"><small>No runs recorded yet.</small></td></tr>'; return; }
    tb.innerHTML = S.runs.map((r) => {
      const id = encodeURIComponent(r.id), sel = S.view && S.view.id === r.id ? ' class="runs-sel"' : "";
      return "<tr" + sel + "><td>" + esc(r.id) + "</td><td>" + esc(r.mode == null ? "" : r.mode) + "</td><td>" + esc(r.label == null ? "" : r.label) +
        "</td><td>" + esc(fmtStart(r.start)) + "</td><td>" + esc(fmtDuration(r.duration_s)) + "</td><td>" + esc(r.result == null ? "" : r.result) +
        "</td><td>" + esc(fmtSize(r.bytes)) + '</td><td><button data-runs-view="' + esc(r.id) + '">View</button> ' +
        '<a href="/runs/' + id + '.tar.gz" download="' + esc(r.id) + '.tar.gz">Download</a></td></tr>';
    }).join("");
  }

  $id("runs-refresh").addEventListener("click", refresh);
  $id("runs-table").addEventListener("click", (e) => {
    const b = e.target.closest("button[data-runs-view]");
    if (b) view(b.getAttribute("data-runs-view"));
  });
  G5.onTab("runs", (active) => {
    if (active && !S.loaded) refresh();
    if (active && S.view) draw();
  });

  const META_FIELDS = [["mode", "Mode"], ["label", "Label"], ["result", "Result"], ["route", "Route"], ["start", "Start"],
    ["started", "Start"], ["end", "End"], ["ended", "End"], ["duration_s", "Duration"], ["red_wait_s", "Red wait"],
    ["git_rev", "Git rev"], ["git", "Git"], ["robot_toml_hash", "robot.toml hash"]];

  function renderMeta(meta) {
    const rows = [], seen = new Set();
    for (const [k, label] of META_FIELDS) {
      if (meta[k] === undefined || meta[k] === null || seen.has(label)) continue;
      seen.add(label);
      let v = meta[k];
      if (k === "duration_s") v = fmtDuration(v);
      else if (k === "red_wait_s") v = (num(v) === null ? v : num(v).toFixed(1) + " s");
      else if (typeof v === "object") v = JSON.stringify(v).slice(0, 200);
      rows.push("<b>" + esc(label) + "</b><span>" + esc(v) + "</span>");
    }
    $id("runs-meta").innerHTML = rows.join("") || "<b>meta</b><span>(no known fields)</span>";
  }

  async function view(id) {
    const my = ++S.seq;
    $id("runs-view").hidden = false;
    $id("runs-vid").textContent = id + " (loading...)";
    $id("runs-plots").hidden = true; $id("runs-legwrap").hidden = true;
    G5.note("runs-vnote", "");
    S.view = { id };
    renderList();
    const enc = encodeURIComponent(id);
    const [m, ev, pr] = await Promise.all([
      G5.get("/runs/" + enc + "/meta"),
      G5.get("/runs/" + enc + "/events?max=4000"),
      G5.api({ t: "params" }, true),
    ]);
    if (my !== S.seq) return;            // another View was clicked meanwhile
    $id("runs-vid").textContent = id;
    const meta = m && m.t !== "error" ? (m.meta && typeof m.meta === "object" ? m.meta : m) : null;
    const notes = [];
    if (meta) { renderMeta(meta); $id("runs-raw").textContent = JSON.stringify(meta, null, 2); }
    else { $id("runs-meta").innerHTML = ""; $id("runs-raw").textContent = ""; notes.push("meta.json: " + ((m && m.msg) || "not available")); }
    const live = pr && pr.t !== "error" ? pr.values : null;
    const geo = pickGeometry(live, meta);
    if (!ev || ev.t === "error") {
      notes.push("events: " + ((ev && ev.msg) || "not available"));
      G5.note("runs-vnote", notes.join(" | "));
      return;
    }
    const P = parseEvents(ev.lines);
    const traj = deadReckon(P.tel, geo);
    S.view = { id, meta, geo, P, traj, tof: tofSeries(P.tel), spans: waitSpans(P.states, P.tEnd), times: P.tel.map((s) => s.t) };
    const total = num(ev.total), kept = num(ev.kept), every = num(ev.every), nTel = num(ev.telemetry);
    if (every !== null && every > 1) notes.push("telemetry thinned by the server: every " + every + "th of " + (nTel === null ? "?" : nTel) + " lines");
    else if (total !== null && kept !== null && kept < total) notes.push("showing " + kept + " of " + total + " lines (thinned by the server)");
    if (P.bad) notes.push(P.bad + " unreadable lines skipped");
    if (traj.jumps) notes.push(traj.jumps + " encoder jumps skipped (reset?)");
    if (!P.tel.length) {
      const kinds = Object.keys(P.counts).map((k) => k + " " + P.counts[k]).join(", ");
      notes.push("No telemetry in this run, so no charts" + (P.total ? " (" + P.total + " lines: " + kinds + ")" : " (no event lines)") + ".");
    } else if (!P.tel.some((s) => s.enc)) notes.push("Telemetry has no encoder counts: trajectory not available.");
    G5.note("runs-vnote", notes.join(" | "));
    $id("runs-geo").textContent = "Geometry: " + geo.label + " | wheel " + geo.diaL + "/" + geo.diaR + " mm, track " + geo.track +
      " mm, counts/rev " + geo.cprL + "/" + geo.cprR + ", enc sign " + geo.signL + "/" + geo.signR +
      " | heading from " + (traj.usedYaw ? (traj.usedEncHeading ? "IMU yaw + encoders (gaps)" : "IMU yaw") : "encoders");
    $id("runs-geo").title = $id("runs-geo").textContent;
    renderLegs(P.legs);
    if (P.tel.length) {
      const sc = $id("runs-scrub");
      sc.max = String(P.tel.length - 1); sc.value = "0";
      $id("runs-plots").hidden = false;
      draw();
    }
  }

  function renderLegs(legs) {
    if (!legs.length) { $id("runs-legwrap").hidden = true; return; }
    $id("runs-legwrap").hidden = false;
    const f = (v, d) => (v === null || v === undefined ? "" : (typeof v === "number" ? v.toFixed(d) : String(v)));
    $id("runs-legs").innerHTML = "<tr><th>t (s)</th><th>id</th><th>result</th><th>dist mm</th><th>yaw deg</th><th>ms</th></tr>" +
      legs.map((l) => "<tr><td>" + f(l.t, 2) + "</td><td>" + esc(f(l.id, 0)) + "</td><td>" + esc(f(l.result)) + "</td><td>" + f(l.dist_mm, 0) +
        "</td><td>" + f(l.yaw_deg, 1) + "</td><td>" + f(l.ms, 0) + "</td></tr>").join("");
  }

  // Height left for a canvas in its chart box. The one-screen layout gives the box its height (not the
  // canvas), so the plot fills it; when the box just wraps the canvas (small screens) keep the old height.
  function fitHeight(cv, want) {
    const box = cv.parentElement;
    if (!box) return want;
    const free = Math.floor(box.getBoundingClientRect().bottom - cv.getBoundingClientRect().top) - 6;
    return free >= 140 && getComputedStyle(box).overflow === "hidden" ? Math.min(free, 640) : want;
  }

  function setupCanvas(cv, h) {
    const w = Math.max(240, cv.clientWidth || (cv.parentElement && cv.parentElement.clientWidth) || 480);
    const dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); cv.style.height = h + "px";
    const ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.font = "11px -apple-system,system-ui,sans-serif";
    return { ctx, w, h };
  }

  function draw() {
    const V = S.view;
    if (!V || !V.P || !V.P.tel.length || $id("runs-plots").hidden) return;
    const idx = Math.min(V.P.tel.length - 1, Math.max(0, Number($id("runs-scrub").value) || 0));
    readout(V, idx); drawTraj(V, idx); drawTof(V, idx);  // readout first: it sets the height left for the charts
  }

  function drawTraj(V, idx) {
    const cv = $id("runs-traj");
    const wGuess = cv.clientWidth || 480;
    const { ctx, w, h } = setupCanvas(cv, fitHeight(cv, Math.min(520, Math.max(260, wGuess))));
    const pts = V.traj.pts;
    if (!V.P.tel.some((s) => s.enc)) { ctx.fillStyle = C.dim; ctx.fillText("no encoder data", 12, 20); return; }
    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    for (const p of pts) { if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x; if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y; }
    const pad = 28, rx = Math.max(200, maxX - minX), ry = Math.max(200, maxY - minY);
    const s = Math.min((w - 2 * pad) / rx, (h - 2 * pad) / ry);
    const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
    const X = (x) => w / 2 + (x - cx) * s, Y = (y) => h / 2 - (y - cy) * s;
    // grid
    const step = niceStep(60 / s);
    ctx.strokeStyle = C.grid; ctx.fillStyle = C.dim; ctx.lineWidth = 1;
    const x0 = cx - w / 2 / s, x1 = cx + w / 2 / s, y0 = cy - h / 2 / s, y1 = cy + h / 2 / s;
    for (let g = Math.ceil(x0 / step) * step; g <= x1; g += step) {
      ctx.beginPath(); ctx.moveTo(X(g) + .5, 0); ctx.lineTo(X(g) + .5, h); ctx.stroke(); ctx.fillText(String(Math.round(g)), X(g) + 2, h - 4);
    }
    for (let g = Math.ceil(y0 / step) * step; g <= y1; g += step) {
      ctx.beginPath(); ctx.moveTo(0, Y(g) + .5); ctx.lineTo(w, Y(g) + .5); ctx.stroke(); ctx.fillText(String(Math.round(g)), 2, Y(g) - 2);
    }
    ctx.strokeStyle = C.line; ctx.beginPath(); ctx.moveTo(X(0), 0); ctx.lineTo(X(0), h); ctx.moveTo(0, Y(0)); ctx.lineTo(w, Y(0)); ctx.stroke();
    // path
    ctx.strokeStyle = C.acc; ctx.lineWidth = 2; ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(X(p.x), Y(p.y)) : ctx.moveTo(X(p.x), Y(p.y))));
    ctx.stroke();
    // legs
    ctx.fillStyle = C.warn;
    for (const l of V.P.legs) {
      const i = nearestIndex(V.times, l.t); if (i < 0) continue;
      const px = X(pts[i].x), py = Y(pts[i].y);
      ctx.beginPath(); ctx.moveTo(px, py - 6); ctx.lineTo(px + 6, py); ctx.lineTo(px, py + 6); ctx.lineTo(px - 6, py); ctx.closePath(); ctx.fill();
      ctx.fillText(String(l.id === undefined ? "" : l.id) + " " + String(l.result || ""), px + 8, py - 6);
    }
    // start / end
    const a = pts[0], b = pts[pts.length - 1];
    ctx.fillStyle = C.ok; ctx.beginPath(); ctx.arc(X(a.x), Y(a.y), 6, 0, 2 * Math.PI); ctx.fill();
    ctx.fillStyle = C.bad; ctx.fillRect(X(b.x) - 5, Y(b.y) - 5, 10, 10);
    // scrubber marker with heading
    const p = pts[idx];
    ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), 7, 0, 2 * Math.PI); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y)); ctx.lineTo(X(p.x) - Math.sin(p.th) * 18, Y(p.y) - Math.cos(p.th) * 18); ctx.stroke();
    ctx.fillStyle = C.dim; ctx.fillText("+Y fwd at start, grid " + step + " mm", 6, 12);
  }

  function drawTof(V, idx) {
    const cv = $id("runs-tof");
    const { ctx, w, h } = setupCanvas(cv, fitHeight(cv, 300));
    const T = V.tof;
    if (!T.any) { ctx.fillStyle = C.dim; ctx.fillText("no valid ToF readings in this run", 12, 20); }
    const padL = 42, padR = 8, padT = 18, padB = 20;
    const tMax = Math.max(V.P.tEnd, T.t[T.t.length - 1] || 0, 0.1);
    const vMax = Math.max(100, T.max * 1.05);
    const X = (t) => padL + (t / tMax) * (w - padL - padR), Y = (v) => h - padB - (v / vMax) * (h - padT - padB);
    // waiting_light spans
    ctx.fillStyle = "rgba(248,81,73,0.16)";
    for (const sp of V.spans) ctx.fillRect(X(sp.t0), padT, Math.max(1, X(sp.t1) - X(sp.t0)), h - padT - padB);
    // grid
    ctx.strokeStyle = C.grid; ctx.fillStyle = C.dim; ctx.lineWidth = 1;
    const vs = niceStep(vMax / 5), ts = niceStep(tMax / 8);
    for (let v = 0; v <= vMax; v += vs) { ctx.beginPath(); ctx.moveTo(padL, Y(v) + .5); ctx.lineTo(w - padR, Y(v) + .5); ctx.stroke(); ctx.fillText(String(Math.round(v)), 4, Y(v) + 4); }
    for (let t = 0; t <= tMax + 1e-9; t += ts) { ctx.beginPath(); ctx.moveTo(X(t) + .5, padT); ctx.lineTo(X(t) + .5, h - padB); ctx.stroke(); ctx.fillText(String(+t.toFixed(2)), X(t) + 2, h - 6); }
    // lines with gaps
    for (const k of ["left", "front", "right"]) {
      ctx.strokeStyle = TOF_COL[k]; ctx.lineWidth = 1.5; ctx.beginPath();
      let pen = false;
      T[k].forEach((v, i) => {
        if (v === null) { pen = false; return; }
        if (pen) ctx.lineTo(X(T.t[i]), Y(v)); else { ctx.moveTo(X(T.t[i]), Y(v)); pen = true; }
      });
      ctx.stroke();
    }
    // leg_done markers
    ctx.setLineDash([4, 3]); ctx.strokeStyle = C.warn; ctx.fillStyle = C.warn;
    V.P.legs.forEach((l, i) => {
      ctx.beginPath(); ctx.moveTo(X(l.t) + .5, padT); ctx.lineTo(X(l.t) + .5, h - padB); ctx.stroke();
      ctx.fillText(String(l.result || l.id || "leg"), X(l.t) + 3, padT - 4 + (i % 2) * 12 + 8);
    });
    ctx.setLineDash([]);
    // scrubber
    const t = T.t[idx];
    ctx.strokeStyle = "#fff"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(X(t) + .5, padT); ctx.lineTo(X(t) + .5, h - padB); ctx.stroke();
  }

  function readout(V, idx) {
    const s = V.P.tel[idx], p = V.traj.pts[idx];
    const f = (v, d) => (v === null || v === undefined ? "-" : Number(v).toFixed(d));
    const a2 = (a) => (a ? a.map((v) => (v === null ? "-" : v)).join(" / ") : "-");
    const rows = [
      ["t", f(s.t, 3) + " s  (" + (idx + 1) + "/" + V.P.tel.length + ")"],
      ["enc L / R", a2(s.enc)],
      ["ToF L / F / R mm", a2(s.tof)],
      ["yaw", s.yaw === null ? "-" : f(s.yaw / 100, 1) + " deg"],
      ["wheel mm/s", a2(s.wheel)],
      ["motors", a2(s.motors)],
      ["x, y (DR)", f(p.x, 0) + ", " + f(p.y, 0) + " mm, heading " + f(p.th * 180 / Math.PI, 1) + " deg"],
    ];
    if (s.leg_id !== null) rows.push(["leg id / phase", f(s.leg_id, 0) + " / " + f(s.leg_phase, 0)]);
    if (s.battery_mv !== null) rows.push(["battery", f(s.battery_mv / 1000, 2) + " V"]);
    $id("runs-at").innerHTML = rows.map(([k, v]) => "<b>" + esc(k) + "</b><span>" + esc(v) + "</span>").join("");
  }

  $id("runs-scrub").addEventListener("input", draw);
  let rz = 0;
  window.addEventListener("resize", () => { clearTimeout(rz); rz = setTimeout(() => { if (G5.activeTab() === "runs") draw(); }, 150); });
})();
