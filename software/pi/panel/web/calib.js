"use strict";
// Calibration tab: live robot.toml params vs the git baseline, edit one value live, save / reload.
// Pure logic at the top (exported for node tests); DOM only inside the document guard.
(function () {

  // Nested objects -> dotted keys ("drive": {"track_width_mm": 245} -> "drive.track_width_mm"). Arrays stay values.
  function flatten(obj, prefix, out) {
    out = out || {};
    if (!obj || typeof obj !== "object" || Array.isArray(obj)) return out;
    for (const k of Object.keys(obj)) {
      const key = prefix ? prefix + "." + k : k, v = obj[k];
      if (v && typeof v === "object" && !Array.isArray(v)) flatten(v, key, out);
      else out[key] = v;
    }
    return out;
  }

  function kindOf(v) {
    if (v === null || v === undefined) return "null";
    if (typeof v === "boolean") return "bool";
    if (typeof v === "number") return "number";
    if (typeof v === "string") return "string";
    if (Array.isArray(v)) return "array";
    return "object";
  }

  // Equal within tol (relative to the size of the numbers, absolute below 1; 1e-6 because ESP32 values
  // come back as f32). Bools only equal bools.
  function valuesEqual(a, b, tol) {
    tol = tol === undefined ? 1e-6 : tol;
    if (typeof a === "number" && typeof b === "number") {
      if (Number.isNaN(a) || Number.isNaN(b)) return Number.isNaN(a) && Number.isNaN(b);
      return Math.abs(a - b) <= tol * Math.max(1, Math.abs(a), Math.abs(b));
    }
    if (typeof a !== typeof b) return false;
    if (a && b && typeof a === "object") return JSON.stringify(a) === JSON.stringify(b);
    return a === b;
  }

  function sectionOf(key) {
    const i = String(key).indexOf(".");
    return i < 0 ? "(top)" : String(key).slice(0, i);
  }

  // live, baseline: flat or nested values. -> rows sorted by key:
  // {key, section, value, base, kind, status: "same"|"changed"|"new"|"missing"}
  // "missing" = in the baseline file but not reported live.
  function diffParams(live, baseline, tol) {
    const L = flatten(live || {}), B = baseline ? flatten(baseline) : null;
    const rows = [];
    for (const key of Object.keys(L)) {
      const value = L[key];
      let status, base;
      if (!B) status = "same";
      else if (!Object.prototype.hasOwnProperty.call(B, key)) status = "new";
      else { base = B[key]; status = valuesEqual(value, base, tol) ? "same" : "changed"; }
      rows.push({ key, section: sectionOf(key), value, base, kind: kindOf(value), status });
    }
    if (B) for (const key of Object.keys(B)) if (!Object.prototype.hasOwnProperty.call(L, key))
      rows.push({ key, section: sectionOf(key), value: undefined, base: B[key], kind: kindOf(B[key]), status: "missing" });
    rows.sort((a, b) => (a.key < b.key ? -1 : a.key > b.key ? 1 : 0));
    return rows;
  }

  function countStatus(rows) {
    const c = { same: 0, changed: 0, new: 0, missing: 0 };
    for (const r of rows) c[r.status] = (c[r.status] || 0) + 1;
    return c;
  }

  function filterRows(rows, text, onlyDiff) {
    const q = String(text || "").trim().toLowerCase();
    return rows.filter((r) => (!onlyDiff || r.status !== "same") && (!q || r.key.toLowerCase().includes(q)));
  }

  function groupBySection(rows) {
    const g = new Map();
    for (const r of rows) { if (!g.has(r.section)) g.set(r.section, []); g.get(r.section).push(r); }
    return g;
  }

  // Edit field -> value to send. kind "number": raw text; kind "bool": checked flag.
  function parseEdit(kind, raw) {
    if (kind === "bool") return { ok: true, value: !!raw };
    if (kind === "number") {
      const s = String(raw === undefined || raw === null ? "" : raw).trim();
      if (!s) return { ok: false, error: "enter a number" };
      const n = Number(s);
      if (!Number.isFinite(n)) return { ok: false, error: "not a number: " + s };
      return { ok: true, value: n };
    }
    return { ok: false, error: kind + " values are read-only here" };
  }

  function fmtVal(v) {
    if (v === undefined) return "";
    if (typeof v === "string") return JSON.stringify(v);
    if (typeof v === "number" || typeof v === "boolean" || v === null) return String(v);
    return JSON.stringify(v);
  }

  // A reply -> clear error text, or null if it is not an error.
  function errorText(reply) {
    if (!reply || typeof reply !== "object") return "no reply from the panel";
    if (reply.t !== "error" && reply.ok !== false) return null;
    const m = String(reply.msg || reply.error || "error");
    if (/view.?only|403/i.test(m)) return "View only: another browser holds the driver seat, so this one cannot change params. (" + m + ")";
    if (/robotd.*down|503|not running|connect/i.test(m)) return "robotd is not reachable: " + m;
    if (/unknown (t\b|command)/i.test(m)) return "robotd does not support this command yet: " + m;
    if (/not allowed|400/i.test(m)) return "The panel refused the command: " + m;
    return m;
  }

  // Short human text for a save/reload/set reply.
  function replyText(reply) {
    const err = errorText(reply);
    if (err) return err;
    const parts = [];
    const path = reply.path || reply.file || reply.source || reply.written;
    const bak = reply.backup || reply.bak || reply.backup_path;
    if (path) parts.push("file " + path);
    if (bak) parts.push("backup " + bak);
    if (reply.key !== undefined) parts.push(reply.key + " = " + fmtVal(reply.value));
    if (reply.msg) parts.push(String(reply.msg));
    return parts.length ? parts.join(", ") : "ok (" + (reply.t || "reply") + ")";
  }

  const api = { flatten, kindOf, valuesEqual, sectionOf, diffParams, countStatus, filterRows, groupBySection, parseEdit, fmtVal, errorText, replyText };
  if (typeof module !== "undefined" && module.exports) module.exports = api;

  if (typeof document === "undefined") return;
  // ------------------------------------------------------------------ DOM
  const G5 = window.G5;
  const root = document.getElementById("tab-calib");
  if (!G5 || !root) return;
  const esc = G5.esc;

  const style = document.createElement("style");
  style.textContent =
    ".cal-sec{margin:6px 0;border:1px solid var(--line);border-radius:8px;padding:4px 8px}" +
    ".cal-sec>summary{cursor:pointer;color:var(--fg);font-weight:600;padding:2px 0}" +
    ".cal-sec>summary small{color:var(--dim);font-weight:400;margin-left:8px}" +
    ".cal-tab{width:100%;border-collapse:collapse}" +
    ".cal-tab td,.cal-tab th{padding:3px 6px;text-align:left;vertical-align:middle;border-top:1px solid var(--line)}" +
    ".cal-tab td.cal-k{font:12px ui-monospace,Menlo,monospace;word-break:break-all}" +
    ".cal-tab td.cal-v,.cal-tab td.cal-b{font-variant-numeric:tabular-nums;font:12px ui-monospace,Menlo,monospace;max-width:260px;word-break:break-all}" +
    ".cal-changed td{background:rgba(210,153,34,0.13)}" +
    ".cal-new td{background:rgba(76,141,255,0.12)}" +
    ".cal-missing td{color:var(--dim);font-style:italic}" +
    ".cal-tag{font-size:11px;padding:0 6px;border-radius:8px;margin-left:6px}" +
    ".cal-tag.ch{background:#5a4513;color:#ffe3a3}.cal-tag.nw{background:#1d3260;color:#c8dbff}.cal-tag.ms{background:var(--line);color:var(--dim)}" +
    ".cal-ed{display:flex;gap:6px;align-items:center;flex-wrap:wrap}" +
    ".cal-ed input[type=number]{width:110px}" +
    ".cal-res{font-size:12px}.cal-res.err{color:var(--bad)}.cal-res.ok{color:var(--ok)}" +
    "#cal-msg{font-size:13px;margin:4px 0}#cal-msg.err{color:var(--bad)}#cal-msg.ok{color:var(--ok)}" +
    "#cal-dirty.dirty{color:var(--warn);font-weight:600}";
  document.head.appendChild(style);

  root.innerHTML =
    '<section class="fill"><h2>Calibration (robot.toml)</h2>' +
    '<div class="kv kv2"><b>Live source</b><span id="cal-src">-</span><b>State</b><span id="cal-dirty">-</span>' +
    '<b>Baseline (git)</b><span id="cal-bsrc">-</span><b>Keys</b><span id="cal-count">-</span></div>' +
    '<div class="note" id="cal-note" hidden></div>' +
    '<div class="row"><button id="cal-reload-vals" title="Read the live values again">Reload values</button>' +
    '<button id="cal-save" title="Write the live values into robot.toml on the Pi (keeps a backup)">Save to robot.toml</button>' +
    '<button id="cal-reload-file" title="Drop live changes and load robot.toml again">Reload from file</button></div>' +
    '<div class="row"><input type="text" id="cal-filter" placeholder="filter keys">' +
    '<label><input type="checkbox" id="cal-only"> only differences</label>' +
    '<button id="cal-open">Expand all</button><button id="cal-close">Collapse all</button></div>' +
    '<div id="cal-msg"></div>' +
    '<div id="cal-body" class="scroll"><small>Open this tab to load the values.</small></div></section>';

  const $id = (id) => document.getElementById(id);
  const S = { live: null, base: null, rows: [], loaded: false, pending: {}, res: {}, closed: new Set(), openAll: null, deferred: false };

  function setMsg(text, cls) { const m = $id("cal-msg"); m.textContent = text || ""; m.className = cls || ""; }

  function applyLive(reply) {
    S.live = reply;
    $id("cal-src").textContent = reply.source || "-";
    const d = $id("cal-dirty");
    d.textContent = reply.dirty ? "unsaved live changes (not in robot.toml yet)" : (reply.dirty === false ? "saved (live = robot.toml)" : "-");
    d.className = reply.dirty ? "dirty" : "";
  }

  async function loadLive(quiet) {
    const r = await G5.api({ t: "params" }, quiet);
    const err = errorText(r);
    if (err) { G5.note("cal-note", "Could not read params: " + err); return false; }
    if (!r.values || typeof r.values !== "object") { G5.note("cal-note", "params reply has no values: " + JSON.stringify(r).slice(0, 200)); return false; }
    G5.note("cal-note", "");
    applyLive(r);
    return true;
  }

  async function loadBase() {
    const b = await G5.get("/params/baseline");
    if (!b || b.t === "error") { S.base = null; $id("cal-bsrc").textContent = "not available (" + ((b && b.msg) || "no reply") + ")"; return; }
    S.base = b.source ? b : null;            // no source = no baseline (values {}), don't mark every key "new"
    $id("cal-bsrc").textContent = b.source ? b.source + (b.why ? " (" + b.why + ")" : "") : "none: " + (b.why || "no git copy");
  }

  async function loadAll(quiet) {
    S.loaded = true;
    await Promise.all([loadLive(quiet), loadBase()]);
    render();
  }

  function editorHtml(r) {
    if (r.status === "missing") return "<small>not reported live</small>";
    const key = esc(r.key), p = S.pending[r.key];
    let inp;
    if (r.kind === "number") inp = '<input type="number" step="any" class="cal-in" data-key="' + key + '" value="' + esc(p !== undefined ? p : String(r.value)) + '">';
    else if (r.kind === "bool") inp = '<label><input type="checkbox" class="cal-in" data-key="' + key + '"' + ((p !== undefined ? p : r.value) ? " checked" : "") + "> on</label>";
    else return "<small>read-only</small>";
    const res = S.res[r.key];
    return '<div class="cal-ed">' + inp + '<button class="cal-set" data-key="' + key + '" data-kind="' + r.kind + '">Set</button>' +
      (res ? '<span class="cal-res ' + res.cls + '">' + esc(res.text) + "</span>" : "") + "</div>";
  }

  function render() {
    const body = $id("cal-body");
    const ae = document.activeElement;
    if (ae && body.contains(ae) && ae.classList.contains("cal-in") && ae.type === "number") { S.deferred = true; return; }  // don't wipe a field being typed in
    S.deferred = false;
    if (!S.live) { body.innerHTML = "<small>No values loaded.</small>"; $id("cal-count").textContent = "-"; return; }
    const baseVals = S.base ? S.base.values : null;
    S.rows = diffParams(S.live.values, baseVals);
    const c = countStatus(S.rows);
    $id("cal-count").textContent = (S.rows.length - c.missing) + " live" + (baseVals ? ", " + c.changed + " changed vs baseline, " + c.new + " new" + (c.missing ? ", " + c.missing + " only in baseline" : "") : " (no baseline to compare)");
    const rows = filterRows(S.rows, $id("cal-filter").value, $id("cal-only").checked);
    if (!rows.length) { body.innerHTML = "<small>No keys match.</small>"; return; }
    const html = [];
    for (const [sec, list] of groupBySection(rows)) {
      const cs = countStatus(list);
      const open = S.openAll === null ? !S.closed.has(sec) : S.openAll;
      html.push('<details class="cal-sec" data-sec="' + esc(sec) + '"' + (open ? " open" : "") + "><summary>" + esc(sec) +
        "<small>" + list.length + " keys" + (cs.changed ? ", " + cs.changed + " changed" : "") + (cs.new ? ", " + cs.new + " new" : "") + "</small></summary>" +
        '<table class="cal-tab"><tr><th>key</th><th>value</th><th>baseline</th><th>edit</th></tr>');
      for (const r of list) {
        const cls = r.status === "changed" ? "cal-changed" : r.status === "new" ? "cal-new" : r.status === "missing" ? "cal-missing" : "";
        const tag = r.status === "changed" ? '<span class="cal-tag ch">changed</span>' : r.status === "new" ? '<span class="cal-tag nw">new</span>' : r.status === "missing" ? '<span class="cal-tag ms">baseline only</span>' : "";
        const baseTxt = r.status === "new" ? "" : fmtVal(r.base);
        html.push('<tr class="' + cls + '"' + (r.status === "changed" ? ' title="baseline: ' + esc(baseTxt) + '"' : "") + '><td class="cal-k">' + esc(r.key) + tag +
          '</td><td class="cal-v">' + esc(fmtVal(r.value)) + '</td><td class="cal-b">' + esc(baseTxt) + "</td><td>" + editorHtml(r) + "</td></tr>");
      }
      html.push("</table></details>");
    }
    body.innerHTML = html.join("");
  }

  async function setOne(key, kind) {
    const inp = $id("cal-body").querySelector('.cal-in[data-key="' + CSS.escape(key) + '"]');
    if (!inp) return;
    const pe = parseEdit(kind, kind === "bool" ? inp.checked : inp.value);
    if (!pe.ok) { S.res[key] = { cls: "err", text: pe.error }; render(); return; }
    S.res[key] = { cls: "", text: "sending..." }; inp.blur(); render();
    const r = await G5.api({ t: "param", key, value: pe.value });
    const err = errorText(r);
    if (err) { S.res[key] = { cls: "err", text: err }; render(); return; }
    S.res[key] = { cls: "ok", text: "set " + fmtVal(pe.value) + " (" + G5.fmtTime() + ")" };
    delete S.pending[key];
    await loadLive(true);
    render();
  }

  const body = $id("cal-body");
  body.addEventListener("click", (e) => {
    const b = e.target.closest("button.cal-set");
    if (b) setOne(b.getAttribute("data-key"), b.getAttribute("data-kind"));
  });
  body.addEventListener("input", (e) => {
    const t = e.target;
    if (!t.classList || !t.classList.contains("cal-in")) return;
    S.pending[t.getAttribute("data-key")] = t.type === "checkbox" ? t.checked : t.value;
  });
  body.addEventListener("keydown", (e) => {
    const t = e.target;
    if (e.key === "Enter" && t.classList && t.classList.contains("cal-in") && t.type === "number") { e.preventDefault(); setOne(t.getAttribute("data-key"), "number"); }
  });
  body.addEventListener("focusout", () => { setTimeout(() => { if (S.deferred) render(); }, 0); });
  body.addEventListener("toggle", (e) => {
    const d = e.target;
    if (!d.classList || !d.classList.contains("cal-sec")) return;
    S.openAll = null;
    const sec = d.getAttribute("data-sec");
    if (d.open) S.closed.delete(sec); else S.closed.add(sec);
  }, true);

  $id("cal-filter").addEventListener("input", render);
  $id("cal-only").addEventListener("change", render);
  $id("cal-open").addEventListener("click", () => { S.closed.clear(); S.openAll = null; render(); });
  $id("cal-close").addEventListener("click", () => { S.closed = new Set(S.rows.map((r) => r.section)); S.openAll = null; render(); });
  $id("cal-reload-vals").addEventListener("click", () => { setMsg(""); loadAll(false); });

  $id("cal-save").addEventListener("click", async () => {
    if (!confirm("Write the live values into robot.toml on the robot? A backup copy is kept.")) return;
    setMsg("saving...");
    const r = await G5.api({ t: "params_save" });
    const err = errorText(r);
    setMsg(err ? "Save failed: " + err : "Saved: " + replyText(r), err ? "err" : "ok");
    await loadLive(true); render();
  });

  $id("cal-reload-file").addEventListener("click", async () => {
    if (!confirm("Reload robot.toml from the file? Live changes that are not saved are lost.")) return;
    setMsg("reloading...");
    const r = await G5.api({ t: "params_reload" });
    const err = errorText(r);
    setMsg(err ? "Reload failed: " + err : "Reloaded: " + replyText(r), err ? "err" : "ok");
    S.pending = {}; S.res = {};
    await loadLive(true); render();
  });

  G5.on("params", (o) => { if (o && o.values && typeof o.values === "object") { applyLive(o); render(); } });
  G5.onTab("calib", (active) => { if (active && !S.loaded) loadAll(true); });
})();
