// Browser check of the one-stream-per-browser leader (audit M4) and STOP from a follower tab.
// Run: just panel-tabs-smoke (headless Chrome, ~20 s). Expect streams 1 with 5 tabs, the driving tab leads,
// STOP from a follower reaches robotd, closing the driving tab gives one more stop and a new leader.
const [,, url, port, statf] = process.argv;
const fs = require("fs");
const sleep = ms => new Promise(r => setTimeout(r, ms));
const st = () => JSON.parse(fs.readFileSync(statf, "utf8"));
async function tab() {
  const t = await (await fetch("http://127.0.0.1:" + port + "/json/new?" + encodeURIComponent(url), { method: "PUT" })).json();
  const ws = new WebSocket(t.webSocketDebuggerUrl);
  await new Promise(r => ws.onopen = r);
  let id = 0; const pend = new Map(); const logs = [];
  ws.onmessage = ev => { const m = JSON.parse(ev.data); if (m.id && pend.has(m.id)) { pend.get(m.id)(m); pend.delete(m.id); } else if (m.method === "Runtime.exceptionThrown") logs.push(JSON.stringify(m.params.exceptionDetails).slice(0, 300)); };
  const send = (method, params = {}) => new Promise(r => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
  await send("Runtime.enable");
  const ev = async e => { const r = await send("Runtime.evaluate", { expression: e, awaitPromise: true, returnByValue: true }); return r.result.result ? r.result.result.value : r; };
  return { id: t.id, ev, logs, close: () => fetch("http://127.0.0.1:" + port + "/json/close/" + t.id) };
}
(async () => {
  for (let i = 0; i < 50; i++) { try { await fetch("http://127.0.0.1:" + port + "/json/version"); break; } catch (e) { await sleep(200); } }
  const out = {};
  const tabs = [];
  for (let i = 0; i < 5; i++) { tabs.push(await tab()); await sleep(900); }
  await sleep(1500);
  out.after5tabs = st();
  out.leaders = await Promise.all(tabs.map(t => t.ev("G5.isStreamLeader()")));
  out.sse = await Promise.all(tabs.map(t => t.ev("G5.state.sseUp")));
  await tabs[3].ev("G5.api({t:'drive',v_mm_s:0,w_dps:0})");
  await sleep(2500);
  out.afterTab3Drives = st();
  out.leaders2 = await Promise.all(tabs.map(t => t.ev("G5.isStreamLeader()")));
  out.driverIsTab3 = await tabs[3].ev("G5.isDriver()");
  const s0 = st().stops;
  await tabs[1].ev("G5.stopNow('test')");
  await sleep(600);
  out.stopFromFollower = st().stops - s0;
  out.banner = await tabs[1].ev("(document.getElementById('stop-banner')||{}).textContent || ''");
  await tabs[3].close();
  await sleep(4000);
  out.afterLeaderClosed = st();
  out.leaders3 = await Promise.all(tabs.filter((_, i) => i !== 3).map(t => t.ev("G5.isStreamLeader()")));
  out.sse3 = await Promise.all(tabs.filter((_, i) => i !== 3).map(t => t.ev("G5.state.sseUp")));
  out.exceptions = tabs.map(t => t.logs);
  console.log(JSON.stringify(out));
  const bad = [];
  if (out.after5tabs.streams !== 1) bad.push("5 tabs should share 1 stream");
  if (!out.leaders2[3] || !out.driverIsTab3) bad.push("driving tab should lead");
  if (out.stopFromFollower < 1) bad.push("STOP from a follower tab did not reach robotd");
  if (out.afterLeaderClosed.streams !== 1 || out.leaders3.filter(Boolean).length !== 1) bad.push("no single new leader after the leader closed");
  if (out.afterLeaderClosed.stops < 2) bad.push("closing the driving tab sent no stop");
  if (!out.sse3.every(Boolean)) bad.push("a tab is not live after takeover");
  if (out.exceptions.some(l => l.length)) bad.push("page exceptions");
  console.log(bad.length ? "FAIL: " + bad.join("; ") : "OK tabs smoke");
  process.exit(bad.length ? 1 : 0);
})().catch(e => { console.error("failed", e); process.exit(1); });
