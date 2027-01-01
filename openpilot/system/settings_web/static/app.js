"use strict";
// ---------- tiny DOM helper ----------
function h(tag, attrs, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (k === "html") el.innerHTML = v; // only used with our own static SVG strings
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const kid of kids.flat()) if (kid != null && kid !== false) el.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  return el;
}
const $ = (s) => document.querySelector(s);

// ---------- icons (static strings) ----------
const P = (d) => `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">${d}</svg>`;
const ICONS = {
  steering: P('<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="2.2"/><path d="M12 14.2V21M9.9 11.4 3.4 9.6M14.1 11.4l6.5-1.8"/>'),
  cruise: P('<path d="M4.5 16.5a8 8 0 1 1 15 0"/><path d="m12 13 4-5"/><circle cx="12" cy="13" r="1.3"/>'),
  display: P('<rect x="3" y="4" width="18" height="13" rx="2"/><path d="M8 21h8M12 17v4"/>'),
  visuals: P('<path d="M2 12s3.6-7 10-7 10 7 10 7-3.6 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>'),
  toggles: P('<rect x="2" y="7" width="20" height="10" rx="5"/><circle cx="16" cy="12" r="3"/>'),
  device: '<img src="/icon.png" alt="">', // the app's own icon
  software: P('<path d="M12 3v12m0 0-4-4m4 4 4-4"/><path d="M4 17v2a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2v-2"/>'),
  developer: P('<path d="m8 8-4 4 4 4M16 8l4 4-4 4M13.5 5l-3 14"/>'),
  models: P('<path d="M12 2 3 7l9 5 9-5-9-5z"/><path d="m3 12 9 5 9-5M3 17l9 5 9-5"/>'),
  vehicle: P('<path d="M5 17h14M5 17a2 2 0 1 1-4 0v-4l2.5-6h17L23 13v4a2 2 0 1 1-4 0"/><circle cx="7" cy="17" r="2"/><circle cx="17" cy="17" r="2"/>'),
  lock: P('<rect x="5" y="11" width="14" height="10" rx="2"/><path d="M8 11V7a4 4 0 0 1 8 0v4"/>'),
  search: P('<circle cx="11" cy="11" r="7"/><path d="m21 21-4.3-4.3"/>'),
  check: P('<path d="M20 6 9 17l-5-5"/>'),
  warn: P('<path d="M12 9v4M12 17h.01"/><path d="M10.3 3.9 1.8 18a2 2 0 0 0 1.7 3h17a2 2 0 0 0 1.7-3L13.7 3.9a2 2 0 0 0-3.4 0z"/>'),
  park: P('<rect x="4" y="3" width="16" height="18" rx="3"/><path d="M10 17V8h3a2.5 2.5 0 0 1 0 5h-3"/>'),
  x: P('<circle cx="12" cy="12" r="9" fill="currentColor" stroke="none" opacity=".35"/><path d="m9 9 6 6M15 9l-6 6" stroke="var(--card)"/>'),
};
const CHEV = '<svg viewBox="0 0 8 14" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="m1 1 6 6-6 6"/></svg>';
const BACK = '<svg viewBox="0 0 13 21" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M11 2 2.5 10.5 11 19"/></svg>';
const PANEL_COLORS = { steering: "#0a84ff", cruise: "#30d158", display: "#5e5ce6", visuals: "#ff9f0a", toggles: "#64d2ff",
  device: "#8e8e93", software: "#34c759", developer: "#ff375f", models: "#bf5af2", vehicle: "#ff6b22" };
const ICON_ALIAS = { cruise_control: "cruise", visibility: "visuals", tune: "toggles", phone: "device", system_update: "software", code: "developer", model_training: "models" };
function panelIcon(p) { const k = ICONS[p.id] ? p.id : (ICON_ALIAS[p.icon] || "toggles"); return { svg: ICONS[k] || ICONS.toggles, color: PANEL_COLORS[p.id] || "#8e8e93" }; }

// ---------- state ----------
let schema = null, state = { values: {}, caps: {} }, online = true, lastOk = 0;
const updaters = new Set(); // functions called on every state change
const pending = new Map();  // key -> optimistic value

function val(key) { return pending.has(key) ? pending.get(key) : state.values[key]; }
function num(v) { if (typeof v === "boolean") return v ? 1 : 0; if (v === null || v === undefined || v === "") return null; const n = Number(v); return Number.isFinite(n) ? n : null; }
function isOn(v) { return v === true || v === 1 || v === "1"; }
const netErr = (e) => e instanceof TypeError || (e && e.name === "AbortError") || (e && e.name === "TimeoutError");
function eq(a, b) {
  if (typeof a === "boolean" || typeof b === "boolean") {
    if (typeof a === "string" || typeof b === "string") return String(a).toLowerCase() === String(b).toLowerCase();
    return !!a === !!b;
  }
  const na = num(a), nb = num(b);
  if (na !== null && nb !== null && a !== "" && b !== "") return Math.abs(na - nb) < 1e-6;
  return a === b;
}
function evalRule(r) {
  switch (r.type) {
    case "offroad_only": return !!state.values.IsOffroad;
    case "not_engaged": return !state.values.IsEngaged;
    case "capability": return eq(state.caps[r.field], r.equals);
    case "param": return eq(val(r.key), r.equals);
    case "param_compare": { const a = num(val(r.key)), b = num(r.value); if (a === null || b === null) return false;
      return { ">": a > b, "<": a < b, ">=": a >= b, "<=": a <= b }[r.op] || false; }
    case "not": return !evalRule(r.condition || {});
    case "any": return (r.conditions || []).some(evalRule);
    case "all": return (r.conditions || []).every(evalRule);
  }
  return false;
}
const ok = (rules) => (rules || []).every(evalRule);
const HIDDEN_KEYS = new Set(["UpdateRequest", "OffroadModeRequested"]); // sunnylink's update buttons: the Software page replaces them; Force Offroad Mode: the Drive tab's Offroad mode switch
const keyTitles = {}; // param key -> setting title, for "Turn on X first"
function findParamRule(r, negated = false) {
  if (!r) return null;
  if ((r.type === "param" || r.type === "param_compare") && !evalRule(r) !== negated) return { rule: r, negated };
  if (r.type === "not") return findParamRule(r.condition, !negated);
  for (const c of r.conditions || []) { const f = findParamRule(c, negated); if (f) return f; }
  return null;
}
function hasType(rules, t) { return JSON.stringify(rules || []).includes(`"type":"${t}"`); }
function lockReason(rules) {
  if (ok(rules)) return "";
  const failing = (rules || []).filter((r) => !evalRule(r));
  if (state.values.IsEngaged && failing.some((r) => hasType([r], "not_engaged"))) return "Disengage to change (also MADS steering)";
  if (!state.values.IsOffroad && failing.some((r) => hasType([r], "offroad_only"))) return "Turn the car off to change";
  for (const r of failing) { // depends on another setting: name it
    const p = findParamRule(r);
    if (p && keyTitles[p.rule.key]) {
      const t = `“${keyTitles[p.rule.key]}”`;
      if (p.rule.type === "param" && typeof p.rule.equals === "boolean") return (p.rule.equals !== p.negated) ? `Turn on ${t} first` : `Turn off ${t} first`;
      return `Change ${t} first`;
    }
  }
  if (failing.some((r) => hasType([r], "capability"))) return "Not available on this car";
  return "Not available right now";
}
function unitText(u) { if (!u) return ""; if (typeof u === "string") return u; return state.values.IsMetric ? (u.metric || "") : (u.imperial || ""); }
function fmtNum(v, step) {
  const s = String(step || 1); const d = s.includes(".") ? s.split(".")[1].length : 0;
  const n = num(v); return n === null ? "–" : n.toFixed(d);
}
function titleOf(item) {
  let t = item.title || item.key;
  const s = item.title_param_suffix;
  if (s && s.param) { const v = val(s.param); const k = String(!!v && v !== "0"); if (s.values && s.values[k]) t += " " + s.values[k]; }
  return t;
}

// ---------- network ----------
async function api(path, body) {
  const opt = body ? { method: "POST", headers: { "Content-Type": "application/json", "X-C4": "1" }, body: JSON.stringify(body) } : { headers: { "X-C4": "1" } };
  const r = await fetch(path, { credentials: "same-origin", cache: "no-store", signal: AbortSignal.timeout ? AbortSignal.timeout((path.startsWith("/api/drives") || path.startsWith("/api/timeline") || path.startsWith("/api/segdata")) ? 25000 : path.startsWith("/api/jetlink") ? 15000 : path.startsWith("/api/logs") ? 10000 : body ? 6000 : 4000) : undefined, ...opt });
  // signed out at the proxy: its login page answers instead of the C4 (the kept page would otherwise just say offline)
  if (r.redirected && !(r.headers.get("Content-Type") || "").includes("json")) { location.replace("/?fresh=1"); throw new Error("Sign in again"); }
  const j = await r.json().catch(() => ({}));
  if (!r.ok) { const e = new Error(j.error || `Error ${r.status}`); e.data = j; throw e; }
  return j;
}
function setOnline(v) {
  const wasCache = fromCache;
  if (v) lastOk = Date.now();
  online = v; $("#banner").classList.toggle("show", !v && schema);
  if (v) {
    if (fromCache) { // back from the last data: get the C4's settings list before saving it again
      fromCache = false; cacheT = Date.now(); $("#banner").textContent = "Reconnecting to your C4…";
      // only a changed settings list needs a reload; these fields change while the C4 runs (model switch, every call)
      const shape = (x) => JSON.stringify({ ...x, generated_at: 0, capabilities: 0, default_big_model: 0, chestnut_active: 0 });
      api("/api/schema").then((sc) => { const re = shape(sc) !== shape(schema); schema = sc; cacheT = 0; saveCache(); if (re) location.replace(freshHere(true)); }, () => { cacheT = 0; });
    }
    saveCache();
  }
  document.querySelectorAll(".dot").forEach((d) => d.classList.toggle("off", !v));
  document.querySelectorAll(".livetxt").forEach((d) => (d.textContent = v ? "Live" : "Offline"));
  if (wasCache || fromCache) updaters.forEach((fn) => fn(null)); // status card: "Connecting…" -> live state, or "C4 offline"
}
// ---------- refresh: pull down at the top, or by itself when the C4 has a new version of this page ----------
let uiVersion = null;
const busyUI = () => $("#sheet").classList.contains("show") || ["INPUT", "TEXTAREA"].includes((document.activeElement || {}).tagName);
function checkVersion(v) {
  if (!v) return;
  if (uiVersion === null) {
    // a page the app kept on the phone (sw.js) says its version (or "1": kept before it did, then the last live one): reload if the C4 has a newer one
    const k = document.documentElement.dataset.kept; let mine = v;
    try {
      if (k) mine = k !== "1" ? k : localStorage.getItem("c4ui") || v;
      else localStorage.setItem("c4ui", v);
      if (mine !== v) { if (sessionStorage.getItem("c4kr") === v) mine = v; else sessionStorage.setItem("c4kr", v); } // one reload per version: no loop on a slow link
    } catch (e) {}
    uiVersion = mine;
  }
  // fresh: sw.js loads the C4's page, not the kept one
  if (v !== uiVersion && !busyUI()) location.replace(freshHere(true));
}
// a reload that opens the page on screen again (/?fresh=1 alone landed on the tab's first page: Install on Software ->
// Settings); with no page open, a new version's reload opens a link tapped since the app came up (it may not have opened yet).
// here=1: boot doesn't take the page's link for a tapped one (that would ignore a real tap on it for a minute).
function freshHere(withLink) {
  // the page on screen, by its own link (a sub-panel has none: the page it was opened from), not the address: a link the
  // phone opened can leave its own there. Pages boot can't build again are skipped for the one under them: a drive
  // (it needs the drive list or its report, which a recording drive doesn't have yet), Jetlink (a proxied page), search
  let here = "";
  for (let i = stack.length - 1; i > 0 && !here; i--) { const r = stack[i].route || ""; here = /^#\/(drive|d\/jetlink|s\/)/.test(r) ? "" : r; }
  if (here) return "/?fresh=1&here=1" + here;
  return "/?fresh=1" + (withLink && lastLink.hash && lastLink.at > cameUp - 1000 && Date.now() - lastLink.at < 60000 ? lastLink.hash : "");
}
(() => {
  const PULL = 80; let y0 = null, dy = 0;
  const top = () => { const t = stack[stack.length - 1]; return t && t.el; };
  const innerScrolled = (el, v) => { for (; el && el !== v; el = el.parentElement) if (el.scrollTop > 0) return true; return false; }; // e.g. the Diagnostics log box
  document.addEventListener("touchstart", (e) => { const v = top(); y0 = v && v.scrollTop <= 0 && !busyUI() && e.touches.length === 1 && !innerScrolled(e.target, v) ? e.touches[0].clientY : null; dy = 0; }, { passive: true });
  document.addEventListener("touchmove", (e) => {
    if (y0 === null) return; dy = e.touches[0].clientY - y0;
    const ptr = $("#ptr"), k = Math.max(0, Math.min(1, dy / PULL));
    ptr.style.opacity = k; ptr.style.transform = `translateY(${k * 30}px) rotate(${k * 270}deg)`;
  }, { passive: true });
  document.addEventListener("touchend", () => {
    if (y0 === null) return; y0 = null;
    const ptr = $("#ptr");
    if (dy >= PULL) { ptr.style.transform = "translateY(30px)"; ptr.classList.add("go"); setTimeout(() => location.replace(freshHere(false)), 250); }
    else { ptr.style.opacity = 0; ptr.style.transform = ""; }
  }, { passive: true });
})();
// redraws that show the per-second parts of the state (device, live, location); everything else only redraws when the
// settings, caps or pending writes change, and at least every 10 s (each poll used to redraw every row of every page)
const tick = (fn) => { fn.tick = true; return fn; };
let stateSig = "", fullDrawT = 0;
function applyState(s, changedByDevice) {
  checkVersion(s.ui);
  const prev = state.values; state = s; noteTick();
  for (const [k, v] of pending) if (eq(state.values[k], v)) pending.delete(k);
  const sig = JSON.stringify([s.values, s.caps, s.maps, [...pending.keys()]]);
  if (sig === stateSig && Date.now() - fullDrawT < 10000) { updaters.forEach((fn) => { if (fn.tick) fn(null); }); return; }
  stateSig = sig; fullDrawT = Date.now();
  updaters.forEach((fn) => fn(changedByDevice ? prev : null));
}
let pollTimer = null, polling = false, setGen = 0;
// open timing (ms from the tap's page start): page from the worker, first frame, app.js running, app drawn, first C4 answer.
// One line per page load in the C4's push trace (GET /api/push?trace=1); "show" = back from the background (no load).
if (window.__open) window.__open.js = Math.round(performance.now());
function openTrace(ok) {
  const o = window.__open; if (!o || o.sent) return; o.sent = 1;
  const n = (performance.getEntriesByType && performance.getEntriesByType("navigation")[0]) || {};
  const line = `snap=${o.snap} kept=${document.documentElement.dataset.kept ? 1 : 0} resp=${Math.round(n.responseStart || 0)} paint=${o.paint} js=${o.js} ui=${o.ui} data=${ok ? Math.round(performance.now()) : "fail"}`;
  api("/api/push", { action: "trace", ev: o.link ? "open-link" : "open", hash: o.link ? `${o.link.slice(0, 24)} ${line}` : line }).catch(() => {});
}
document.addEventListener("visibilitychange", () => { if (!document.hidden && window.__open && window.__open.sent) listedNotes().then((x) => pageTrace("show", x)); });
async function poll() {
  if (window.__open && window.__open.ui == null) window.__open.ui = Math.round(performance.now());
  clearTimeout(pollTimer);
  if (document.hidden || !schema) return;
  if (!polling) {
    polling = true;
    const gen = setGen;
    try { const s = await api("/api/state"); if (gen === setGen) applyState(s, true); setOnline(true); openTrace(true); }
    catch (e) { setOnline(false); openTrace(false); }
    polling = false;
  }
  pollTimer = setTimeout(poll, online ? 1000 : 2500);
}
document.addEventListener("visibilitychange", () => { if (!document.hidden) poll(); });

const inflight = new Map(); // key -> promise; one write per key at a time, in order
function setValue(key, value, label) {
  pending.set(key, value); setGen++; updaters.forEach((fn) => fn(null));
  const run = async () => {
    if (pending.get(key) !== value) return; // a newer tap on this key replaced this one
    try {
      const r = await api("/api/set", { key, value });
      setGen++;
      if (pending.get(key) === value) pending.delete(key);
      applyState(r.state, false);
      toast(ICONS.check, `${label || "Saved"}${r.error ? " · " + r.error : ""}`);
    } catch (e) {
      setGen++;
      if (pending.get(key) === value) pending.delete(key);
      if (e.data && e.data.state) applyState(e.data.state, false); else updaters.forEach((fn) => fn(null));
      toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true);
    }
  };
  const p = (inflight.get(key) || Promise.resolve()).then(run);
  inflight.set(key, p); p.finally(() => { if (inflight.get(key) === p) inflight.delete(key); });
  return p;
}

// ---------- toast / sheet ----------
let toastT = null;
function toast(icon, text, bad) {
  if (bad && !online && schema && /^(Couldn't reach your C4|Your C4 is offline)/.test(text)) return; // the banner already says so
  const t = $("#toast"); t.replaceChildren(h("span", { html: icon, style: `color:${bad ? "var(--red)" : "var(--green)"};display:flex` }), h("span", {}, text));
  t.classList.add("show"); clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove("show"), bad ? 2600 : 1300);
}
function openSheet(content) {
  const s = $("#sheet"); s.replaceChildren(h("div", { class: "grab" }), content);
  delete s.dataset.look; s.scrollTop = 0; $("#scrim").classList.add("show"); s.classList.add("show");
}
function closeSheet() { $("#sheet").classList.remove("show"); $("#scrim").classList.remove("show"); sheetUpdater && updaters.delete(sheetUpdater); sheetUpdater = null; }
let sheetUpdater = null;
$("#scrim").addEventListener("click", closeSheet);
(() => { // drag sheet down to close
  const s = $("#sheet"); let y0 = null, dy = 0;
  s.addEventListener("touchstart", (e) => { if (s.scrollTop <= 0) { y0 = e.touches[0].clientY; dy = 0; } }, { passive: true });
  s.addEventListener("touchmove", (e) => { if (y0 === null) return; dy = Math.max(0, e.touches[0].clientY - y0); if (dy > 0) { s.style.transition = "none"; s.style.transform = `translateY(${dy}px)`; } }, { passive: true });
  s.addEventListener("touchend", () => { if (y0 === null) return; s.style.transition = ""; s.style.transform = ""; if (dy > 90) closeSheet(); y0 = null; });
})();

// ---------- controls ----------
function descBlock(text) {
  if (!text) return [];
  const d = h("div", { class: "desc" }, text), more = h("button", { class: "more", onclick: (e) => { e.stopPropagation(); d.classList.add("open"); more.classList.remove("show"); } }, "More");
  requestAnimationFrame(() => { if (d.scrollHeight > d.clientHeight + 2) more.classList.add("show"); });
  return [d, more];
}

function itemRow(item, gates, opts = {}) {
  // gates: rule lists (section/sub-panel) that hide the row; item.visibility hides, item.enablement locks
  const lock = h("div", { class: "lock" }, h("span", { html: ICONS.lock, style: "display:flex" }), h("span", {}));
  const title = h("div", { class: "title" }, titleOf(item));
  const body = h("div", { class: "body" }, title, ...descBlock(item.details ? `${item.description || ""} ${item.details}`.trim() : item.description), lock);
  const row = h("div", { class: "row" + (opts.sub ? " sub" : "") }, body);
  const readonly = item.blocked || item.requires_attestation || opts.readonly;
  let update = () => {};
  const w = item.widget;
  const options = item.options || [];

  if (w === "toggle") {
    const sw = h("button", { class: "sw ctrl", role: "switch", "aria-label": titleOf(item) });
    sw.addEventListener("click", () => {
      const nv = !isOn(val(item.key)), go = () => setValue(item.key, nv, `${titleOf(item)} ${nv ? "on" : "off"}`);
      if (nv && item.confirm) confirmSheet(titleOf(item), item.confirm, "Turn On", go); else go();
    });
    row.append(sw);
    update = () => { const v = val(item.key); sw.classList.toggle("on", isOn(v)); sw.classList.toggle("busy", pending.has(item.key)); sw.setAttribute("aria-checked", sw.classList.contains("on")); };
  } else if (w === "multiple_button" && options.length) {
    row.classList.add("vertical");
    const thumb = h("div", { class: "thumb" });
    const btns = options.map((o) => h("button", { onclick: () => { if (!eq(val(item.key), o.value)) setValue(item.key, o.value, `${titleOf(item)}: ${o.label}`); } }, o.label));
    const seg = h("div", { class: "seg ctrl" }, thumb, ...btns);
    row.append(seg);
    const place = () => { const i = options.findIndex((o) => eq(val(item.key), o.value)); const b = btns[i];
      thumb.style.opacity = b ? 1 : 0; if (b) { thumb.style.left = b.offsetLeft + "px"; thumb.style.width = b.offsetWidth + "px"; } };
    update = () => { options.forEach((o, i) => { btns[i].classList.toggle("sel", eq(val(item.key), o.value)); btns[i].disabled = !ok(o.enablement); }); place(); };
    new ResizeObserver(place).observe(seg);
  } else if (options.length) { // option with a list -> sheet picker
    row.classList.add("tap");
    const v = h("div", { class: "val" }); const chev = h("span", { class: "chev", html: CHEV });
    const ctrl = h("div", { class: "ctrl", style: "display:flex;align-items:center;gap:8px" }, v, chev);
    row.append(ctrl);
    row.addEventListener("click", () => { if (row.classList.contains("locked") || readonly) return; pickSheet(item); });
    update = () => { const o = options.find((o) => eq(val(item.key), o.value)); v.textContent = o ? o.label : (val(item.key) ?? "–"); };
  } else if (item.min !== undefined && item.max !== undefined) { // numeric stepper
    const step = Number(item.step || 1), min = Number(item.min), max = Number(item.max);
    const nv = h("div", { class: "numval" }); const minus = h("button", {}, "−"), plus = h("button", {}, "+");
    const ctrl = h("div", { class: "ctrl", style: "display:flex;align-items:center" }, nv, h("div", { class: "stepper" }, minus, h("span", { class: "sep" }), plus));
    row.append(ctrl);
    let local = null, commitT = null, rep = null;
    const cur = () => (local !== null ? local : num(val(item.key)) ?? (num(item.default) ?? min));
    const mphNote = () => (item.unit === "km/h" && !state.values.IsMetric ? ` · ${Math.round(cur() * 0.621371)} mph` : "");
    const show = () => { nv.textContent = `${fmtNum(cur(), item.step)} ${unitText(item.unit)}`.trim() + mphNote(); minus.disabled = cur() <= min + 1e-9; plus.disabled = cur() >= max - 1e-9; };
    const bump = (dir) => {
      local = Math.min(max, Math.max(min, Math.round((cur() + dir * step - min) / step) * step + min));
      local = Number(local.toFixed(6)); show(); nv.classList.add("bump"); setTimeout(() => nv.classList.remove("bump"), 120);
      clearTimeout(commitT); commitT = setTimeout(() => { const v = local; setValue(item.key, v, `${titleOf(item)}: ${fmtNum(v, item.step)} ${unitText(item.unit)}`.trim()).finally(() => { if (local === v) local = null; show(); }); }, 650);
    };
    const hold = (btn, dir) => {
      // a tap = one step on release; holding 0.4 s repeats. A scroll that starts on the button (pointercancel / move) does nothing.
      let down = null, repeated = false;
      const stop = () => { clearTimeout(rep); rep = null; down = null; };
      btn.addEventListener("pointerdown", (e) => {
        if (btn.disabled) return; down = { x: e.clientX, y: e.clientY }; repeated = false;
        let d = 300; const go = (first) => { rep = setTimeout(() => { if (!down || btn.disabled) return stop(); repeated = true; bump(dir); d = Math.max(60, d * 0.8); go(false); }, first ? 400 : d); }; go(true);
      });
      btn.addEventListener("pointermove", (e) => { if (down && Math.hypot(e.clientX - down.x, e.clientY - down.y) > 10) stop(); });
      btn.addEventListener("pointerup", () => { if (down && !repeated && !btn.disabled) bump(dir); stop(); });
      ["pointercancel", "pointerleave"].forEach((ev) => btn.addEventListener(ev, stop));
      btn.addEventListener("contextmenu", (e) => e.preventDefault());
    };
    hold(minus, -1); hold(plus, 1);
    update = show;
  } else { // info
    const v = h("div", { class: "val", style: "max-width:55%;overflow:hidden;text-overflow:ellipsis" });
    row.append(v);
    update = () => { const x = val(item.key); v.textContent = x == null || x === "" ? "–" : (typeof x === "object" ? JSON.stringify(x) : String(x)); };
  }

  let prevVisible = null;
  const full = (prev) => {
    title.textContent = titleOf(item);
    const visible = gates.every(ok) && ok(item.visibility);
    row.hidden = !visible;
    let reason = readonly && w !== "info" ? "Change this on the C4" : lockReason(item.enablement);
    row.classList.toggle("locked", !!reason && w !== "info");
    lock.lastChild.textContent = reason;
    update();
    if (prev && visible && prevVisible && !pending.has(item.key) && prev[item.key] !== undefined && !eq(prev[item.key], state.values[item.key])) {
      row.classList.remove("flash"); void row.offsetWidth; row.classList.add("flash");
    }
    prevVisible = visible;
  };
  return { row, update: full };
}

function confirmSheet(title, text, action, onYes) {
  const yes = h("button", { class: "row tap", style: "justify-content:center;color:var(--red);font-weight:600" }, action);
  const no = h("button", { class: "row tap", style: "justify-content:center;font-weight:600" }, "Cancel");
  yes.addEventListener("click", () => { closeSheet(); onYes(); });
  no.addEventListener("click", closeSheet);
  openSheet(h("div", {}, h("div", { class: "stitle" }, title), h("div", { class: "sdesc" }, text),
    h("div", { class: "card" }, yes), h("div", { class: "card", style: "margin-top:10px" }, no)));
}

function pickSheet(item) {
  const rows = item.options.map((o) => {
    const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, o.label)), h("span", { class: "check", html: ICONS.check }));
    r.addEventListener("click", () => { if (!eq(val(item.key), o.value)) setValue(item.key, o.value, `${titleOf(item)}: ${o.label}`); setTimeout(closeSheet, 180); sheetUpdater && sheetUpdater(); });
    return { r, o };
  });
  sheetUpdater = () => rows.forEach(({ r, o }) => { r.classList.toggle("sel", eq(val(item.key), o.value)); r.disabled = !ok(o.enablement); });
  updaters.add(sheetUpdater); sheetUpdater();
  openSheet(h("div", {}, h("div", { class: "stitle" }, titleOf(item)), item.description ? h("div", { class: "sdesc" }, item.description) : null,
    h("div", { class: "card" }, rows.map((x) => x.r))));
}

// ---------- views / navigation ----------
const stack = [];
function jumpTo(title) { // after opening a page: scroll to the row with this title and flash it
  const t0 = performance.now(), want = title.toLowerCase();
  const look = () => {
    const top = stack[stack.length - 1];
    const el = top && [...top.el.querySelectorAll(".row .title")].find((x) => x.textContent.trim().toLowerCase().startsWith(want));
    if (el) { const row = el.closest(".row"); row.scrollIntoView({ block: "center", behavior: "smooth" }); row.classList.remove("flash"); void row.offsetWidth; row.classList.add("flash"); }
    else if (performance.now() - t0 < 4000) setTimeout(look, 150);
  };
  setTimeout(look, 450);
}
function makeView(titleText, backText) {
  if (backText === "Settings") { const t = stack.length && stack[stack.length - 1].el._title; backText = t && t.length < 14 ? t : "Back"; } // back names the page it returns to
  const ntitle = h("div", { class: "ntitle" }, titleText);
  const nav = h("div", { class: "nav" }, backText ? h("button", { class: "back", onclick: () => goBack() }, h("span", { html: BACK, style: "display:flex" }), backText) : h("div", { class: "spacer" }), ntitle, h("div", { class: "spacer" }));
  const v = h("div", { class: "view" }, nav);
  v._title = typeof titleText === "string" ? titleText : "";
  v.addEventListener("scroll", () => nav.classList.toggle("solid", v.scrollTop > 30), { passive: true });
  return v;
}

// ---------- tabs: Drive / Settings / C4 roots + search, one shared page stack ----------
const tabs = {}; let curTab = "drive";
function toRoot() { // drop every pushed page at once (no slide)
  const n = stack.length - 1; if (n <= 0) return;
  while (stack.length > 1) { const top = stack.pop(); if (top.el.contains(document.activeElement)) document.activeElement.blur(); top.fns.forEach((f) => updaters.delete(f)); top.el.remove(); }
  stack[0].el.classList.remove("below", "anim"); stack[0].el.style.transform = ""; stack[0].el.style.filter = "";
  closeSheet(); syncEntry();
}
function showTab(id) {
  const t = tabs[id]; if (!t) return;
  if (id === curTab) { if (stack.length > 1) toRoot(); else t.el.scrollTo({ top: 0, behavior: "smooth" }); return; }
  toRoot();
  for (const [k, x] of Object.entries(tabs)) x.el.classList.toggle("tabhide", k !== id);
  stack[0] = { el: t.el, fns: [] }; curTab = id;
  try { sessionStorage.setItem("tab", id); } catch (e) {}
  tabUI();
}
let tabUI = () => {};
function buildTabBar() {
  const GEAR = P('<circle cx="12" cy="12" r="3"/><path d="M19.4 15a1.65 1.65 0 0 0 .33 1.82l.06.06a2 2 0 1 1-2.83 2.83l-.06-.06a1.65 1.65 0 0 0-1.82-.33 1.65 1.65 0 0 0-1 1.51V21a2 2 0 1 1-4 0v-.09A1.65 1.65 0 0 0 9 19.4a1.65 1.65 0 0 0-1.82.33l-.06.06a2 2 0 1 1-2.83-2.83l.06-.06a1.65 1.65 0 0 0 .33-1.82 1.65 1.65 0 0 0-1.51-1H3a2 2 0 1 1 0-4h.09A1.65 1.65 0 0 0 4.6 9a1.65 1.65 0 0 0-.33-1.82l-.06-.06a2 2 0 1 1 2.83-2.83l.06.06a1.65 1.65 0 0 0 1.82.33H9a1.65 1.65 0 0 0 1-1.51V3a2 2 0 1 1 4 0v.09a1.65 1.65 0 0 0 1 1.51 1.65 1.65 0 0 0 1.82-.33l.06-.06a2 2 0 1 1 2.83 2.83l-.06.06a1.65 1.65 0 0 0-.33 1.82V9a1.65 1.65 0 0 0 1.51 1H21a2 2 0 1 1 0 4h-.09a1.65 1.65 0 0 0-1.51 1z"/>');
  const PULSE = P('<path d="M3 12h4l3-8 4 16 3-8h4"/>');
  const bar = $("#tabbar"), wrap = h("div", { class: "tabs glass" }), btn = {};
  for (const [id, label, icon] of [["drive", "Drive", h("span", { class: "ti", html: ICONS.steering })], ["settings", "Settings", h("span", { class: "ti", html: GEAR })], ["c4", "C4", h("span", { class: "ti c4m" })], ["health", "Health", h("span", { class: "ti", html: PULSE })]]) {
    const dot = h("i", { class: "tdot" });
    btn[id] = h("button", { class: "tab", "aria-label": label }, icon, h("span", { class: "tl" }, label), dot); btn[id]._dot = dot;
    btn[id].addEventListener("click", () => { if (bar.classList.contains("mini")) { bar.classList.remove("mini"); if (id === curTab) return; } showTab(id); });
    wrap.append(btn[id]);
  }
  const srch = h("button", { class: "tsearch glass", "aria-label": "Search", html: ICONS.search });
  srch.addEventListener("click", () => { const top = stack[stack.length - 1].el; if (top._search) top._search.focus({ preventScroll: true }); else searchView(); });
  bar.replaceChildren(wrap, srch);
  tabUI = () => { for (const [id, b] of Object.entries(btn)) b.classList.toggle("on", id === curTab); };
  tabUI();
  // badges: Settings = software update waiting, Health = a health value in the red
  swListeners.add(() => { const ph = swPhase(sw); btn.settings._dot.classList.toggle("show", ph === "ready" || ph === "available" || ph === "failed"); });
  updaters.add(tick(() => { const d = state.device; btn.health._dot.classList.toggle("show", !!d && [lvl(d.temp, 70, 85), lvl(d.cpu, 75, 90), lvl(d.mem, 80, 92), lvl(100 - d.storage_free, 80, 92), voltColor(d.voltage)].includes("var(--red)")); }));
  // shrink while scrolling down, grow back when scrolling up or near the top
  const last = new WeakMap();
  document.addEventListener("scroll", (e) => {
    const el = e.target; if (!el.classList || !el.classList.contains("view")) return;
    const y = el.scrollTop, dy = y - (last.get(el) ?? y); last.set(el, y);
    if (y < 40 || dy < -6) bar.classList.remove("mini"); else if (dy > 6) bar.classList.add("mini");
  }, { capture: true, passive: true });
  // out of the way while typing
  document.addEventListener("focusin", (e) => { if (["INPUT", "TEXTAREA"].includes(e.target.tagName)) bar.classList.add("kb"); });
  document.addEventListener("focusout", () => setTimeout(() => { if (!["INPUT", "TEXTAREA"].includes((document.activeElement || {}).tagName)) bar.classList.remove("kb"); }, 50));
}
let lastPush = -1e9;
// iPhone Home Screen app: iOS's own edge swipe goes back through history (any entry before this one, even an older load's:
// a full reload, black screen). With one entry per load it has nowhere to go, so pages never get one; Back and our swipe close them.
const IOS_APP = navigator.standalone === true;
let lastPop = -1e9, lastBack = -1e9, swiping = false, ignorePopUntil = 0, baseLen = 1;
function pushView(v, fns, route) {
  if (performance.now() - lastPush < 450) return false; // double tap
  if (route) noteOpened(route, false);
  lastPush = performance.now();
  const prev = stack[stack.length - 1];
  v.classList.add("off", "shadowed"); $("#stack").append(v);
  stack.push({ el: v, fns, route }); // route: what a reload opens again (freshHere)
  fns.forEach((f) => { updaters.add(f); f(null); });
  requestAnimationFrame(() => requestAnimationFrame(() => {
    v.classList.add("anim"); v.classList.remove("off");
    if (prev) { prev.el.classList.add("anim", "below"); }
  }));
  if (route && !IOS_APP) {
    if (!history.state) history.replaceState({ depth: stack.length - 1 }, ""); // a link entry the phone left without a state is never mistaken for a new one on Back
    history.pushState({ depth: stack.length }, "", route);
  }
  return true;
}
function popView(animated = true) {
  if (stack.length <= 1) return;
  const top = stack.pop(), prev = stack[stack.length - 1]; lastPop = performance.now();
  if (top.el.contains(document.activeElement)) document.activeElement.blur(); // iPhone sends no focusout for a removed field: the tab bar would stay hidden
  top.fns.forEach((f) => updaters.delete(f));
  const done = () => top.el.remove();
  if (animated) { top.el.classList.add("anim", "off"); prev.el.classList.add("anim"); prev.el.classList.remove("below"); setTimeout(done, 400); }
  else { prev.el.classList.remove("below"); setTimeout(done, 400); } // swipe already slid it out: let it finish
  closeSheet();
}
// The app's own Back (button, edge swipe, tab tap) closes the page itself and never steps through history: iOS skips, on a
// history.back(), every entry a page added without a tap (WebKit's Back-button-abuse intervention), so a page the app opened by
// itself (a reload's or a notification's page) was skipped (Back from a page over it landed two pages down) and the entry a
// reload left was too (Back left this load: a full reload). The entries the app pushes are only for a browser's own Back.
function syncEntry() { // the current entry becomes the page now on top (a reload opens it again)
  if (IOS_APP) return; // its one entry stays "/" (a link to any page is then always a change)
  let route = "";
  for (let i = stack.length - 1; i > 0 && !route; i--) route = stack[i].route || "";
  history.replaceState({ depth: stack.length }, "", route || location.pathname);
}
function goBack() {
  if (stack.length <= 1 || performance.now() - Math.max(lastPop, lastBack) < 350) return; // double tap: one page
  lastBack = performance.now();
  popView(); syncEntry();
}
// Every entry the app makes has a state (boot's replaceState marks the first one), so an entry without one is the phone opening a
// notification's link in the running app (push.py declarative navigate): open its page on top, don't treat it as Back.
function linkNavigated() {
  if (history.state || !location.hash || !schema) return false;
  const hash = location.hash;
  if (IOS_APP) { // step back off the entry the link added (to this load's own one), so iOS's swipe still has nowhere to go
    const added = history.length > baseLen;
    history.replaceState(added ? { fwd: 1 } : { depth: 1 }, "", location.pathname);
    if (added) { ignorePopUntil = Date.now() + 1500; history.back(); try { sessionStorage.setItem("c4fwd", "1"); } catch (e) {} } // a replace reload keeps the forward entry: boot counts it out
  } else history.replaceState({ depth: stack.length }, "", location.pathname); // the page it opens pushes its own
  pageTrace("navigate", hash);
  if (!(lastLink.hash === hash && Date.now() - lastLink.at < 60000)) openLink(hash); // not twice (notificationclick)
  return true;
}
// a browser's own Back or Forward (not the app's: goBack): close the pages above the entry it landed on
window.addEventListener("popstate", (e) => {
  if (linkNavigated()) return;
  if (IOS_APP) {
    if (Date.now() < ignorePopUntil) { ignorePopUntil = 0; return; } // our own step off a link's entry
    if (history.state && history.state.fwd) { ignorePopUntil = Date.now() + 1500; history.back(); return; } // Forward onto it
    // iOS's swipe to an entry left from before (an older build's, a Jetlink frame's): one page, never two with our own swipe
    if (!swiping && performance.now() - lastPop > 800) { closeSheet(); goBack(); }
    return;
  }
  const st = e.state || history.state; // a link to the URL already shown: no state on the event, the entry keeps its own
  const d = (st && st.depth) || 1;
  closeSheet(); while (stack.length > d) popView();
});
window.addEventListener("hashchange", linkNavigated); // in case the phone sends only this one

(() => { // iOS-style edge swipe back
  let x0 = null, y0 = 0, dx = 0, top = null, prev = null, decided = false;
  if (!IOS_APP) return; // a browser's own swipe steps the entries pages push
  const reset = () => { if (top) { top.classList.add("anim"); prev.classList.add("anim"); top.style.transform = ""; prev.style.transform = ""; prev.style.filter = ""; } };
  document.addEventListener("touchcancel", () => { if (x0 !== null && decided) reset(); x0 = null; swiping = false; }); // iOS took the touch
  document.addEventListener("touchstart", (e) => {
    if (stack.length < 2 || $("#sheet").classList.contains("show")) return;
    const t = e.touches[0]; if (t.clientX > 28) return;
    x0 = t.clientX; y0 = t.clientY; dx = 0; decided = false; top = stack[stack.length - 1].el; prev = stack[stack.length - 2].el;
  }, { passive: true });
  document.addEventListener("touchmove", (e) => {
    if (x0 === null) return; const t = e.touches[0]; dx = Math.max(0, t.clientX - x0);
    if (!decided) { if (Math.abs(t.clientY - y0) > 12 && Math.abs(t.clientY - y0) > dx) { x0 = null; return; } if (dx > 8) decided = swiping = true; else return; }
    const w = innerWidth, p = Math.min(1, dx / w);
    top.classList.remove("anim"); prev.classList.remove("anim");
    top.style.transform = `translateX(${dx}px)`; prev.style.transform = `translateX(${-28 * (1 - p)}%)`; prev.style.filter = `brightness(${0.92 + 0.08 * p})`;
  }, { passive: true });
  document.addEventListener("touchend", () => {
    if (x0 === null) return; x0 = null; swiping = false; if (!decided) return;
    reset();
    if (stack[stack.length - 1].el !== top || stack.length < 2) return; // already closed (a Back during the swipe)
    if (dx > innerWidth * 0.33) { top.classList.add("off"); prev.classList.remove("below"); popView(false); }
  });
})();

function sectionBlock(section, gates, parent, readonly) {
  const fns = []; const card = h("div", { class: "card" });
  const sGates = [...gates, section.visibility || []];
  const sEnable = section.enablement || [];
  const addItem = (item, sub, g) => {
    if (HIDDEN_KEYS.has(item.key)) return;
    const it = itemRow({ ...item, enablement: [...sEnable, ...(item.enablement || [])] }, g, { sub, readonly });
    card.append(it.row); fns.push(it.update);
    for (const s of item.sub_items || []) addItem(s, true, [...g, item.visibility || []]);
  };
  (section.items || []).forEach((it) => addItem(it, false, sGates));
  for (const sp of section.sub_panels || []) {
    const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, sp.label)), h("span", { class: "chev", html: CHEV }));
    r.addEventListener("click", () => openSubPanel(sp, sGates, sEnable, section.title || parent, readonly));
    card.append(r);
    fns.push(() => { r.hidden = !(sGates.every(ok) && (!sp.trigger_condition || evalRule(sp.trigger_condition))); });
  }
  const titleEl = section.title ? h("div", { class: "group-title" }, section.title) : null;
  const wrap = h("div", { style: titleEl ? null : "margin-top:22px" }, titleEl, card, section.description ? h("div", { class: "group-desc" }, section.description) : null);
  fns.push(() => { wrap.hidden = !sGates.every(ok) || [...card.children].every((c) => c.hidden); });
  return { el: wrap, fns };
}

function openPanel(panel, route) {
  const v = makeView(panel.label, "Settings");
  v.append(h("h1", {}, panel.label));
  if (panel.description) v.append(h("div", { class: "hero-sub" }, panel.description));
  const fns = [];
  const ro = panel.remote_configurable === false;
  for (const s of panel.sections || []) {
    if (s.id === "network") continue; // Cellular Metered / Roaming: on the Network page (networkView)
    const b = sectionBlock(s, [], panel.label, ro || !!s.attestation_required); v.append(b.el); fns.push(...b.fns);
  }
  if (ro) v.append(h("div", { class: "foot" }, "This page is view-only on the phone."));
  if (panel.id === "steering") epsRow(v);
  if (panel.id === "developer") raceRow(v);
  pushView(v, fns, route);
}
function openVehicle(brand, data, route) {
  const label = data.title || "Vehicle";
  const v = makeView(label, "Settings");
  v.append(h("h1", {}, label));
  const b = sectionBlock({ items: data.items || [], description: data.description }, [], label, false);
  v.append(b.el); pushView(v, b.fns, route);
}
function openSubPanel(sp, gates, enable, backText, readonly) {
  const v = makeView(sp.label, backText && backText.length < 14 ? backText : "Back");
  v.append(h("h1", {}, sp.label));
  const b = sectionBlock({ items: sp.items || [], enablement: enable }, [...gates, sp.trigger_condition ? [sp.trigger_condition] : []], sp.label, readonly);
  v.append(b.el);
  if (pushView(v, b.fns, null) && !IOS_APP) history.pushState({ depth: stack.length }, "", location.hash);
}

const CACHE_SUB = "settings from the last update";
function statusCard() {
  const ring = h("div", { class: "ring" }); const main = h("div", { class: "st-main" }); const sub = h("div", { class: "st-sub" });
  const el = h("div", { class: "status" }, ring, h("div", {}, main, sub), h("div", { class: "live" }, h("span", { class: "dot" }), h("span", { class: "livetxt" }, "Live")));
  const upd = () => {
    if (fromCache) { // the last data, maybe saved while driving: engaged/parked is unknown until the C4 answers
      ring.classList.remove("cx5"); ring.style.background = "#8e8e93"; ring.innerHTML = ICONS.vehicle;
      main.textContent = $("#banner").classList.contains("show") ? "C4 offline" : "Connecting…"; sub.textContent = CACHE_SUB; return;
    }
    const eng = !!state.values.IsEngaged, off = !!state.values.IsOffroad;
    const cx5 = !!state.caps.mazda_cx5_2022, pic = cx5 && off && !eng; // parked: the car itself
    ring.classList.toggle("cx5", pic); ring.style.background = pic ? "none" : eng ? "var(--green)" : off ? "#8e8e93" : "var(--accent)";
    ring.innerHTML = pic ? cx5Front("card") : eng ? ICONS.steering : off ? ICONS.park : ICONS.vehicle;
    main.textContent = eng ? "Engaged" : off ? "Parked" : "Car on";
    const brand = state.caps.brand ? state.caps.brand[0].toUpperCase() + state.caps.brand.slice(1) : "";
    sub.textContent = [cx5 ? "CX-5" : brand, eng ? "restart settings locked" : "all settings available"].filter(Boolean).join(" · ");
  };
  return { el, upd };
}

const GEAR = { park: "P", reverse: "R", neutral: "N", drive: "D", sport: "S", low: "L", brake: "B", eco: "E", manumatic: "M" };
function liveCard() {
  const spd = h("div", { class: "lv-spd" }), unit = h("div", { class: "lv-unit" }), set = h("div", { class: "lv-set" });
  const chips = h("div", { class: "lv-chips" }), alert = h("div", { class: "lv-alert", hidden: true });
  const el = h("div", { class: "lv", hidden: true }, h("div", { class: "lv-top" }, h("div", {}, spd, unit), set), chips, alert);
  const upd = tick(() => {
    const L = fromCache ? null : state.live; el.hidden = !L; if (!L) return; // no old speed/alert from the last data
    const metric = !!state.values.IsMetric;
    spd.textContent = Math.round(Math.max(0, L.speed) * (metric ? 3.6 : 2.23694)); unit.textContent = metric ? "km/h" : "mph";
    set.replaceChildren(h("div", { class: "lv-k" }, "SET"), h("div", { class: "lv-v" }, L.set_kph != null ? String(Math.round(metric ? L.set_kph : L.set_kph / 1.609344)) : "–"));
    const chip = (t, on, color) => (t ? h("span", { class: "lv-chip" + (on ? " on" : ""), style: on ? `background:${color}` : "" }, t) : null);
    const pers = L.personality ? L.personality[0].toUpperCase() + L.personality.slice(1) : "";
    chips.replaceChildren(...[chip(L.enabled ? "Engaged" : "Not engaged", L.enabled, "var(--green)"), chip(L.mads ? "Steering on" : "Steering off", L.mads, "var(--accent)"),
      chip(L.cruise ? "Cruise on" : "", false), chip(state.values.ExperimentalMode ? "Experimental" : "", true, "var(--orange)"), chip(pers, false), chip(GEAR[L.gear] ? `Gear ${GEAR[L.gear]}` : "", false)].filter(Boolean));
    alert.hidden = !L.alert1;
    if (L.alert1) {
      alert.style.background = L.alert_status === "critical" ? "var(--red)" : L.alert_status === "userPrompt" ? "var(--orange)" : "var(--card2)";
      alert.style.color = L.alert_status === "normal" ? "var(--text)" : "#fff";
      alert.replaceChildren(L.alert1, L.alert2 ? h("small", {}, L.alert2) : "");
    }
  });
  return { el, upd };
}

const PIN_ICON = P('<path d="M12 21s-7-6.2-7-11.5a7 7 0 0 1 14 0C19 14.8 12 21 12 21z"/><circle cx="12" cy="9.5" r="2.5"/>');
function mapsSheet() {
  const ta = h("textarea", { rows: 2, placeholder: "pk.…", autocapitalize: "off", autocorrect: "off", autocomplete: "off", spellcheck: "false",
    style: "width:100%;border:0;border-radius:10px;padding:10px;background:var(--card);color:var(--text);font:16px ui-monospace,Menlo,monospace;-webkit-user-select:text;user-select:text;resize:none" });
  const send = async (token) => { try { const r = await api("/api/maps", { token }); closeSheet(); toast(ICONS.check, r.message); poll(); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } };
  const save = h("button", { class: "btn" }, "Save Token"); save.addEventListener("click", () => send(ta.value));
  const steps = "\n\n1. Sign in at account.mapbox.com.\n2. Under Tokens, copy the Default public token (starts with pk.).\n3. Paste it here.";
  const kids = [h("div", { class: "stitle" }, "Mapbox")];
  if (state.maps) {
    // already saved: show that, paste box only if the owner asks to replace it
    const form = h("div", { hidden: true }, h("div", { class: "sdesc", style: "text-align:left" }, steps.trim()), ta, save);
    const rep = h("button", { class: "btn" }, "Replace Token"); rep.addEventListener("click", () => { rep.hidden = true; form.hidden = false; ta.focus(); });
    const rm = h("button", { class: "btn secondary", style: "margin-top:10px;color:var(--red)" }, "Remove Token"); rm.addEventListener("click", () => send(""));
    kids.push(h("div", { class: "sdesc", style: "text-align:left" }, "Token saved on your C4. Place names are on (navigation uses the same token)."), rep, form, rm);
  } else {
    kids.push(h("div", { class: "sdesc", style: "text-align:left" }, "Shows place names for where the C4 is and for your drives. The C4 asks Mapbox, so the token stays on the C4 (navigation uses the same token). Mapbox sees the C4's position and your drives' start and end points." + steps), ta, save);
  }
  openSheet(h("div", { style: "white-space:pre-wrap" }, ...kids));
}

function rootView(title, header) { // a tab's top page: large title, small title in the bar when scrolled
  const v = makeView(title, null); v._title = title; v.classList.add("tabhide");
  v.append(header || h("h1", {}, title));
  return v;
}
function navRowEl(icon, color, title, onClick) { // Settings-style row with a colored icon, subtitle line and chevron
  const sub = h("span", {}), dot = h("span", { class: "sdot" });
  const r = h("button", { class: "row tap withicon" }, h("span", { class: "ico", style: `background:${color}`, html: icon }),
    h("div", { class: "body" }, h("div", { class: "title" }, title), h("div", { class: "desc", style: "-webkit-line-clamp:1" }, dot, sub)), h("span", { class: "chev", html: CHEV }));
  r.addEventListener("click", onClick);
  return { r, sub, dot };
}
function findItem(key) { let hit = null; (function walk(x) { if (hit) return; if (Array.isArray(x)) x.forEach(walk); else if (x && typeof x === "object") { if (x.key === key && x.widget) hit = x; else Object.values(x).forEach(walk); } })(schema.panels); return hit; }
function offroadRow() {
  const sw = h("button", { class: "sw ctrl", role: "switch", "aria-label": "Offroad mode" }), desc = h("div", { class: "desc" });
  sw.addEventListener("click", () => {
    const nv = !isOn(val("OffroadModeRequested")), go = () => setValue("OffroadModeRequested", nv, `Offroad mode ${nv ? "on" : "off"}`);
    if (nv) confirmSheet("Turn on offroad mode?", "openpilot stops and the car goes offroad until you turn this off.", "Turn On", go); else go();
  });
  const el = h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Offroad mode"), desc), sw);
  const upd = () => {
    const on = isOn(val("OffroadModeRequested"));
    sw.classList.toggle("on", on); sw.classList.toggle("busy", pending.has("OffroadModeRequested")); sw.setAttribute("aria-checked", on);
    sw.disabled = !!state.values.IsEngaged && !on;
    desc.textContent = on ? "On: openpilot is stopped. Turn off to go back to normal." : state.values.IsEngaged ? "Disengage first" : "Stops openpilot until you turn it off";
  };
  return { el, upd };
}
function hotspotRow() {
  const sw = h("button", { class: "sw ctrl", role: "switch", "aria-label": "Hotspot" }), desc = h("div", { class: "desc" });
  const el = h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Hotspot"), desc), sw);
  sw.addEventListener("click", () => { const t = net && net.tether; if (!t) return;
    const on = !t.active, go = () => netAction("tethering", on);
    on ? go() : confirmSheet("Turn off the hotspot?", "Phones and devices on the C4's hotspot lose their connection.", "Turn Off", go); });
  const upd = () => { const t = net && net.tether; el.hidden = !!net && !t; if (!t) { desc.textContent = ""; return; }
    sw.classList.toggle("on", !!t.active); sw.setAttribute("aria-checked", !!t.active);
    desc.textContent = t.active ? `${t.ssid} · ${net.hotspot.clients} connected` : "Share the C4's internet over Wi-Fi"; };
  netListeners.add(upd); upd();
  return { el, upd };
}

function driveTab() {
  const pill = devicePill();
  const v = rootView("Drive", h("div", { class: "hdr" }, h("h1", {}, "Drive"), pill.el));
  const st = statusCard(), lv = liveCard(); v.append(st.el, lv.el);
  const fns = [st.upd, lv.upd, pill.upd];
  // quick switches
  const q = h("div", { class: "card" });
  const pers = findItem("LongitudinalPersonality");
  if (pers) { const it = itemRow({ ...pers, description: null, details: null }, []); q.append(it.row); fns.push(it.update); } // short here; full text on its Settings page
  const off = offroadRow(); q.append(off.el); fns.push(off.upd);
  q.append(hotspotRow().el);
  v.append(h("div", { class: "group-title" }, "Quick switches"), q);
  // the newest drives on the C4
  const dWrap = h("div", {}); v.append(dWrap);
  let sig = "", placesBusy = false; const places = new Map(), tried = new Map(); // route -> "A to B" (needs a Konik/comma login + Mapbox token)
  const loadPlaces = async (ds) => {
    const c = cloud || {}, svc = c.login && c.login.konik ? "konik" : c.login && c.login.comma ? "comma" : null;
    // a drive still recording isn't in the cloud yet
    const want = ds.filter((d) => !d.recording && !places.has(d.route) && Date.now() - (tried.get(d.route) || 0) > 120000); if (!svc || !want.length || placesBusy) return;
    want.forEach((d) => tried.set(d.route, Date.now())); // a drive not in the cloud yet (or a failed lookup) is asked again 2 min later
    placesBusy = true;
    try {
      const r = await api(`/api/drives?svc=${svc}`); // also fills the C4's drive list that the place lookup reads
      if (r.ok === false) return;
      for (const d of want) {
        const rd = (r.drives || []).find((x) => ((x.fullname || "").split("|")[1] || x.fullname) === d.route);
        let txt = "";
        if (rd) { try { const pl = (await api(`/api/timeline?svc=${svc}&only=places&route=${encodeURIComponent(rd.fullname)}`)).places; if (pl && (pl.start || pl.end)) txt = pl.start === pl.end ? `Around ${pl.start}` : `${pl.start || "?"} to ${pl.end || "?"}`; } catch (e) {} }
        if (rd) places.set(d.route, txt);
      }
    } catch (e) {} finally { placesBusy = false; }
    drawDrives();
  };
  const drawDrives = () => {
    const ds = ((cloud || {}).drives || []).slice(0, 3); const s = JSON.stringify([ds, ds.map((d) => places.get(d.route))]); if (s === sig) return; sig = s;
    if (cloud) loadPlaces(ds);
    const svc = cloud && cloud.konik && cloud.konik.enabled ? "konik" : "comma";
    const all = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "See all drives")), h("span", { class: "chev", html: CHEV }));
    all.addEventListener("click", () => cloudView(svc));
    const rows = ds.map((d) => {
      const p = driveProgress(svc, d), done = p.total && p.done >= p.total;
      const chip = d.recording ? h("span", { class: "chip part" }, "recording") : h("span", { class: "chip " + (done ? "done" : p.done ? "part" : "none") }, done ? "✓ uploaded" : `${Math.round(p.pct * 100)}%`);
      const r = h("button", { class: "row tap" }, miniRing(d) || h("span", { style: "width:44px;height:44px;border-radius:50%;background:var(--accent);color:#fff;display:grid;place-items:center;flex:none" }, h("span", { html: PLAY, style: "width:18px;height:18px;display:flex;margin-left:2px" })),
        h("div", { class: "body" }, h("div", { class: "title", style: "font-size:16px" }, fmtWhen(d.start)), places.get(d.route) ? h("div", { class: "desc", style: "-webkit-line-clamp:1;color:var(--text);opacity:.85" }, places.get(d.route)) : null, h("div", { class: "desc" }, `${d.segments} min · ${fmtBytes(d.bytes)}`), reportLine(d), driveStrip(d)), chip);
      r.addEventListener("click", () => openDrive(d));
      return r;
    });
    dWrap.replaceChildren(h("div", { class: "group-title" }, "Recent drives"), h("div", { class: "card" }, ...(rows.length ? rows : [h("div", { class: "row" }, h("div", { class: "body desc" }, cloud ? "No drives on the C4." : "Loading…"))]), all));
  };
  cloudListeners.add(drawDrives); drawDrives();
  refreshCloud(); refreshNet();
  // drives + cloud status: shown on the Drive and C4 tabs only (the C4 scans every drive folder for it)
  if (!window.__cloudTimer) window.__cloudTimer = setInterval(() => { if (!document.hidden && stack.length === 1 && (curTab === "drive" || curTab === "c4")) refreshCloud(); }, 15000);
  if (!window.__netTimer) window.__netTimer = setInterval(() => { if (!document.hidden && stack.length === 1) refreshNet(); }, 15000);
  const foot = h("div", { class: "foot" }); v.append(foot);
  fns.push(() => { foot.textContent = state.values.ParamsVersion != null ? "Updates live from your C4" : ""; });
  return { v, fns };
}

function settingsTab() {
  const v = rootView("Settings");
  const fns = [];
  const card = h("div", { class: "card" });
  { const vi = h("span", { class: "ico" }); let was = null;
    fns.push(() => { const cx5 = !!state.caps.mazda_cx5_2022; if (cx5 === was) return; was = cx5; vi.classList.toggle("cx5", cx5); vi.style.background = cx5 ? "none" : PANEL_COLORS.vehicle; vi.innerHTML = cx5 ? cx5Front("row") : ICONS.vehicle; }); // same icon as the Vehicle page
    const vr = h("button", { class: "row tap withicon" }, vi,
      h("div", { class: "body" }, h("div", { class: "title" }, "Vehicle")), h("span", { class: "chev", html: CHEV }));
    vr.addEventListener("click", vehicleView); card.append(vr); }
  const panels = [...schema.panels].sort((a, b) => (a.order ?? 99) - (b.order ?? 99));
  for (const p of panels) {
    const ic = panelIcon(p);
    if (p.id === "software") { // iPhone-style Software Update page, with a red badge when something is waiting
      const swSub = h("div", { class: "desc", style: "-webkit-line-clamp:1" }), swBadge = h("span", { class: "badge", hidden: true }, "1");
      const r = h("button", { class: "row tap withicon" }, h("span", { class: "ico", style: `background:${ic.color}`, html: ic.svg }),
        h("div", { class: "body" }, h("div", { class: "title" }, p.label), swSub), swBadge, h("span", { class: "chev", html: CHEV }));
      r.addEventListener("click", () => softwareView(p));
      card.append(r);
      const swHome = () => {
        const ph = swRestarting() ? "restarting" : swPhase(sw);
        swBadge.hidden = !(ph === "ready" || ph === "available" || ph === "failed");
        swSub.textContent = { loading: "", checking: "Checking…", downloading: "Downloading…", ready: "Update ready to install", available: "Update available", failed: "Update failed", disabled: "Automatic updates off", uptodate: "Up to date", restarting: "Restarting…" }[ph];
      };
      swListeners.add(swHome); swHome(); refreshSoftware();
      if (!window.__swTimer) window.__swTimer = setInterval(() => { if (!document.hidden && stack.length === 1) refreshSoftware(); }, 30000);
      continue;
    }
    const r = h("button", { class: "row tap withicon" }, h("span", { class: "ico", style: `background:${ic.color}`, html: ic.svg }),
      h("div", { class: "body" }, h("div", { class: "title" }, p.label)), h("span", { class: "chev", html: CHEV }));
    r.addEventListener("click", () => (p.id === "models" ? modelsView(p) : openPanel(p, `#/p/${p.id}`)));
    card.append(r);
  }
  v.append(card);
  return { v, fns };
}

function healthTab() { // the C4's live health: tiles (Car battery opens its 48 h chart) and where it is
  const v = rootView("Health");
  const fns = [];
  const grid = h("div", { class: "tiles" });
  const note = h("div", { class: "sdesc", style: "margin-top:10px;text-align:center;color:var(--sub);font-size:13px" });
  const tile = (icon, k, val, pct, color) => h("div", { class: "tile" }, h("div", { class: "tk" }, h("span", { html: icon, style: `display:flex;color:${color}` }), k),
    h("div", { class: "tv" }, val), pct != null ? h("div", { class: "bar" }, h("i", { style: `width:${Math.max(2, Math.min(100, pct))}%;background:${color}` })) : null);
  // the C4's last GPS fix; tapping opens Apple Maps (the only time the position leaves the phone). Built once: only its text changes
  const locV = h("div", { class: "tv", style: "font-size:19px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis" }), locD = h("div", { class: "desc", style: "margin-top:6px;font-size:12px" });
  const loc = h("a", { class: "tile", target: "_blank", rel: "noopener", style: "text-decoration:none;color:inherit;display:block;min-width:0" },
    h("div", { class: "tk" }, h("span", { html: PIN_ICON, style: "display:flex;color:#ff375f" }), "Location"), locV, locD);
  const tiles = h("span", { style: "display:contents" }); grid.append(tiles, loc);
  const battTile = (t) => { t.style.cursor = "pointer"; t.addEventListener("click", batteryView); return t; }; // its 48 h chart
  const locUpd = () => { const L = state.location;
    locV.textContent = L ? (L.place || `${L.lat.toFixed(3)}, ${L.lng.toFixed(3)}`) : "No GPS fix";
    locD.textContent = L ? (state.live ? "Driving now · Maps ›" : `${ageText(L.age)} · Maps ›`) : "";
    if (L) loc.href = `https://maps.apple.com/?ll=${L.lat},${L.lng}&q=${encodeURIComponent("My C4")}`; else loc.removeAttribute("href"); };
  fns.push(tick(() => {
    const d = state.device;
    locUpd(); loc.hidden = !d;
    if (!d) { tiles.replaceChildren(h("div", { class: "empty", style: "grid-column:1/-1" }, "Waiting for the C4…")); return; }
    const used = 100 - d.storage_free, thermal = (d.thermal || "").replace(/^\w/, (c) => c.toUpperCase());
    tiles.replaceChildren(
      tile(DI.temp, "Temperature", `${d.temp} °C`, (d.temp / 100) * 100, lvl(d.temp, 70, 85)),
      battTile(tile(DI.volt, d.voltage != null && d.voltage < 7 ? "Supply (USB)" : "Car battery ›", d.voltage != null ? `${d.voltage.toFixed(1)} V` : "–", null, voltColor(d.voltage))),
      tile(DI.cpu, "CPU", `${d.cpu ?? "–"}%`, d.cpu, lvl(d.cpu, 75, 90)),
      tile(DI.gpu, "GPU", `${d.gpu}%`, d.gpu, lvl(d.gpu, 80, 95)),
      tile(DI.mem, "Memory", `${d.mem}%`, d.mem, lvl(d.mem, 80, 92)),
      tile(DI.disk, "Storage used", `${used}%`, used, lvl(used, 80, 92)),
      tile(DI.fan, "Fan", `${d.fan}%`, d.fan, "var(--accent)"),
      tile(DI.power, "Power draw", `${d.power_w} W`, null, "var(--accent)"));
    note.textContent = `Thermal: ${thermal || "–"} · Ignition ${d.ignition ? "on" : "off"} · live`;
  }));
  v.append(grid, note);
  return { v, fns };
}

function deviceTab() {
  const v = rootView("C4", h("h1", {}, h("img", { src: "/c4.png", alt: "comma 4", class: "c4logo" })));
  const fns = [];
  // connections
  const ccard = h("div", { class: "card" });
  { const n = navRowEl(WIFI_ICON, "#0a84ff", "Network", networkView); ccard.append(n.r);
    const upd = () => { const x = net; if (!x) return; const c = x.cell || {}; const td = usageSum(x.usage, (d) => d === x.today);
      n.dot.classList.toggle("on", x.wifi.connected || !!c.connected);
      n.sub.textContent = [x.wifi.connected ? `Wi-Fi ${x.wifi.ssid}` : c.connected ? `${c.operator || "Cellular"} ${(c.network_type || "").toUpperCase()}` : "Offline", `SIM today ${fmtB(td[0] + td[1])}`].join(" · "); };
    netListeners.add(upd); upd(); }
  for (const [svc, label, color] of [["konik", "Konik", "#30b0c7"], ["comma", "comma connect", "#48484a"]]) {
    const n = navRowEl(CLOUD_ICON, color, label, () => cloudView(svc)); ccard.append(n.r);
    cloudListeners.add(() => { const sm = cloudSummary(svc, cloud); n.dot.classList.toggle("on", sm.on); n.sub.textContent = sm.text; });
  }
  { const n = navRowEl(PIN_ICON, "#ff375f", "Mapbox", mapsSheet); ccard.append(n.r);
    fns.push(() => { n.dot.classList.toggle("on", !!state.maps); n.sub.textContent = state.maps ? "Token saved · place names on" : "Not set"; }); }
  { const n = navRowEl(JET_ICON, "#76b900", "Jetlink", jetlinkView); ccard.append(n.r);
    const upd = () => { const sm = jetSummary(jet); n.dot.classList.toggle("on", sm.on); n.sub.textContent = sm.text; };
    jetListeners.add(upd); upd(); loadJet(); }
  { const n = navRowEl(ZP_ICON, "#5e5ce6", "zoompilot", zoompilotView); n.dot.remove(); ccard.append(n.r);
    api("/api/zoompilot").then((z) => { n.sub.textContent = [z.name, z.sending ? `${z.sending} sending` : ""].filter(Boolean).join(" · ") || "Send a drive"; }).catch(() => {}); }
  { const n = navRowEl(CARD_ICON, "#ff9500", "Card Maps", cardMapsView); ccard.append(n.r);
    const upd = async () => { try { const c = await api("/api/cardmaps"); const st = cardSummary(c); n.dot.classList.toggle("on", st.on); n.sub.textContent = st.size ? `${st.text} · ${st.size}` : st.text; } catch (e) { /* offline: keep */ } };
    upd(); setInterval(() => { if (!document.hidden && curTab === "c4") upd(); }, 10000); } // the tab is built once: a download's % went stale
  v.append(h("div", { class: "group-title" }, "Connections"), ccard);
  { const n = navRowEl(ICONS.warn, "#ff9f0a", "Diagnostics", logsView); n.dot.remove(); n.sub.textContent = "Processes and recent errors";
    v.append(h("div", { class: "card", style: "margin-top:22px" }, n.r)); }
  { const card = h("div", { class: "card", style: "margin-top:22px" });
    for (const [icon, color, title, sub, fn] of [[ICONS.software, "#34c759", "Backup & Restore", "Save settings and logins to this phone", backupView],
      [HIST_ICON, "#5e5ce6", "Settings History", "Every change, with undo", historyView], [BELL_ICON, "#ff3b30", "Notifications", "Updates, problems, drive reports", notifyView]]) {
      const n = navRowEl(icon, color, title, fn); n.dot.remove(); n.sub.textContent = sub; card.append(n.r);
    }
    v.append(card); }
  // power (Offroad mode is a Drive tab quick switch)
  const power = async (action) => { try { const r = await api("/api/device", { action }); toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } };
  const rb = h("button", { class: "btn secondary" }, "Restart C4"), po = h("button", { class: "btn secondary", style: "margin-top:10px;color:var(--red)" }, "Power Off");
  const pnote = h("div", { class: "group-desc", style: "text-align:center" });
  rb.addEventListener("click", () => confirmSheet("Restart the C4?", "openpilot stops and starts again in about a minute.", "Restart", () => power("reboot")));
  po.addEventListener("click", () => confirmSheet("Power off the C4?", "To turn it back on, unplug it and plug it back in.", "Power Off", () => power("poweroff")));
  fns.push(() => { const parked = !!state.values.IsOffroad; rb.disabled = po.disabled = !parked; pnote.textContent = parked ? "" : "Turn the car off to restart or power off."; });
  v.append(h("div", { class: "group-title" }, "Power"), rb, po, pnote);
  return { v, fns };
}

function searchView() {
  const v = makeView("Search", "Settings"); v.append(h("h1", {}, "Search"));
  const input = h("input", { type: "search", placeholder: "Search settings", autocomplete: "off", autocorrect: "off", spellcheck: "false", enterkeyhint: "search" });
  const search = h("div", { class: "search" }, h("span", { html: ICONS.search, style: "display:flex" }), input,
    h("button", { class: "clear", html: ICONS.x, onclick: () => { input.value = ""; runSearch(); input.focus(); } }));
  const results = h("div", {});
  v.append(h("div", { class: "srch-top" }, search), results);
  const panels = [...schema.panels].sort((a, b) => (a.order ?? 99) - (b.order ?? 99));
  let searchFns = [];
  // forgiving search: spaces/punctuation ignored ("off road" = "offroad"), any word order, one typo per word
  const normS = (x) => (x || "").toLowerCase().replace(/[^a-z0-9]+/g, "");
  const words = (x) => (x || "").toLowerCase().split(/[^a-z0-9]+/).filter(Boolean);
  const near = (a, b) => { // edit distance <= 1
    if (Math.abs(a.length - b.length) > 1) return false;
    let i = 0, j = 0, e = 0;
    while (i < a.length && j < b.length) { if (a[i] === b[j]) { i++; j++; continue; } if (++e > 1) return false; if (a.length > b.length) i++; else if (b.length > a.length) j++; else { i++; j++; } }
    return e + (a.length - i) + (b.length - j) <= 1;
  };
  const fuzzy = (q, text) => {
    const nq = normS(q), nt = normS(text); if (!nq) return false;
    if (nt.includes(nq)) return true;
    const tw = words(text);
    return words(q).every((w) => nt.includes(w) || (w.length >= 4 && tw.some((x) => near(w, x) || (x.length > w.length && near(w, x.slice(0, w.length))))));
  };
  const openP = (p) => (p.id === "software" ? softwareView(p) : p.id === "models" ? modelsView(p) : openPanel(p, `#/p/${p.id}`));
  const onC4 = (title) => () => { showTab("c4"); if (title) jumpTo(title); };
  const PAGES = [
    ["Offroad mode", "Drive", "off road parked stop openpilot", () => { showTab("drive"); jumpTo("Offroad mode"); }],
    ["Restart C4", "C4", "reboot restart", onC4()],
    ["Power off", "C4", "shutdown turn off shut down", onC4()],
    ["Device health", "Health", "temperature cpu gpu memory storage fan voltage supply power battery", () => showTab("health")],
    ["Location", "Health", "location gps where map maps position place", () => showTab("health")],
    ["Recent drives", "Drive", "drives recordings video play recent", () => showTab("drive")],
    ["Backup & Restore", "C4", "backup restore save settings export import reflash file", backupView],
    ["Settings History", "C4", "history changes undo log changed recent settings", historyView],
    ["Notifications", "C4", "notifications push alerts notify bell update problem report", notifyView],
    ["Drive reports", "Drive", "report summary disengagements engaged miles hard braking warnings", () => showTab("drive")],
    ["Network", "Wi-Fi, hotspot, SIM", "wifi wi fi hotspot tethering sim cellular data usage lte apn internet", networkView],
    ["Wi-Fi", "Network", "wifi wi fi wireless internet ssid connected", () => { networkView(); jumpTo("Wi-Fi"); }],
    ["Choose Wi-Fi network", "Network", "wifi wi fi change switch join network password scan", () => { networkView(); jumpTo("Choose Network"); }],
    ["Wi-Fi metered usage", "Network", "wifi wi fi metered unmetered data uploads", () => { networkView(); jumpTo("Usage on"); }],
    ["Hotspot", "Network", "hotspot tethering share internet wifi wi fi", () => { networkView(); jumpTo("Hotspot"); }],
    ["Auto hotspot", "Network", "auto hotspot automatic tethering driving jetson", () => { networkView(); jumpTo("Auto hotspot"); }],
    ["Hotspot band", "Network", "hotspot band 2.4 5 ghz wifi wi fi", () => { networkView(); jumpTo("Hotspot band"); }],
    ["Hotspot password", "Network", "hotspot password key wifi wi fi", () => { networkView(); jumpTo("Hotspot password"); }],
    ["Bluetooth", "Network", "bluetooth phone sunnylink pair connect", () => { networkView(); jumpTo("Bluetooth"); }],
    ["SIM data usage", "Network", "sim cellular data usage lte mobile", networkView],
    ["Cellular", "Network", "sim cellular lte signal operator modem carrier mobile", () => { networkView(); jumpTo("Signal"); }],
    ["Konik", "Cloud drives", "cloud drives upload backup pair login video", () => cloudView("konik")],
    ["comma connect", "Cloud drives", "cloud drives upload pair login video", () => cloudView("comma")],
    ["Mapbox", "Map and place names", "map maps token navigation places location", mapsSheet],
    ["Vehicle", "Car and fingerprint", "car platform fingerprint mazda model", vehicleView],
    ["Diagnostics", "Processes and errors", "logs errors processes crash", logsView],
    ["Jetlink", "Jetson big model", "jetlink jetson big model gpu orin accelerator", jetlinkView],
    ["zoompilot", "Send a drive, support name", "zoompilot send drive route support name discord help zoomlink", zoompilotView],
    ["Radar Race Test", "Developer", "radar race test calibration pcm mazda radar active probe", raceProbeView],
  ];
  function runSearch() {
    const q = input.value.trim().toLowerCase();
    search.classList.toggle("has", !!q);
    searchFns = []; results.replaceChildren();
    if (!q) { results.append(h("div", { class: "empty" }, "Search every setting, page and switch.")); return; }
    const pages = [...PAGES.filter(([t, d, k]) => fuzzy(q, `${t} ${d} ${k}`)).map(([t, d, , fn]) => [t, d, fn]),
      ...panels.filter((p) => fuzzy(q, `${p.label} ${p.id}`)).map((p) => [p.label, "Settings page", () => openP(p)])];
    if (pages.length) {
      const c = h("div", { class: "card" });
      for (const [t, d, fn] of pages) { const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, t), h("div", { class: "desc" }, d)), h("span", { class: "chev", html: CHEV })); r.addEventListener("click", () => { input.blur(); fn(); }); c.append(r); }
      results.append(h("div", {}, h("div", { class: "group-title" }, "Pages"), c));
    }
    const groups = [];
    const scan = (label, items, gates, ro, enable = []) => {
      const hits = [];
      const walk = (arr, g) => arr.forEach((it) => {
        if (!HIDDEN_KEYS.has(it.key) && fuzzy(q, `${it.title || ""} ${it.description || ""} ${it.key}`)) hits.push({ it: { ...it, enablement: [...enable, ...(it.enablement || [])] }, g });
        if (it.sub_items) walk(it.sub_items, [...g, it.visibility || []]);
      });
      walk(items, gates);
      if (hits.length) groups.push({ label, hits, ro });
    };
    for (const p of panels) for (const s of p.sections || []) {
      const g = [s.visibility || []]; const ro = p.remote_configurable === false || !!s.attestation_required;
      scan(s.id === "network" ? "Network · Cellular Settings" : `${p.label}${s.title ? " · " + s.title : ""}`, s.items || [], g, ro, s.enablement || []);
      for (const sp of s.sub_panels || []) scan(`${p.label} · ${sp.label}`, sp.items || [], [...g, sp.trigger_condition ? [sp.trigger_condition] : []], ro, s.enablement || []);
    }
    for (const [brand, d] of Object.entries(schema.vehicle_settings || {})) scan(d.title || brand, d.items || [], [[{ type: "capability", field: "brand", equals: brand }]], false);
    for (const gr of groups) {
      const c = h("div", { class: "card" });
      for (const { it, g } of gr.hits) { const r = itemRow(it, g, { readonly: gr.ro }); c.append(r.row); searchFns.push(r.update); }
      const wrap = h("div", {}, h("div", { class: "group-title" }, gr.label), c);
      results.append(wrap);
      searchFns.push(() => { wrap.hidden = [...c.children].every((x) => x.hidden); });
    }
    const none = h("div", { class: "empty" }, "No settings match.");
    results.append(none);
    searchFns.push(() => { none.hidden = [...results.children].some((x) => x !== none && !x.hidden); });
    searchFns.forEach((f) => f(null));
  }
  input.addEventListener("input", runSearch);
  runSearch();
  v._search = input;
  if (pushView(v, [(prev) => searchFns.forEach((f) => f(prev))], "#/s/search")) input.focus({ preventScroll: true }); // focus inside the tap so iPhone opens the keyboard
}


// ---------- software update ----------
let sw = null; // last /api/software
const swListeners = new Set();
async function refreshSoftware() { try { sw = await api("/api/software"); swListeners.forEach((f) => f()); } catch (e) {} }
function desc4(d) { const p = (d || "").split(" / ").map((x) => x.trim()); return p.length === 4 ? { version: p[0], branch: p[1], commit: p[2], date: p[3] } : null; }
function ago(iso) {
  if (!iso) return ""; const t = Date.parse(iso); if (!Number.isFinite(t)) return "";
  const m = Math.round((Date.now() - t) / 60000);
  if (m < 1) return "just now"; if (m < 60) return `${m} min ago`; const h = Math.round(m / 60); if (h < 24) return `${h} h ago`; return `${Math.round(h / 24)} d ago`;
}
function htmlText(html) { const d = new DOMParser().parseFromString(html || "", "text/html"); d.querySelectorAll("br,p,li,h1,h2,h3").forEach((e) => e.append("\n")); return (d.body.textContent || "").replace(/\n{3,}/g, "\n\n").trim(); }
function swPhase(x) {
  if (!x) return "loading";
  const st = (x.UpdaterState || "idle").toLowerCase();
  if (st.startsWith("checking")) return "checking";
  if (st.startsWith("downloading") || st.startsWith("finalizing")) return "downloading";
  if (x.UpdateAvailable) return "ready";
  if (Number(x.UpdateFailedCount || 0) > 0) return "failed";
  if (x.UpdaterFetchAvailable) return "available";
  if (x.DisableUpdates) return "disabled";
  return "uptodate";
}
// after Install / Roll Back the C4 restarts: show that until it comes back on a different version (or 15 min pass)
// kept in localStorage so a reload or reopening the app mid-restart still shows it
let swRestart = (() => { try { const r = JSON.parse(localStorage.getItem("c4swRestart")); return r && Date.now() - r.at < 900e3 ? r : null; } catch (e) { return null; } })();
const swSaveRestart = (r) => { swRestart = r; try { r ? localStorage.setItem("c4swRestart", JSON.stringify(r)) : localStorage.removeItem("c4swRestart"); } catch (e) {} };
// shown until the C4 is back on a new boot AND the app is reconnected; then say how it went
const swRestarting = () => {
  if (!swRestart) return null;
  if (Date.now() - swRestart.at > 900e3) { swSaveRestart(null); return null; }
  if (sw && sw.boot && swRestart.boot && sw.boot !== swRestart.boot) {
    if (!online) return swRestart;
    const same = sw.GitCommit === swRestart.from, rollback = swRestart.label === "Rolling Back";
    if (same) toast(ICONS.warn, rollback ? "Roll back didn't finish. Still on the same version." : "Update didn't install. Still on the same version.", true);
    else toast(ICONS.check, rollback ? "Rolled back. Your C4 is ready." : "Update installed. Your C4 is ready.");
    swSaveRestart(null); return null;
  }
  return swRestart;
};
async function swAction(body, okText) {
  try { const r = await api("/api/software", body); if (body.action === "install" || body.action === "rollback") swSaveRestart({ from: (sw || {}).GitCommit, boot: (sw || {}).boot, at: Date.now(), label: body.action === "install" ? "Installing Update" : "Rolling Back" }); sw = r.software; swListeners.forEach((f) => f()); toast(ICONS.check, r.message || okText || "Done"); return true; }
  catch (e) { if (e.data && e.data.software) { sw = e.data.software; swListeners.forEach((f) => f()); } toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); return false; }
}
function softwareView(panel) {
  const v = makeView("Software", "Settings");
  v.append(h("h1", {}, "Software"));
  const hero = h("div", { class: "hero" }); v.append(hero);
  const curTitle = h("div", { class: "group-title" }, "This C4"); const cur = h("div", { class: "card" }); v.append(curTitle, cur);
  const newWrap = h("div", {}); v.append(newWrap);
  const moreTitle = h("div", { class: "group-title" }, "More"); const more = h("div", { class: "card" }); v.append(moreTitle, more);
  const settingsFns = [];
  for (const sec of (panel && panel.sections) || []) {
    const items = (sec.items || []).filter((i) => i.widget !== "info" && !HIDDEN_KEYS.has(i.key));
    if (!items.length && !(sec.sub_panels || []).length) continue;
    const b = sectionBlock({ ...sec, title: sec.title || "Settings", items }, [], panel.label, false);
    v.append(b.el); settingsFns.push(...b.fns);
  }
  const msg = h("div", { class: "foot" }); v.append(msg);
  let lastPhase = null, lastSig = "";
  // "Check for Newer Version" tapped on a downloaded update: once that check ends with nothing newer, say so instead of offering the button again
  let swCheck = null;
  const swBatt = { at: 0, b: null };

  const infoRow = (title, value, extra) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, title)), h("div", { class: "val" }, value), extra || null);
  const navRow = (title, value, onClick, red) => { const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: red ? "color:var(--red)" : null }, title)), value ? h("div", { class: "val" }, value) : null, h("span", { class: "chev", html: CHEV })); r.addEventListener("click", onClick); return r; };

  function renderHero(x, phase) {
    const rs = swRestarting();
    if (rs) { hero.replaceChildren(h("div", { class: "spinner" }), h("div", { class: "htitle" }, rs.label), h("div", { class: "hsub" }, "Your C4 is restarting…"),
      h("div", { class: "hmeta" }, "Takes a few minutes. This page comes back by itself. Don't drive until it's back.")); return; }
    const icon = h("div", { class: "appicon", html: ICONS.software });
    const nd = desc4(x.UpdaterNewDescription), cd = desc4(x.UpdaterCurrentDescription);
    const off = !!x.IsOffroad;
    const kids = [];
    if (phase === "checking" || phase === "loading") kids.push(h("div", { class: "spinner" }), h("div", { class: "htitle" }, "Checking for Update…"), h("div", { class: "hsub" }, cd ? `${cd.branch}` : ""));
    else if (phase === "downloading") kids.push(icon, h("div", { class: "htitle" }, nd ? nd.version : "Downloading…"), h("div", { class: "hsub" }, x.UpdaterState.replace(/\.+$/, "") + "…"), h("div", { class: "progress" }, h("i")), h("div", { class: "hmeta" }, "Keep the C4 on Wi-Fi. When it's done, press Install Now (or it installs on the next start)."));
    else if (phase === "ready") {
      const b = h("button", { class: "btn", disabled: !off }, off ? "Install Now" : "Park to Install");
      if (off && Date.now() - swBatt.at > 60000) { swBatt.at = Date.now(); api("/api/battery").then((bt) => { swBatt.b = bt; }, () => {}); } // for the warning below, fetched ahead so the tap opens at once
      b.addEventListener("click", () => { // parked on a low car battery: a restart keeps the C4 on at least 1 h and restarts its parked time limit
        const bt = swBatt.b; let warn = "";
        if (bt && bt.rest != null && bt.limit && bt.rest <= bt.limit + 0.3) warn = ` Car battery ${bt.rest.toFixed(2)} V, close to the ${bt.limit.toFixed(1)} V turn-off: after the restart the C4 stays on at least 1 hour and its parked time limit starts over, so the battery keeps draining. Installing after a drive is easier on it.`;
        confirmSheet("Install update?", `Your C4 restarts and updates to ${nd ? nd.version + " (" + nd.commit + ")" : "the new version"}. Takes a few minutes; don't drive until it's back.${warn}`, "Install Now", () => swAction({ action: "install" }));
      });
      kids.push(icon, h("div", { class: "htitle" }, nd ? nd.version : "Update ready"), h("div", { class: "hsub" }, nd ? `${nd.branch} · ${nd.commit} · ${nd.date}` : "Downloaded"), h("div", { class: "hmeta" }, "Downloaded and ready to install"));
      if (x.UpdaterFetchAvailable) { // a newer commit came out after this download: fetch it so both arrive in one install
        const list = Array.isArray(x.UpdaterCommitList) ? x.UpdaterCommitList : [], i = nd ? list.findIndex((c) => c.sha.startsWith(nd.commit)) : -1;
        const dl = h("button", { class: "btn", disabled: !off }, off ? "Download Newer Version" : "Park to Download");
        dl.addEventListener("click", () => swAction({ action: "download" }));
        b.className = "btn secondary"; b.style.marginTop = "10px"; if (off) b.textContent = "Install Downloaded";
        kids.push(h("div", { class: "hmeta", style: "color:var(--accent)" }, i > 0 ? `Newer version available: ${i} more change${i > 1 ? "s" : ""}` : "Newer version available"), dl, b);
      } else {
        const c = swCheck && nd && swCheck.commit === nd.commit ? swCheck : null;
        if (c && c.done) kids.push(b, h("div", { class: "hmeta", style: "margin-top:10px" }, `No newer version. This is the latest (checked ${new Date(c.at).toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" })}).`));
        else {
          const busy = c && !c.unconfirmed;
          const chk = h("button", { class: "btn secondary", style: "margin-top:10px", disabled: !!busy }, busy ? "Checking…" : "Check for Newer Version");
          chk.addEventListener("click", () => { swCheck = { commit: nd ? nd.commit : "", at: Date.now(), result: x.UpdaterCheckResult, seen: false, done: false }; lastSig = ""; render(); swAction({ action: "check" }).then((ok) => { if (!ok) { swCheck = null; lastSig = ""; render(); return; } if (!swCheck.seen && sw && sw.UpdaterCheckResult === swCheck.result && swPhase(sw) !== "checking") setTimeout(() => { if (swCheck && !swCheck.done) { swCheck.unconfirmed = true; lastSig = ""; render(); } }, 20000); }); });
          kids.push(b, chk);
          if (c && c.unconfirmed) kids.push(h("div", { class: "hmeta", style: "margin-top:10px" }, "The C4 didn't run the check (it may still be starting up). Try again in a minute."));
        }
      }
    } else if (phase === "available") {
      const b = h("button", { class: "btn", disabled: !x.IsOffroad }, x.IsOffroad ? "Download Update" : "Park to Download"); b.addEventListener("click", () => swAction({ action: "download" }));
      kids.push(icon, h("div", { class: "htitle" }, "Update Available"), h("div", { class: "hsub" }, newCommits(x).length ? `${newCommits(x).length} new change${newCommits(x).length > 1 ? "s" : ""} on ${x.UpdaterTargetBranch || "your branch"}` : (x.UpdaterTargetBranch || "")), b);
    } else if (phase === "failed") {
      const b = h("button", { class: "btn", disabled: !x.IsOffroad }, x.IsOffroad ? "Try Again" : "Park to Retry"); b.addEventListener("click", () => swAction({ action: "download" }));
      kids.push(h("div", { class: "appicon", style: "background:linear-gradient(135deg,#ff453a,#ff9f0a)", html: ICONS.warn }), h("div", { class: "htitle" }, "Update Failed"), h("div", { class: "hsub" }, `${x.UpdateFailedCount} failed tr${Number(x.UpdateFailedCount) > 1 ? "ies" : "y"}. Check the C4's internet.`), b);
    } else {
      icon.append(h("span", { class: "ok", html: ICONS.check }));
      const b = h("button", { class: "btn secondary" }, "Check for Updates"); b.addEventListener("click", () => { swAction({ action: "check" }); });
      kids.push(icon, h("div", { class: "htitle" }, phase === "disabled" ? "Automatic Updates Off" : "Up to Date"), h("div", { class: "hsub" }, cd ? `${cd.version} · ${cd.branch}` : (x.Version || "")),
        h("div", { class: "hmeta" }, x.LastUpdateTime ? `Checked ${ago(x.LastUpdateTime)}` : ""), b);
    }
    if (!x.UpdaterRunning && x.UpdaterRunning !== undefined && phase !== "loading") kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, "The updater isn't running on the C4 right now."));
    hero.replaceChildren(...kids);
  }
  function newCommits(x) {
    const list = Array.isArray(x.UpdaterCommitList) ? x.UpdaterCommitList : [];
    const i = list.findIndex((c) => c.sha === x.GitCommit);
    return i > 0 ? list.slice(0, i) : [];
  }
  function commitRow(c, x) {
    const tags = [];
    if (c.sha === x.GitCommit) tags.push(h("span", { class: "tag green" }, "running"));
    if (c.sha === x.UpdaterTargetCommit) tags.push(h("span", { class: "tag blue" }, "pinned"));
    return h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title", style: "font-size:15px" }, c.title, ...tags), h("div", { class: "desc mono" }, `${c.date} · ${c.sha.slice(0, 7)}`)));
  }
  function versionsSheet(x) {
    const list = Array.isArray(x.UpdaterCommitList) ? x.UpdaterCommitList : [];
    if (!list.length) return toast(ICONS.warn, "No version list yet. Check for updates first.", true);
    const rows = list.map((c, i) => {
      const r = commitRow(c, x); r.classList.add("tap");
      r.addEventListener("click", () => { closeSheet(); setTimeout(() => confirmSheet(i === 0 ? "Follow latest?" : `Go to ${c.sha.slice(0, 7)}?`,
        i === 0 ? "Stops pinning and follows the newest version of the branch." : `Pins your C4 to "${c.title}" (${c.date}). It downloads now and installs like an update.`,
        i === 0 ? "Follow Latest" : "Download", () => swAction(i === 0 ? { action: "latest" } : { action: "pin", sha: c.sha })), 300); });
      return r;
    });
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Versions"), h("div", { class: "sdesc" }, `Recent versions of ${x.UpdaterTargetBranch || "your branch"}, newest first`), h("div", { class: "card" }, rows)));
  }
  function branchSheet(x) {
    const branches = (x.UpdaterAvailableBranches || "").split(",").filter(Boolean).sort();
    if (!branches.length) return toast(ICONS.warn, "No branch list yet. Check for updates first.", true);
    const rows = branches.map((b) => {
      const r = h("button", { class: "row tap" + (b === x.UpdaterTargetBranch ? " sel" : "") }, h("div", { class: "body" }, h("div", { class: "title" }, b)), h("span", { class: "check", html: ICONS.check }));
      r.addEventListener("click", () => { if (b === x.UpdaterTargetBranch) return closeSheet(); closeSheet(); setTimeout(() => confirmSheet(`Switch to ${b}?`, "Your C4 will download and install this branch's latest version like an update.", "Switch", () => swAction({ action: "branch", branch: b })), 300); });
      return r;
    });
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Update Branch"), h("div", { class: "card" }, rows)));
  }
  function render() {
    const x = sw; const phase = swPhase(x);
    if (!x) { renderHero({}, "loading"); return; }
    if (swCheck && !swCheck.done) { if (phase === "checking") swCheck.seen = true; else if (phase === "ready" && (swCheck.seen || x.UpdaterCheckResult !== swCheck.result)) swCheck.done = true; }
    const sig = JSON.stringify([!!swRestarting(), phase, swCheck && swCheck.done, x.UpdaterState, x.UpdaterNewDescription, x.UpdaterCurrentDescription, x.LastUpdateTime && ago(x.LastUpdateTime), x.UpdaterCommitList, x.UpdaterTargetCommit, x.UpdaterTargetBranch, x.UpdaterRollbackDescription, x.UpdaterCheckResult, x.UpdaterFetchAvailable, x.IsOffroad, x.UpdaterRunning, x.UpdateFailedCount]);
    if (sig === lastSig) return; lastSig = sig;
    if (phase !== lastPhase && !matchMedia("(prefers-reduced-motion: reduce)").matches) { hero.animate([{ opacity: 0, transform: "scale(.97)" }, { opacity: 1, transform: "none" }], { duration: 320, easing: "ease-out" }); lastPhase = phase; }
    renderHero(x, phase);
    const cd = desc4(x.UpdaterCurrentDescription);
    const proven = x.UpdaterCurrentProven === "proven good";
    cur.replaceChildren(
      infoRow("Version", cd ? cd.version : (x.Version || "–")), // the branch: the Branch row below (also where it's changed)
      infoRow("Commit", cd ? `${cd.commit} · ${cd.date}` : (x.GitCommit || "").slice(0, 7)),
      infoRow("Drove clean", x.UpdaterCurrentProven ? (proven ? "Yes" : "Not yet") : "–", null));
    if (x.UpdaterCurrentReleaseNotes) {
      cur.append(navRow("Release Notes", "", () => openSheet(h("div", {}, h("div", { class: "stitle" }, "Release Notes"), h("div", { class: "card" }, h("div", { class: "notes" }, htmlText(x.UpdaterCurrentReleaseNotes)))))));
    }
    const nc = newCommits(x);
    const notes = htmlText(x.UpdaterNewReleaseNotes);
    newWrap.replaceChildren();
    if (nc.length || (phase === "ready" && notes)) {
      newWrap.append(h("div", { class: "group-title" }, "What's New"));
      const c = h("div", { class: "card" }); nc.slice(0, 15).forEach((cm) => c.append(commitRow(cm, x)));
      if (!nc.length && notes) c.append(h("div", { class: "notes" }, notes));
      if (nc.length > 15) c.append(h("div", { class: "row" }, h("div", { class: "body desc" }, `and ${nc.length - 15} more`)));
      newWrap.append(c);
    }
    const rb = x.UpdaterRollbackDescription || "none"; const rbd = desc4(rb.split(" - ")[0]);
    more.replaceChildren(
      navRow("Versions", x.UpdaterTargetCommit ? `pinned ${x.UpdaterTargetCommit.slice(0, 7)}` : "latest", () => versionsSheet(x)),
      navRow("Branch", x.UpdaterTargetBranch || "–", () => branchSheet(x)));
    if (rb !== "none") {
      const blocked = rb.includes(" - not possible: ");
      more.append(navRow("Roll Back", blocked ? "not possible" : (rbd ? `${rbd.commit} · ${rbd.date}` : ""), () => {
        if (blocked) return toast(ICONS.warn, "Roll back not possible: " + rb.split(" - not possible: ")[1], true);
        if (!x.IsOffroad) return toast(ICONS.warn, "Park and turn the car off first", true);
        confirmSheet("Roll back?", `Your C4 restarts into the version it ran before the last update${rbd ? " (" + rbd.commit + ", " + rbd.date + ")" : ""}.`, "Roll Back", () => swAction({ action: "rollback" }));
      }, true));
    }
    msg.textContent = x.UpdaterCheckResult || "";
  }
  swListeners.add(render); render();
  let t = null; const loop = async () => { if (!v.isConnected) { swListeners.delete(render); return; } if (!document.hidden) await refreshSoftware(); t = setTimeout(loop, swPhase(sw) === "checking" || swPhase(sw) === "downloading" ? 1000 : 2500); };
  if (pushView(v, settingsFns, "#/p/software")) loop(); else swListeners.delete(render);
}


// ---------- cloud: Konik and comma connect ----------
let cloud = null; const cloudListeners = new Set();
async function refreshCloud() { try { cloud = await api("/api/cloud"); cloudListeners.forEach((f) => f()); } catch (e) {} }
const CLOUD_ICON = P('<path d="M17.5 19a4.5 4.5 0 1 0-1.4-8.8A6 6 0 0 0 4.3 12.6 3.5 3.5 0 0 0 6 19z"/>');
function fmtBytes(b) { return b > 1e9 ? `${(b / 1e9).toFixed(1)} GB` : `${Math.max(1, Math.round(b / 1e6))} MB`; }
function fmtWhen(t) { const d = new Date(t * 1000); const today = new Date(); const y = new Date(Date.now() - 864e5);
  const day = d.toDateString() === today.toDateString() ? "Today" : d.toDateString() === y.toDateString() ? "Yesterday" : d.toLocaleDateString(undefined, { month: "short", day: "numeric" });
  return `${day}, ${d.toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" })}`; }
function ageText(sec) { if (sec == null) return "never"; if (sec < 60) return "just now"; if (sec < 3600) return `${Math.round(sec / 60)} min ago`; if (sec < 172800) return `${Math.round(sec / 3600)} h ago`; return `${Math.round(sec / 86400)} d ago`; }
function cloudSummary(svc, c) {
  if (!c) return { on: false, text: "" };
  if (svc === "konik") {
    const k = c.konik;
    if (!k.enabled) return { on: false, text: "Backups off" };
    return { on: k.online, text: k.online ? (k.upload_status || "Connected") : (k.connection || "Offline") };
  }
  const m = c.comma; return { on: m.online, text: m.online ? "Connected" : `Offline · last seen ${ageText(m.ping_age)}` };
}
function driveProgress(svc, d) {
  const done = svc === "konik" ? d.konik_done : d.comma_qlog_done, total = svc === "konik" ? d.konik_total : d.segments;
  return { done, total, pct: total ? done / total : 0 };
}
function fmtRange(a, b) { const o = { hour: "numeric", minute: "2-digit" }; return `${new Date(a * 1000).toLocaleTimeString(undefined, o)} to ${new Date(b * 1000).toLocaleTimeString(undefined, o)}`; }
function dayLabel(t) { const d = new Date(t * 1000), now = new Date(), y = new Date(Date.now() - 864e5);
  const full = d.toLocaleDateString(undefined, { weekday: "long", month: "short", day: "numeric" });
  return d.toDateString() === now.toDateString() ? `Today – ${full}` : d.toDateString() === y.toDateString() ? `Yesterday – ${full}` : full; }
const PLAY = '<svg viewBox="0 0 24 24" fill="currentColor"><path d="M8 5.5v13a1 1 0 0 0 1.5.86l10.5-6.5a1 1 0 0 0 0-1.72L9.5 4.64A1 1 0 0 0 8 5.5z"/></svg>';
function cloudView(svc) {
  const name = svc === "konik" ? "Konik" : "comma connect";
  const v = makeView(name, "Settings"); v.append(h("h1", {}, name));
  const hero = h("div", { class: "hero" }); const pairWrap = h("div", {}); const loginWrap = h("div", {});
  const info = h("div", { class: "card" }); const statsWrap = h("div", {}); const vehWrap = h("div", {}); const drivesWrap = h("div", {}); const localWrap = h("div", {});
  v.append(hero, pairWrap, loginWrap);
  const ring = h("div", { class: "cring" }, h("span", { class: "wave" }), h("span", { class: "wave" }), h("span", { class: "core", html: CLOUD_ICON }));
  const htitle = h("div", { class: "htitle" }), hsub = h("div", { class: "hsub" }), hmeta = h("div", { class: "hmeta" });
  hero.append(ring, htitle, hsub, hmeta);
  let remote = null, statsMode = "all", lastSig = "", remoteSig = "", localSig = "";
  // each part of the page, each month and each day opens with its arrow: Konik keeps every drive
  const opened = new Set();
  const arrow = (key, title, sub, box, fill) => { // fill: makes what is inside, the first time it opens
    const desc = h("div", { class: "desc" }, sub), row = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, title), desc), h("span", { class: "chev", html: CHEV }));
    const el = h("div", { class: "fold" }, row); let filled = !fill;
    const show = () => { const on = opened.has(key); if (on && !filled) { filled = true; box.append(...fill()); } box.hidden = !on; el.classList.toggle("open", on); row.setAttribute("aria-expanded", String(on)); };
    row.addEventListener("click", () => { if (!opened.delete(key)) opened.add(key); show(); });
    show(); return { el, desc, show };
  };
  const section = (key, title, ...kids) => { const box = h("div", { style: "margin-top:8px" }, ...kids), a = arrow(key, title, "", box); return { el: h("div", { style: "margin-top:12px" }, h("div", { class: "card" }, a.el), box), desc: a.desc }; };
  const kDay = h("input", { type: "date", class: "dinp", "aria-label": "Go to a day" }), kNote = h("div", { class: "group-desc", hidden: true }), kList = h("div", {});
  const kDrives = h("div", {}, h("div", { class: "drange", style: "margin:0 0 8px" }, h("span", {}, "Go to day"), kDay), kNote, kList);
  const sec = { stats: section("stats", "Statistics", statsWrap), veh: section("veh", "Vehicle info", vehWrap), status: section("status", "Status", info), drives: section("drives", `Drives on ${svc === "konik" ? "Konik" : "comma"}`, drivesWrap), local: section("local", "On this C4", localWrap) };
  v.append(...Object.values(sec).map((x) => x.el)); sec.stats.el.hidden = true; // until there are numbers
  const dayOf = (d) => localDay(new Date(d.start * 1000));
  const group = (ds, n) => { const m = new Map(); for (const d of ds) { const k = dayOf(d).slice(0, n); if (!m.has(k)) m.set(k, []); m.get(k).push(d); } return [...m]; };
  const byMonth = (id, drives, rowOf, sub) => group(drives, 7).flatMap(([m, ds]) => { // months, their days, a day's drives: each made when its arrow opens it
    const box = h("div", { class: "card", style: "margin:0 0 8px 14px" });
    const a = arrow(id + "m:" + m, new Date(m + "-01T12:00:00").toLocaleDateString(undefined, { month: "long", year: "numeric" }), sub(ds), box, () => group(ds, 10).map(([k, dd]) => {
      const rows = h("div", { style: "border-top:.5px solid var(--sep)" }), b = arrow(id + "d:" + k, dayLabel(dd[0].start), sub(dd), rows, () => dd.map(rowOf));
      b.el.append(rows); b.el.dataset.day = k; return b.el;
    }));
    return [h("div", { class: "card", style: "margin-bottom:8px" }, a.el), box];
  });
  kDay.addEventListener("change", () => { const k = kDay.value; if (!k) { kNote.hidden = true; return; }
    const found = ((remote || {}).drives || []).some((d) => dayOf(d) === k);
    kNote.hidden = found; kNote.textContent = svc !== "konik" && kDay.min && k < kDay.min ? "Older than the drives listed here." : `No drives on ${new Date(k + "T12:00:00").toLocaleDateString(undefined, { weekday: "long", month: "short", day: "numeric", year: "numeric" })}.`;
    if (!found) return;
    for (const o of [...opened]) if (/^[md]:/.test(o)) opened.delete(o);
    opened.add("m:" + k.slice(0, 7)); opened.add("d:" + k); remoteSig = ""; renderRemote();
    const at = kList.querySelector(`[data-day="${k}"]`); if (at) { at.style.scrollMarginTop = "110px"; at.scrollIntoView(); } }); // clear of the top bar
  // engaged stretches per cloud drive, loaded as rows scroll into view, two at a time
  const tlCache = new Map(), tlQ = [], tlWait = new Map(); let tlBusy = 0;
  const drawInfo = (bar, info) => {
    const pl = info && info.places, place = bar._place;
    if (place && pl && (pl.start || pl.end)) { place.textContent = `${pl.start || "?"} to ${pl.end || "?"}`; place.hidden = false; }
    drawTl(bar, info && info.timeline);
  };
  const drawTl = (bar, tl) => { if (!tl || !tl.duration) { bar.remove(); return; }
    bar.replaceChildren(...tl.engaged.map(([a, b]) => h("i", { style: `left:${(a / tl.duration) * 100}%;width:${Math.max(0.6, ((b - a) / tl.duration) * 100)}%` }))); };
  const tlPump = () => { while (tlBusy < 2 && tlQ.length) { const [bar, name] = tlQ.shift(); if (!bar.isConnected) continue; tlBusy++;
    if (tlWait.has(name)) { tlWait.get(name).push(bar); tlBusy--; continue; }
    tlWait.set(name, [bar]);
    const done = (info) => { tlCache.set(name, info); (tlWait.get(name) || []).forEach((b) => drawInfo(b, info)); tlWait.delete(name); };
    api(`/api/timeline?svc=${svc}&route=${encodeURIComponent(name)}`).then(done).catch(() => done(null)).finally(() => { tlBusy--; tlPump(); }); } };
  const tlObs = "IntersectionObserver" in window ? new IntersectionObserver((ents) => ents.forEach((en) => { if (!en.isIntersecting) return; tlObs.unobserve(en.target); tlQ.push([en.target, en.target.dataset.route]); tlPump(); }), { rootMargin: "200px" }) : null;
  const infoRow = (t, val, mono) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t)), h("div", { class: "val" + (mono ? " mono" : ""), style: "max-width:62%;overflow:hidden;text-overflow:ellipsis" }, val || "–"));
  const loadRemote = async () => { try { remote = await api(`/api/drives?svc=${svc}${svc === "konik" ? "&all=1" : ""}`); } catch (e) { remote = { ok: false, error: netErr(e) ? "Couldn't reach your C4" : e.message, drives: [] }; } renderRemote(); };
  async function pairNow() {
    try { const r = await api("/api/cloud", { action: "pair", service: svc }); window.open(r.url, "_blank"); }
    catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); }
  }
  function renderPair(c) {
    const paired = c.paired ? c.paired[svc] : null;
    if (paired !== false) { pairWrap.replaceChildren(); return; }
    const site = svc === "konik" ? "stable.konik.ai" : "connect.comma.ai";
    const b = h("button", { class: "btn" }, `Pair Now`); b.addEventListener("click", pairNow);
    pairWrap.replaceChildren(h("div", { class: "group-title" }, "Not paired"), h("div", { class: "card" },
      h("div", { class: "notes" }, `Pair this C4 with your ${name} account to see drives and live status on ${site}.\n\n1. Sign in to ${site} on this phone.\n2. Tap Pair Now below. It opens ${site} with this C4's one-time pairing code (the same as the QR code on the C4).\n3. Confirm in ${site}. This page updates within a few minutes.`),
      h("div", { style: "padding:0 16px 16px" }, b)));
  }
  let loginMode = "";
  function renderLogin(c) {
    const has = !!(c.login && c.login[svc]), expired = has && remote && remote.ok === false && /login/.test(remote.error || "");
    const mode = has && !expired ? "none" : expired ? "expired" : "new";
    if (mode === loginMode) return; // keep the box (and whatever is being pasted into it)
    loginMode = mode;
    if (mode === "none") { loginWrap.replaceChildren(); return; }
    const site = svc === "konik" ? "stable.konik.ai" : "connect.comma.ai";
    const ta = h("textarea", { rows: 3, placeholder: `Paste your ${name} login`, autocapitalize: "off", autocorrect: "off", autocomplete: "off", spellcheck: "false", style: "width:100%;border:0;border-radius:10px;padding:10px;background:var(--card2);color:var(--text);font:16px ui-monospace,Menlo,monospace;-webkit-user-select:text;user-select:text;resize:none" });
    const save = h("button", { class: "btn" }, "Save Login");
    save.addEventListener("click", async () => { try { const r = await api("/api/cloud", { action: "token", service: svc, token: ta.value }); toast(ICONS.check, r.message); ta.value = ""; loginMode = ""; await refreshCloud(); loadRemote(); } catch (e) { toast(ICONS.warn, e.message, true); } });
    loginWrap.replaceChildren(h("div", { class: "group-title" }, remote && remote.ok === false && has ? `${name} login expired` : `All your ${name} drives`), h("div", { class: "card" },
      h("div", { class: "notes" }, `${name} lists your cloud drives only to your account. Paste your login once; it stays on the C4 and is never sent anywhere else.\n\n1. On a computer, open ${site} and sign in.\n2. Press F12 → Application → Local storage → https://${site}.\n3. Click the key ai.comma.api.authorization, copy its value, and paste it here.`),
      h("div", { style: "padding:0 16px 16px" }, ta, save)));
  }
  function renderRemote() {
    const c = cloud || {}; renderLogin(c);
    const sig = JSON.stringify([remote, statsMode, c.device, (c.konik || {}).dongle_id, (c.comma || {}).dongle_id, (c.drives || []).map((d) => [d.route, d.report && d.report.ring])]); if (sig === remoteSig) return; remoteSig = sig;
    if (!remote) { sec.drives.desc.textContent = "Loading…"; drivesWrap.replaceChildren(h("div", { class: "skeleton" }), h("div", { class: "skeleton" })); return; }
    // stats
    const st = remote.stats && (remote.stats[statsMode] || remote.stats[statsMode === "all" ? "all" : "week"]);
    if (st) {
      const seg = h("div", { class: "seg", style: "margin:0 0 8px;width:160px;margin-left:auto" });
      for (const [k, l] of [["all", "All"], ["week", "Weekly"]]) { const bt = h("button", { class: k === statsMode ? "sel" : "", style: k === statsMode ? "background:var(--card);border-radius:7px" : "" }, l); bt.addEventListener("click", () => { statsMode = k; renderRemote(); }); seg.append(bt); }
      const mins = st.minutes || 0;
      sec.stats.desc.textContent = `${statsMode === "all" ? "All time" : "This week"} · ${Math.round(st.distance || 0)} mi`;
      statsWrap.replaceChildren(seg, h("div", { class: "card" },
        infoRow("Distance", `${Math.round((st.distance || 0) * 10) / 10} mi`), infoRow("Time", `${Math.floor(mins / 60)} hr ${mins % 60} min`), infoRow("Drives", String(st.routes ?? "–"))));
    }
    sec.stats.el.hidden = !st;
    const latest = (remote.drives || [])[0];
    const did = svc === "konik" ? (c.konik || {}).dongle_id : (c.comma || {}).dongle_id;
    sec.veh.desc.textContent = (c.device || {}).car || (latest && latest.platform) || "";
    vehWrap.replaceChildren(h("div", { class: "card" },
      infoRow("Dongle ID", did, true), infoRow("Vehicle", (c.device || {}).car || (latest && latest.platform), true))); // branch and commit: Settings › Software
    if (!remote.ok) { sec.drives.desc.textContent = remote.error || "Couldn't load drives"; drivesWrap.replaceChildren(h("div", { class: "empty" }, remote.error || "Couldn't load drives")); return; }
    const locals = new Map((c.drives || []).map((d) => [d.route, d])); // drives still on the C4: their report has the ring
    if (tlObs) tlObs.disconnect(); // old rows are about to be replaced
    const driveRow = (d) => {
      const short = (d.fullname || "").split("|")[1] || d.fullname, loc = locals.get(short), onC4 = !!loc;
      const mins = Math.max(1, Math.round((d.end - d.start) / 60));
      const play = (loc && miniRing(loc)) || miniRing({ report: d }) || h("span", { style: "width:44px;height:44px;border-radius:50%;background:var(--accent);color:#fff;display:grid;place-items:center;flex:none" }, h("span", { html: PLAY, style: "width:20px;height:20px;display:flex;margin-left:3px" }));
      const thumb = d.thumb ? h("img", { src: d.thumb, loading: "lazy", alt: "", class: "dthumb", referrerpolicy: "no-referrer" }) : null;
      if (thumb) thumb.addEventListener("error", () => thumb.remove());
      const bar = h("div", { class: "ebar", "data-route": d.fullname, "aria-label": "Engaged parts of the drive" });
      const place = h("div", { class: "desc", style: "margin-top:2px;-webkit-line-clamp:1", hidden: true }); bar._place = place;
      if (tlCache.has(d.fullname)) drawInfo(bar, tlCache.get(d.fullname)); else if (tlObs) tlObs.observe(bar); else bar.remove();
      const r = h("button", { class: "row tap", style: "padding:14px 16px" }, thumb, h("div", { class: "body" }, h("div", { class: "title", style: "font-weight:600" }, fmtRange(d.start, d.end), onC4 ? h("span", { class: "tag green" }, "on C4") : null), place,
        h("div", { style: "display:flex;gap:22px;margin-top:8px" }, ...[["Distance", d.distance_mi != null ? `${(Math.round(d.distance_mi * 10) / 10)} mi` : "–"], ["Duration", `${mins} min`]].map(([k, x]) => h("div", {}, h("div", { class: "desc", style: "margin:0" }, k), h("div", { class: "mono", style: "color:var(--text);font-size:14px" }, x)))), bar), play);
      r.addEventListener("click", () => { const loc = onC4 && ((cloud || {}).drives || []).find((x) => x.route === short); driveView(loc || { svc, fullname: d.fullname, route: short, start: d.start, segments: d.segments || mins }); });
      return r;
    };
    sec.drives.desc.textContent = plural(remote.drives.length, "drive");
    if (!remote.drives.length) { drivesWrap.replaceChildren(h("div", { class: "empty" }, "No drives here yet.")); return; }
    kDay.min = dayOf(remote.drives[remote.drives.length - 1]); kDay.max = localDay(new Date());
    kList.replaceChildren(...byMonth("", remote.drives, driveRow, (ds) => plural(ds.length, "drive")));
    if (kDrives.parentNode !== drivesWrap) drivesWrap.replaceChildren(kDrives); // the day picker stays in place: the phone's calendar is open on it
  }
  const render = () => {
    const c = cloud; if (!c) { htitle.textContent = "Loading…"; return; }
    const sum = cloudSummary(svc, c); const x = svc === "konik" ? c.konik : c.comma;
    ring.classList.toggle("on", sum.on); ring.lastChild.style.background = sum.on ? "var(--green)" : "#8e8e93";
    htitle.textContent = sum.on ? "Online" : (svc === "konik" && !x.enabled ? "Backups Off" : "Offline");
    const paired = c.paired ? c.paired[svc] : null;
    hsub.textContent = [paired === true ? "Paired" : paired === false ? "Not paired" : "", svc === "comma" ? (x.prime_type > 0 ? "comma prime" : "No prime") : ""].filter(Boolean).join(" · ");
    hmeta.textContent = x.ping_age != null ? `Last heard ${ageText(x.ping_age)}` : "";
    renderPair(c); renderLogin(c);
    const sig = JSON.stringify([c, sum]); if (sig === lastSig) return; lastSig = sig;
    const rows = [];
    if (svc === "konik") {
      const tg = h("button", { class: "sw ctrl" + (x.enabled ? " on" : "") });
      tg.addEventListener("click", () => {
        const en = !x.enabled;
        confirmSheet(en ? "Turn on Konik backups?" : "Turn off Konik backups?", en ? "Konik online status and parked live view turn on, and drives back up on parked Wi-Fi. comma stays connected." : "Drives stop backing up to Konik.",
          en ? "Turn On" : "Turn Off", async () => { try { const r = await api("/api/cloud", { action: "konik_backups", enabled: en }); toast(ICONS.check, r.message); refreshCloud(); } catch (e) { toast(ICONS.warn, e.message, true); } });
      });
      rows.push(h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Konik Backups"), h("div", { class: "desc" }, "Back up drives on parked Wi-Fi")), tg));
      rows.push(infoRow("Upload status", x.upload_status));
      if (x.current && x.current.path) {
        const pct = Math.round((x.current.progress || 0) * 100);
        rows.push(h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Uploading now"), h("div", { class: "desc mono" }, x.current.path),
          h("div", { class: "minibar" }, h("i", { style: `width:${pct}%` }))), h("div", { class: "val" }, `${pct}%`)));
      }
    } else {
      rows.push(infoRow("Upload while driving", x.onroad_uploads ? "On" : "Off"));
      rows.push(infoRow("Upload status", x.upload_status));
    }
    if (c.login && c.login[svc]) { const lo = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--red)" }, `Remove ${name} login`)));
      lo.addEventListener("click", () => confirmSheet(`Remove ${name} login?`, "Cloud drives stop showing until you paste it again.", "Remove", async () => { await api("/api/cloud", { action: "token", service: svc, token: "" }).catch(() => {}); refreshCloud(); loadRemote(); }));
      rows.push(lo); }
    info.replaceChildren(...rows);
    // drives still on the C4, with upload progress
    const ds = c.drives || [];
    const localRow = (d) => {
      const p = driveProgress(svc, d), done = p.total && p.done >= p.total;
      const chip = d.recording ? h("span", { class: "chip part" }, "recording") : h("span", { class: "chip " + (done ? "done" : p.done ? "part" : "none") }, done ? "✓ uploaded" : `${Math.round(p.pct * 100)}%`);
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "font-size:16px" }, fmtWhen(d.start)),
        h("div", { class: "desc" }, `${d.segments} min · ${fmtBytes(d.bytes)}`), reportLine(d), h("div", { class: "minibar" + (done ? " done" : "") }, h("i", { style: `width:${Math.round(p.pct * 100)}%` }))), chip);
      r.addEventListener("click", () => openDrive(d));
      return r;
    };
    const upOf = (l) => l.filter((d) => { const p = driveProgress(svc, d); return p.total && p.done >= p.total; }).length, up = upOf(ds);
    const tapNote = h("div", { class: "group-desc" }, "Tap to play straight from the C4 (works on its hotspot without internet).");
    sec.status.desc.textContent = x.upload_status || (svc === "konik" && !x.enabled ? "Backups off" : "");
    sec.local.desc.textContent = ds.length ? `${up} of ${ds.length} uploaded` : "No drives";
    const ls = JSON.stringify(ds); if (ls !== localSig) { localSig = ls; // only when a drive changed: a redraw on every poll could swallow a tap
      localWrap.replaceChildren(...(ds.length ? byMonth("c4", ds, localRow, (l) => `${upOf(l)} of ${l.length} uploaded`) : [h("div", { class: "empty" }, "No drives on the C4.")]), tapNote); }
    renderRemote();
  };
  cloudListeners.add(render); render();
  const loop = async () => { if (!v.isConnected) { cloudListeners.delete(render); return; } if (!document.hidden) await refreshCloud(); setTimeout(loop, 3000); };
  if (pushView(v, [], `#/c/${svc}`)) { loop(); loadRemote(); } else cloudListeners.delete(render);
}

// ---------- network ----------
let net = null; const netListeners = new Set();
const phoneTZ = (() => { try { return Intl.DateTimeFormat().resolvedOptions().timeZone || ""; } catch (e) { return ""; } })();
// full: with the usage history (the Network page); the tabs' rows only need today's
async function refreshNet(full) {
  try {
    const q = [phoneTZ ? `tz=${encodeURIComponent(phoneTZ)}` : "", full ? "" : "usage=today"].filter(Boolean).join("&");
    const r = await api(`/api/network${q ? "?" + q : ""}`);
    if (!full && net && net.today === r.today) { r.usage = { ...net.usage, ...r.usage }; r.wifi_usage = { ...net.wifi_usage, ...r.wifi_usage }; } // keep the history already here
    net = r; netListeners.forEach((f) => f());
  } catch (e) {}
}
const WIFI_ICON = P('<path d="M5 12.5a10 10 0 0 1 14 0M8.5 16a5 5 0 0 1 7 0M2 9a15 15 0 0 1 20 0"/><circle cx="12" cy="19.5" r="1" fill="currentColor"/>');
const CELL_ICON = P('<path d="M4 20v-3M9 20v-7M14 20V9M19 20V4"/>');
function fmtB(b) { if (b == null || b < 0) return "–"; if (b < 1e6) return `${Math.round(b / 1e3)} KB`; if (b < 1e9) return `${(b / 1e6).toFixed(b < 1e7 ? 1 : 0)} MB`; return `${(b / 1e9).toFixed(2)} GB`; }
function barsEl(q) { const n = q == null ? 0 : Math.max(0, Math.min(4, Math.round(q / 25))); return h("span", { class: "bars" }, [5, 8, 11, 14].map((ht, i) => h("i", { class: i < n ? "on" : "", style: `height:${ht}px` }))); }
function usageSum(days, pred) { let t = [0, 0, 0, 0]; for (const [d, r] of Object.entries(days || {})) if (pred(d)) t = t.map((x, i) => x + (r[i] || 0)); return t; }
const localDay = (d) => `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, "0")}-${String(d.getDate()).padStart(2, "0")}`;
// usage buckets for a range: 7d / 30d daily, 12m monthly, custom daily up to 62 days else monthly
function usageBuckets(days, today, rg) {
  const day = (k) => new Date(k + "T12:00:00"), key = localDay;
  let a, b = day(today);
  if (rg.k === "custom" && rg.from && rg.to) { a = day(rg.from); b = day(rg.to); if (a > b) [a, b] = [b, a]; if (b > day(today)) b = day(today); if (a > b) a = b; }
  else if (rg.k === "12m") a = new Date(b.getFullYear(), b.getMonth() - 11, 1, 12);
  else a = new Date(b - ((rg.k === "30d" ? 30 : 7) - 1) * 864e5);
  const from = key(a), to = key(b), monthly = rg.k === "12m" || (b - a) / 864e5 > 62, list = [];
  if (monthly) for (let d = new Date(a.getFullYear(), a.getMonth(), 1, 12); d <= b; d = new Date(d.getFullYear(), d.getMonth() + 1, 1, 12)) {
    const m = key(d).slice(0, 7); list.push({ k: m, d, monthly: true, r: usageSum(days, (x) => x.startsWith(m) && x >= from && x <= to) }); }
  else for (let d = a; key(d) <= to; d = new Date(+d + 864e5)) { const k = key(d); list.push({ k, d, r: days[k] || [0, 0, 0, 0] }); }
  return { list, from, to, total: usageSum(days, (x) => x >= from && x <= to) };
}
function chartSvg(list, today, onPick) {
  const n = list.length, step = Math.ceil(n / 8);
  const max = Math.max(1, ...list.map((x) => x.r[0] + x.r[1]));
  const W = 320, H = 150, pad = 18, bw = (W - 8) / n;
  const ns = "http://www.w3.org/2000/svg", svg = document.createElementNS(ns, "svg");
  svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
  const mk = (tag, a) => { const e = document.createElementNS(ns, tag); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); return e; };
  list.forEach((x, i) => {
    const total = x.r[0] + x.r[1], hRx = (x.r[1] / max) * (H - pad - 6), hTx = (x.r[0] / max) * (H - pad - 6);
    const gx = 4 + i * bw + bw * 0.18, w = bw * 0.64, y0 = H - pad, cur = x.monthly ? x.k === today.slice(0, 7) : x.k === today;
    const g = mk("g", { style: "cursor:pointer" });
    g.append(mk("rect", { x: 4 + i * bw, y: 0, width: bw, height: H, fill: "transparent" }));
    if (total > 0) {
      g.append(mk("rect", { x: gx, y: y0 - hRx, width: w, height: Math.max(hRx, 0.5), rx: Math.min(2, w / 3), fill: "var(--accent)" }));
      g.append(mk("rect", { x: gx, y: y0 - hRx - hTx - (hTx > 0 ? 1.5 : 0), width: w, height: Math.max(hTx, hTx > 0 ? 1 : 0), rx: Math.min(2, w / 3), fill: "#bf5af2" }));
    } else g.append(mk("rect", { x: gx, y: y0 - 1.5, width: w, height: 1.5, rx: 1, fill: "var(--track)" }));
    // labels: weekday (7 bars), month letter (<=12 months), else every step-th bar (day of month / short month) + the current one
    const lab = x.monthly ? (n <= 12 ? x.d.toLocaleDateString(undefined, { month: "narrow" }) : (i % step === 0 || cur) && x.d.toLocaleDateString(undefined, { month: "short" }))
      : n <= 10 ? x.d.toLocaleDateString(undefined, { weekday: "narrow" }) : ((n - 1 - i) % step === 0) && String(x.d.getDate());
    if (lab) { const t = mk("text", { x: gx + w / 2, y: H - 4, "text-anchor": "middle", "font-size": 9, fill: cur ? "var(--text)" : "var(--sub)", "font-weight": cur ? 700 : 400 }); t.textContent = lab; g.append(t); }
    g.addEventListener("click", () => onPick(x));
    svg.append(g);
  });
  return { svg, list };
}
async function netAction(op, value) {
  try { const r = await api("/api/network", { op, value }); toast(ICONS.check, r.message); setTimeout(refreshNet, 1500); setTimeout(refreshNet, 4000); }
  catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4 (it may be restarting the hotspot)" : e.message, true); }
}
function passwordSheet(current, warn) {
  const inp = h("input", { type: "password", value: current, autocomplete: "off", autocapitalize: "off", spellcheck: "false", maxlength: 63,
    style: "width:100%;border:0;outline:0;border-radius:10px;padding:12px;background:var(--card);color:var(--text);font:16px ui-monospace,Menlo,monospace;-webkit-user-select:text;user-select:text" });
  const show = h("button", { style: "color:var(--accent);font-size:15px;margin:8px 4px" }, "Show");
  show.addEventListener("click", () => { inp.type = inp.type === "password" ? "text" : "password"; show.textContent = inp.type === "password" ? "Show" : "Hide"; });
  const save = h("button", { class: "btn" }, "Save Password");
  save.addEventListener("click", () => { const v = inp.value; if (v.length < 8 || v.length > 63) return toast(ICONS.warn, "Password must be 8-63 characters", true); if (v === current) return closeSheet(); closeSheet(); netAction("password", v); });
  openSheet(h("div", {}, h("div", { class: "stitle" }, "Hotspot Password"), h("div", { class: "sdesc" }, warn), inp, show, save));
}
// the networks around the C4; it only switches while parked. The result shows on the Network page's Choose Network row
function wifiSheet() {
  const list = h("div", { class: "card" }), again = h("button", { class: "btn" }, "Scan Again");
  let waiting = Date.now(); // until the C4 screen has taken the scan request
  const scan = async () => { waiting = Date.now(); render();
    try { await api("/api/network", { op: "scan" }); setTimeout(() => refreshNet(true), 1000); }
    catch (e) { waiting = 0; toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); render(); } };
  const join = (n, password) => confirmSheet(`Join ${n.ssid}?`, "The C4 leaves its current Wi-Fi and its hotspot may drop, so this app can lose it for a minute. It stays away if that network has no internet. If the join fails, the C4 goes back to its current Wi-Fi.",
    "Join", () => netAction("join", { ssid: n.ssid, password }));
  const pick = (n) => {
    if (n.saved || !n.secure) return join(n, "");
    const inp = h("input", { type: "password", "aria-label": "Wi-Fi password", autocomplete: "off", autocapitalize: "off", spellcheck: "false", maxlength: 63,
      style: "width:100%;border:0;outline:0;border-radius:10px;padding:12px;margin-bottom:12px;background:var(--card);color:var(--text);font:16px ui-monospace,Menlo,monospace;-webkit-user-select:text;user-select:text" });
    const go = h("button", { class: "btn" }, "Continue");
    go.addEventListener("click", () => inp.value.length < 8 ? toast(ICONS.warn, "Password must be 8-63 characters", true) : join(n, inp.value));
    openSheet(h("div", {}, h("div", { class: "stitle" }, n.ssid), h("div", { class: "sdesc" }, "Enter the password for this Wi-Fi."), inp, go));
  };
  let sig = "";
  const render = () => {
    const w = (net && net.tether && net.tether.wifi) || {}, busy = w.scanning || Date.now() - waiting < 5000;
    const s = JSON.stringify([w, busy]); if (s === sig) return; sig = s;
    again.disabled = busy; again.textContent = busy ? "Looking for networks…" : "Scan Again";
    const rows = (w.nets || []).map((n) => {
      const cur = n.ssid === w.current;
      const r = h("button", { class: "row tap" + (cur ? " sel" : "") }, h("div", { class: "body" }, h("div", { class: "title" }, n.ssid),
        h("div", { class: "desc" }, cur ? "Connected" : n.saved ? "Saved" : n.secure ? "Password needed" : "Open network")), barsEl(n.signal), h("span", { class: "check", html: ICONS.check }));
      r.addEventListener("click", () => { if (!cur) pick(n); });
      return r; });
    list.replaceChildren(...(rows.length ? rows : [h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "desc" }, busy ? "Looking for networks…" : w.scan_failed ? "The scan failed. Try again." : "No networks found")))]));
  };
  again.addEventListener("click", scan);
  const content = h("div", {}, h("div", { class: "stitle" }, "Choose Network"), h("div", { class: "sdesc" }, "Wi-Fi networks around your C4"), list, h("div", { style: "height:12px" }), again);
  openSheet(content);
  const tick = () => { if (!content.isConnected || !$("#sheet").classList.contains("show")) { netListeners.delete(render); return; } render(); setTimeout(tick, 1000); };
  netListeners.add(render); scan(); tick();
}
// connect a phone over Bluetooth, the same steps as on the C4 screen: code, then allow. Closing the sheet cancels it
const BT_CLOSED = { granted: "Phone connected", denied: "Phone not connected", no_answer: "Allow wasn't tapped in time", phone_left: "The phone disconnected", wrong_codes: "Too many wrong codes",
  limit: "8 phones are already added. Remove one first.", timeout: "The code expired", bluetooth_off: "Bluetooth was turned off", no_key: "The C4's device key is unavailable" };
let btSheet = 0; // a newer sheet replaced the code itself: the one before must not cancel it
async function connectPhoneSheet() {
  const me = ++btSheet, drop = () => { if (me === btSheet) api("/api/network", { op: "bt_cancel" }).catch(() => {}); };
  const body = h("div", { style: "text-align:center" }), t0 = Date.now(); let sig = "", seen = false, failed = false;
  const content = h("div", {}, h("div", { class: "stitle" }, "Connect Phone"), body);
  const send = (op, value) => api("/api/network", { op, value });
  const say = (title, sub, ...rest) => body.replaceChildren(h("div", { class: "sdesc" }, title), ...(sub ? [sub] : []), ...rest);
  const again = () => { const b = h("button", { class: "btn secondary" }, "Try Again"); b.addEventListener("click", connectPhoneSheet); return b; };
  const big = (t) => h("div", { style: "font:600 34px ui-monospace,Menlo,monospace;letter-spacing:2px;margin:14px 0" }, t);
  say("Starting Bluetooth…", h("div", { class: "spinner" })); openSheet(content);
  try { await send("bt_connect"); } catch (e) { say(netErr(e) ? "Couldn't reach your C4" : e.message, null, again()); return; }
  const open = () => content.isConnected && $("#sheet").classList.contains("show");
  const tick = async () => {
    if (!open()) { drop(); return; }
    await refreshNet(); if (!open()) { drop(); return; }
    const w = net && net.bluetooth.window;
    if (w && w.state === "closed") { say(BT_CLOSED[w.reason] || "Connecting stopped", null, ...(w.reason === "granted" ? [] : [again()])); return; }
    if (w && w.state === "open") seen = true;
    if (!seen && Date.now() - t0 > 45000) { drop(); say("Bluetooth did not start", null, again()); return; }
    if (seen && !w) { if (failed) { say("Connecting stopped", null, again()); return; } failed = true; } else failed = false;
    if (w && w.check) {
      if (sig !== w.check) { sig = w.check;
        const yes = h("button", { class: "btn" }, "Allow This Phone"), no = h("button", { class: "btn secondary", style: "margin-top:10px" }, "Don't Allow");
        for (const [b, op] of [[yes, "bt_allow"], [no, "bt_deny"]]) b.addEventListener("click", async () => { yes.disabled = no.disabled = true;
          try { await send(op, w.check); } catch (e) { yes.disabled = no.disabled = false; toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } });
        say("Does the phone show the same code?", big(w.check), yes, no); }
    } else if (w && w.state === "open" && !w.held) { sig = "";
      say("In the sunnylink app, connect to this C4 over Bluetooth and type this code:", big(`${w.code.slice(0, 4)} ${w.code.slice(4)}`), h("div", { class: "desc" }, `Expires in ${Math.floor(w.left / 60)}:${String(w.left % 60).padStart(2, "0")}`));
    } else if (w && w.held && sig !== "held") { sig = "held"; say("Connecting phone…", h("div", { class: "spinner" })); }
    setTimeout(tick, 1000);
  };
  tick();
}
function networkView() {
  const v = makeView("Network", "Settings"); v.append(h("h1", {}, "Network"));
  const hero = h("div", { class: "hero" }); v.append(hero);
  const usageWrap = h("div", {}); v.append(h("div", { class: "group-title" }, "Data Usage"), usageWrap);
  const cellCard = h("div", { class: "card" }); v.append(h("div", { class: "group-title" }, "Cellular"), cellCard);
  // Cellular Metered / Roaming switches from the schema
  const fns = [];
  for (const p of schema.panels) for (const sec of p.sections || []) if (sec.id === "network") { const b = sectionBlock({ ...sec, title: "Cellular Settings" }, [], p.label, false); v.append(b.el); fns.push(...b.fns); }
  const wifiCard = h("div", { class: "card" }); v.append(h("div", { class: "group-title" }, "Wi-Fi & Hotspot"), wifiCard);
  v.append(h("div", { class: "group-desc" }, "SIM counts everything over the C4's cellular link, including phones on its hotspot. Wi-Fi counts the C4's own Wi-Fi traffic (not while it is the hotspot), counted from this update on. Totals are kept on the C4."));
  const btCard = h("div", { class: "card" }); v.append(h("div", { class: "group-title" }, "Bluetooth"), btCard);
  v.append(h("div", { class: "group-desc" }, "For phones with the sunnylink app only, not for headphones or car audio."));
  let picked = null, lastSig = "";
  // usage range (7D / 30D / 12M / Custom): controls built once so the 3 s refresh never closes the date picker
  let rg = (() => { try { const r = JSON.parse(localStorage.getItem("c4usageRange")); const ok = (v) => /^\d{4}-\d{2}-\d{2}$/.test(v || ""); return r && ["7d", "30d", "12m"].includes(r.k) ? r : r && r.k === "custom" && ok(r.from) && ok(r.to) ? r : { k: "7d" }; } catch (e) { return { k: "7d" }; } })();
  const usageStats = h("div", {}), usageChart = h("div", {});
  // source (SIM / Wi-Fi / Both)
  let src = (() => { try { const v = localStorage.getItem("c4usageSrc"); return ["sim", "wifi", "both"].includes(v) ? v : "both"; } catch (e) { return "both"; } })();
  const srcBtns = {}, srcSeg = h("div", { class: "seg ctrl useg", style: "margin:0 0 10px" });
  for (const [k, lab] of [["sim", "SIM"], ["wifi", "Wi-Fi"], ["both", "Both"]]) {
    const bt = h("button", { class: src === k ? "sel" : "" }, lab); srcBtns[k] = bt; srcSeg.append(bt);
    bt.addEventListener("click", () => { src = k; picked = null; lastSig = ""; try { localStorage.setItem("c4usageSrc", k); } catch (e) {}
      for (const [kk, b] of Object.entries(srcBtns)) b.className = kk === k ? "sel" : ""; render(); });
  }
  const segBtns = {}, rangeSeg = h("div", { class: "seg ctrl useg", style: "margin:0 0 10px" });
  const dFrom = h("input", { type: "date", class: "dinp" }), dTo = h("input", { type: "date", class: "dinp" });
  const customRow = h("div", { class: "drange" }, dFrom, h("span", {}, "to"), dTo);
  const setRange = (r) => { rg = r; picked = null; lastSig = ""; try { localStorage.setItem("c4usageRange", JSON.stringify(rg)); } catch (e) {} paintSeg(); render(); };
  const paintSeg = () => { for (const [k, bt] of Object.entries(segBtns)) { bt.className = rg.k === k ? "sel" : ""; }
    customRow.style.display = rg.k === "custom" ? "" : "none"; };
  for (const [k, lab] of [["7d", "7D"], ["30d", "30D"], ["12m", "12M"], ["custom", "Custom"]]) {
    const bt = h("button", {}, lab); segBtns[k] = bt; rangeSeg.append(bt);
    bt.addEventListener("click", () => { if (k !== "custom") return setRange({ k });
      const today = net ? net.today : localDay(new Date());
      const from = rg.from || localDay(new Date(new Date(today + "T12:00:00") - 29 * 864e5));
      dFrom.value = from; dTo.value = rg.to || today; setRange({ k: "custom", from: dFrom.value, to: dTo.value }); });
  }
  const onDate = () => { if (dFrom.value && dTo.value) setRange({ k: "custom", from: dFrom.value, to: dTo.value }); };
  dFrom.addEventListener("change", onDate); dTo.addEventListener("change", onDate);
  if (rg.k === "custom") { dFrom.value = rg.from || ""; dTo.value = rg.to || ""; }
  usageWrap.append(srcSeg, usageStats, h("div", { class: "chart" }, rangeSeg, customRow, usageChart)); paintSeg();
  const row = (t, val, extra) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t)), extra || null, h("div", { class: "val" }, val ?? "–"));
  const render = () => {
    const x = net; if (!x) { hero.replaceChildren(h("div", { class: "spinner" })); return; }
    const sig = JSON.stringify([x, picked && picked.k, rg, src]); if (sig === lastSig) return; lastSig = sig;
    const c = x.cell || {};
    const kind = x.wifi.connected ? "wifi" : c.connected ? "cell" : "none";
    const ring = h("div", { class: "cring" + (kind !== "none" ? " on" : "") }, h("span", { class: "wave" }), h("span", { class: "wave" }),
      h("span", { class: "core", style: `background:${kind === "wifi" ? "var(--accent)" : kind === "cell" ? "var(--green)" : "#8e8e93"}`, html: kind === "wifi" ? WIFI_ICON : CELL_ICON }));
    hero.replaceChildren(ring, h("div", { class: "htitle" }, kind === "wifi" ? x.wifi.ssid : kind === "cell" ? `${c.operator || "Cellular"}` : "No Connection"),
      h("div", { class: "hsub" }, kind === "wifi" ? "Wi-Fi" + (c.connected ? ` · cellular standby (${c.operator || "SIM"})` : "") : kind === "cell" ? `${(c.network_type || "").toUpperCase()} · ${c.band || ""}` : ""),
      h("div", { class: "hmeta" }, x.hotspot.on ? `Hotspot on · ${x.hotspot.clients} device${x.hotspot.clients === 1 ? "" : "s"} connected` : ""));
    // usage
    const sim = x.usage || {}, wifi = x.wifi_usage || {}, month = x.today.slice(0, 7);
    let days = src === "sim" ? sim : src === "wifi" ? wifi : {};
    if (src === "both") for (const m of [sim, wifi]) for (const [d, r] of Object.entries(m)) days[d] = (days[d] || [0, 0, 0, 0]).map((v, i) => v + (r[i] || 0));
    const td = usageSum(days, (d) => d === x.today), mo = usageSum(days, (d) => d.startsWith(month));
    const stat = (k, t) => h("div", { class: "stat" }, h("div", { class: "k" }, k), h("div", { class: "v" }, fmtB(t[0] + t[1])),
      h("div", { class: "d" }, h("b", { class: "dn" }, "↓ "), fmtB(t[1]), "  ", h("b", { class: "up" }, "↑ "), fmtB(t[0])),
      h("div", { class: "d" }, `Driving ${fmtB(t[2] + t[3])}`));
    usageStats.replaceChildren(h("div", { class: "bigstats" }, stat("Today", td), stat(new Date(x.today + "T12:00:00").toLocaleDateString(undefined, { month: "long" }), mo)));
    dFrom.max = dTo.max = x.today; const first = Object.keys(days).sort()[0]; if (first) dFrom.min = dTo.min = first;
    const bk = usageBuckets(days, x.today, rg);
    const fmtD = (k) => new Date(k + "T12:00:00").toLocaleDateString(undefined, { month: "short", day: "numeric" });
    const name = (y) => y.monthly ? y.d.toLocaleDateString(undefined, { month: "long", year: "numeric" }) : y.k === x.today ? "Today" : y.d.toLocaleDateString(undefined, { weekday: "short", month: "short", day: "numeric" });
    const line = (t, r) => `${t}: ${fmtB(r[0] + r[1])}  ·  ↓ ${fmtB(r[1])}  ↑ ${fmtB(r[0])}`;
    const rname = { "7d": "Last 7 days", "30d": "Last 30 days", "12m": "Last 12 months" }[rg.k] || `${fmtD(bk.from)} – ${fmtD(bk.to)}`;
    const cap = h("div", { class: "cap" }), tot = h("div", { class: "cap", style: "margin-top:2px" });
    const ch = chartSvg(bk.list, x.today, (y) => { picked = picked && picked.k === y.k ? null : y; lastSig = ""; render(); });
    const sel = picked && ch.list.find((y) => y.k === picked.k);
    cap.textContent = sel ? line(name(sel), sel.r) : line(rname, bk.total);
    tot.textContent = sel ? `Driving ${fmtB(sel.r[2] + sel.r[3])}` : `Driving ${fmtB(bk.total[2] + bk.total[3])}${Object.keys(days).length ? `  ·  counted since ${fmtD(Object.keys(days).sort()[0])}` : ""}`;
    usageChart.replaceChildren(ch.svg, cap, tot, h("div", { class: "legend" }, h("span", {}, h("i", { style: "background:var(--accent)" }), "Download"), h("span", {}, h("i", { style: "background:#bf5af2" }), "Upload")));
    // cellular
    const temp = Array.isArray(c.temperatures) && c.temperatures.length ? `${Math.round(Math.max(...c.temperatures))} °C` : "–";
    cellCard.replaceChildren(
      row("Status", c.connected ? "Connected" : (c.state ? c.state.toLowerCase() : "No SIM / modem")),
      row("Carrier", c.operator || "–"),
      row("Network", c.network_type ? `${c.network_type.toUpperCase()}${c.band ? " · " + c.band.replace(/^LTE /, "") : ""}` : "–"),
      row("Signal", c.signal_quality != null ? `${c.signal_quality}%` : "–", c.signal_quality != null ? barsEl(c.signal_quality) : null),
      row("Registration", c.registration ? (c.registration === "home" ? "Home" : c.registration[0].toUpperCase() + c.registration.slice(1)) : "–"),
      row("Since connect", x.cell_bytes[0] >= 0 ? `↓ ${fmtB(x.cell_bytes[1])}  ↑ ${fmtB(x.cell_bytes[0])}` : "–"),
      row("Modem temperature", temp));
    const t = x.tether;
    const kids = [row("Wi-Fi", x.wifi.connected ? x.wifi.ssid : "Not connected"),
      row("Wi-Fi data since boot", x.wifi.rx >= 0 ? `↓ ${fmtB(x.wifi.rx)}  ↑ ${fmtB(x.wifi.tx)}` : "–")];
    if (t && t.wifi) {
      const j = t.wifi.join, can = x.offroad && !t.on_station && !(j && j.state === "joining");
      const b = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, "Choose Network"),
        h("div", { class: "desc" }, !x.offroad ? "Only while parked" : t.on_station ? "Turn off the hotspot first: it is using the C4's Wi-Fi" : !j || (j.state === "joined" && t.wifi.current !== j.ssid) ? "Join another Wi-Fi"
          : j.state === "joining" ? `Joining ${j.ssid}…` : j.state === "joined" ? `Joined ${j.ssid}` : `Couldn't join ${j.ssid}. ${t.wifi.current ? `On ${t.wifi.current}` : "Not on Wi-Fi now"}. If its password changed, forget it on the C4 screen first.`)),
        h("span", { class: "chev", html: CHEV }));
      b.disabled = !can; b.addEventListener("click", wifiSheet);
      kids.splice(1, 0, b);
    }
    if (t) {
      const drop = "If this phone is connected through the C4's hotspot, it disconnects for a moment.";
      const sw = h("button", { class: "sw ctrl" + (t.active ? " on" : "") });
      sw.addEventListener("click", () => { const on = !t.active;
        const go = () => netAction("tethering", on);
        on ? go() : confirmSheet("Turn off the hotspot?", "Phones and devices on the C4's hotspot lose their connection.", "Turn Off", go); });
      kids.push(h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Hotspot"), h("div", { class: "desc" }, t.active ? `${t.ssid} · ${x.hotspot.clients} connected` : "Share the C4's internet over Wi-Fi")), sw));
      const asw = h("button", { class: "sw ctrl" + (x.hotspot.auto ? " on" : ""), role: "switch", "aria-label": "Auto hotspot", "aria-checked": !!x.hotspot.auto });
      asw.addEventListener("click", () => netAction("auto", !x.hotspot.auto));
      kids.push(h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Auto hotspot"), h("div", { class: "desc" }, "On while driving or when the Jetson is woken, off 10 min after. Switching the hotspot by hand wins until the next drive.")), asw));
      const seg = h("div", { class: "seg ctrl", style: "margin-top:10px" });
      for (const [val, lab] of [["bg", "2.4 GHz"], ["a", "5 GHz"]]) { const bt = h("button", { class: t.band === val ? "sel" : "", style: t.band === val ? "background:var(--card);border-radius:7px" : "" }, lab);
        bt.addEventListener("click", () => { if (t.band !== val) confirmSheet(`Move the hotspot to ${lab}?`, `${drop} Some older devices can't see 5 GHz.`, "Change Band", () => netAction("band", val)); }); seg.append(bt); }
      kids.push(h("div", { class: "row vertical" }, h("div", { class: "body" }, h("div", { class: "title" }, "Hotspot band")), seg));
      const pw = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, "Hotspot password")), h("div", { class: "val mono" }, "••••••••"), h("span", { class: "chev", html: CHEV }));
      pw.addEventListener("click", () => passwordSheet(t.password || "", drop));
      kids.push(pw);
      if (x.wifi.connected) {
        const ms = h("div", { class: "seg ctrl", style: "margin-top:10px" });
        for (const [val, lab] of [[0, "Default"], [1, "Metered"], [2, "Unmetered"]]) { const bt = h("button", { class: t.metered === val ? "sel" : "", style: t.metered === val ? "background:var(--card);border-radius:7px" : "" }, lab);
          bt.addEventListener("click", () => { if (t.metered !== val) netAction("metered", val); }); ms.append(bt); }
        kids.push(h("div", { class: "row vertical" }, h("div", { class: "body" }, h("div", { class: "title" }, `Usage on ${x.wifi.ssid}`), h("div", { class: "desc" }, "Metered Wi-Fi skips big uploads, like cellular")), ms));
      }
    } else kids.push(row("Hotspot", x.hotspot.on ? `On · ${x.hotspot.clients} connected` : "Off"));
    const bt = x.bluetooth, live = bt.phones.filter((p) => p.connected);
    const bsw = h("button", { class: "sw ctrl" + (bt.on ? " on" : ""), role: "switch", "aria-label": "Bluetooth", "aria-checked": bt.on });
    bsw.addEventListener("click", () => netAction("bluetooth", !bt.on));
    const bkids = [h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Bluetooth"),
      h("div", { class: "desc" }, !bt.on ? "Off" : live.length ? `Connected: ${live.map((p) => p.name).join(", ")}` : bt.phones.length ? "On, no phone connected" : "On, no phones added")), bsw)];
    for (const p of bt.phones) {
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, p.name),
        h("div", { class: "desc", style: p.connected ? "color:var(--green)" : null }, p.connected ? "Connected" : p.last_seen ? `Not connected · last seen ${ago(new Date(p.last_seen * 1000).toISOString())}` : "Not connected")), h("span", { class: "chev", html: CHEV }));
      r.addEventListener("click", () => confirmSheet(`Remove ${p.name}?`, "This phone can't connect to the C4 over Bluetooth until you add it again.", "Remove", () => netAction("bt_remove", p.id)));
      bkids.push(r);
    }
    const add = h("button", { class: "row tap", disabled: !bt.on }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "Connect Phone")));
    add.addEventListener("click", connectPhoneSheet); bkids.push(add);
    btCard.replaceChildren(...bkids);
    wifiCard.replaceChildren(...kids);
  };
  netListeners.add(render); render();
  const loop = async () => { if (!v.isConnected) { netListeners.delete(render); return; } if (!document.hidden) await refreshNet(true); setTimeout(loop, 3000); };
  if (pushView(v, fns, "#/n/net")) loop(); else netListeners.delete(render);
}




// ---------- device health (header pill + sheet) ----------
const DI = {
  temp: P('<path d="M14 14.8V5a2 2 0 0 0-4 0v9.8a4 4 0 1 0 4 0z"/>'),
  volt: P('<path d="M13 2 4 14h7l-1 8 9-12h-7z"/>'),
  cpu: P('<rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4"/>'),
  gpu: P('<rect x="2" y="7" width="20" height="10" rx="2"/><circle cx="8" cy="12" r="2"/><path d="M14 10h4M14 14h4"/>'),
  mem: P('<rect x="3" y="7" width="18" height="10" rx="1.5"/><path d="M7 7v10M11 7v10M15 7v10M3 20h18"/>'),
  disk: P('<ellipse cx="12" cy="6" rx="8" ry="3"/><path d="M4 6v12c0 1.7 3.6 3 8 3s8-1.3 8-3V6M4 12c0 1.7 3.6 3 8 3s8-1.3 8-3"/>'),
  fan: P('<circle cx="12" cy="12" r="2"/><path d="M12 10c0-4 1-7 4-7s2 5-2 7M14 12c4 0 7 1 7 4s-5 2-7-2M12 14c0 4-1 7-4 7s-2-5 2-7M10 12c-4 0-7-1-7-4s5-2 7 2"/>'),
  power: P('<path d="M12 2v10M18.4 6.6a9 9 0 1 1-12.8 0"/>'),
  key: P('<circle cx="7.5" cy="15.5" r="4.5"/><path d="m10.7 12.3 9.8-9.8M17 6l3 3M14 9l2 2"/>'),
};
const lvl = (v, warn, bad) => (v == null ? "var(--sub)" : v >= bad ? "var(--red)" : v >= warn ? "var(--orange)" : "var(--green)");
// under 7 V = powered over USB (bench), not the car battery: no low-battery color
const voltColor = (v) => (v == null || v < 7 ? "var(--sub)" : v < 11.8 ? "var(--red)" : v < 12.2 ? "var(--orange)" : "var(--green)");
function devicePill() {
  const t = h("span", {}), vv = h("span", {});
  const el = h("button", { class: "dpill", "aria-label": "Device status" }, t, vv);
  el.addEventListener("click", () => showTab("health"));
  const upd = tick(() => {
    const d = state.device;
    t.replaceChildren(h("span", { html: DI.temp, style: `color:${lvl(d && d.temp, 70, 85)};display:flex` }), d ? `${d.temp}°` : "–");
    vv.replaceChildren(h("span", { html: DI.volt, style: `color:${voltColor(d && d.voltage)};display:flex` }), d && d.voltage != null ? `${d.voltage.toFixed(1)} V` : "–");
  });
  return { el, upd };
}

// ---------- diagnostics ----------
function logsView() {
  const v = makeView("Diagnostics", "Settings"); v.append(h("h1", {}, "Diagnostics"));
  const procWrap = h("div", {}), errWrap = h("div", {});
  v.append(procWrap, errWrap);
  let lg = null, sig = "";
  const load = async () => { try { lg = await api("/api/logs"); } catch (e) { if (!lg) lg = { error: netErr(e) ? "Couldn't reach your C4" : e.message }; } render(); };
  const line = (t, d, val, color) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title", style: color ? `color:${color}` : "" }, t), d ? h("div", { class: "desc" }, d) : null), val != null ? h("div", { class: "val" }, val) : null);
  function errSheet(e) {
    openSheet(h("div", {}, h("div", { class: "stitle" }, e.module || "Error"), h("div", { class: "sdesc" }, `${e.level || "ERROR"} · ${e.t ? ageText(Date.now() / 1000 - e.t) : "time unknown"}${e.count > 1 ? ` · ${e.count}× in a row` : ""}`),
      h("pre", { class: "logpre" }, [e.msg, e.exc].filter(Boolean).join("\n\n"))));
  }
  function render() {
    const s2 = JSON.stringify(lg); if (s2 === sig) return; sig = s2;
    if (lg.error) { procWrap.replaceChildren(h("div", { class: "empty" }, lg.error)); errWrap.replaceChildren(); return; }
    const running = lg.procs.filter((p) => p.running).length;
    const rows = !lg.procs_live ? [line("Process list unavailable", "openpilot's manager isn't reporting")]
      : lg.down.length ? lg.down.map((p) => line(p.name, "Should be running but stopped", `exit ${p.exit}`, "var(--red)"))
      : [line("Everything is running", lg.offroad ? "Parked: driving processes start with the car" : "", `${running} running`, "var(--green)")];
    procWrap.replaceChildren(h("div", { class: "group-title" }, lg.down.length ? `Stopped processes · ${lg.down.length}` : "Processes"), h("div", { class: "card" }, ...rows));
    const errs = lg.errors.map((e) => {
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, e.module || "openpilot", e.count > 1 ? h("span", { class: "tag" }, `${e.count}×`) : null),
        h("div", { class: "desc", style: "-webkit-line-clamp:2" }, e.msg || (e.exc || "").split("\n").pop())), h("div", { class: "val", style: "font-size:13px" }, e.t ? ageText(Date.now() / 1000 - e.t) : ""));
      r.addEventListener("click", () => errSheet(e)); return r;
    });
    errWrap.replaceChildren(h("div", { class: "group-title" }, "Recent errors"), errs.length ? h("div", { class: "card" }, ...errs) : h("div", { class: "empty" }, "No errors in the recent logs."));
  }
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, 5000); };
  if (pushView(v, [], "#/d/logs")) loop();
}

// ---------- Jetlink: the Jetson's own page, served by the C4 under /jetlink/ ----------
const JET_ICON = P('<rect x="5" y="5" width="14" height="14" rx="2"/><rect x="9" y="9" width="6" height="6"/><path d="M9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>');
let jet = null; const jetListeners = new Set(); let jetBusy = false, jetT = 0;
async function loadJet(force, page) {
  if (jetBusy || (!force && Date.now() - jetT < 12000)) return; jetBusy = true;
  try { jet = await api(page ? "/api/jetlink?page=1" : "/api/jetlink"); } catch (e) { jet = { error: netErr(e) ? "Couldn't reach your C4" : e.message }; }
  jetBusy = false; jetT = Date.now(); jetListeners.forEach((f) => f());
}
setInterval(() => { if (!document.hidden && curTab === "c4") loadJet(); }, 15000);
const JET_LINK = { usb3: "USB 3", usb2: "USB 2", usb1: "USB 1", usb: "USB", tcp: "network" };
function jetSummary(x) {
  if (!x) return { on: false, text: "Looking for the Jetson…" };
  if (x.error && !x.found) return { on: false, text: x.error };
  if (!x.found) return { on: false, text: "Jetson not found on the C4's hotspot" };
  if (x.error) return { on: false, text: x.error };
  if (x.auth === "required" && !x.signed_in) return { on: false, text: "Found · sign in once" };
  const l = x.link || {}, s = x.stats;
  return { on: true, text: [l.state === "connected" ? `comma on ${JET_LINK[l.medium] || l.medium}` : "comma not linked",
    s && s.ms != null ? `${s.ms.toFixed(1)} ms` : (x.engine || {}).model || "", x.system && x.system.version ? `v${String(x.system.version).replace(/^v/, "")}` : ""].filter(Boolean).join(" · ") };
}
// ---------- card maps: the nav SD card's roads per US state, downloaded from the owner's server (card_download.py) ----------
const CARD_ICON = P('<path d="M3 6l6-2 6 2 6-2v14l-6 2-6-2-6 2z"/><path d="M9 4v14M15 6v14"/>');
const US_STATES = { AL: "Alabama", AK: "Alaska", AZ: "Arizona", AR: "Arkansas", CA: "California", CO: "Colorado", CT: "Connecticut", DE: "Delaware", DC: "Washington DC", FL: "Florida", GA: "Georgia", HI: "Hawaii", ID: "Idaho", IL: "Illinois", IN: "Indiana", IA: "Iowa", KS: "Kansas", KY: "Kentucky", LA: "Louisiana", ME: "Maine", MD: "Maryland", MA: "Massachusetts", MI: "Michigan", MN: "Minnesota", MS: "Mississippi", MO: "Missouri", MT: "Montana", NE: "Nebraska", NV: "Nevada", NH: "New Hampshire", NJ: "New Jersey", NM: "New Mexico", NY: "New York", NC: "North Carolina", ND: "North Dakota", OH: "Ohio", OK: "Oklahoma", OR: "Oregon", PA: "Pennsylvania", RI: "Rhode Island", SC: "South Carolina", SD: "South Dakota", TN: "Tennessee", TX: "Texas", UT: "Utah", VT: "Vermont", VA: "Virginia", WA: "Washington", WV: "West Virginia", WI: "Wisconsin", WY: "Wyoming", PR: "Puerto Rico" };
const TRASH_ICON = P('<path d="M4 7h16M10 11v6M14 11v6M6 7l1 13h10l1-13M9 7V4h6v3"/>');
const CARD_LEGACY_STATES = ["IL", "WI"]; // the hand-copied card_wi_il.sqlite covers these until their own files arrive
function cardStates(c) { // what the C4 has: its own state files, plus the hand-copied WI + IL file while it is still there
  const inst = Object.keys(c.installed || {});
  return [...new Set([...inst, ...(c.legacy ? CARD_LEGACY_STATES : [])])];
}
function cardDown(c) { return !!c.server && (c.status_age == null || c.status_age > 120); } // it writes status.json at least every 60 s
function cardSummary(c) {
  const dl = c.status && c.status.downloading, have = cardStates(c);
  const bytes = Object.values(c.installed || {}).reduce((a, x) => a + x.size, 0) + (c.legacy || 0);
  if (dl) return { on: true, text: `Downloading ${US_STATES[dl.state] || dl.state} · ${Math.round(100 * dl.done / Math.max(1, dl.total))}%` };
  if (have.length) return { on: true, text: `${have.length} state${have.length === 1 ? "" : "s"} on your C4`, size: fmtB(bytes) };
  return { on: false, text: c.server ? "No state maps yet" : "Not set up" };
}
function cardMapsView() {
  const v = makeView("Card Maps", "Settings"); v.append(h("h1", {}, "Card Maps"));
  const hero = h("div", { class: "hero" }), body = h("div", {}); v.append(hero, body);
  let c = null, sig = "";
  const load = async () => { try { c = await api("/api/cardmaps"); render(); } catch (e) { if (!c) hero.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  const act = async (b) => { try { const r = await api("/api/cardmaps", b); toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } sig = ""; load(); };
  const name = (cd) => US_STATES[cd] || cd;
  function serverForm() {
    const inp = (ph, type) => h("input", { placeholder: ph, type: type || "text", autocapitalize: "off", autocorrect: "off", spellcheck: "false",
      style: "width:100%;border:0;border-radius:10px;padding:10px;margin-top:8px;background:var(--card);color:var(--text);font-size:16px" });
    const url = inp("https://…/cardmap/"), user = inp("User name"), pw = inp("Password", "password");
    const save = h("button", { class: "btn", style: "margin-top:10px" }, "Save Server"); save.addEventListener("click", () => { act({ action: "server", url: url.value, user: user.value, password: pw.value }); closeSheet(); });
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Map Server"), h("div", { class: "sdesc", style: "text-align:left" },
      "Where the C4 downloads the state maps from: your own server, signed in. The card data is for your car only, so keep this private."), url, user, pw, save));
  }
  function addSheet() { // every state, always (the C4 need not have reached the server yet); several at once
    const st = c.status || {}, avail = st.available || {}, have = new Set(cardStates(c)), coming = new Set([...(c.chosen || []), ...(st.wanted || [])]);
    const pick = new Set();
    const go = h("button", { class: "btn", style: "margin-top:12px;position:sticky;bottom:calc(12px + env(safe-area-inset-bottom));box-shadow:0 4px 18px rgba(0,0,0,.35)", disabled: true }, "Download");
    const upd = () => {
      const size = [...pick].reduce((a, cd) => a + ((avail[cd] || {}).size || 0), 0);
      go.disabled = !pick.size;
      go.textContent = pick.size ? `Download ${pick.size} state${pick.size === 1 ? "" : "s"}${size ? " · " + fmtB(size) : ""}` : "Download";
    };
    const rows = Object.keys(US_STATES).sort((a, b) => name(a).localeCompare(name(b))).map((cd) => {
      const on = have.has(cd), q = !on && coming.has(cd), size = (avail[cd] || {}).size;
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, name(cd),
        on ? h("span", { class: "tag green" }, "on C4") : q ? h("span", { class: "tag" }, "queued") : null)),
        h("div", { class: "val" }, size ? fmtB(size) : ""), h("span", { class: "check", html: ICONS.check }));
      r.disabled = on || q;
      r.addEventListener("click", () => { pick.has(cd) ? pick.delete(cd) : pick.add(cd); r.classList.toggle("sel", pick.has(cd)); upd(); });
      return { r, cd };
    });
    const find = h("input", { placeholder: "Search states", type: "search", autocapitalize: "off", autocorrect: "off", spellcheck: "false",
      style: "width:100%;border:0;border-radius:10px;padding:10px;margin:4px 0 10px;background:var(--card);color:var(--text);font-size:16px" });
    find.addEventListener("input", () => { const q = find.value.trim().toLowerCase(); rows.forEach(({ r, cd }) => { r.style.display = !q || name(cd).toLowerCase().includes(q) || cd.toLowerCase() === q ? "" : "none"; }); });
    go.addEventListener("click", () => { act({ action: "add", states: [...pick] }); closeSheet(); });
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Add States"), h("div", { class: "sdesc" }, "Downloads start right away, on Wi-Fi or cellular."),
      find, h("div", { class: "card" }, rows.map((x) => x.r)), go)); // the button stays at the bottom of the sheet while the list scrolls
  }
  function render() {
    const s2 = JSON.stringify(c); if (s2 === sig) return; sig = s2;
    const st = c.status || {}, inst = c.installed || {}, avail = st.available || {}, chosen = new Set(c.chosen || []), want = new Set(st.wanted || []);
    const sm = cardSummary(c), dl = st.downloading, down = cardDown(c);
    const kids = [h("div", { class: "appicon", style: "background:linear-gradient(135deg,#ff9500,#ff375f)", html: CARD_ICON }),
      h("div", { class: "htitle" }, sm.text), h("div", { class: "hsub" }, [sm.size, st.data_version ? `Map data ${st.data_version}` : ""].filter(Boolean).join(" · ") || "Roads, speed limits and stop signs from the car's nav card")];
    if (dl) kids.push(h("div", { class: "progress" }, h("i", { style: `width:${Math.round(100 * dl.done / Math.max(1, dl.total))}%;animation:none;transform:none` })));
    if (!c.server) kids.push(h("div", { class: "hmeta" }, "Set the map server below to start."));
    else if (down) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, "The C4's map downloader isn't running. Restart the C4; if it stays, an update is needed."));
    else if (st.error) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, `Last check: ${st.error}`));
    else if (c.check_pending) kids.push(h("div", { class: "hmeta" }, "Checking the server…"));
    else if (st.checked) kids.push(h("div", { class: "hmeta" }, `Checked ${ageText(Date.now() / 1000 - st.checked)}`));
    hero.replaceChildren(...kids);
    // on your C4: state files, the hand-copied WI + IL file, and what is downloading or queued
    const rows = [];
    const mine = Object.keys(inst), queued = [...new Set([...chosen, ...want])].filter((cd) => !(cd in inst) && !(dl && dl.state === cd));
    const legacyLeft = c.legacy ? CARD_LEGACY_STATES.filter((cd) => !(cd in inst)) : [];
    const legacyNote = c.legacy ? `Copied by hand (Wisconsin + Illinois file, ${fmtB(c.legacy)})` : "";
    const row = (cd, tag, size, del, desc) => { // del: a red trash button (a removed state stays removed until added again)
      const r = h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, name(cd), tag), desc ? h("div", { class: "desc" }, desc) : null),
        h("div", { class: "val" }, size ? fmtB(size) : ""));
      if (del) {
        const b = h("button", { "aria-label": `Remove ${name(cd)}`, html: TRASH_ICON,
          style: "border:0;background:none;color:var(--red);padding:6px;margin:-6px -6px -6px 6px;width:36px;height:36px;display:flex;align-items:center;justify-content:center" });
        b.addEventListener("click", () => confirmSheet(`Remove ${name(cd)}?`, cd in inst ? "Its map file is deleted from the C4 and not downloaded again until you add it. Driving there uses OSM maps." : "It won't be downloaded until you add it again.", "Remove", () => act({ action: "remove", state: cd })));
        r.append(b);
      }
      return { cd, r };
    };
    const until = (cd) => legacyLeft.includes(cd) ? "Hand-copied map in use until then" : "";
    mine.forEach((cd) => rows.push(row(cd, null, inst[cd].size, true)));
    if (dl) rows.push(row(dl.state, h("span", { class: "tag" }, `downloading ${Math.round(100 * dl.done / Math.max(1, dl.total))}%`), dl.total, true, until(dl.state)));
    queued.forEach((cd) => rows.push(row(cd, h("span", { class: "tag" }, "queued"), (avail[cd] || {}).size, true, until(cd))));
    legacyLeft.filter((cd) => !rows.some((x) => x.cd === cd)).forEach((cd) => rows.push(row(cd, null, 0, false, legacyNote)));
    rows.sort((a, b) => name(a.cd).localeCompare(name(b.cd)));
    const add = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "Add States")), h("span", { class: "chev", html: CHEV }));
    add.addEventListener("click", addSheet);
    const sw = h("button", { class: "sw ctrl" + (c.auto ? " on" : ""), role: "switch", "aria-label": "Download where I drive" });
    sw.addEventListener("click", () => act({ action: "auto", on: !c.auto }));
    const autoRow = h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Download where I drive"),
      h("div", { class: "desc" }, `The state the C4 parks in and every state within ${c.near_km} km`)), sw);
    const srv = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, "Map server"), h("div", { class: "desc" }, c.server || "Not set")), h("span", { class: "chev", html: CHEV }));
    srv.addEventListener("click", serverForm);
    const chk = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "Check for maps now")));
    chk.addEventListener("click", () => act({ action: "check" }));
    body.replaceChildren(
      h("div", { class: "group-title" }, "On your C4"), h("div", { class: "card" }, ...(rows.length ? rows.map((x) => x.r) : [h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "desc" }, "No state maps yet")))]), add),
      h("div", { class: "group-title" }, "Downloads"), h("div", { class: "card" }, autoRow, srv, chk),
      h("div", { class: "group-desc" }, "Used for speed limits, turn slowdowns and stop-sign help. Without a state's map the C4 uses OSM there, as before. Downloads run any time, on Wi-Fi or cellular; a new map is used within 30 s."));
  }
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, 5000); };
  if (pushView(v, [], "#/d/cardmaps")) loop();
}

// Steering › EPS Firmware (Mazda): the C4's developer page (sunnypilot/system/eps_flash) on the phone. The C4's flasher does the work
// and decides what is allowed (the same card text, steps and buttons as its page); while this page is open its poll holds the C4
// offroad. A running backup or flash holds the C4 offroad by itself, so the phone may sleep or drop meanwhile.
function holdSheet(label, text, onDone) { // an erase's one confirmation, as the C4's red slider: press and hold 2 s (a tap or a key never does it)
  const HOLD_MS = 2000;
  const fill = h("i", { style: "position:absolute;left:0;top:0;bottom:0;width:0;background:rgba(255,69,58,.35)" });
  const b = h("button", { class: "row tap", style: "position:relative;overflow:hidden;justify-content:center;color:var(--red);font-weight:600;touch-action:none;user-select:none;-webkit-user-select:none" },
    fill, h("span", { style: "position:relative" }, label));
  let timer = null, start = 0, raf = 0;
  const stop = () => { clearTimeout(timer); timer = null; cancelAnimationFrame(raf); fill.style.width = "0"; };
  const tick = () => { fill.style.width = `${Math.min(100, (performance.now() - start) / HOLD_MS * 100)}%`; if (timer) raf = requestAnimationFrame(tick); };
  b.addEventListener("pointerdown", (e) => { e.preventDefault(); start = performance.now(); timer = setTimeout(() => { stop(); closeSheet(); onDone(); }, HOLD_MS); tick(); });
  for (const ev of ["pointerup", "pointerleave", "pointercancel"]) b.addEventListener(ev, stop);
  b.addEventListener("contextmenu", (e) => e.preventDefault());
  openSheet(h("div", {}, h("div", { class: "stitle", style: "color:var(--red)" }, label),
    h("div", { class: "sdesc" }, `${text} Press and hold to confirm.`),
    h("div", { class: "card" }, b)));
}
function epsFlashView() {
  const v = makeView("EPS Firmware", "Settings"); v.append(h("h1", {}, "EPS Firmware"));
  const hero = h("div", { class: "hero" }), body = h("div", {}); v.append(hero, body);
  let c = null, sig = "";
  const pid = Math.random().toString(36).slice(2, 12); // this page's hold (another phone's page keeps its own)
  const load = async () => { try { c = await api(`/api/epsflash?page=${pid}`); render(); } catch (e) { if (!c) hero.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  const act = async (b) => { try { const r = await api("/api/epsflash", { ...b, page: pid }); if (r.message) toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } sig = ""; load(); };
  function logSheet() {
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Last operation"),
      h("div", { class: "card" }, ...(c.log.length ? c.log : ["No log yet"]).map((l) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "desc" }, l))))),
      c.log_path ? h("div", { class: "sdesc" }, `Full log on the C4: ${c.log_path}`) : null));
  }
  function render() {
    const s2 = JSON.stringify(c); if (s2 === sig) return; sig = s2;
    const kids = [h("div", { class: "appicon", style: "background:linear-gradient(135deg,#0a84ff,#5e5ce6)", html: ICONS.steering }),
      h("div", { class: "htitle" }, c.title || "EPS"), h("div", { class: "hsub" }, c.line || "")];
    if (!c.mazda) kids.push(h("div", { class: "hmeta" }, "EPS firmware is for a Mazda."));
    else if (c.lock) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, "Steering stays off until the EPS firmware is finished or restored."));
    if (c.note) kids.push(h("div", { class: "hmeta" }, c.note));
    if (c.mazda && !c.held) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, c.may_hold ? "Connecting to the flasher…" : "Stop the car and put it in park to use this page."));
    else if (c.held && !c.busy) kids.push(h("div", { class: "hmeta" }, "The C4 stays offroad while this page is open."));
    hero.replaceChildren(...kids);
    const parts = [];
    if (c.steps && c.steps.length) {
      parts.push(h("div", { class: "group-title" }, "Progress"), h("div", { class: "card" }, ...c.steps.map(([label, mark, st]) =>
        h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title", style: st === "fail" ? "color:var(--red)" : st === "done" ? "opacity:.55" : "" }, label)),
          h("div", { class: "val", style: st === "fail" ? "color:var(--red)" : "" }, mark)))));
    }
    const btns = (c.buttons || []).map((b) => {
      const danger = !!b.slider;
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: `color:${danger ? "var(--red)" : "var(--accent)"}` }, b.title.charAt(0).toUpperCase() + b.title.slice(1))));
      r.disabled = b.action !== "log" && (!b.enabled || (!c.held && b.action !== "stop"));
      r.addEventListener("click", () => {
        if (b.action === "log") return logSheet();
        if (b.slider) return holdSheet(`Hold to ${b.title}`, b.ask, () => act({ action: b.action, confirm: b.action, parked: b.parked }));
        if (b.action === "stop") return confirmSheet("Stop?", b.ask || "The flasher stops at the next safe point.", "Stop", () => act({ action: "stop" }));
        act({ action: b.action });
      });
      return r;
    });
    if (btns.length) parts.push(h("div", { class: "group-title" }, "Actions"), h("div", { class: "card" }, ...btns));
    parts.push(h("div", { class: "group-desc" }, "Back up reads the steering ECU and changes nothing (about 10 min, engine running or a charger on). Install, update and restore rewrite it: engine off, ignition on, and the car must not be driven until it finishes." +
      ((c.buttons || []).some((b) => b.action !== "log") ? " Greyed actions say why on the card above."
        : ["none", "unread"].includes(c.firmware) ? " Actions appear once the EPS answers." : "")));
    body.replaceChildren(...parts);
  }
  const loop = async () => { if (!v.isConnected) { api("/api/epsflash", { action: "leave", page: pid }).catch(() => {}); return; } if (!document.hidden) await load(); setTimeout(loop, 1000); };
  if (pushView(v, [], "#/d/epsflash")) loop();
}
function epsRow(v) { // Steering: the EPS Firmware row, on a Mazda
  const card = h("div", { class: "card" }), title = h("div", { class: "group-title" }, "EPS Firmware");
  title.style.display = card.style.display = "none"; v.append(title, card);
  api("/api/epsflash").then((c) => {
    if (!c.mazda) return;
    const n = navRowEl(ICONS.steering, "#5e5ce6", "EPS Firmware", epsFlashView); n.sub.textContent = [c.title, c.line].filter(Boolean).join(" · ");
    card.append(n.r); title.style.display = card.style.display = "";
  }).catch(() => {});
}

const RADAR_ICON = P('<path d="M4.9 19.1a10 10 0 0 1 0-14.2M19.1 4.9a10 10 0 0 1 0 14.2M7.8 16.2a6 6 0 0 1 0-8.4M16.2 7.8a6 6 0 0 1 0 8.4"/><circle cx="12" cy="12" r="1.5"/>');
// Developer > Radar Race Test: the C4's page (race_probe/view.py card and buttons). The run lasts while a page that
// holds the C4 is open, so this one keeps polling and asks the screen to stay on; leaving it ends the run.
function raceProbeView() {
  const v = makeView("Radar Race Test", "Developer"); v.append(h("h1", {}, "Radar Race Test"));
  const hero = h("div", { class: "hero" }), body = h("div", {}); v.append(hero, body);
  let c = null, sig = "", lock = null;
  const pid = Math.random().toString(36).slice(2, 12);
  const wake = () => { if (!lock && navigator.wakeLock && !document.hidden) navigator.wakeLock.request("screen").then((l) => { lock = l; l.addEventListener("release", () => { lock = null; }); }, () => {}); };
  const load = async () => { try { c = await api(`/api/raceprobe?page=${pid}`); render(); } catch (e) { if (!c) hero.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  const act = async (b) => { try { const r = await api("/api/raceprobe", { ...b, page: pid }); if (r.message) toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } sig = ""; load(); };
  function render() {
    const s2 = JSON.stringify(c); if (s2 === sig) return; sig = s2;
    const tone = { warn: "var(--orange)", error: "var(--red)" }[c.tone] || "";
    const kids = [h("div", { class: "appicon", style: "background:linear-gradient(135deg,#30b0c7,#0a84ff)", html: RADAR_ICON }),
      h("div", { class: "htitle", style: tone ? `color:${tone}` : "" }, c.title || "Radar Race Test"), h("div", { class: "hsub" }, c.sub || "")];
    if (c.bar != null) kids.push(h("div", { class: "progress" }, h("i", { style: `width:${Math.round(100 * c.bar)}%;animation:none;transform:none` })));
    if (c.detail) kids.push(h("div", { class: "hmeta" }, c.detail));
    if (!c.offered) kids.push(h("div", { class: "hmeta" }, "The test is for a Mazda with openpilot longitudinal."));
    else if (!c.held) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, c.may_hold ? "Connecting to the C4…" : "Stop the car and put it in park to use this page."));
    else kids.push(h("div", { class: "hmeta" }, c.busy ? "Keep this page open and the phone unlocked: leaving it stops the test." : "The C4 stays offroad while this page is open."));
    hero.replaceChildren(...kids);
    const btns = (c.buttons || []).map((b) => {
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: `color:${b.action === "stop" ? "var(--red)" : "var(--accent)"}` }, b.title)));
      r.disabled = !b.enabled || (!c.held && b.action !== "stop");
      r.addEventListener("click", () => b.action === "stop" ? confirmSheet("Stop the test?", "The run ends now and gives no result.", "Stop", () => act({ action: "stop" })) : act({ action: b.action }));
      return r;
    });
    body.replaceChildren(...(btns.length ? [h("div", { class: "group-title" }, "Actions"), h("div", { class: "card" }, ...btns)] : []),
      h("div", { class: "group-desc" }, "Finds where the engine computer reads the radar's frame, so Radar Active can be checked for this car. Engine on, in park, cruise off. Takes up to 40 minutes; the result is sent to zoompilot."));
  }
  const loop = async () => {
    if (!v.isConnected) { if (lock) lock.release().catch(() => {}); api("/api/raceprobe", { action: "leave", page: pid }).catch(() => {}); return; }
    if (!document.hidden) { wake(); await load(); }
    setTimeout(loop, 1000);
  };
  if (pushView(v, [], "#/d/raceprobe")) loop();
}
function raceRow(v) { // Developer: the Radar Race Test row, where the C4 offers it
  const card = h("div", { class: "card" }); card.style.display = "none"; v.append(card);
  api("/api/raceprobe").then((c) => {
    if (!c.offered) return;
    const n = navRowEl(RADAR_ICON, "#30b0c7", "Radar Race Test", raceProbeView); n.dot.remove(); n.sub.textContent = [c.title, c.sub].filter(Boolean).join(" · ");
    card.append(n.r); card.style.display = "";
  }).catch(() => {});
}

const ZP_ICON = P('<path d="M7 17 17 7M9 7h8v8"/>');
// C4 > zoompilot: the C4's Cloud page's zoompilot part: the support name and Send a Drive (zoomlink's outbox, as the C4).
function zoompilotView() {
  const v = makeView("zoompilot", "C4"); v.append(h("h1", {}, "zoompilot"));
  const top = h("div", {}), list = h("div", {}); v.append(top, list);
  let z = null, sig = "";
  const load = async () => { try { z = await api("/api/zoompilot"); render(); } catch (e) { if (!z) top.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  async function send(d) {
    let mb = null; try { mb = (await api(`/api/zoompilot?route=${encodeURIComponent(d.route)}`)).megabytes; } catch (e) { /* the size is only a hint */ }
    confirmSheet("Send this drive?", `${fmtWhen(d.start)}, ${d.minutes} min${mb != null ? `, ${mb} MB` : ""}. It goes to the zoompilot developer and includes your VIN and where you drove (no video).`, "Send Drive",
      async () => { try { const r = await api("/api/zoompilot", { action: "send", route: d.route }); toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } sig = ""; load(); });
  }
  function render() {
    const s2 = JSON.stringify(z); if (s2 === sig) return; sig = s2;
    top.replaceChildren(h("div", { class: "card" },
      h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Support Name")), h("div", { class: "val" }, z.name || "–"))),
      h("div", { class: "group-desc" }, "Give this name on Discord when you ask for help."));
    const rows = (z.drives || []).map((d) => {
      const sub = d.state === "sending" ? `Sending ${d.pct}%` : d.state === "sent" ? "Sent" : [`${d.minutes} min`, d.issues].filter(Boolean).join(" · ");
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, fmtWhen(d.start)), h("div", { class: "desc" }, sub)),
        d.state === "new" ? h("div", { class: "val", style: "color:var(--accent)" }, "Send") : null);
      r.disabled = d.state !== "new";
      r.addEventListener("click", () => send(d));
      return r;
    });
    list.replaceChildren(h("div", { class: "group-title" }, z.sending ? `Send a Drive · ${z.sending} sending` : "Send a Drive"),
      h("div", { class: "card" }, ...(rows.length ? rows : [h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "desc" }, "No drives on the C4")))])),
      h("div", { class: "group-desc" }, z.online || !z.sending ? "A sent drive goes privately to the zoompilot developer, to look into a problem with you." : "Sending resumes when the C4 is online."));
  }
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, 3000); };
  if (pushView(v, [], "#/d/zoompilot")) loop();
}

const JET_WAKE_SECS = 90;  // a sleeping Jetson connects in about a minute; longer means it never answered
// where the Jetson is while its page can't be found, in one line (hold: the C4's keep-awake hold and its USB port)
function jetsonAway(x) {
  const hd = x.hold, age = hd ? hd.age : null, young = age != null && age < JET_WAKE_SECS;
  if (x.error) return { text: x.error, color: "var(--red)" };
  if (hd && hd.usb === "configured") return young ? { text: "Awake, joining Wi-Fi…", color: "var(--green)", hint: "The Jetson is on. Its page opens once it joins the C4's hotspot or Wi-Fi." }
    : { text: "Awake, page not found", color: "var(--orange)", hint: "The Jetson is on and connected by USB, but the C4 can't reach its Jetlink page. Check that it joined the C4's hotspot or the C4's Wi-Fi." };
  if (!hd || !x.parked) return { text: "Not found", color: "var(--red)" };
  if (!hd.running) return { text: "Asleep or off", color: "var(--sub)" };
  if (age == null) return { text: "Waking…", color: "var(--sub)" };  // a hold started from the PC: its age isn't known
  if (young) return { text: `Waking… ${age} s`, color: "var(--sub)", hint: "A sleeping Jetson shows up in about a minute." };
  if (hd.plugged === false && hd.usb === "not attached") return { text: "Off or unplugged", color: "var(--red)", hint: "Nothing is answering on the C4's USB port. Check the Jetson's power and USB cable, then Try Again." };
  return { text: "No answer", color: "var(--red)", hint: "The Jetson didn't connect. A sleeping Jetson wakes by itself, but one that is powered off can't: check its power, then Try Again." };
}
function jetlinkView() {
  const v = makeView("Jetlink", "Settings"); v.append(h("h1", {}, "Jetlink"));
  const body = h("div", {}); v.append(body);
  const line = (t, val, color) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t)), h("div", { class: "val wrap", style: color ? `color:${color}` : "" }, val ?? "–"));
  let sig = "";
  const jetAct = async (action) => { try { const r = await api("/api/jetlink", { action }); toast(ICONS.check, r.message); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } loadJet(true); };
  const holdPart = (x) => {
    if (!("hold" in x)) return [];
    const hd = x.hold || {}, mins = hd.left != null ? ` · ${Math.ceil(hd.left / 60)} min left` : "";
    const awake = hd.running && hd.usb === "configured", young = hd.running && !awake && hd.age != null && hd.age < JET_WAKE_SECS, silent = hd.running && !awake && hd.age != null && !young;
    const val = !hd.running ? "None (sleeps when parked)" : !x.found ? (mins.slice(3) || "On") : awake ? `Awake${mins}` : silent ? `No answer${mins}` : `Waking…${mins}`;
    const wake = h("button", { class: "btn secondary", style: "margin-top:10px" }, silent ? "Try Again" : young ? "Waking…" : hd.running ? "Wake for 10 More Minutes" : "Wake Jetson (10 min)");
    const rel = h("button", { class: "btn secondary", style: "margin-top:10px" }, "Release Jetson");
    wake.disabled = !x.parked || young; rel.disabled = !hd.running;
    const go = (b, a) => async () => { b.disabled = true; await jetAct(a); };
    wake.addEventListener("click", go(wake, "wake")); rel.addEventListener("click", go(rel, "release"));
    return [h("div", { class: "group-title" }, "Keep Awake"), h("div", { class: "card" }, line("Hold", val, !x.found ? "var(--sub)" : awake ? "var(--green)" : silent ? "var(--red)" : hd.running ? "var(--sub)" : null)), wake, rel,
      h("div", { class: "group-desc" }, silent && x.found ? "The Jetson didn't connect. A sleeping Jetson wakes by itself, but one that is powered off can't: check its power, then Try Again or Release." : x.parked ? "Same as jetlink wake / release on the PC. The hold ends by itself after 10 min or when the car turns on." : "Turn the car off to wake the Jetson from here.")];
  };
  const render = () => {
    const x = jet, s2 = JSON.stringify(x); if (s2 === sig) return; sig = s2;
    if (!x) return body.replaceChildren(h("div", { class: "empty" }, "Looking for the Jetson…"));
    const open = h("button", { class: "btn", style: "margin-top:22px" }, "Open Jetlink");
    open.disabled = !x.found; open.addEventListener("click", jetlinkPage);
    if (!x.found) {
      const js0 = jetsonWork(x.progress), away = jetsonAway(x);
      return body.replaceChildren(h("div", { class: "card" }, line("Jetson", away.text, away.color), js0 ? line("Big model", js0.text, js0.color) : null), open,
        h("div", { class: "group-desc" }, away.hint || "The C4 looks for the Jetlink page on its own hotspot, and on the C4's Wi-Fi once the Jetson has joined the hotspot one time. Wake the Jetson below; it shows up in about a minute."), ...holdPart(x));
    }
    const l = x.link || {}, e = x.engine || {}, s = x.stats, sy = x.system || {};
    const rows = [line("Jetson", x.error || `Found · ${x.host}`, x.error ? "var(--red)" : "var(--green)")];
    const js = jetsonWork(x.progress);
    if (js) rows.push(line("Big model", js.text, js.color));
    if (x.error) { /* stopped answering: nothing more to show */ } else if (x.auth === "required" && !x.signed_in) rows.push(line("Sign-in", "Needed once", "var(--orange, #ff9f0a)"));
    else {
      rows.push(line("comma link", l.state === "connected" ? `${JET_LINK[l.medium] || l.medium}${l.client ? ` · ${l.client}` : ""}` : (l.state || "–"), l.state === "connected" ? "var(--green)" : null));
      rows.push(line("Model", [e.model, e.state && e.state !== "ready" ? e.state + (e.frac != null && e.state === "building" ? ` ${Math.round(e.frac * 100)}%` : "") : ""].filter(Boolean).join(" · ") || "None"));
      if (s && s.ms != null) rows.push(line("Frame time", `${s.ms.toFixed(1)} ms · p99 ${s.p99 != null ? s.p99.toFixed(1) : "–"} · ${s.fps != null ? s.fps.toFixed(0) : "–"} fps`));
      if (sy.version) rows.push(line("Version", `${String(sy.version)}${sy.platform ? ` · ${sy.platform}` : ""}`));
      if (x.free_bytes != null) rows.push(line("Free space", fmtBytes(x.free_bytes)));
    }
    body.replaceChildren(h("div", { class: "card" }, ...rows), open,
      h("div", { class: "group-desc" }, x.auth === "required" && !x.signed_in ? "Open Jetlink and sign in with its password once. The C4 keeps it, so you won't be asked again (signing out there makes the C4 forget it)."
        : "Models, speed test, settings, updates and logs. Settings, updates and model changes need the car parked."), ...holdPart(x));
  };
  jetListeners.add(render); render(); loadJet(true, true);
  const loop = () => { if (!v.isConnected) return jetListeners.delete(render); if (!document.hidden && stack[stack.length - 1].el === v) loadJet(true, true); setTimeout(loop, 5000); };
  if (pushView(v, [], "#/d/jetlink")) setTimeout(loop, 5000); else jetListeners.delete(render);
}
function jetlinkPage() {
  const v = makeView("Jetlink", "Jetlink"); v.style.overflow = "hidden";
  const f = h("iframe", { class: "jlframe", src: "/jetlink/", title: "Jetlink" }); v.append(f);
  const fit = () => { const n = v.querySelector(".nav"); if (n) { n.classList.add("solid"); f.style.top = `${n.offsetHeight}px`; f.style.height = `calc(100% - ${n.offsetHeight}px)`; } };
  if (!pushView(v, [], "#/d/jetlink/page")) return;
  requestAnimationFrame(fit); document.body.classList.add("fullframe"); window.addEventListener("resize", fit);
  const watch = () => { if (!v.isConnected) { document.body.classList.remove("fullframe"); window.removeEventListener("resize", fit); loadJet(true); return; } setTimeout(watch, 400); };
  setTimeout(watch, 400);
}

// ---------- driving models ----------
const STAR = (on) => `<svg viewBox="0 0 24 24" fill="${on ? "#ffd60a" : "none"}" stroke="${on ? "#ffd60a" : "currentColor"}" stroke-width="1.8" stroke-linejoin="round"><path d="m12 3 2.7 5.6 6.1.9-4.4 4.3 1 6.1L12 17l-5.4 2.9 1-6.1L3.2 9.5l6.1-.9z"/></svg>`;
// the Jetson's own big-model work (download, build, load), from Jetlink's report to the C4
const JET_STAGE = { download: "Downloading", downloading: "Downloading", upload: "Sending to the Jetson", patch: "Building", parse: "Building", convert: "Building",
  compile: "Building", build: "Building", load: "Loading", warm: "Warming up", connect: "Connecting", connecting: "Connecting", waiting: "Waiting", ready: "Ready", failed: "Failed" };
function jetsonState(p) {
  if (!p) return null;
  const done = p.stage === "ready", failed = p.stage === "failed" || /failed/.test(p.code || "");
  const stale = !done && !failed && p.age > 90;
  const busy = !done && !failed && !stale;
  const pct = busy && p.frac > 0 && p.frac < 1 ? Math.round(p.frac * 100) : null;
  const parts = [JET_STAGE[p.stage] || p.stage, pct != null ? `${pct}%` : ""].filter(Boolean).join(" ");
  const msg = done ? "" : (p.msg || "").replace(/^jetson downloading /i, "");
  const text = [parts, msg, stale ? `no news for ${Math.round(p.age / 60)} min` : ""].filter(Boolean).join(" · ");
  return { text, busy, pct, color: done ? "var(--green)" : failed ? "var(--red)" : stale ? "var(--sub)" : "var(--accent)" };
}
// only work on a model (or a failure): "waiting for jetlink" is the link's state, not the model's
function jetsonWork(p) {
  const js = jetsonState(p);
  return js && /^(connect|connecting|waiting)$/.test(p.stage) && js.color !== "var(--red)" ? null : js;
}
function modelsView(panel) {
  const v = makeView("Models", "Settings"); v.append(h("h1", {}, "Models"));
  const hero = h("div", { class: "hero" }); const srcWrap = h("div", {}); const tools = h("div", { class: "card" });
  v.append(hero, srcWrap, h("div", { class: "group-title" }, "Model list"), tools);
  const fns = [];
  for (const sec of (panel && panel.sections) || []) { const b = sectionBlock(sec, [], panel.label, false); v.append(b.el); fns.push(...b.fns); }
  let ms = null, lastSig = "";
  const load = async () => { try { ms = await api("/api/models"); render(); } catch (e) { if (!ms) hero.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  const act = async (body) => { try { const r = await api("/api/models", body); toast(ICONS.check, r.message); load(); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } };
  function chooser(src) {
    const favs = new Set(ms.favorites);
    const folders = {};
    for (const b of src.bundles) (folders[b.folder || "Other"] = folders[b.folder || "Other"] || []).push(b);
    const order = Object.keys(folders).sort((a, b) => Math.max(...folders[b].map((x) => x.index)) - Math.max(...folders[a].map((x) => x.index)));
    const favList = src.bundles.filter((b) => favs.has(b.ref));
    const rowFor = (b) => {
      const star = h("button", { html: STAR(favs.has(b.ref)), style: "width:26px;height:26px;flex:none;color:var(--sub)" });
      star.addEventListener("click", (e) => { e.stopPropagation(); favs.has(b.ref) ? favs.delete(b.ref) : favs.add(b.ref); star.innerHTML = STAR(favs.has(b.ref)); act({ action: "favorite", ref: b.ref }); });
      const sel = src.selected && src.selected.ref === b.ref;
      const r = h("button", { class: "row tap" + (sel ? " sel" : "") }, h("div", { class: "body" }, h("div", { class: "title", style: "font-size:16px" }, b.name)), star, h("span", { class: "check", html: ICONS.check }));
      r.addEventListener("click", () => { if (sel) return closeSheet(); closeSheet(); setTimeout(() => confirmSheet(`Use ${b.name}?`, `${src.label.replace(/s$/, "")} downloads now and drives from the next start.`, "Download", () => act({ action: "select", source: src.source, ref: b.ref })), 300); });
      return r;
    };
    const def = h("button", { class: "row tap" + (!src.selected ? " sel" : "") }, h("div", { class: "body" }, h("div", { class: "title" }, `${src.default || "Default"} (Default)`)), h("span", { class: "check", html: ICONS.check }));
    def.addEventListener("click", () => { closeSheet(); if (src.selected) act({ action: "default", source: src.source }); });
    const body = [h("div", { class: "card" }, def)];
    if (favList.length) body.push(h("div", { class: "group-title" }, "★ Favorites"), h("div", { class: "card" }, favList.sort((a, b) => b.index - a.index).map(rowFor)));
    for (const f of order) {
      const list = h("div", { class: "card", hidden: true }, folders[f].sort((a, b) => b.index - a.index).map(rowFor));
      const head = h("button", { class: "row tap", style: "margin-top:10px;background:var(--card);border-radius:12px" }, h("div", { class: "body" }, h("div", { class: "title", style: "font-weight:600" }, f), h("div", { class: "desc" }, `${folders[f].length} model${folders[f].length > 1 ? "s" : ""}`)), h("span", { class: "chev", html: CHEV }));
      head.addEventListener("click", () => { list.hidden = !list.hidden; head.querySelector(".chev").style.transform = list.hidden ? "" : "rotate(90deg)"; });
      body.push(head, list);
    }
    if (!src.bundles.length) body.push(h("div", { class: "empty" }, "No models listed yet. Refresh the list on Wi-Fi."));
    openSheet(h("div", {}, h("div", { class: "stitle" }, src.label), h("div", { class: "sdesc" }, "Tap a folder, then a model. ★ adds it to favorites."), ...body));
  }
  function render() {
    const sig = JSON.stringify(ms); if (sig === lastSig) return; lastSig = sig;
    const act0 = ms.sources.find((x) => x.active) || ms.sources[0];
    const p = ms.progress, dl = ms.downloading;
    const kids = [h("div", { class: "appicon", style: "background:linear-gradient(135deg,#bf5af2,#5e5ce6)", html: ICONS.models }),
      h("div", { class: "htitle" }, act0.jetson || (act0.selected ? act0.selected.name : `${act0.default} (Default)`)),
      h("div", { class: "hsub" }, `Driving now · ${act0.label.replace(/s$/, "").toLowerCase()}${act0.jetson ? " on the Jetson" : ""}`)];
    if (dl) {
      const name = (p && p.ref === dl && p.name) || (ms.sources.flatMap((x) => x.bundles).find((b) => b.ref === dl) || {}).name || "model";
      const frac = p && p.ref === dl ? p.progress : 0;
      const cancel = h("button", { class: "btn secondary" }, "Cancel Download"); cancel.addEventListener("click", () => act({ action: "cancel" }));
      const paused = !!(p && p.paused) || !ms.offroad;
      kids.push(h("div", { class: "hmeta" }, paused ? `${name} · paused at ${Math.round(frac * 100)}% · resumes when the car is off` : `Downloading ${name} · ${Math.round(frac * 100)}%`),
        h("div", { class: "progress" }, h("i", { style: frac > 0 || paused ? `width:${Math.round(frac * 100)}%;animation:none;transform:none${paused ? ";background:var(--sub)" : ""}` : "" })), cancel);
    }
    const js = jetsonState(ms.jetson);
    if (js) {
      kids.push(h("div", { class: "hmeta", style: `color:${js.color}` }, `Big model on the Jetson: ${js.text}`));
      if (js.busy) kids.push(h("div", { class: "progress" }, h("i", { style: js.pct != null ? `width:${js.pct}%;animation:none;transform:none` : "" })));
    }
    if (!ms.offroad) kids.push(h("div", { class: "hmeta", style: "color:var(--orange)" }, "Park and turn the car off to change models."));
    hero.replaceChildren(...kids);
    srcWrap.replaceChildren(...ms.sources.map((src) => {
      const pick = src.selected ? src.selected.name : `${src.default || "Default"} (Default)`;
      // a pick made in Jetlink runs on the Jetson before (or without) reaching the C4's list: name both
      const undated = (s) => (s || "").replace(/\s*\([^()]*\)$/, "");
      const desc = src.jetson && undated(src.jetson) !== undated(src.selected ? src.selected.name : src.default || "") ? `Jetson runs ${src.jetson} · C4 pick: ${pick}` : pick;
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, src.label, src.active ? h("span", { class: "tag green" }, "driving") : null),
        h("div", { class: "desc" }, desc)), h("div", { class: "val" }, `${src.bundles.length}`), h("span", { class: "chev", html: CHEV }));
      r.addEventListener("click", () => chooser(src));
      return h("div", {}, h("div", { class: "group-title" }, src.label), h("div", { class: "card" }, r));
    }));
    const refresh = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "Refresh model list")));
    refresh.addEventListener("click", () => act({ action: "refresh" }));
    const clear = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--red)" }, "Clear downloaded models")));
    clear.addEventListener("click", () => confirmSheet("Clear downloaded models?", "Deletes downloaded models from the C4. The selected model downloads again when needed.", "Clear", () => act({ action: "clear_cache" })));
    tools.replaceChildren(refresh, clear);
  }
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, ms && (ms.downloading || (jetsonState(ms.jetson) || {}).busy) ? 1500 : 4000); };
  if (pushView(v, fns, "#/p/models")) loop();
}

// ---------- tire pressure (settings_web.vehicle_state "tires") ----------
const CX5_TOP = `<svg class="tcar" aria-hidden="true" viewBox="0 0 100 220"><defs><linearGradient id="cxb" x1="0" x2="1"><stop offset="0" stop-color="#3c3f45"/><stop offset=".22" stop-color="#6b7078"/><stop offset=".5" stop-color="#858b94"/><stop offset=".78" stop-color="#6b7078"/><stop offset="1" stop-color="#3c3f45"/></linearGradient></defs><path d="M14 74 L4 78 Q1 80 3 85 L13 84Z M86 74 L96 78 Q99 80 97 85 L87 84Z" fill="#4c5057"/><path d="M50 3 C66 3 78 7 83 17 C87 26 88 40 87 58 L88 150 C89 176 88 196 84 207 C80 215 66 217 50 217 C34 217 20 215 16 207 C12 196 11 176 12 150 L13 58 C12 40 13 26 17 17 C22 7 34 3 50 3Z" fill="url(#cxb)" stroke="#a9afb8" stroke-width="1"/><path d="M36 5.5 Q50 3.5 64 5.5 L59 12 Q50 15 41 12Z" fill="#17171a"/><path d="M41 12 Q50 15.5 59 12 L66 6" fill="none" stroke="#d9d9de" stroke-width="1.3"/><path d="M41 12 L34 6" stroke="#d9d9de" stroke-width="1.3"/><path d="M18 20 Q22 10 34 7 L38 12 Q27 14 20 23Z M82 20 Q78 10 66 7 L62 12 Q73 14 80 23Z" fill="#eef3f7"/><path d="M34 16 Q28 36 25 58 M66 16 Q72 36 75 58 M43 18 Q40 38 39 56 M57 18 Q60 38 61 56" fill="none" stroke="#4c5057" stroke-width="1.3"/><path d="M17 66 Q50 48 83 66 L76 91 Q50 82 24 91Z" fill="#1d2228" stroke="#0c0e10"/><path d="M15 72 L22 94 L22 158 L15 176Z M85 72 L78 94 L78 158 L85 176Z" fill="#1d2228"/><path d="M14 122 H22 M78 122 H86 M15 156 H22 M78 156 H85" stroke="#6b7078" stroke-width="2.5"/><path d="M24 93 Q50 85 76 93 L77 172 Q50 178 23 172Z" fill="#757b84"/><rect x="33" y="97" width="34" height="27" rx="4" fill="#1d2228"/><path d="M26 98 V168 M74 98 V168" stroke="#2a2a2e" stroke-width="2" stroke-linecap="round"/><path d="M23 174 Q50 181 77 174 L79 181 Q50 188 21 181Z" fill="#4c5057"/><path d="M22 183 Q50 190 78 183 L82 198 Q50 205 18 198Z" fill="#1d2228"/><path d="M14 196 L18 202 L33 206 L31 211 Q19 210 16 205Z M86 196 L82 202 L67 206 L69 211 Q81 210 84 205Z" fill="#ff4a4a"/><path d="M40 210 H60" stroke="#d9d9de" stroke-width="1.5"/></svg>`;
const TIRE_POS = [["front_left", "Front left"], ["front_right", "Front right"], ["rear_left", "Rear left"], ["rear_right", "Rear right"]];
const TIRE_TAG = { low: "Low", very_low: "Very low" };
const tempText = (c) => (c == null ? "–" : state.values.IsMetric ? `${Math.round(c)}°C` : `${Math.round(c * 9 / 5 + 32)}°F`);
const SIDE_MIN_PSI = 1; // closer than this a gauge cannot tell the two tires apart
function sideSheet(t, axle, act) {
  const [l, r] = ["left", "right"].map((s) => ({ tire: t.tire[`${axle}_${s}`], psi: t.wheels[`${axle}_${s}`].psi }));
  const title = `Set ${axle} tire sides`;
  if (l.psi == null || r.psi == null || Math.abs(l.psi - r.psi) < SIDE_MIN_PSI) {
    return openSheet(h("div", {}, h("div", { class: "stitle" }, title), h("div", { class: "sdesc" }, l.psi == null || r.psi == null ? "Drive first, so both tires have a reading." :
      `The two ${axle} tires are too close to tell apart (${l.psi.toFixed(1)} and ${r.psi.toFixed(1)} psi). Let about 2 psi out of one, drive until the numbers change, then come back.`)));
  }
  const high = l.psi > r.psi ? l : r, low = high === l ? r : l;
  const row = (side) => { const other = side === "left" ? "right" : "left";
    const b = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, side === "left" ? "Left" : "Right"),
      h("div", { class: "desc" }, `${side === "left" ? "Left" : "Right"} ${high.psi.toFixed(1)} psi, ${other} ${low.psi.toFixed(1)} psi`)), h("span", { class: "chev", html: CHEV }));
    b.addEventListener("click", () => { closeSheet(); setTimeout(() => confirmSheet(`Higher pressure on the ${side}?`, `The ${axle} ${side} tire is saved as ${high.psi.toFixed(1)} psi and the ${axle} ${other} tire as ${low.psi.toFixed(1)} psi. If that turns out wrong, swap the two on the C4's Vehicle page.`, "Save", () => act({ action: "tire_side", tire: high.tire, side })), 300); });
    return b; };
  openSheet(h("div", {}, h("div", { class: "stitle" }, title), h("div", { class: "sdesc" }, `Measure both ${axle} tires with a gauge. Which one has the higher pressure?`), h("div", { class: "card" }, row("left"), row("right"))));
}
function tiresCard(t, act) {
  const all = TIRE_POS.map(([k]) => t.wheels[k]), bad = all.filter((x) => TIRE_TAG[x.level]), none = all.every((x) => x.psi == null);
  const worst = bad.some((x) => x.level === "very_low") ? "very_low" : bad.length ? "low" : none || all.some((x) => x.psi == null) ? "" : "good";
  const cell = ([k, name]) => { const x = t.wheels[k];
    return h("div", { class: `tcell ${k.replace("_", " ")} ${x.level || ""}` }, h("div", { class: "tn" }, t.unsure.includes(k) ? `${k.startsWith("front") ? "Front" : "Rear"}, side unknown` : name), h("div", { class: "tp" }, x.psi == null ? "–" : x.psi.toFixed(1)), x.celsius == null ? null : h("div", { class: "tn" }, tempText(x.celsius)), TIRE_TAG[x.level] ? h("div", { class: "tl" }, TIRE_TAG[x.level]) : null); };
  const car = h("div", { class: "tcarbox" }, ...TIRE_POS.map(([k]) => h("i", { class: `twheel ${k.replace("_", " ")} ${t.unsure.includes(k) ? "" : t.wheels[k].level || ""}` })), h("div", { html: CX5_TOP }));
  const head = none ? "No reading yet" : worst === "good" ? "All tires good" : bad.length ? `${bad.length} tire${bad.length > 1 ? "s" : ""} low` : "Some tires have no reading";
  return h("div", { class: "card tcard" }, h("div", { class: `thead ${worst}` }, head), h("div", { class: "tgrid" }, ...TIRE_POS.map(cell), car),
    h("div", { class: "tfoot" }, none ? "Drive to update" : `Recommended ${t.recommended} psi` + (t.t ? ` · read ${ago(new Date(t.t * 1000).toISOString())}` : "")),
    ...["front", "rear"].filter((a) => t.unsure.includes(`${a}_left`)).map((a) => { const b = h("button", { class: "tset" }, `Set ${a} sides`); b.addEventListener("click", () => sideSheet(t, a, act)); return b; }));
}
// ---------- vehicle ----------
const CX5_FRONT = `<svg aria-hidden="true" viewBox="0 0 180 180"><defs><linearGradient id="cxf-g" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#1f1f1f"/><stop offset="1" stop-color="#0f0f0f"/></linearGradient><linearGradient id="cxf-m" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#c3c9d0"/><stop offset=".3" stop-color="#8f969e"/><stop offset=".42" stop-color="#a7aeb6"/><stop offset=".7" stop-color="#6d747c"/><stop offset="1" stop-color="#4a5057"/></linearGradient><linearGradient id="cxf-w" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#2d3b4c"/><stop offset="1" stop-color="#0b1119"/></linearGradient><linearGradient id="cxf-c" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#ffffff"/><stop offset="1" stop-color="#cfd6de"/></linearGradient><pattern id="cxf-n" width="5" height="4" patternUnits="userSpaceOnUse"><rect width="5" height="4" fill="#07090c"/><path d="M.8 1.300H2.300M3.300 3.300H4.800" stroke="#39414b" stroke-width=".9"/></pattern></defs><rect width="180" height="180" rx="40" fill="url(#cxf-g)"/><g transform="translate(90 90) scale(1.330) translate(-90 -95)"><rect x="35" y="122" width="20" height="21" rx="5" fill="#30353b"/><path d="M47 70 36 68Q30 67 29.500 72 29.500 77 35 77L46 77Z" fill="#8a9199"/><g transform="translate(180 0) scale(-1 1)"><rect x="35" y="122" width="20" height="21" rx="5" fill="#30353b"/><path d="M47 70 36 68Q30 67 29.500 72 29.500 77 35 77L46 77Z" fill="#8a9199"/></g><path d="M90 44L66 44Q59 44 56 50L45 73Q35 78 33 88Q31 96 31 106L31 126Q31 133 38 133L90 133L142 133Q149 133 149 126L149 106Q149 96 147 88Q145 78 135 73L124 50Q121 44 114 44L90 44Z" fill="url(#cxf-m)"/><path d="M90 50L68 50Q64 50 62 54L53.5 73Q72 70.5 90 70.5Q108 70.5 126.5 73L118 54Q116 50 112 50L90 50Z" fill="url(#cxf-w)"/><path d="M69 51.500H82L70 70.800 56 72.200Z" fill="#fff" opacity=".09"/><path d="M58 76Q66 81 67 87" fill="none" stroke="#565d65" stroke-width="1.600" stroke-linecap="round"/><path d="M45.500 74.500Q68 72.200 90 72.200" fill="none" stroke="#dfe4e9" stroke-width="1.200"/><g transform="translate(180 0) scale(-1 1)"><path d="M58 76Q66 81 67 87" fill="none" stroke="#565d65" stroke-width="1.600" stroke-linecap="round"/><path d="M45.500 74.500Q68 72.200 90 72.200" fill="none" stroke="#dfe4e9" stroke-width="1.200"/></g><path d="M90 89L64 89Q61 89 62 93L65 107Q67 115 75 117L90 119L105 117Q113 115 115 107L118 93Q119 89 116 89L90 89Z" fill="url(#cxf-n)"/><path d="M35.500 86.500Q48 87.500 60 91.500L61.500 98.500Q48 99.500 38 95.500 34.500 91.500 35.500 86.500Z" fill="#0a0e13"/><path d="M39 89.300V93.600H46.500M49.500 91V96H57.500" fill="none" stroke="#fff" stroke-width="2.300" stroke-linecap="round" stroke-linejoin="round"/><g transform="translate(180 0) scale(-1 1)"><path d="M35.500 86.500Q48 87.500 60 91.500L61.500 98.500Q48 99.500 38 95.500 34.500 91.500 35.500 86.500Z" fill="#0a0e13"/><path d="M39 89.300V93.600H46.500M49.500 91V96H57.500" fill="none" stroke="#fff" stroke-width="2.300" stroke-linecap="round" stroke-linejoin="round"/></g><path d="M39 99.500Q52 103.500 62 101L65 109Q67.500 118 76 119.500L90 121.300 104 119.500Q112.500 118 115 109L118 101Q128 103.500 141 99.500" fill="none" stroke="url(#cxf-c)" stroke-width="2.800" stroke-linecap="round" stroke-linejoin="round"/><path d="M36 113.500Q46 112.500 56 115.500L55.500 118Q45 116.500 36 117.500Z" fill="#14181d"/><g transform="translate(180 0) scale(-1 1)"><path d="M36 113.500Q46 112.500 56 115.500L55.500 118Q45 116.500 36 117.500Z" fill="#14181d"/></g><path d="M50 128.500H130" stroke="#1b1f24" stroke-width="4.500" stroke-linecap="round"/><g transform="translate(90 101.5) scale(1.2)" fill="none" stroke="#fff" stroke-width="1.5"><ellipse rx="8" ry="6.3"/><path d="M-7.4-2.2C-3.5-2.6-1.6-.6 0 2.2 1.6-.6 3.5-2.6 7.4-2.2" stroke-linejoin="round"/></g></g></svg>`; // the CarPhone app's icon
const cx5Front = (where) => CX5_FRONT.replaceAll("cxf-", `cxf-${where}-`); // ids of its own: a copy on a hidden tab takes the grille from the others
function foldRow(title, key) { // a row that opens its values below it; the row stays while they are updated, so a tap always lands
  const desc = h("div", { class: "desc", style: "-webkit-line-clamp:1" }), vals = h("div", { class: "foldvals" });
  const row = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, title), desc), h("span", { class: "chev", html: CHEV }));
  const el = h("div", { class: "fold" }, row, vals);
  const show = (open) => { el.classList.toggle("open", open); row.setAttribute("aria-expanded", open); };
  try { show(localStorage.getItem(key) === "1"); } catch (e) { show(false); }
  row.addEventListener("click", () => { const open = !el.classList.contains("open"); show(open); try { localStorage.setItem(key, open ? "1" : "0"); } catch (e) {} });
  return { el, set: (summary, values) => { desc.textContent = summary.filter(Boolean).join(" · ");
    vals.replaceChildren(...values.map(([k, val]) => h("div", {}, h("div", { class: "fk" }, k), h("div", { class: "fv" }, val)))); } };
}
function driveSections() { // Vehicle page: the car's values while it is on, and the last drive
  const now = foldRow("Live", "c4foldLive"), last = foldRow("Last drive", "c4foldLast"), note = h("div", { class: "group-desc" });
  const fuel = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, "Fuel"), h("div", { class: "desc" }, "Tank level, fuel used and refuels")), h("span", { class: "chev", html: CHEV }));
  fuel.addEventListener("click", fuelView);
  const card = h("div", { class: "card", style: "margin-top:22px" }, now.el, last.el, h("div", { class: "fold" }, fuel)), el = h("div", {}, card, note);
  const or = (val, unit = "") => (val == null ? "–" : `${val}${unit}`), temp = (x, k) => (state.values.IsMetric ? or(x[`${k}_c`], "°C") : or(x[`${k}_f`], "°F"));
  const update = (x) => {
    const l = x.last, level = l && x.on ? l.end : x.tank; // parked: what is in the tank now
    now.el.hidden = !x.on; last.el.hidden = !l;
    if (x.on) now.set([x.fuel != null && `Fuel ${x.fuel}%`, x.mph != null && `${x.mph} mph`, x.gear], [
      ["Fuel", or(x.fuel, "%")], ["Mpg right now", or(x.mpg)],
      ["Engine", x.rpm ? `${x.rpm.toLocaleString()} rpm` : "Off"], ["Gear", or(x.gear)],
      ["Speed", or(x.mph, " mph")], ["Coolant", temp(x, "coolant")],
      ["Engine oil", temp(x, "oil")], ["Transmission", temp(x, "trans")],
      ["Outside", temp(x, "outside")],
      ["Doors", !x.doors ? "–" : !x.doors.length ? "Closed" : x.doors.length > 1 ? `${x.doors.length} open` : `${x.doors[0]} open`]]);
    if (l) last.set([level != null && `Fuel ${level}%`, `${l.miles} mi`, fmtWhen(l.t)], [
      ["Fuel left", or(level, "%")], ["Fuel used", l.gallons == null ? "–" : `${l.gallons.toFixed(2)} gal`],
      ["Average mpg", or(l.mpg)], ["Distance", `${l.miles} mi`],
      ["Time", l.duration_s == null ? "–" : fmtDur(l.duration_s)], ["openpilot", or(l.engaged_pct, "%")],
      ["Average speed", or(l.avg_mph, " mph")], ["Top speed", or(l.max_mph, " mph")]]);
    note.textContent = !x.on && x.tank == null ? "Fuel and live values show up once you start the car." : "";
  };
  return { el, update };
}
// ---------- fuel page: tank level, fuel used and refuels, from every drive ----------
const REFUEL_PCT = 8; // the level swings a few percent by itself on hills
function fuelRefuels(drives) { // [{ t, from, to }]: the level went up between two drives (or with the car on)
  const out = [];
  drives.forEach((d, i) => { const p = drives[i - 1];
    if (p && d[2] - p[3] >= REFUEL_PCT) out.push({ t: d[0], from: p[3], to: Math.max(d[2], d[3]) });
    else if (d[3] - d[2] >= REFUEL_PCT) out.push({ t: d[1], from: d[2], to: d[3] }); });
  return out;
}
function levelSvg(drives, refuels, from, to, sel, onPick) {
  const W = 320, H = 150, L = 24, R = 6, top = 8, bottom = 18, ns = "http://www.w3.org/2000/svg";
  const mk = (tag, a, text) => { const e = document.createElementNS(ns, tag); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); if (text != null) e.textContent = text; return e; };
  const X = (t) => L + (W - L - R) * Math.min(1, Math.max(0, (t - from) / (to - from))), Y = (p) => top + (H - top - bottom) * (1 - p / 100);
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, style: "cursor:pointer" });
  for (const p of [0, 50, 100]) svg.append(mk("line", { x1: L, x2: W - R, y1: Y(p), y2: Y(p), stroke: "var(--track)", "stroke-width": 1 }), mk("text", { x: L - 4, y: Y(p) + 3, "text-anchor": "end", "font-size": 9, fill: "var(--sub)" }, p));
  const days = (to - from) / 86400, short = { month: "short", day: "numeric" };
  for (let i = 0; i < 4; i++) { const t = from + (to - from) * i / 3; svg.append(mk("text", { x: X(t), y: H - 4, "text-anchor": i === 0 ? "start" : i === 3 ? "end" : "middle", "font-size": 9, fill: "var(--sub)" },
    i === 3 ? "Today" : new Date(t * 1000).toLocaleDateString(undefined, days > 100 ? { month: "short" } : short))); }
  const before = drives.filter((d) => d[1] < from).pop(), shown = drives.filter((d) => d[1] >= from), pts = [];
  if (before) pts.push([from, before[3]]);
  for (const d of shown) { if (pts.length) pts.push([d[0], pts[pts.length - 1][1]]); pts.push([d[0], d[2]], [d[1], d[3]]); } // flat while parked, straight up at a refuel
  if (pts.length) {
    pts.push([to, pts[pts.length - 1][1]]);
    const line = pts.map(([t, p]) => `${X(t).toFixed(1)},${Y(p).toFixed(1)}`).join(" ");
    svg.append(mk("polygon", { points: `${X(pts[0][0]).toFixed(1)},${Y(0)} ${line} ${X(to)},${Y(0)}`, fill: "var(--accent)", opacity: .15 }), mk("polyline", { points: line, fill: "none", stroke: "var(--accent)", "stroke-width": 2, "stroke-linejoin": "round" }));
  }
  for (const r of refuels) if (r.t >= from) svg.append(mk("circle", { cx: X(r.t), cy: Y(r.to), r: 3.5, fill: "var(--green)" }));
  if (sel) svg.append(mk("line", { x1: X(sel[1]), x2: X(sel[1]), y1: top, y2: H - bottom, stroke: "var(--sub)", "stroke-width": 1, "stroke-dasharray": "3 3" }), mk("circle", { cx: X(sel[1]), cy: Y(sel[3]), r: 4, fill: "var(--accent)" }));
  svg.addEventListener("click", (e) => { const b = svg.getBoundingClientRect(), x = (e.clientX - b.left) / b.width * W; let best = null;
    for (const d of shown) if (!best || Math.abs(X(d[1]) - x) < Math.abs(X(best[1]) - x)) best = d; if (best) onPick(best); });
  return svg;
}
function fuelView() {
  const v = makeView("Fuel", "Settings"); v.append(h("h1", {}, "Fuel"));
  const stats = h("div", {}), chart = h("div", {}), list = h("div", {});
  let data = null, picked = null;
  const saved = (k, ok, d) => { try { const x = localStorage.getItem(k); return ok.includes(x) ? x : d; } catch (e) { return d; } };
  let show = saved("c4fuelShow", ["level", "used"], "level"), rg = saved("c4fuelRange", ["7d", "30d", "12m"], "30d");
  const seg = (opts, key, cur, set) => { const el = h("div", { class: "seg ctrl useg", style: "margin:0 0 10px" });
    for (const [k, lab] of opts) { const b = h("button", { class: cur === k ? "sel" : "" }, lab); el.append(b);
      b.addEventListener("click", () => { set(k); picked = null; try { localStorage.setItem(key, k); } catch (e) {} [...el.children].forEach((c) => { c.className = c === b ? "sel" : ""; }); draw(); }); }
    return el; };
  v.append(stats, seg([["level", "Tank Level"], ["used", "Fuel Used"]], "c4fuelShow", show, (k) => { show = k; }),
    h("div", { class: "chart" }, seg([["7d", "7D"], ["30d", "30D"], ["12m", "12M"]], "c4fuelRange", rg, (k) => { rg = k; }), chart), list);
  const mpg = (r) => (r[1] > 0 && r[2] >= .5 ? `${Math.round(r[2] / r[1])} mpg` : "");
  const used = (r) => [`${r[1].toFixed(1)} gal`, `${r[2].toFixed(1)} mi`, mpg(r)].filter(Boolean).join("  ·  ");
  function draw() {
    if (!data) return;
    const ds = data.drives, last = ds[ds.length - 1];
    if (!last) { stats.replaceChildren(h("div", { class: "card" }, h("div", { class: "empty" }, "The history starts with your next drive."))); chart.replaceChildren(); list.replaceChildren(); return; }
    const days = {}, today = localDay(new Date()); // like the data usage: [-, gallons, miles, -] per day
    for (const d of ds) { const k = localDay(new Date(d[1] * 1000)), r = days[k] = days[k] || [0, 0, 0, 0]; r[1] += d[4]; r[2] += d[5]; }
    const now = Date.now() / 1000, m30 = ds.filter((d) => d[1] > now - 30 * 86400).reduce((a, d) => [0, a[1] + d[4], a[2] + d[5]], [0, 0, 0]);
    const left = last[3] / 100 * data.tank_gal, mo = usageSum(days, (d) => d.startsWith(today.slice(0, 7)));
    const stat = (k, val, ...sub) => h("div", { class: "stat" }, h("div", { class: "k" }, k), h("div", { class: "v" }, val), ...sub.filter(Boolean).map((x) => h("div", { class: "d" }, x)));
    stats.replaceChildren(h("div", { class: "bigstats" },
      stat("In the tank", `${Math.round(last[3])}%`, `About ${left.toFixed(1)} gal`, m30[1] > .2 && `About ${Math.round(left * m30[2] / m30[1] / 5) * 5} mi`),
      stat(new Date().toLocaleDateString(undefined, { month: "long" }), `${mo[1].toFixed(1)} gal`, `${Math.round(mo[2])} mi`, mpg(mo))));
    const bk = usageBuckets(days, today, { k: rg }), rname = { "7d": "Last 7 days", "30d": "Last 30 days", "12m": "Last 12 months" }[rg];
    const refuels = fuelRefuels(ds), cap = h("div", { class: "cap" }), since = h("div", { class: "cap", style: "margin-top:2px" });
    if (show === "level") {
      const from = new Date(bk.from + "T00:00:00") / 1000, n = refuels.filter((r) => r.t >= from).length;
      chart.replaceChildren(levelSvg(ds, refuels, from, now, picked, (d) => { picked = picked === d ? null : d; draw(); }), cap, since);
      cap.textContent = picked ? `${fmtWhen(picked[1])}: ${Math.round(picked[3])}%` : `${rname}: ${plural(n, "refuel")}`;
      since.textContent = picked ? used([0, picked[4], picked[5]]) : "Tap the graph for a drive";
    } else {
      const ch = chartSvg(bk.list, today, (y) => { picked = picked && picked.k === y.k ? null : y; draw(); }), sel = picked && ch.list.find((y) => y.k === picked.k);
      const name = (y) => (y.monthly ? y.d.toLocaleDateString(undefined, { month: "long", year: "numeric" }) : y.k === today ? "Today" : y.d.toLocaleDateString(undefined, { weekday: "short", month: "short", day: "numeric" }));
      chart.replaceChildren(ch.svg, cap, since);
      cap.textContent = `${sel ? name(sel) : rname}: ${used(sel ? sel.r : bk.total)}`;
      since.textContent = `Counted since ${new Date(ds[0][0] * 1000).toLocaleDateString(undefined, { month: "short", day: "numeric" })}`;
    }
    const line = (t, d, val) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t), h("div", { class: "desc" }, d)), h("div", { class: "val" }, val));
    const rows = refuels.slice(-5).reverse().map((r) => line(fmtWhen(r.t), `${Math.round(r.from)}% → ${Math.round(r.to)}%`, `about ${((r.to - r.from) / 100 * data.tank_gal).toFixed(1)} gal`));
    list.replaceChildren(...(rows.length ? [h("div", { class: "group-title" }, "Refuels"), h("div", { class: "card" }, ...rows)] : []));
  }
  const loop = async () => {
    if (!v.isConnected) return;
    if (!document.hidden) try { data = await api("/api/vehicle/fuel"); if (!picked) draw(); } catch (e) { if (!data) stats.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); }
    setTimeout(loop, 30000);
  };
  if (pushView(v, [], "#/x/fuel")) loop();
}
function vehicleView() {
  const v = makeView("Vehicle", "Settings"); v.append(h("h1", {}, "Vehicle"));
  const hero = h("div", { class: "hero" }); const carCard = h("div", { class: "card" }); const capCard = h("div", { class: "card" }); const tires = h("div", {}), drive = driveSections();
  drive.el.hidden = true;
  v.append(hero, drive.el, tires, h("div", { class: "group-title" }, "Car"), carCard, h("div", { class: "group-title" }, "What this car supports"), capCard);
  let veh = null;
  const drawTires = () => tires.replaceChildren(...(veh && veh.tires ? [h("div", { class: "group-title" }, "Tires"), tiresCard(veh.tires, act)] : []));
  let last = Date.now(); // new pressures every 30 s while driving
  const fns = [tick(() => { if (document.hidden || Date.now() - last < 15000) return; last = Date.now(); if (!veh) return load(); api("/api/vehicle").then((r) => { veh = r; drawTires(); }).catch(() => {}); })];
  const load = async () => { try { veh = await api("/api/vehicle"); render(); } catch (e) { hero.replaceChildren(h("div", { class: "empty" }, netErr(e) ? "Couldn't reach your C4" : e.message)); } };
  const act = async (body) => { try { const r = await api("/api/vehicle", body); toast(ICONS.check, r.message); load(); } catch (e) { toast(ICONS.warn, netErr(e) ? "Couldn't reach your C4" : e.message, true); } };
  function picker() {
    const q = h("input", { type: "search", placeholder: "Search make, model or year", autocomplete: "off", style: "width:100%;border:0;outline:0;border-radius:10px;padding:10px 12px;background:var(--card);color:var(--text);font:inherit;margin-bottom:12px;-webkit-user-select:text;user-select:text" });
    const list = h("div", {});
    const draw = () => {
      const t = q.value.trim().toLowerCase().split(/\s+/).filter(Boolean);
      const hits = veh.cars.filter((c) => { const hay = `${c.name} ${c.make} ${c.model} ${c.platform} ${(c.year || []).join(" ")}`.toLowerCase(); return t.every((w) => hay.includes(w)); }).slice(0, 120);
      const groups = {};
      for (const c of hits) (groups[c.make] = groups[c.make] || []).push(c);
      list.replaceChildren(...Object.entries(groups).map(([make, cs]) => h("div", {}, h("div", { class: "group-title" }, make), h("div", { class: "card" }, cs.map((c) => {
        const r = h("button", { class: "row tap" + (c.name === veh.selected ? " sel" : "") }, h("div", { class: "body" }, h("div", { class: "title" }, c.name), h("div", { class: "desc mono" }, c.platform)), h("span", { class: "check", html: ICONS.check }));
        r.addEventListener("click", () => { closeSheet(); setTimeout(() => confirmSheet(`Use ${c.name}?`, veh.offroad ? "openpilot treats the car as this model from now on. Use it only if the car isn't recognized." : "Takes effect when the car is turned off.", "Use This Car", () => act({ action: "set", name: c.name })), 300); });
        return r;
      })))), hits.length ? null : h("div", { class: "empty" }, "No cars match."));
    };
    q.addEventListener("input", draw); draw();
    openSheet(h("div", {}, h("div", { class: "stitle" }, "Select your car"), h("div", { class: "sdesc" }, "Only needed if the car isn't recognized automatically"), q, list));
    setTimeout(() => q.focus(), 350);
  }
  function render() {
    const x = veh, c = x.caps || {};
    drawTires();
    const name = x.selected || x.detected || "No car detected yet";
    const cx5 = (x.selected ? x.selected_platform : x.detected) === "MAZDA_CX5_2022";
    hero.replaceChildren(cx5 ? h("div", { class: "appicon cx5", html: cx5Front("page") }) : h("div", { class: "appicon", style: "background:linear-gradient(135deg,#ff6b22,#ff9f0a)", html: ICONS.vehicle }),
      h("div", { class: "htitle" }, name), h("div", { class: "hsub" }, x.selected ? `Selected manually · ${x.selected_platform}` : x.detected ? "Detected automatically" : "Drive once to detect the car"));
    const pick = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, x.selected ? "Change car" : "Select car manually")), h("div", { class: "val" }, x.selected ? "" : "Auto"), h("span", { class: "chev", html: CHEV }));
    pick.addEventListener("click", picker);
    const rows = [h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Detected")), h("div", { class: "val mono" }, x.detected || "–")), pick];
    if (x.selected) { const clr = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, "Use detected car")));
      clr.addEventListener("click", () => confirmSheet("Use the detected car?", "openpilot goes back to recognizing the car by itself.", "Use Detected", () => act({ action: "clear" }))); rows.push(clr); }
    carCard.replaceChildren(...rows);
    const yes = (b) => h("span", { class: "tag " + (b ? "green" : "") }, b ? "Yes" : "No");
    const cap = (t, b) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t)), yes(!!b));
    capCard.replaceChildren(cap("openpilot gas & brake (alpha)", c.alpha_long_available || c.has_longitudinal_control), cap("Using openpilot gas & brake now", c.has_longitudinal_control && !c.stock_longitudinal),
      cap("Blind spot monitoring", c.has_bsm), cap("Stop and go", c.has_stop_and_go), cap("Car's own speed limit", c.has_speed_limit),
      h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, "Steering control")), h("div", { class: "val" }, c.steer_control_type || "–")));
  }
  // the car brand's settings, wherever the C4 menu keeps them
  const brand = (state.caps.brand || "").toLowerCase();
  if (brand) {
    for (const p of schema.panels) for (const sec of p.sections || [])
      if ((sec.title || "").toLowerCase() === brand) { const b = sectionBlock({ ...sec, title: `${sec.title} settings` }, [], p.label, false); v.append(b.el); fns.push(...b.fns); }
    const vs = (schema.vehicle_settings || {})[brand];
    if (vs) { const b = sectionBlock({ items: vs.items || [], title: vs.title, description: vs.description }, [], "Vehicle", false); v.append(b.el); fns.push(...b.fns); }
  }
  let shown = null, fails = 0;
  const liveLoop = async () => { // every second while the car is on
    if (!v.isConnected) return;
    let on = false;
    if (!document.hidden && stack[stack.length - 1].el === v && veh && veh.tires) try { const x = await api("/api/vehicle/live"); on = x.on; shown = x; fails = 0; drive.update(x); drive.el.hidden = false; } catch (e) { on = !!shown && shown.on && ++fails < 3; if (shown && !on) drive.update({ ...shown, on: false }); } // no old values as live
    setTimeout(liveLoop, on || !veh ? 1000 : 5000);
  };
  if (pushView(v, fns, "#/x/vehicle")) load().then(liveLoop);
}

// ---------- boot ----------
// ---------- settings backup, settings history, drive reports, notifications ----------
const HIST_ICON = P('<circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/>');
const BELL_ICON = P('<path d="M6 8a6 6 0 0 1 12 0c0 7 3 9 3 9H3s3-2 3-9"/><path d="M10.3 21a1.94 1.94 0 0 0 3.4 0"/>');
const errText = (e) => (netErr(e) ? "Couldn't reach your C4" : e.message);
function fmtSetting(key, v) { // a setting's value the way its row shows it
  const it = findItem(key);
  if (typeof v === "boolean" || (it && it.widget === "toggle")) return isOn(v) ? "On" : "Off";
  const o = it && (it.options || []).find((x) => eq(x.value, v)); if (o) return o.label;
  if (v === null || v === undefined || v === "") return "–";
  if (typeof v === "object") return "changed";
  const n = num(v); if (n !== null && it) { const u = unitText(it.unit); return fmtNum(n, it.step) + (u ? ` ${u}` : ""); }
  const s = String(v); return s.length > 40 ? s.slice(0, 40) + "…" : s;
}
function fmtDur(s) { const m = Math.round((s || 0) / 60); return m < 60 ? `${m} min` : `${Math.floor(m / 60)} h ${m % 60} min`; }
const plural = (n, w) => `${n} ${w}${n === 1 ? "" : "s"}`;

function backupView() {
  const v = makeView("Backup & Restore", "Settings"); v.append(h("h1", {}, "Backup & Restore"));
  const save = h("button", { class: "btn" }, "Save Backup"), restore = h("button", { class: "btn secondary", style: "margin-top:10px" }, "Restore from Backup…");
  const file = h("input", { type: "file", accept: ".json,application/json", style: "display:none" });
  const undoWrap = h("div", {}), pnote = h("div", { class: "group-desc", style: "text-align:center" });
  const savedWrap = h("div", {});
  v.append(h("div", { class: "group-desc", style: "margin-top:4px" }, "Saves every setting, your Konik, comma and Mapbox logins and the hotspot password to a file on this phone. After a reflash, restore it here. Keep the file private: it holds your logins."),
    save, restore, file, pnote, undoWrap, savedWrap);
  let saved = null;
  const loadSaved = async () => { try { saved = await api("/api/backup?list=1"); } catch (e) { saved = saved || { error: errText(e) }; } renderSaved(); };
  const renderSaved = () => {
    const list = (saved && saved.backups) || [], parked = !!state.values.IsOffroad;
    const rows = list.map((b) => {
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, b.created ? new Date(b.created).toLocaleString() : b.id),
        h("div", { class: "desc" }, [plural(b.count, "setting"), b.hotspot ? "hotspot password" : "", b.commit ? `version ${b.commit.slice(0, 7)}` : ""].filter(Boolean).join(" · "))));
      r.addEventListener("click", () => {
        const res = h("button", { class: "row tap", style: "justify-content:center;font-weight:600" }, parked ? "Restore" : "Restore (turn the car off first)");
        const del = h("button", { class: "row tap", style: "justify-content:center;color:var(--red);font-weight:600" }, "Delete");
        const no = h("button", { class: "row tap", style: "justify-content:center;font-weight:600" }, "Cancel");
        res.disabled = !parked;
        res.addEventListener("click", async () => { closeSheet(); try { const x = await api("/api/backup", { action: "restore_saved", id: b.id }); loadStatus(); prefetch(); restartAsk(x.message); } catch (e) { toast(ICONS.warn, errText(e), true); } });
        del.addEventListener("click", async () => { closeSheet(); try { const x = await api("/api/backup", { action: "delete_saved", id: b.id }); toast(ICONS.check, x.message); } catch (e) { toast(ICONS.warn, errText(e), true); } loadSaved(); });
        no.addEventListener("click", closeSheet);
        openSheet(h("div", {}, h("div", { class: "stitle" }, "Backup on the C4"), h("div", { class: "sdesc" }, `${plural(b.count, "setting")} from ${b.created ? new Date(b.created).toLocaleString() : b.id}. Restoring keeps your current settings so you can undo.`),
          h("div", { class: "card" }, res, del), h("div", { class: "card", style: "margin-top:10px" }, no)));
      });
      return r;
    });
    const empty = !saved ? "Loading…" : saved.error ? saved.error : "No backups on the C4 yet. Save Backup keeps a copy here too.";
    savedWrap.replaceChildren(h("div", { class: "group-title" }, "Saved on the C4"), h("div", { class: "card" }, ...(rows.length ? rows : [h("div", { class: "row" }, h("div", { class: "body desc" }, empty))])),
      h("div", { class: "group-desc" }, `The C4 keeps the last ${(saved && saved.max) || 10}. A reflash erases them: keep the phone file too.`));
  };
  const restartAsk = (msg) => confirmSheet("Restart the C4?", `${msg} Some settings only take effect after a restart.`, "Restart Now", () => api("/api/device", { action: "reboot" }).then((r) => toast(ICONS.check, r.message), (e) => toast(ICONS.warn, errText(e), true)));
  const loadStatus = async () => {
    let st = null; try { st = await api("/api/backup?status=1"); } catch (e) {}
    undoWrap.replaceChildren();
    if (st && st.undo) {
      const u = h("button", { class: "btn secondary", style: "margin-top:22px" }, "Undo Last Restore");
      u.addEventListener("click", () => confirmSheet("Undo the restore?", `Puts back the settings you had before it (saved ${new Date(st.undo).toLocaleString()}).`, "Undo Restore", async () => {
        try { const r = await api("/api/backup", { action: "undo_restore" }); loadStatus(); restartAsk(r.message); } catch (e) { toast(ICONS.warn, errText(e), true); } }));
      undoWrap.append(u);
    }
  };
  // fetched when the page opens: iPhone only shows the share sheet straight from a tap, not after a network wait
  let latest = null; const prefetch = () => api("/api/backup").then((d) => { latest = d; }, () => {});
  const download = (blob, name, n) => { const url = URL.createObjectURL(blob), a = h("a", { href: url, download: name }); document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 10000); toast(ICONS.check, `Backup downloaded (${n} settings)`); };
  save.addEventListener("click", async () => {
    let data = latest;
    if (!data) { try { data = await api("/api/backup"); } catch (e) { return toast(ICONS.warn, errText(e), true); } }
    api("/api/backup", { action: "save_device" }).then(loadSaved, (e) => toast(ICONS.warn, `Not saved on the C4: ${errText(e)}`, true)); // not awaited: the share sheet must open straight from the tap
    const n = Object.keys(data.params).length, name = `c4-settings-${new Date().toISOString().slice(0, 10)}.json`;
    const blob = new Blob([JSON.stringify(data, null, 1)], { type: "application/json" }), f = new File([blob], name, { type: "application/json" });
    if (!(navigator.canShare && navigator.canShare({ files: [f] }))) return download(blob, name, n);
    try { await navigator.share({ files: [f] }); toast(ICONS.check, `Backup saved (${n} settings)`); } // share sheet -> Save to Files
    catch (e) { if (e.name !== "AbortError") download(blob, name, n); }
    prefetch();
  });
  restore.addEventListener("click", () => { file.value = ""; file.click(); });
  file.addEventListener("change", async () => {
    const f = file.files && file.files[0]; if (!f) return;
    let data = null; try { data = JSON.parse(await f.text()); } catch (e) {}
    if (!data || data.format !== "c4-settings-backup" || !data.params || typeof data.params !== "object") return toast(ICONS.warn, "This isn't a C4 settings backup", true);
    const when = data.created ? new Date(data.created).toLocaleString() : "unknown date", dev = data.device || {};
    confirmSheet("Restore this backup?", `${Object.keys(data.params).length} settings${data.hotspot ? " and the hotspot password" : ""} from ${when}${dev.commit ? ` (version ${dev.commit.slice(0, 7)})` : ""}. Your current settings are kept so you can undo.`, "Restore", async () => {
      try { const r = await api("/api/backup", { action: "restore", backup: data }); loadStatus(); prefetch(); restartAsk(r.message); } catch (e) { toast(ICONS.warn, errText(e), true); }
    });
  });
  const upd = () => { const parked = !!state.values.IsOffroad; restore.disabled = !parked; pnote.textContent = parked ? "" : "Turn the car off to restore."; };
  if (pushView(v, [upd], "#/d/backup")) { upd(); loadStatus(); prefetch(); renderSaved(); loadSaved(); }
}

function batteryView() { // car battery over the last 48 h, with the voltage the C4 turns itself off at
  const v = makeView("Car Battery", "Settings"); v.append(h("h1", {}, "Car Battery")); // back names the page it came from (Health, or any tab a notification opened it on)
  const hero = h("div", { class: "hero" }), readout = h("div", { class: "desc", style: "min-height:18px;margin:4px 2px" }), chart = h("div", { class: "card", style: "padding:10px 8px 6px" });
  const table = h("details", { style: "margin:10px 2px" });
  // when the C4 turns itself off while parked (Settings › Device): Minimum Battery Voltage and Max Time Offroad
  const rulesSub = h("div", { class: "desc" }), rules = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, "Turns itself off"), rulesSub),
    h("div", { class: "val", style: "color:var(--accent)" }, "Change ›"));
  rules.addEventListener("click", () => { // just the two rules (the rest of Settings › Device has nothing to do with the battery)
    const items = ["CustomShutdownVoltage", "MaxTimeOffroad"].map(findItem).filter(Boolean);
    const rv = makeView("Turns Itself Off", "Car Battery"); rv.append(h("h1", {}, "Turns Itself Off"));
    const b = sectionBlock({ items, description: "While parked, the C4 turns itself off at whichever comes first. Also in Settings › Device." }, [], "Car Battery", false); rv.append(b.el);
    if (pushView(rv, b.fns, null) && !IOS_APP) history.pushState({ depth: stack.length }, "", location.hash);
  });
  const rulesUpd = () => {
    const volts = parseFloat(val("CustomShutdownVoltage") ?? 11.8), mins = parseInt(val("MaxTimeOffroad") ?? 1800, 10), parts = [];
    if (volts >= 11.8) parts.push(`at ${volts.toFixed(1)} V`);
    if (mins > 0) parts.push(`after ${mins % 60 ? (mins < 60 ? `${mins} min` : `${(mins / 60).toFixed(1)} h`) : `${mins / 60} h`} parked`);
    const txt = parts.join(", or "); rulesSub.textContent = txt ? txt[0].toUpperCase() + txt.slice(1) : "Never (both rules are off)";
  };
  v.append(hero, h("div", { class: "card" }, rules), h("div", { class: "group-title" }, "Last 48 hours"), readout, chart, table,
    h("div", { class: "group-desc" }, "Measured by the C4 once a minute. The shaded parts are drives (the alternator charges the battery). While parked the battery slowly drains; at the dashed line the C4 turns itself off to protect it."));
  // battery health: one reading 30 min after each drive of 15 min or more (battery.py), 90 days
  const hTitle = h("div", { class: "group-title" }, "Battery health · 90 days"), hSum = h("div", { class: "desc", style: "min-height:18px;margin:4px 2px" }), hChart = h("div", { class: "card", style: "padding:10px 8px 6px", hidden: true });
  const hNote = h("div", { class: "group-desc" }, "Read 30 min after each drive of 15 min or more, so the days compare. A slow drop over weeks is an aging battery. Cold weather lowers it too, so compare weeks, not days.");
  v.append(hTitle, hSum, hChart, hNote);
  let hSig = "";
  function healthRender(H) {
    const s = JSON.stringify(H); if (s === hSig) return; hSig = s;
    const P = H.filter((x) => x[1] != null), now = Date.now() / 1000, day = 86400;
    const early = H.filter((x) => x[1] == null && now - x[0] <= 30 * day).length;
    const avg = (a, b) => { const xs = P.filter((x) => now - x[0] > a * day && now - x[0] <= b * day).map((x) => x[1]); return xs.length >= 5 ? xs.reduce((m, x) => m + x, 0) / xs.length : null; };
    const a = avg(0, 30), b = avg(30, 60);
    const earlyTxt = early ? ` The C4 turned off before the reading after ${plural(early, "drive")} in the last 30 days (battery too low).` : "";
    if (!P.length) { hSum.textContent = "No readings yet. One comes 30 min after each drive of 15 min or more." + earlyTxt; hChart.replaceChildren(); hChart.hidden = true; return; }
    hChart.hidden = false;
    hSum.textContent = (a != null && b != null ? `Last 30 days ${a.toFixed(2)} V · the 30 before ${b.toFixed(2)} V (${a - b >= 0 ? "+" : "−"}${Math.abs(a - b).toFixed(2)} V).` : `${plural(P.length, "reading")} so far. The 30-day comparison needs 5 in each month.`) + earlyTxt;
    const W = 340, Hh = 130, L = 34, R = 8, T = 8, B = 20, t1 = now, t0 = Math.min(P[0][0], now - 14 * day);
    const vs = P.map((x) => x[1]), lo = Math.floor((Math.min(...vs) - 0.05) * 10) / 10, hi = Math.ceil((Math.max(...vs) + 0.05) * 10) / 10;
    const X = (t) => L + ((t - t0) / Math.max(1, t1 - t0)) * (W - L - R), Y = (x) => T + (1 - (x - lo) / Math.max(0.1, hi - lo)) * (Hh - T - B);
    const ns = "http://www.w3.org/2000/svg", svg = document.createElementNS(ns, "svg"); svg.setAttribute("viewBox", `0 0 ${W} ${Hh}`); svg.style.cssText = "width:100%;display:block;touch-action:pan-y";
    const mk = (tag, at, txt) => { const e = document.createElementNS(ns, tag); for (const [k, x] of Object.entries(at)) e.setAttribute(k, x); if (txt != null) e.textContent = txt; svg.append(e); return e; };
    const ystep = hi - lo > 1 ? 0.5 : hi - lo > 0.4 ? 0.2 : 0.1;
    for (let y = Math.ceil(lo / ystep - 1e-6) * ystep; y <= hi + 1e-6; y += ystep) { mk("line", { x1: L, x2: W - R, y1: Y(y), y2: Y(y), stroke: "var(--track)", "stroke-width": 0.5 }); mk("text", { x: L - 4, y: Y(y) + 3, "text-anchor": "end", "font-size": 9, fill: "var(--sub)" }, y.toFixed(1)); }
    const span = t1 - t0, step = span > 45 * day ? 30 : span > 20 * day ? 14 : 7;
    for (let k = 0; k * step * day <= span; k++) { const t = t1 - k * step * day; mk("text", { x: Math.max(L + 14, X(t)), y: Hh - 6, "text-anchor": k ? "middle" : "end", "font-size": 9, fill: "var(--sub)" }, k ? new Date(t * 1000).toLocaleDateString(undefined, { month: "short", day: "numeric" }) : "today"); }
    P.forEach((x) => mk("circle", { cx: X(x[0]), cy: Y(x[1]), r: 4, fill: "var(--accent)", stroke: "var(--card)", "stroke-width": 2 }));
    const ring = mk("circle", { r: 7, fill: "none", stroke: "var(--sub)", "stroke-width": 1.5, visibility: "hidden" });
    const hover = (e) => {
      const r = svg.getBoundingClientRect(), px = ((e.clientX - r.left) / r.width) * W; let best = P[0];
      for (const x of P) if (Math.abs(X(x[0]) - px) < Math.abs(X(best[0]) - px)) best = x;
      ring.setAttribute("cx", X(best[0])); ring.setAttribute("cy", Y(best[1])); ring.setAttribute("visibility", "visible");
      hSum.textContent = `${new Date(best[0] * 1000).toLocaleDateString(undefined, { weekday: "short", month: "short", day: "numeric" })} · ${best[1].toFixed(2)} V · after a ${best[2]} min drive`;
    };
    svg.addEventListener("pointermove", hover); svg.addEventListener("pointerdown", hover);
    hChart.replaceChildren(svg);
  }
  let data = null, sig = "";
  const when = (t) => new Date(t * 1000).toLocaleString(undefined, { weekday: "short", hour: "numeric", minute: "2-digit" });
  function render() {
    const s = JSON.stringify(data); if (s === sig) return; sig = s;
    if (data.error) return hero.replaceChildren(h("div", { class: "empty" }, data.error));
    const S = data.samples || [], lim = data.limit, last = S[S.length - 1];
    if (!S.length) { hero.replaceChildren(h("div", { class: "empty" }, "No readings yet. The C4 records the car battery once a minute from this update on.")); chart.replaceChildren(); table.replaceChildren(); healthRender(data.health || []); return; }
    const left = data.hours == null ? (last[2] ? "Charging (driving)" : "Not dropping right now") : data.hours < 1 ? `About ${Math.round(data.hours * 60)} min until ${lim.toFixed(1)} V at this rate` : `About ${data.hours.toFixed(1)} h until ${lim.toFixed(1)} V at this rate`;
    const inTxt = (sec) => sec < 60 ? "less than a minute" : fmtDur(sec).replace(/ h 0 min$/, " h");
    const off = data.off_in == null ? null : data.off_by === "time" ? `Turns off in about ${inTxt(data.off_in)} · ${fmtDur((parseInt(val("MaxTimeOffroad") ?? 1800, 10) || 0) * 60).replace(/ h 0 min$/, " h")} parked limit`
      : `Turns off in about ${inTxt(data.off_in)} · battery reaches ${lim.toFixed(1)} V at this rate`;
    hero.replaceChildren(h("div", { class: "tv", style: "font-size:34px" }, `${last[1].toFixed(2)} V`), h("div", { class: "desc" }, off || (lim ? left : "Low-battery turn-off is off")));
    healthRender(data.health || []);
    const W = 340, H = 170, L = 34, R = 6, T = 8, B = 20, t0 = Math.min(S[0][0], last[0] - 6 * 3600), t1 = last[0];
    // the scale fits the parked readings (the drain is what matters); charging on drives runs off the top, inside its shaded band
    const parked = S.filter((x) => !x[2]).map((x) => x[1]), vs = (parked.length ? parked : S.map((x) => x[1])).concat(lim ? [lim] : []);
    const lo = Math.floor((Math.min(...vs) - 0.15) * 10) / 10, hi = Math.ceil((Math.max(...vs) + 0.05) * 10) / 10;
    const X = (t) => L + ((t - t0) / Math.max(1, t1 - t0)) * (W - L - R), Y = (val) => T + (1 - (Math.min(hi, Math.max(lo, val)) - lo) / (hi - lo)) * (H - T - B);
    const ns = "http://www.w3.org/2000/svg", svg = document.createElementNS(ns, "svg"); svg.setAttribute("viewBox", `0 0 ${W} ${H}`); svg.style.cssText = "width:100%;display:block;touch-action:pan-y";
    const mk = (tag, a, txt) => { const e = document.createElementNS(ns, tag); for (const [k, val] of Object.entries(a)) e.setAttribute(k, val); if (txt != null) e.textContent = txt; svg.append(e); return e; };
    for (let i = 0; i < S.length; i++) if (S[i][2]) { let j = i; while (j + 1 < S.length && S[j + 1][2] && S[j + 1][0] - S[j][0] <= 600) j++; mk("rect", { x: X(S[i][0]), y: T, width: Math.max(1.5, X(S[j][0] + 300) - X(S[i][0])), height: H - T - B, fill: "var(--track)" }); i = j; }
    const ystep = hi - lo > 1 ? 0.5 : hi - lo > 0.4 ? 0.2 : 0.1;
    for (let y = Math.ceil(lo / ystep) * ystep; y <= hi + 1e-6; y += ystep) { mk("line", { x1: L, x2: W - R, y1: Y(y), y2: Y(y), stroke: "var(--track)", "stroke-width": 0.5 }); mk("text", { x: L - 4, y: Y(y) + 3, "text-anchor": "end", "font-size": 9, fill: "var(--sub)" }, y.toFixed(1)); }
    for (let day = new Date(t0 * 1000); day.getTime() / 1000 <= t1; day.setHours(day.getHours() + 1, 0, 0, 0)) { // local midnight = weekday, noon = "noon"
      const hr = day.getHours(), t = day.getTime() / 1000; if ((hr !== 0 && hr !== 12) || t < t0) continue;
      mk("line", { x1: X(t), x2: X(t), y1: T, y2: H - B, stroke: "var(--track)", "stroke-width": hr ? 0.5 : 1 });
      mk("text", { x: X(t), y: H - 6, "text-anchor": "middle", "font-size": 9, fill: "var(--sub)" }, hr ? "noon" : day.toLocaleDateString(undefined, { weekday: "short" }));
    }
    if (lim) { mk("line", { x1: L, x2: W - R, y1: Y(lim), y2: Y(lim), stroke: "var(--sub)", "stroke-width": 1, "stroke-dasharray": "4 3" }); mk("text", { x: W - R, y: Y(lim) + 11, "text-anchor": "end", "font-size": 9, fill: "var(--sub)" }, `C4 turns off ${lim.toFixed(1)} V`); }
    let d = ""; S.forEach((x, i) => { d += `${i && x[0] - S[i - 1][0] <= 600 ? "L" : "M"}${X(x[0]).toFixed(1)},${Y(x[1]).toFixed(1)}`; });
    mk("path", { d, fill: "none", stroke: "var(--accent)", "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" });
    const cross = mk("line", { y1: T, y2: H - B, stroke: "var(--sub)", "stroke-width": 1, visibility: "hidden" }), dot = mk("circle", { r: 4, fill: "var(--accent)", stroke: "var(--card)", "stroke-width": 2, visibility: "hidden" });
    const hover = (e) => { // crosshair: the nearest reading to the finger or pointer
      const r = svg.getBoundingClientRect(), px = ((e.clientX - r.left) / r.width) * W; let best = S[0];
      for (const x of S) if (Math.abs(X(x[0]) - px) < Math.abs(X(best[0]) - px)) best = x;
      cross.setAttribute("x1", X(best[0])); cross.setAttribute("x2", X(best[0])); dot.setAttribute("cx", X(best[0])); dot.setAttribute("cy", Y(best[1]));
      cross.setAttribute("visibility", "visible"); dot.setAttribute("visibility", "visible");
      readout.textContent = `${when(best[0])} · ${best[1].toFixed(2)} V${best[2] ? " · driving" : ""}`;
    };
    svg.addEventListener("pointermove", hover); svg.addEventListener("pointerdown", hover);
    chart.replaceChildren(svg); readout.textContent = "Touch the chart to read a time.";
    const hourly = S.filter((x, i) => i === S.length - 1 || Math.floor(x[0] / 3600) !== Math.floor(S[i + 1][0] / 3600)).reverse();
    table.replaceChildren(h("summary", { class: "desc" }, "Readings by hour"), h("div", { class: "card" }, ...hourly.map((x) => h("div", { class: "row" },
      h("div", { class: "body" }, h("div", { class: "title" }, when(x[0]))), h("div", { class: "val" }, `${x[1].toFixed(2)} V${x[2] ? " · driving" : ""}`)))));
  }
  const load = async () => { try { data = await api("/api/battery"); } catch (e) { if (!data) data = { error: errText(e) }; } render(); };
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, 60000); };
  if (pushView(v, [rulesUpd], "#/d/battery")) { rulesUpd(); loop(); }
}

function historyView() {
  const v = makeView("Settings History", "Settings"); v.append(h("h1", {}, "Settings History"));
  const wrap = h("div", {}); v.append(wrap);
  const SRC = { phone: "Phone", c4: "C4 or car", restore: "Restore", undo: "Undo" };
  let data = null, sig = "";
  const load = async () => { try { data = await api("/api/history"); } catch (e) { if (!data) data = { error: errText(e) }; } render(); };
  const row = (e) => {
    const title = keyTitles[e.key] || data.titles?.[e.key] || e.key;
    const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, title), h("div", { class: "desc" }, `${fmtSetting(e.key, e.old)} → ${fmtSetting(e.key, e.new)}`)),
      h("div", { class: "val", style: "font-size:13px;text-align:right;line-height:1.35" }, new Date(e.t * 1000).toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" }), h("br"), SRC[e.source] || e.source));
    r.addEventListener("click", () => confirmSheet(`Undo “${title}”?`, `Sets it back to ${fmtSetting(e.key, e.old)}.`, "Undo", async () => {
      try { const x = await api("/api/history", { action: "undo", id: e.id }); toast(ICONS.check, x.message || `${title}: ${fmtSetting(e.key, e.old)}`); } catch (err) { toast(ICONS.warn, errText(err), true); }
      load();
    }));
    return r;
  };
  function render() {
    const s = JSON.stringify(data); if (s === sig) return; sig = s;
    if (data.error) return wrap.replaceChildren(h("div", { class: "empty" }, data.error));
    data.entries = data.entries.filter((e) => fmtSetting(e.key, e.old) !== fmtSetting(e.key, e.new)); // e.g. 0 -> false
    if (!data.entries.length) return wrap.replaceChildren(h("div", { class: "empty" }, "No changes yet. Changes made here, on the C4 screen or with the car's buttons show up here."));
    const groups = new Map(); for (const e of data.entries) { const k = dayLabel(e.t); if (!groups.has(k)) groups.set(k, []); groups.get(k).push(e); }
    wrap.replaceChildren(...[...groups].flatMap(([day, es]) => [h("div", { class: "group-title" }, day), h("div", { class: "card" }, ...es.map(row))]));
  }
  const loop = async () => { if (!v.isConnected) return; if (!document.hidden) await load(); setTimeout(loop, 5000); };
  if (pushView(v, [], "#/d/history")) loop();
}

function reportLine(d) { // one line under a drive in the lists
  const r = d.report; if (!r) return null;
  return h("div", { class: "desc", style: "-webkit-line-clamp:1" }, r.miles < 0.1 ? "Didn't move" : `${r.miles} mi · openpilot ${r.ring ? ringShare(r.ring) : r.engaged_pct}%`); // the ring's number, so both say the same
}
function driveStrip(d) { // the drive's timeline in small (drive_report.strip)
  const s = d.report && d.report.strip; if (!s) return null;
  const runs = s.match(/(.)\1*/g); let at = 0;
  return h("div", { class: "ebar", role: "img", "aria-label": "Who drove over the drive" }, ...runs.map((x) => { const i = h("i", { style: `left:${at}%;width:${x.length}%;border-radius:0;background:${[...ST_COLORS, "#ff9f0a"][x[0]]}` }); at += x.length; return i; }));
}
function openDrive(d) { return driveView(d); }
const EV = { steer: ["You steered", "#ff9f0a"], gas: ["You pressed the gas", "#ff9f0a"], off: ["Disengaged", "#8e8e93"], warn: ["Warning", "#ffd60a"], brake: ["Hard brake", "#ff453a"] }; // drive timeline
function ringPct(N, x) { const tot = Object.values(N).reduce((a, y) => a + y, 0); return tot ? Math.round((100 * x) / tot) : 0; }
function ringShare(N) { return ringPct(N, N.both + N.steer + N.cruise + N.stop); } // % of the drive with openpilot on
function ringSvg(parts, tot) { // parts: [name, seconds, color]
  const R = 42, C = 2 * Math.PI * R, gap = parts.filter((p) => p[1] > 0).length > 1 ? 2 : 0; let at = 0;
  const arcs = parts.map(([, x, color]) => { if (x <= 0) return ""; const len = (x / tot) * C, a = `<circle cx="55" cy="55" r="${R}" fill="none" stroke="${color}" stroke-width="13" stroke-dasharray="${Math.max(1, len - gap)} ${C}" stroke-dashoffset="${-at}"/>`; at += len; return a; }).join("");
  return `<svg viewBox="0 0 110 110" aria-hidden="true"><g transform="rotate(-90 55 55)">${arcs}</g></svg>`;
}
function ringOp(N) { return [["Cruise + steering", N.both, ST_COLORS[2]], ["Steering only (MADS)", N.steer, "#bf5af2"], ...(N.cruise ? [["Cruise only", N.cruise, "#64d2ff"]] : []), ["Stopped, openpilot on", N.stop, ST_COLORS[1]]]; }
function miniRing(d) { // the drive page's ring in small, for the drive list (null: no report yet, or one from before the split)
  const N = d.report && d.report.ring, tot = N ? Object.values(N).reduce((a, x) => a + x, 0) : 0; if (!tot) return null;
  return h("div", { class: "ringm", role: "img", "aria-label": `openpilot on ${ringShare(N)}% of the drive` }, h("div", { html: ringSvg([...ringOp(N), ["", N.help, "#ff9f0a"], ["", N.you, "#8e8e93"]], tot) }), h("b", {}, String(ringShare(N))));
}
function reportRing(r) { // who drove, as a share of the drive's time (null: a report made before the timeline)
  const N = r.ring, T = N || r.times, tot = T ? Object.values(T).reduce((a, x) => a + x, 0) : 0; if (!tot) return null; // no ring: a report made before cruise was split out
  const o = r.overrides || { steer: 0, gas: 0 }, dur = (x) => (x < 60 ? `${x} s` : fmtDur(x));
  const helped = [o.steer ? `wheel ${o.steer}×` : "", o.gas ? `gas ${o.gas}×` : ""].filter(Boolean).join(", ");
  const op = N ? ringOp(N) : [[ST_NAMES[2], T.steer, ST_COLORS[2]], [ST_NAMES[1], T.on, ST_COLORS[1]]]; // the timeline's colors
  const parts = [...op, ["You helped", T.help, "#ff9f0a", helped], ["You drove", T.you, "#8e8e93"]];
  const ring = h("div", { class: "ring" }, h("div", { html: ringSvg(parts, tot) }), h("div", { class: "ringc" }, h("b", {}, `${N ? ringShare(N) : Math.round((T.steer / tot) * 100)}%`), h("span", {}, N ? "openpilot on" : "steering")));
  return h("div", { class: "card ringcard" }, ring, h("div", { class: "ringl" }, ...parts.map(([n, x, color, sub]) => h("div", {}, h("i", { style: `background:${color}` }), h("div", {}, n, sub ? h("small", {}, sub) : null), h("b", {}, dur(x))))));
}
async function reportSheet(route, title) {
  let r; try { r = await api(`/api/report?route=${encodeURIComponent(route)}`); } catch (e) { return toast(ICONS.warn, errText(e), true); }
  const tile = (k, val) => h("div", { class: "tile" }, h("div", { class: "tk" }, k), h("div", { class: "tv" }, val));
  const play = h("button", { class: "btn", style: "margin-top:0" }, "Open Drive Page");
  play.addEventListener("click", () => openDrivePage(route));
  const kids = [h("div", { class: "stitle" }, title || "Drive report")];
  noteOpened(`#/r/${route}`, true);
  if (r.error) { openSheet(h("div", {}, ...kids, h("div", { class: "empty" }, r.error), play)); $("#sheet").dataset.look = "1"; return; }
  const t0 = r.start_wall || r.start; // the C4 sends its checked start; start_wall is the log's own clock
  const at = (t) => (t0 ? new Date((t0 + t) * 1000).toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" }) : `${Math.floor(t / 60)} min in`);
  const ring = reportRing(r); if (ring) kids.push(ring);
  kids.push(h("div", { class: "tiles", style: "margin-bottom:14px" },
    tile("Distance", `${r.miles} mi`), tile("Time", fmtDur(r.duration_s)),
    tile("openpilot", `${r.ring ? ringShare(r.ring) : r.engaged_pct}%`), tile("Steering only", `${r.ring ? ringPct(r.ring, r.ring.steer) : r.mads_pct}%`),
    tile("Average", `${r.avg_mph} mph`), tile("Top speed", `${r.max_mph} mph`),
    ...(r.fuel ? [tile(`Fuel used${r.fuel.mpg != null ? ` · ${r.fuel.mpg} mpg` : ""}`, `${r.fuel.gallons.toFixed(2)} gal`), tile("Fuel level", `${r.fuel.start}% → ${r.fuel.end}%`)] : [])), play);
  const list = (titleTxt, rows) => rows.length ? [h("div", { class: "group-title" }, titleTxt), h("div", { class: "card" }, ...rows)] : [];
  const line = (t, d, v) => h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t), d ? h("div", { class: "desc" }, d) : null), v != null ? h("div", { class: "val" }, v) : null);
  kids.push(...list(`Disengagements · ${r.disengagements.length}`, r.disengagements.map((x) => line(x.reason, `${x.mph} mph`, at(x.t)))));
  const cap = (t) => t.charAt(0).toUpperCase() + t.slice(1);
  kids.push(...list("Warnings", r.alerts.map((a) => line(cap(a.text), a.status === "critical" ? "Critical" : "", a.count > 1 ? `${a.count}×` : at(a.first)))));
  kids.push(...list(`Hard braking · ${r.hard_brakes.length}`, r.hard_brakes.map((x) => line(`Hard brake at ${x.mph} mph`, `${Number(x.accel).toFixed(1)} m/s² · ${x.engaged ? "openpilot driving" : "you driving"}`, at(x.t)))));
  if (r.missing) kids.push(h("div", { class: "group-desc" }, `${plural(r.missing, "minute")} of this drive couldn't be read.`));
  openSheet(h("div", {}, ...kids));
  $("#sheet").dataset.look = "1";
}

// ---------- drive page: road video with the drive's data under it, synced (drives on the C4, parked) ----------
const ST_COLORS = ["#c7c7cc", "#0a84ff", "#30d158"], ST_NAMES = ["Driver", "Engaged, not steering", "openpilot steering"];
function mmss(s) { s = Math.max(0, Math.floor(s)); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`; }
function attachHls(vid, src, onErr) { // iPhone Safari plays HLS itself; elsewhere hls.js, served by the C4 (no CDN, works on the hotspot)
  let hls = null;
  vid.addEventListener("error", onErr);
  const native = !!vid.canPlayType("application/vnd.apple.mpegurl"); // Edge and Chrome say so too, but theirs stops with an error on a jump
  if (native && (/Apple/.test(navigator.vendor) || src.startsWith("/api/video/konik/"))) vid.src = src; // Konik's server lets no script load its video (no CORS)
  else {
    const go = () => { if (!window.Hls.isSupported() && native) { vid.src = src; return; } hls = new window.Hls(); hls.loadSource(src); hls.attachMedia(vid); hls.on(window.Hls.Events.ERROR, (_, x) => { if (x.fatal) onErr(); }); };
    if (window.Hls) go(); else { const sc = document.createElement("script"); sc.src = "/hls.min.js"; sc.onload = go; sc.onerror = onErr; document.head.append(sc); }
  }
  return () => { if (hls) { hls.destroy(); hls = null; } vid.pause(); vid.removeAttribute("src"); vid.load(); };
}
function driveView(d) { // d: a drive on the C4, or a cloud drive ({svc, fullname, ...}) that isn't
  const route = d.route, title = fmtWhen(d.start), cl = d.svc ? `&svc=${d.svc}` : "", qr = encodeURIComponent(d.svc ? d.fullname : route);
  const v = makeView(title, "Back");
  const mapWrap = h("div", {});
  v.append(h("h1", {}, title), h("div", { class: "group-desc", style: "margin:-8px 4px 14px" }, plural(d.segments, "saved segment")), mapWrap);
  // video card
  const vid = h("video", { playsinline: true, autoplay: true, muted: true, "webkit-playsinline": true, class: "dvid" }); vid.muted = true;
  const ovl = h("canvas", { class: "dovl", "aria-hidden": "true" });
  const frame = h("div", { class: "dframe" }, vid, ovl);
  let withUI = true;
  const footB = h("button", { class: "dbtn" }, "Footage"), uiB = h("button", { class: "dbtn sel" }, "Replay with UI");
  const setUI = (on) => { withUI = on; footB.classList.toggle("sel", !on); uiB.classList.toggle("sel", on); ovl.hidden = !on; };
  footB.addEventListener("click", () => setUI(false)); uiB.addEventListener("click", () => setUI(true));
  const segSel = h("select", { class: "dsel", "aria-label": "Segment" });
  const prevB = h("button", { class: "dbtn sq", "aria-label": "Previous segment" }, "◀"), nextB = h("button", { class: "dbtn sq", "aria-label": "Next segment" }, "▶");
  const tLbl = h("div", { class: "dtime mono" }, "0:00 / 0:00");
  const scrub = h("input", { type: "range", min: 0, max: 1, step: 0.1, value: 0, class: "dscrub", "aria-label": "Position" });
  const tline = h("div", { hidden: true }); // the whole drive in one bar, from its report
  const back10 = h("button", { class: "dbtn" }, "−10 s"), playB = h("button", { class: "dbtn" }, "Pause"), fwd10 = h("button", { class: "dbtn" }, "+10 s"), rateB = h("button", { class: "dbtn" }, "1×"), stopB = h("button", { class: "dbtn" }, "Stop");
  const note = h("div", { class: "group-desc", style: "margin:8px 2px 0" }, "Road camera preview");
  const expB = h("button", { class: "btn secondary", style: "margin-top:10px" }, "Export Segment");
  v.append(h("div", { class: "card dcard" }, h("div", { class: "drow dtabs" }, footB, uiB), h("div", { class: "drow" }, h("div", { class: "dtitle" }, "Segment"), h("div", { style: "flex:1" }), prevB, segSel, nextB), frame, tLbl, tline, scrub,
    h("div", { class: "dctl" }, back10, playB, fwd10, rateB, stopB), note, expB));
  const ringWrap = h("div", { style: "margin-top:14px" }); v.append(ringWrap); // who drove, from the report
  // driving data grid + strip charts
  const cell = (k) => { const val = h("div", { class: "dv mono" }, "–"); return { el: h("div", { class: "dk" }, h("div", {}, k), val), val }; };
  const G = { v: cell("Speed"), vc: cell("Set speed"), st: cell("openpilot"), sa: cell("Steering angle"), ot: cell("openpilot torque"), dt: cell("Driver torque"),
    la: cell("Lateral accel"), ld: cell("Lead car"), sl: cell("Speed limit"), ped: cell("Pedals") };
  const gMsg = h("div", { class: "desc", style: "padding:0 16px 12px", hidden: true });
  const cv = h("canvas", { class: "dchart", "aria-label": "Driving data, 10 seconds before to 5 seconds after now" });
  const legend = h("div", { class: "dlegend" }, ...ST_NAMES.map((n, i) => h("span", {}, h("i", { style: `background:${ST_COLORS[i]}` }), n)));
  v.append(h("div", { class: "group-title" }, "Driving data"), h("div", { class: "card" }, h("div", { class: "dgrid" }, ...Object.values(G).map((c) => c.el)), gMsg, cv,
    h("div", { class: "dlegend", style: "justify-content:space-between;padding-top:0" }, h("span", {}, "−10 s"), h("span", {}, "−5 s"), h("span", {}, "now"), h("span", {}, "+5 s")), legend));
  // logs & files
  const files = h("div", { class: "card" });
  v.append(h("div", { class: "group-title" }, "Logs & files"), files);
  if (d.report) { const rb = h("button", { class: "btn secondary" }, "Drive Report"); rb.addEventListener("click", () => reportSheet(route, title)); v.append(rb); }

  let vsegs = [], curSeg = -1, filesSeg = -1, lastDraw = 0, stop = () => {};
  const data = new Map(), loading = new Set();
  const vidTotal = () => (Number.isFinite(vid.duration) && vid.duration > 0 ? vid.duration : vsegs.length * 60); // the playlist's real length (a short last minute)
  const segAt = (T) => { const i = Math.min(vsegs.length - 1, Math.max(0, Math.floor(T / 60))); return [vsegs[i], T - i * 60]; };
  const startOf = (seg) => Math.max(0, vsegs.indexOf(seg)) * 60;
  const load = async (seg) => {
    if (seg == null || data.has(seg) || loading.has(seg)) return; loading.add(seg);
    try { data.set(seg, await api(`/api/segdata?route=${qr}&seg=${seg}${cl}`)); } catch (e) { data.set(seg, { error: errText(e), at: Date.now() }); }
    finally { loading.delete(seg); }
    for (const k of data.keys()) if (data.size > 6 && Math.abs(k - curSeg) > 1) data.delete(k);
  };
  const idx = (ts, t) => { let lo = 0, hi = ts.length - 1; while (lo < hi) { const m = (lo + hi + 1) >> 1; if (ts[m] <= t) lo = m; else hi = m - 1; } return lo; };
  const sgn = (x, dp = 0) => `${x > 0 ? "+" : x < 0 ? "−" : ""}${Math.abs(x).toFixed(dp)}`;
  const mph = (x) => `${Math.round(x * 2.237)} mph`;
  const fillFiles = (r) => {
    const rows = Object.entries(r.files || {}).map(([n, b]) => h("a", { class: "row tap", href: `/api/local/${encodeURIComponent(`${route}--${r.seg}`)}/${n.endsWith(".zst") ? n : `${n}.zst`}`, download: `${route}--${r.seg}--${n}` },
      h("div", { class: "body" }, h("div", { class: "title" }, n), h("div", { class: "desc" }, `Segment ${r.seg} · ${n.startsWith("q") ? "quick log" : "full log"}`)), h("div", { class: "val" }, fmtB(b))));
    for (const svc of ["comma", "konik"]) {
      const did = ((cloud || {})[svc] || {}).dongle_id, p = d.svc ? (d.svc === svc ? { done: d.segments, total: d.segments } : { done: 0 }) : driveProgress(svc, d);
      if (!did || !p.done) continue;
      const site = svc === "konik" ? "stable.konik.ai" : "connect.comma.ai";
      rows.push(h("a", { class: "row tap", href: `https://${site}/${encodeURIComponent(did)}/${encodeURIComponent(route)}`, target: "_blank", rel: "noopener noreferrer" },
        h("div", { class: "body" }, h("div", { class: "title", style: "color:var(--accent)" }, `Open in ${svc === "konik" ? "Konik" : "comma connect"}`), h("div", { class: "desc" }, `${p.done} of ${p.total} segments uploaded`))));
    }
    files.replaceChildren(...(rows.length ? rows : [h("div", { class: "empty" }, d.svc ? "This drive is only in the cloud." : "No log files on the C4 for this segment.")]));
  };
  const series = (seg, key, t0, t1) => { // [t relative to now-segment start, value] from this segment and loaded neighbours
    const out = [], i = vsegs.indexOf(seg);
    for (const j of [i - 1, i, i + 1]) {
      const r = data.get(vsegs[j]); if (j < 0 || !r || !r.cols || Math.abs(vsegs[j] - seg) !== Math.abs(j - i)) continue; const off = (j - i) * 60, ts = r.cols.t, ys = r.cols[key];
      for (let k = idx(ts, t0 - off); k < ts.length && ts[k] + off <= t1; k++) if (ts[k] + off >= t0) out.push([ts[k] + off, ys[k]]);
    }
    return out;
  };
  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim() || "#888";
  const STRIPS = [["Speed", [["v", "#30d158", 2.237], ["vc", "#8e8e93", 2.237, true]]], ["Steering angle", [["sa", "#bf5af2", 1]]], ["openpilot torque", [["ot", "#30d158", 1]]],
    ["Driver torque", [["dt", "#ff9f0a", 1]]], ["Lateral accel · wanted / actual", [["law", "#8e8e93", 1, true], ["laa", "#0a84ff", 1]]]];
  const drawCharts = (seg, t) => {
    const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, SH = 46, H = STRIPS.length * SH + 8;
    if (!W) return;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); cv.style.height = `${H}px`; }
    const c = cv.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
    const t0 = t - 10, t1 = t + 5, X = (x) => ((x - t0) / (t1 - t0)) * W;
    const sts = series(seg, "st", t0, t1); // engagement band on top
    for (let k = 0; k < sts.length; k++) { c.fillStyle = ST_COLORS[sts[k][1]] || "#888"; const a = X(sts[k][0]), b = k + 1 < sts.length ? X(sts[k + 1][0]) : X(Math.min(t1, sts[k][0] + 0.1)); c.fillRect(a, 0, b - a + 0.5, 4); }
    c.font = "11px -apple-system, system-ui, sans-serif"; c.textBaseline = "top";
    STRIPS.forEach(([name, lines], si) => {
      const y0 = 8 + si * SH, pts = lines.map(([k, , m]) => series(seg, k, t0, t1).filter((p) => p[1] != null).map(([a, b]) => [a, b * m]));
      const all = pts.flat().map((p) => p[1]); let lo = Math.min(...all), hi = Math.max(...all);
      if (!all.length) { lo = -1; hi = 1; } if (hi - lo < 1e-3) { lo -= 1; hi += 1; }
      const pad = (hi - lo) * 0.12, Y = (y) => y0 + SH - 6 - ((y - lo + pad) / (hi - lo + 2 * pad)) * (SH - 18);
      c.strokeStyle = css("--sep"); c.lineWidth = 1; c.beginPath(); c.moveTo(0, y0 + SH - 0.5); c.lineTo(W, y0 + SH - 0.5); c.stroke();
      c.fillStyle = css("--sub"); c.fillText(name, 4, y0 + 2);
      lines.forEach(([, color, , dash], li) => {
        c.strokeStyle = color; c.lineWidth = 1.6; c.setLineDash(dash ? [4, 3] : []); c.beginPath();
        let prevT = null; for (const [a, b] of pts[li]) { if (prevT == null || a - prevT > 0.5) c.moveTo(X(a), Y(b)); else c.lineTo(X(a), Y(b)); prevT = a; }
        c.stroke(); c.setLineDash([]);
      });
    });
    c.strokeStyle = css("--text"); c.globalAlpha = 0.5; c.lineWidth = 1; c.beginPath(); c.moveTo(X(t), 0); c.lineTo(X(t), H); c.stroke(); c.globalAlpha = 1;
  };
  const render = (seg, t) => {
    const r = data.get(seg);
    if (!r || !r.cols) {
      gMsg.hidden = !(r && r.error); gMsg.textContent = r && r.error ? r.error : ""; frame.style.borderColor = "transparent";
      if (r && r.error && Date.now() - r.at > 15000) data.delete(seg); // try again (the car may be parked now)
      return;
    }
    gMsg.hidden = true;
    if (filesSeg !== seg) { filesSeg = seg; fillFiles(r); }
    const c = r.cols, k = idx(c.t, t), g = (n) => c[n][k];
    const st = g("st");
    G.v.val.textContent = mph(g("v")); G.vc.val.textContent = g("vc") != null ? mph(g("vc")) : "–";
    G.st.val.replaceChildren(h("i", { class: "ddot", style: `background:${ST_COLORS[st]}` }), ST_NAMES[st]);
    G.sa.val.textContent = `${sgn(g("sa"), 1)}°`; G.ot.val.textContent = `${sgn(g("ot"))}%`; G.dt.val.textContent = sgn(g("dt"));
    G.la.val.textContent = `${sgn(g("law"), 2)} wanted · ${sgn(g("laa"), 2)} actual`;
    G.ld.val.textContent = g("ld") != null ? `${Math.round(g("ld") * 3.281)} ft · ${mph(g("lv"))}` : "None";
    G.sl.val.textContent = g("sl") != null ? mph(g("sl")) : "–";
    G.ped.val.textContent = [g("ped") & 1 ? "Gas" : "", g("ped") & 2 ? "Brake" : ""].filter(Boolean).join(" + ") || "—";
    frame.style.borderColor = st ? ST_COLORS[st] : "transparent";
    drawCharts(seg, t);
  };
  // timeline: who drove over the whole drive, with what happened on it; a tap jumps there, the arrows go from one event to the next
  let events = [], lineMark = () => {};
  const evT = (e) => startOf(e.seg) + Math.min(59.5, e.s), evAt = (e) => Math.max(0, evT(e) - 3); // the video starts a little before it
  const evText = (e) => [EV[e.k][0] + (e.text ? `: ${e.text}` : ""), e.dur ? `${e.dur} s` : "", `${e.mph} mph`, mmss(evT(e))].filter(Boolean).join(" · ");
  const loadLine = async () => {
    let r; try { r = await api(`/api/report?route=${encodeURIComponent(route)}`); } catch (e) { return; }
    const ring = reportRing(r); if (ring) ringWrap.replaceChildren(ring);
    const bar = (r.bar || []).filter((b) => vsegs.includes(b[0])).map((b) => [startOf(b[0]) + Math.min(60, b[1]), b[2]]); if (!bar.length) return;
    events = r.events.filter((e) => EV[e.k] && vsegs.includes(e.seg));
    const lc = h("canvas", { class: "dline", role: "img", "aria-label": `Drive timeline, ${plural(events.length, "event")}` }), info = h("div", { class: "dlinfo" });
    const pb = h("button", { class: "dbtn sq", "aria-label": "Previous event" }, "◀"), nb = h("button", { class: "dbtn sq", "aria-label": "Next event" }, "▶");
    let cur = -1, W = 0, lastT = 0;
    const X = (T) => (T / vidTotal()) * W;
    const pick = (i) => { cur = i; info.textContent = evText(events[i]); seek(evAt(events[i])); draw(); };
    const draw = () => {
      const dpr = window.devicePixelRatio || 1, H = 40; W = lc.clientWidth; if (!W) return;
      if (lc.width !== Math.round(W * dpr)) { lc.width = Math.round(W * dpr); lc.height = Math.round(H * dpr); }
      const c = lc.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
      c.save(); rrect(c, 0, 14, W, 20, 5); c.clip();
      bar.forEach(([a, st], i) => { const b = i + 1 < bar.length ? bar[i + 1][0] : vidTotal(); c.fillStyle = ST_COLORS[st]; c.fillRect(X(a), 14, X(b) - X(a) + 0.5, 20); });
      for (const e of events) if (e.dur) { c.fillStyle = EV[e.k][1]; c.fillRect(X(evT(e)), 14, Math.max(2, X(e.dur)), 20); }
      c.restore();
      for (const e of events) { // above the bar: triangle = warning, diamond = hard brake, square = disengaged
        if (e.dur) continue; const x = Math.max(5, Math.min(W - 5, X(evT(e)))); c.fillStyle = EV[e.k][1]; c.beginPath();
        if (e.k === "warn") { c.moveTo(x - 5, 11); c.lineTo(x, 2); c.lineTo(x + 5, 11); } else if (e.k === "brake") { c.moveTo(x, 1); c.lineTo(x + 5, 6.5); c.lineTo(x, 12); c.lineTo(x - 5, 6.5); } else c.rect(x - 4, 3, 8, 8);
        c.closePath(); c.fill(); c.strokeStyle = css("--card"); c.lineWidth = 1; c.stroke();
      }
      const x = Math.max(1, Math.min(W - 1, X(lastT))); c.fillStyle = css("--text"); c.fillRect(x - 1, 10, 2, 28); c.beginPath(); c.arc(x, 37, 3, 0, 7); c.fill();
    };
    let x0 = null, dragged = false; // a sideways drag scrubs the video; up and down still scrolls the page (touch-action)
    lc.addEventListener("pointerdown", (e) => { x0 = e.clientX; dragged = false; try { lc.setPointerCapture(e.pointerId); } catch (err) {} });
    lc.addEventListener("pointermove", (e) => {
      if (x0 === null || (!dragged && Math.abs(e.clientX - x0) < 6)) return;
      dragged = true; cur = -1; lastT = Math.max(0, Math.min(vidTotal() - 0.5, ((e.clientX - lc.getBoundingClientRect().left) / W) * vidTotal()));
      info.textContent = mmss(lastT); seek(lastT); draw();
    });
    for (const ev of ["pointerup", "pointercancel"]) lc.addEventListener(ev, () => { x0 = null; if (dragged) info.textContent = hint; });
    lc.addEventListener("click", (e) => {
      if (dragged) return;
      const x = e.clientX - lc.getBoundingClientRect().left; let best = -1, bd = 12;
      events.forEach((v2, i) => { const a = X(evT(v2)), b = a + (v2.dur ? X(v2.dur) : 0), dd = x < a ? a - x : x > b ? x - b : 0; if (dd < bd) { bd = dd; best = i; } });
      if (best >= 0) pick(best); else { cur = -1; info.textContent = hint; seek((x / W) * vidTotal()); }
    });
    const step = (dir) => { // from the picked event, else from where the video is
      let i = cur >= 0 ? cur + dir : dir > 0 ? events.findIndex((e) => evT(e) > lastT) : events.findLastIndex((e) => evT(e) < lastT);
      if (i >= 0 && i < events.length) pick(i);
    };
    pb.addEventListener("click", () => step(-1)); nb.addEventListener("click", () => step(1));
    const n = (k) => events.filter((e) => k.includes(e.k)).length, hint = events.length ? "Tap or drag the bar, or step through the events." : "Tap or drag the bar."; info.textContent = hint; pb.disabled = nb.disabled = !events.length;
    const sw = (color, t, shape) => h("span", {}, h("i", { style: `background:${color}`, class: shape || "" }), t);
    tline.replaceChildren(lc, h("div", { class: "drow", style: "margin:4px 0 0" }, pb, info, nb), h("div", { class: "dlegend", style: "padding:8px 2px 4px" }, ...ST_NAMES.map((t, i) => sw(ST_COLORS[i], t)),
      ...[["steer gas", "You helped", "#ff9f0a", ""], ["warn", "Warning", EV.warn[1], "tri"], ["brake", "Hard brake", EV.brake[1], "dia"], ["off", "Disengaged", EV.off[1], "sqr"]].filter(([k]) => n(k)).map(([k, t, color, shape]) => sw(color, `${t} ${n(k)}`, shape))));
    tline.hidden = false; scrub.hidden = true; draw(); // the timeline does the slider's job
    lineMark = (T) => { if (Math.abs(T - lastT) < 0.2 && W === lc.clientWidth) return; lastT = T; if (cur >= 0 && (T < evAt(events[cur]) - 1 || T > evT(events[cur]) + (events[cur].dur || 0) + 10)) { cur = -1; info.textContent = hint; } draw(); };
  };
  // route map: the drive's GPS path from its report (made after the drive, while parked); the picture comes through the C4
  let mapMark = () => {};
  const hms = (x) => { x = Math.max(0, Math.round(x)); return `${Math.floor(x / 3600)}:${String(Math.floor(x / 60) % 60).padStart(2, "0")}:${String(x % 60).padStart(2, "0")}`; };
  const loadMap = async () => {
    const det = h("details", { class: "card dmap", open: true }, h("summary", {}, "Route map")); mapWrap.replaceChildren(det);
    let m; try { m = await api(`/api/drivemap?route=${encodeURIComponent(route)}`); } catch (e) { det.append(h("div", { class: "desc", style: "padding:0 16px 14px" }, errText(e))); return; }
    const V = m.view, P = m.path.filter((p) => vsegs.includes(p[0])), dark = document.documentElement.dataset.theme === "dark" || (document.documentElement.dataset.theme !== "light" && matchMedia("(prefers-color-scheme: dark)").matches);
    if (!V || !P.length) { det.append(h("div", { class: "desc", style: "padding:0 16px 14px" }, "No GPS on this drive.")); return; }
    // a small slippy map: 512 px Mapbox tiles through the C4 (/api/tile), the path drawn on a canvas over them
    const box = h("div", { class: "dmapbox", style: `aspect-ratio:${V.w}/${V.h}` }), tl = h("div", { class: "dmaptiles" });
    const mc = h("canvas", { class: "dmapcv" }), dot = h("i", { class: "dmapdot" });
    const zin = h("button", { class: "dmapbtn", "aria-label": "Zoom in" }, "+"), zout = h("button", { class: "dmapbtn", "aria-label": "Zoom out" }, "−"), fitB = h("button", { class: "dmapbtn", "aria-label": "Whole drive" }, "⤢");
    box.append(tl, mc, dot, h("div", { class: "dmapctl" }, fitB, zin, zout));
    const merc = (lat, lng) => { const sn = Math.sin(Math.max(-85, Math.min(85, lat)) * Math.PI / 180); return [(lng + 180) / 360, 0.5 - Math.log((1 + sn) / (1 - sn)) / (4 * Math.PI)]; };
    const W0 = merc(V.lat, V.lng), wp = P.map((p) => merc(p[2], p[3])); // world position 0..1
    const vt = P.map((p) => startOf(p[0]) + p[1]); // video position of each point
    const helpI = events.filter((e) => e.dur).map((e) => { const T = evT(e); let b = 0; vt.forEach((x, i) => { if (Math.abs(x - T) < Math.abs(vt[b] - T)) b = i; }); return b; }); // where you helped
    let cx = W0[0], cy = W0[1], z = V.zoom, mode = "eng", curI = -1;
    const fit = () => { cx = W0[0]; cy = W0[1]; z = V.zoom + Math.log2(Math.max(1, box.clientWidth) / V.w); };
    const S = () => 512 * 2 ** z; // world size in CSS px
    const toPx = (w) => [(w[0] - cx) * S() + box.clientWidth / 2, (w[1] - cy) * S() + box.clientHeight / 2];
    const spdColor = (mph) => `hsl(${Math.round(Math.min(1, mph / 70) * 130)},85%,50%)`;
    const tiles = new Map();
    const draw = () => {
      const Wd = box.clientWidth, Hd = box.clientHeight; if (!Wd) return;
      z = Math.max(2, Math.min(18, z));
      // tiles
      if (m.tiles) {
        const zi = Math.max(0, Math.min(18, Math.round(z))), n = 2 ** zi, ts = S() / n, want = new Set();
        const x0 = Math.floor((cx * S() - Wd / 2) / ts), x1 = Math.floor((cx * S() + Wd / 2) / ts), y0 = Math.floor((cy * S() - Hd / 2) / ts), y1 = Math.floor((cy * S() + Hd / 2) / ts);
        for (let x = x0; x <= x1; x++) for (let y = Math.max(0, y0); y <= Math.min(n - 1, y1); y++) {
          const xx = ((x % n) + n) % n, k = `${zi}/${xx}/${y}`; want.add(k);
          let im = tiles.get(k); if (!im) { im = h("img", { src: `/api/tile/${dark ? "dark" : "light"}/${k}`, alt: "", draggable: "false" }); im.addEventListener("error", () => { im.style.visibility = "hidden"; }); tiles.set(k, im); tl.append(im); }
          im.style.cssText = `left:${x * ts - cx * S() + Wd / 2}px;top:${y * ts - cy * S() + Hd / 2}px;width:${ts + 0.5}px;height:${ts + 0.5}px`;
        }
        for (const [k, im] of tiles) if (!want.has(k)) { im.remove(); tiles.delete(k); }
      }
      // path
      const dpr = window.devicePixelRatio || 1;
      if (mc.width !== Math.round(Wd * dpr) || mc.height !== Math.round(Hd * dpr)) { mc.width = Math.round(Wd * dpr); mc.height = Math.round(Hd * dpr); }
      const c = mc.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, Wd, Hd); c.lineWidth = 4; c.lineCap = "round";
      const xy = wp.map(toPx);
      for (let i = 1; i < P.length; i++) {
        if (vt[i] - vt[i - 1] > 30) continue; // a gap in the logs
        c.strokeStyle = mode === "eng" ? ST_COLORS[P[i][4]] : spdColor(P[i][5]); c.beginPath(); c.moveTo(...xy[i - 1]); c.lineTo(...xy[i]); c.stroke();
      }
      for (const i of helpI) { c.fillStyle = "#ff9f0a"; c.strokeStyle = "#fff"; c.lineWidth = 1.5; c.beginPath(); c.arc(xy[i][0], xy[i][1], 4.5, 0, 7); c.fill(); c.stroke(); }
      for (const [p, col] of [[xy[0], "#30d158"], [xy[xy.length - 1], "#ff453a"]]) { c.fillStyle = col; c.strokeStyle = "#fff"; c.lineWidth = 2; c.beginPath(); c.arc(p[0], p[1], 6, 0, 7); c.fill(); c.stroke(); }
      if (curI >= 0) dot.style.transform = `translate(${xy[curI][0]}px,${xy[curI][1]}px)`;
    };
    let raf = 0; const redraw = () => { if (!raf) raf = requestAnimationFrame(() => { raf = 0; draw(); }); };
    const zoomAt = (f, px, py) => { // keep the point under (px, py) where it is
      const Wd = box.clientWidth, Hd = box.clientHeight, wx = cx + (px - Wd / 2) / S(), wy = cy + (py - Hd / 2) / S();
      z = Math.max(2, Math.min(18, z + f)); cx = wx - (px - Wd / 2) / S(); cy = wy - (py - Hd / 2) / S(); redraw();
    };
    zin.addEventListener("click", (e) => { e.stopPropagation(); zoomAt(1, box.clientWidth / 2, box.clientHeight / 2); });
    zout.addEventListener("click", (e) => { e.stopPropagation(); zoomAt(-1, box.clientWidth / 2, box.clientHeight / 2); });
    fitB.addEventListener("click", (e) => { e.stopPropagation(); fit(); redraw(); });
    box.addEventListener("wheel", (e) => { e.preventDefault(); const r = box.getBoundingClientRect(); zoomAt(-e.deltaY / 300, e.clientX - r.left, e.clientY - r.top); }, { passive: false });
    // one finger pans, two pinch; a short tap picks the nearest point of the route
    const ptrs = new Map(); let moved = 0, pinch = null;
    box.addEventListener("pointerdown", (e) => { if (e.target.closest(".dmapctl")) return; try { box.setPointerCapture(e.pointerId); } catch (err) {} ptrs.set(e.pointerId, [e.clientX, e.clientY]); moved = ptrs.size > 1 ? 99 : 0; pinch = null; });
    box.addEventListener("pointermove", (e) => {
      const p = ptrs.get(e.pointerId); if (!p) return;
      if (ptrs.size === 1) { const dx = e.clientX - p[0], dy = e.clientY - p[1]; moved += Math.abs(dx) + Math.abs(dy); cx -= dx / S(); cy -= dy / S(); ptrs.set(e.pointerId, [e.clientX, e.clientY]); redraw(); return; }
      ptrs.set(e.pointerId, [e.clientX, e.clientY]);
      const [a, b] = [...ptrs.values()], dist = Math.hypot(a[0] - b[0], a[1] - b[1]), r = box.getBoundingClientRect(), mx = (a[0] + b[0]) / 2 - r.left, my = (a[1] + b[1]) / 2 - r.top;
      if (pinch) { cx -= (mx - pinch.mx) / S(); cy -= (my - pinch.my) / S(); zoomAt(Math.log2(dist / pinch.dist), mx, my); }
      pinch = { dist, mx, my };
    });
    const up = (e) => {
      if (!ptrs.has(e.pointerId)) return; ptrs.delete(e.pointerId); pinch = null;
      if (ptrs.size || moved > 8) return;
      const r = box.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top, xy = wp.map(toPx);
      let best = -1, bd = 24 ** 2; xy.forEach(([px, py], i) => { const dd = (px - x) ** 2 + (py - y) ** 2; if (dd < bd) { bd = dd; best = i; } });
      if (best < 0) return; pick = best; const p = P[best];
      info.textContent = `${hms(p[0] * 60 + p[1])} into the drive · ${p[5]} mph · ${ST_NAMES[p[4]]}`;
      showB.textContent = `Show segment ${p[0]} · ${mmss(p[1])}`; showB.hidden = false;
    };
    box.addEventListener("pointerup", up); box.addEventListener("pointercancel", (e) => { ptrs.delete(e.pointerId); pinch = null; });
    const engB = h("button", { class: "dbtn sel" }, "Engagement"), spdB = h("button", { class: "dbtn" }, "Speed");
    const legendKids = () => [...(mode === "eng" ? ST_NAMES.map((n, i) => h("span", {}, h("i", { style: `background:${ST_COLORS[i]}` }), n)) : [0, 35, 70].map((x) => h("span", {}, h("i", { style: `background:${spdColor(x)}` }), `${x}${x === 70 ? "+" : ""} mph`))),
      h("span", {}, h("i", { class: "rnd", style: "background:#30d158" }), "Start"), h("span", {}, h("i", { class: "rnd", style: "background:#ff453a" }), "End"), h("span", {}, h("i", { class: "rnd", style: "background:#bf5af2" }), "Now"), ...(helpI.length ? [h("span", {}, h("i", { class: "rnd", style: "background:#ff9f0a" }), "You helped")] : [])];
    const legend = h("div", { class: "dlegend" }, ...legendKids());
    const setMode = (md) => { mode = md; engB.classList.toggle("sel", md === "eng"); spdB.classList.toggle("sel", md === "spd"); legend.replaceChildren(...legendKids()); redraw(); };
    engB.addEventListener("click", () => setMode("eng")); spdB.addEventListener("click", () => setMode("spd"));
    const gpxB = h("button", { class: "dbtn" }, "Download GPX");
    gpxB.addEventListener("click", () => {
      const t0 = d.start || 0, pts = P.map((p) => `<trkpt lat="${p[2]}" lon="${p[3]}"><time>${new Date((t0 + p[0] * 60 + p[1]) * 1000).toISOString()}</time></trkpt>`).join("\n");
      const blob = new Blob([`<?xml version="1.0" encoding="UTF-8"?>\n<gpx version="1.1" creator="C4" xmlns="http://www.topografix.com/GPX/1/1"><trk><name>${route}</name><trkseg>\n${pts}\n</trkseg></trk></gpx>\n`], { type: "application/gpx+xml" });
      const a = h("a", { href: URL.createObjectURL(blob), download: `${route}.gpx` }); document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    });
    const info = h("div", { class: "dmapinfo" }, "Tap the route to jump there."), showB = h("button", { class: "dbtn", hidden: true });
    let pick = -1;
    showB.addEventListener("click", () => { if (pick >= 0) seek(vt[pick]); });
    det.append(box, h("div", { class: "drow", style: "margin:10px 12px 0" }, engB, spdB, h("div", { style: "flex:1" }), gpxB), legend, h("div", { class: "drow", style: "margin:0 12px 12px" }, info, showB));
    requestAnimationFrame(() => { fit(); draw(); });
    const onResize = () => { if (!v.isConnected) return window.removeEventListener("resize", onResize); redraw(); }; window.addEventListener("resize", onResize);
    mapMark = (T) => {
      let lo = 0, hi = vt.length - 1; while (lo < hi) { const md = (lo + hi + 1) >> 1; if (vt[md] <= T) lo = md; else hi = md - 1; }
      if (lo === curI || !box.clientWidth) return; curI = lo; const q = toPx(wp[lo]); dot.style.transform = `translate(${q[0]}px,${q[1]}px)`;
    };
  };
  // openpilot's view over the video, from the quick log: model path + lane lines (2 a second, blended), lead, SET, speed, speed limit
  const T_IDXS = [...Array(33)].map((_, i) => 10 * (i / 32) ** 2);
  const poly = (c, o, x) => c[o] + x * (c[o + 1] + x * (c[o + 2] + x * (c[o + 3] + x * c[o + 4])));
  const rrect = (c, x, y, w, hh, r) => { c.beginPath(); if (c.roundRect) c.roundRect(x, y, w, hh, r); else c.rect(x, y, w, hh); };
  const drawOverlay = (seg, t) => {
    const dpr = window.devicePixelRatio || 1, W = frame.clientWidth, H = frame.clientHeight; if (W <= 0) return;
    if (ovl.width !== Math.round(W * dpr) || ovl.height !== Math.round(H * dpr)) { ovl.width = Math.round(W * dpr); ovl.height = Math.round(H * dpr); }
    const c = ovl.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
    const r = data.get(seg); if (!withUI || !r || !r.cols) return;
    const col = r.cols, k = idx(col.t, t), g = (n) => col[n][k], st = g("st"), u = W / 526;
    // model path and lane lines
    const cam = r.cam, M = r.mdl || [];
    let pts = null;
    if (cam && M.length) {
      const j = idx(M.map((x) => x[0]), t), a = M[j], b = M[Math.min(j + 1, M.length - 1)];
      const f = b[0] > a[0] ? Math.max(0, Math.min(1, (t - a[0]) / (b[0] - a[0]))) : 0, cf = a.map((x, i) => x + (b[i] - x) * f);
      if (Math.abs(t - a[0]) < 2) pts = T_IDXS.map((x) => [poly(cf, 1, x), poly(cf, 6, x), poly(cf, 11, x)]);
      if (pts) {
        const m = cam.m, hgt = cam.h;
        const P = (x, y, z) => { const Z = m[6] * x + m[7] * y + m[8] * z; if (Z < 1e-3) return null; return [(m[0] * x + m[1] * y + m[2] * z) / Z * W, (m[3] * x + m[4] * y + m[5] * z) / Z * H]; };
        const maxD = Math.max(10, Math.min(100, pts[pts.length - 1][0], g("ld") != null ? g("ld") : 1e9)), use = pts.filter((p) => p[0] >= 0 && p[0] <= maxD);
        const edge = (dy) => use.map((p) => P(p[0], p[1] + dy, p[2] + hgt)).filter(Boolean);
        for (const [y0, pr] of [[cf[16], cf[18]], [cf[17], cf[19]]]) { // lanes follow the path's shape, from where the model saw each line
          const off = y0 - pts[0][1], ln = use.map((p) => P(p[0], p[1] + off, p[2] + hgt)).filter(Boolean); if (ln.length < 2) continue;
          c.strokeStyle = `rgba(255,255,255,${Math.max(0, Math.min(0.7, pr))})`; c.lineWidth = 2.2 * u; c.beginPath(); ln.forEach((q, i) => (i ? c.lineTo(...q) : c.moveTo(...q))); c.stroke();
        }
        const L = edge(-0.9), R = edge(0.9);
        if (L.length > 1 && R.length > 1) {
          const top = Math.min(...L.map((q) => q[1]), ...R.map((q) => q[1])), gr = c.createLinearGradient(0, H, 0, top);
          if (st === 2) { gr.addColorStop(0, "rgba(48,209,88,.75)"); gr.addColorStop(0.6, "rgba(48,209,88,.4)"); gr.addColorStop(1, "rgba(48,209,88,0)"); }
          else { gr.addColorStop(0, "rgba(255,255,255,.4)"); gr.addColorStop(1, "rgba(255,255,255,0)"); }
          c.fillStyle = gr; c.beginPath(); [...L, ...R.reverse()].forEach((q, i) => (i ? c.lineTo(...q) : c.moveTo(...q))); c.closePath(); c.fill();
        }
        // lead car: chevron where the radar puts it, distance and speed above
        if (g("ld") != null) {
          const ld = g("ld"), pi = Math.max(0, T_IDXS.findIndex((x, i) => pts[i][0] > ld) - 1), q = P(ld, -(g("ly") || 0), pts[pi][2] + hgt);
          if (q && q[0] > -20 && q[0] < W + 20) {
            const sz = Math.max(5, Math.min(14, 420 / (ld + 30))) * u, close = g("lv") < g("v") - 1;
            c.fillStyle = "rgba(255,255,255,.85)"; c.beginPath(); c.moveTo(q[0] - sz * 1.35, q[1] + sz * 0.6); c.lineTo(q[0], q[1] - sz * 0.6); c.lineTo(q[0] + sz * 1.35, q[1] + sz * 0.6); c.closePath(); c.fill();
            c.fillStyle = close ? "#ff453a" : "#ffd60a"; c.beginPath(); c.moveTo(q[0] - sz, q[1] + sz * 0.4); c.lineTo(q[0], q[1] - sz * 0.35); c.lineTo(q[0] + sz, q[1] + sz * 0.4); c.closePath(); c.fill();
            c.font = `600 ${12 * u}px -apple-system, system-ui, sans-serif`; c.textAlign = "center"; c.textBaseline = "bottom"; c.shadowColor = "rgba(0,0,0,.8)"; c.shadowBlur = 4 * u; c.fillStyle = "#fff";
            c.fillText(`${Math.round(ld * 3.281)} ft`, q[0], q[1] - sz * 0.9 - 13 * u); c.fillText(mph(g("lv")), q[0], q[1] - sz * 0.9); c.shadowBlur = 0;
          }
        }
      }
    }
    // SET box, speed limit, speed, wheel
    c.textAlign = "center"; c.textBaseline = "alphabetic";
    rrect(c, 8 * u, 8 * u, 52 * u, 52 * u, 10 * u); c.fillStyle = "rgba(0,0,0,.55)"; c.fill(); c.strokeStyle = "rgba(255,255,255,.25)"; c.lineWidth = 1.5 * u; c.stroke();
    c.fillStyle = "#c7c7cc"; c.font = `600 ${11 * u}px -apple-system, system-ui, sans-serif`; c.fillText("SET", 34 * u, 24 * u);
    c.fillStyle = "#fff"; c.font = `700 ${22 * u}px -apple-system, system-ui, sans-serif`; c.fillText(g("vc") != null ? Math.round(g("vc") * 2.237) : "–", 34 * u, 51 * u);
    if (g("sl") != null) {
      rrect(c, 66 * u, 8 * u, 40 * u, 52 * u, 6 * u); c.fillStyle = "#fff"; c.fill(); c.strokeStyle = "#000"; c.lineWidth = 2 * u; rrect(c, 69 * u, 11 * u, 34 * u, 46 * u, 4 * u); c.stroke();
      c.fillStyle = "#000"; c.font = `700 ${7 * u}px -apple-system, system-ui, sans-serif`; c.fillText("SPEED", 86 * u, 21 * u); c.fillText("LIMIT", 86 * u, 29 * u);
      c.font = `700 ${18 * u}px -apple-system, system-ui, sans-serif`; c.fillText(Math.round(g("sl") * 2.237), 86 * u, 50 * u);
    }
    c.shadowColor = "rgba(0,0,0,.7)"; c.shadowBlur = 6 * u; c.fillStyle = "#fff";
    c.font = `700 ${40 * u}px -apple-system, system-ui, sans-serif`; c.fillText(Math.round(g("v") * 2.237), W / 2, 46 * u);
    c.font = `500 ${11 * u}px -apple-system, system-ui, sans-serif`; c.fillStyle = "rgba(255,255,255,.8)"; c.fillText("mph", W / 2, 60 * u); c.shadowBlur = 0;
    const wx = W - 34 * u, wy = 34 * u; c.beginPath(); c.arc(wx, wy, 24 * u, 0, 7); c.fillStyle = st ? (st === 2 ? "rgba(48,209,88,.85)" : "rgba(10,132,255,.85)") : "rgba(0,0,0,.45)"; c.fill();
    c.strokeStyle = "#fff"; c.lineWidth = 2.5 * u; c.beginPath(); c.arc(wx, wy, 13 * u, 0, 7); c.stroke(); c.beginPath(); c.arc(wx, wy + 1 * u, 3.5 * u, 0, 7); c.stroke();
    c.beginPath(); c.moveTo(wx - 13 * u, wy - 1 * u); c.lineTo(wx - 3.5 * u, wy + 1 * u); c.moveTo(wx + 13 * u, wy - 1 * u); c.lineTo(wx + 3.5 * u, wy + 1 * u); c.moveTo(wx, wy + 4.5 * u); c.lineTo(wx, wy + 13 * u); c.stroke();
  };
  // export: this segment with the view drawn over it, recorded by the phone while it plays once (1 minute)
  let rec = null;
  expB.addEventListener("click", () => {
    if (rec) { rec.stop(); return; }
    const seg = curSeg, t0 = startOf(seg), t1 = t0 + 60, out = h("canvas"); out.width = 1052; out.height = 660;
    const types = ["video/mp4;codecs=avc1", "video/mp4", "video/webm;codecs=vp9", "video/webm"], type = window.MediaRecorder && types.find((x) => MediaRecorder.isTypeSupported(x));
    if (!type || !out.captureStream) { toast(ICONS.warn, "This browser can't record video", true); return; }
    const chunks = [], mr = new MediaRecorder(out.captureStream(30), { mimeType: type, videoBitsPerSecond: 4e6 }); rec = mr;
    const oc = out.getContext("2d");
    const draw = () => { if (rec !== mr) return; oc.drawImage(vid, 0, 0, out.width, out.height); if (withUI) oc.drawImage(ovl, 0, 0, out.width, out.height);
      expB.textContent = `Recording… ${Math.max(0, Math.round(t1 - vid.currentTime))} s (tap to stop)`;
      if (vid.currentTime >= t1 - 0.05 || vid.ended || !v.isConnected) mr.stop(); else requestAnimationFrame(draw); };
    mr.ondataavailable = (e) => { if (e.data.size) chunks.push(e.data); };
    mr.onstop = () => {
      rec = null; vid.playbackRate = 1; rateB.textContent = "1×"; expB.textContent = "Export Segment";
      if (!chunks.length) return toast(ICONS.warn, "Nothing was recorded", true);
      const blob = new Blob(chunks, { type: type.split(";")[0] }), a = h("a", { href: URL.createObjectURL(blob), download: `${route}--${seg}${withUI ? "-ui" : ""}.${type.includes("mp4") ? "mp4" : "webm"}` });
      document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 60000);
    };
    seek(t0); vid.playbackRate = 1; rateB.textContent = "1×";
    try { mr.start(1000); } catch (e) { rec = null; toast(ICONS.warn, "This video can't be recorded here", true); return; }
    vid.play().catch(() => {}); requestAnimationFrame(draw);
  });
  const tick = () => {
    if (!v.isConnected) { stop(); return; }
    requestAnimationFrame(tick);
    if (!vsegs.length) return;
    const [s0, t0] = segAt(vid.currentTime || 0); try { drawOverlay(s0, t0); } catch (e) {}
    const now = performance.now(); if (now - lastDraw < 100) return; lastDraw = now;
    const T = vid.currentTime || 0, [seg, t] = segAt(T), total = vidTotal();
    if (seg !== curSeg) { curSeg = seg; segSel.value = String(seg); }
    load(seg); if (t > 45) load(vsegs[vsegs.indexOf(seg) + 1]); if (t < 10) load(vsegs[vsegs.indexOf(seg) - 1]);
    tLbl.textContent = `${mmss(T)} / ${mmss(total)} · segment ${seg}`; mapMark(T); lineMark(T);
    if (document.activeElement !== scrub) { scrub.max = total; scrub.value = T; }
    playB.textContent = vid.paused ? "Play" : "Pause";
    render(seg, t);
  };
  const seek = (T) => { vid.currentTime = Math.max(0, Math.min(vidTotal() - 0.5, T)); lastDraw = 0; };
  scrub.addEventListener("input", () => seek(Number(scrub.value)));
  segSel.addEventListener("change", () => seek(startOf(Number(segSel.value))));
  prevB.addEventListener("click", () => { const i = vsegs.indexOf(curSeg); if (i > 0) seek(startOf(vsegs[i - 1])); });
  nextB.addEventListener("click", () => { const i = vsegs.indexOf(curSeg); if (i >= 0 && i + 1 < vsegs.length) seek(startOf(vsegs[i + 1])); });
  back10.addEventListener("click", () => seek(vid.currentTime - 10)); fwd10.addEventListener("click", () => seek(vid.currentTime + 10));
  playB.addEventListener("click", () => { if (vid.paused) vid.play().catch(() => {}); else vid.pause(); });
  const RATES = [1, 2, 4, 0.5]; rateB.addEventListener("click", () => { vid.playbackRate = RATES[(RATES.indexOf(vid.playbackRate) + 1) % RATES.length]; rateB.textContent = `${vid.playbackRate}×`; });
  stopB.addEventListener("click", () => { vid.pause(); seek(0); });
  const start = async () => {
    let r; try { r = await api(`/api/segdata?route=${qr}${cl}&only=segs`); } catch (e) { r = { error: errText(e) }; }
    vsegs = r.vsegs || [];
    if (!vsegs.length) { note.textContent = r.error || "No video on the C4 for this drive."; note.style.color = "var(--red)"; return; }
    segSel.replaceChildren(...vsegs.map((s, i) => h("option", { value: String(s) }, `Segment ${s} · ${mmss(i * 60)}`)));
    if (!d.svc) loadLine().finally(loadMap); // both come from the C4's drive report; the map shows the timeline's overrides
    stop = attachHls(vid, d.svc ? `/api/video/${d.svc}/${qr}.m3u8` : `/api/local/${encodeURIComponent(route)}.m3u8`, () => { note.textContent = "Couldn't play this video."; note.style.color = "var(--red)"; });
    requestAnimationFrame(tick);
  };
  if (pushView(v, [], `#/drive/${encodeURIComponent(route)}`)) start();
}
async function openDrivePage(route) { // from a report or a link: the drive as the C4 lists it, else what its report knows
  let d = ((cloud || {}).drives || []).find((x) => x.route === route);
  if (!d) { try { const r = await api(`/api/report?route=${encodeURIComponent(route)}`); d = { route, start: r.start, segments: r.segments, report: true }; } catch (e) { d = { route, start: Date.now() / 1000, segments: 0 }; } }
  closeSheet(); driveView(d);
}

const b64uBytes = (s) => { const b = atob((s + "===".slice((s.length + 3) % 4)).replace(/-/g, "+").replace(/_/g, "/")); return Uint8Array.from(b, (c) => c.charCodeAt(0)); };
async function swReg() { if (!("serviceWorker" in navigator) || !window.isSecureContext) return null; try { return await navigator.serviceWorker.register("/sw.js"); } catch (e) { return null; } }
function notifyView() {
  const v = makeView("Notifications", "Settings"); v.append(h("h1", {}, "Notifications"));
  const recent = h("div", {}), body = h("div", {}); v.append(recent, body);
  async function renderRecent() {
    let notes = []; try { notes = (await api("/api/push?notes=1")).notes; } catch (e) { return; }
    recent.replaceChildren(...(notes.length ? [h("div", { class: "group-title" }, "Recent"), h("div", { class: "card" }, ...notes.slice(0, 10).map((n) => {
      const r = h("button", { class: "row tap" }, h("div", { class: "body" }, h("div", { class: "title" }, n.read ? null : h("i", { class: "unread" }), n.title), h("div", { class: "desc" }, n.body), h("div", { class: "desc" }, fmtWhen(n.t))), h("span", { class: "chev", html: CHEV }));
      r.addEventListener("click", () => { const dot = r.querySelector(".unread"); if (dot) dot.remove(); openLink(n.url); });
      return r; }))] : []));
  }
  const EV = [["update", "Update ready", "A new version is downloaded and ready to install"], ["problem", "C4 problem", "A process stopped, overheating, storage almost full, or a tire below 30 psi"], ["report", "Drive report", "A short summary after you park"]];
  async function turnOn() {
    try {
      if ((await Notification.requestPermission()) !== "granted") { toast(ICONS.warn, "Notifications weren't allowed", true); return render(); }
      const reg = await swReg(); if (!reg) throw new Error("Couldn't start notifications on this phone");
      await navigator.serviceWorker.ready;
      const { key } = await api("/api/push");
      const sub = await reg.pushManager.subscribe({ userVisibleOnly: true, applicationServerKey: b64uBytes(key) });
      const r = await api("/api/push", { action: "subscribe", sub: sub.toJSON(), events: EV.map((e) => e[0]) });
      toast(ICONS.check, r.message);
    } catch (e) { toast(ICONS.warn, errText(e) || "Couldn't turn on notifications", true); }
    render();
  }
  async function render() {
    const standalone = navigator.standalone || matchMedia("(display-mode: standalone)").matches;
    if (!window.isSecureContext || !("serviceWorker" in navigator) || !("PushManager" in window) || !("Notification" in window)) {
      return body.replaceChildren(h("div", { class: "empty" }, !window.isSecureContext ? "Notifications need the secure link: open your C4 app from comma4.duckdns.org, not the hotspot address."
        : /iPhone|iPad/.test(navigator.userAgent) && !standalone ? "On iPhone, add this app to your Home Screen first (Share → Add to Home Screen), then open it from there." : "This browser can't show notifications."));
    }
    const reg = await swReg(), sub = reg && (await reg.pushManager.getSubscription());
    let mine = null; if (sub) { try { mine = (await api("/api/push", { action: "get", endpoint: sub.endpoint })).sub; } catch (e) {} }
    if (!sub || !mine) {
      const on = h("button", { class: "btn" }, "Turn On Notifications"); on.addEventListener("click", turnOn);
      return body.replaceChildren(h("div", { class: "group-desc", style: "margin-top:4px" }, "Your C4 can tell you when an update is ready, when something goes wrong, and give you a short report after each drive."), on,
        Notification.permission === "denied" ? h("div", { class: "group-desc", style: "color:var(--red)" }, "Notifications are blocked for this app. Allow them in iPhone Settings → Notifications → C4.") : null);
    }
    const card = h("div", { class: "card" });
    for (const [k, t, d] of EV) {
      const sw = h("button", { class: "sw ctrl" + (mine.events.includes(k) ? " on" : ""), role: "switch", "aria-label": t });
      sw.addEventListener("click", async () => {
        const evs = mine.events.includes(k) ? mine.events.filter((x) => x !== k) : [...mine.events, k];
        try { await api("/api/push", { action: "events", endpoint: sub.endpoint, events: evs }); mine.events = evs; sw.classList.toggle("on", evs.includes(k)); } catch (e) { toast(ICONS.warn, errText(e), true); }
      });
      card.append(h("div", { class: "row" }, h("div", { class: "body" }, h("div", { class: "title" }, t), h("div", { class: "desc" }, d)), sw));
    }
    const test = h("button", { class: "btn secondary" }, "Send Test Notification");
    test.addEventListener("click", async () => { try { toast(ICONS.check, (await api("/api/push", { action: "test", endpoint: sub.endpoint })).message); } catch (e) { toast(ICONS.warn, errText(e), true); } });
    const off = h("button", { class: "btn secondary", style: "margin-top:10px;color:var(--red)" }, "Turn Off on This Phone");
    off.addEventListener("click", async () => {
      // the worker's saved address goes too: else its resync (sw.js) turned them back on when the C4 missed this unsubscribe
      try { await (await caches.open("c4-open")).delete("/__endpoint"); } catch (e) {}
      try { await api("/api/push", { action: "unsubscribe", endpoint: sub.endpoint }); } catch (e) {} try { await sub.unsubscribe(); } catch (e) {}
      try { await (await caches.open("c4-open")).delete("/__endpoint"); } catch (e) {} // again: a push during the wait saved it back (sw.js keepEndpoint)
      render();
    });
    body.replaceChildren(h("div", { class: "group-title" }, "Tell me when"), card, test, off, h("div", { class: "group-desc", style: "text-align:center" }, "Sent by your C4 while it's online (Wi-Fi or SIM)."));
  }
  if (pushView(v, [], "#/d/notify")) { render(); renderRecent(); }
}
// a tapped notification: open what it's about
let lastLink = { hash: "", at: 0 };
function openLink(hash) {
  lastLink = { hash, at: Date.now() };
  if (!/^#\/r\//.test(hash || "")) { noteOpened(hash, true); if (lookOnly()) closeSheet(); } // a report: once it is there (reportSheet)
  if (stack.length > 1 && stack[stack.length - 1].route === hash) return; // already on screen
  if (hash === "#/t/drive") { closeSheet(); return showTab("drive"); }
  const rm = (hash || "").match(/^#\/r\/([\w-]+)/); if (rm) return reportSheet(rm[1], "Drive report");
  const dm = (hash || "").match(/^#\/drive\/([\w-]+)/); if (dm) return openDrivePage(dm[1]);
  if (hash === "#/d/logs") return logsView();
  if (hash === "#/d/battery") return batteryView();
  if (hash === "#/d/cardmaps") return cardMapsView();
  if (hash === "#/d/epsflash") return epsFlashView();
  if (hash === "#/d/raceprobe") return raceProbeView();
  if (hash === "#/d/zoompilot") return zoompilotView();
  if (hash === "#/d/notify") return notifyView();
  if (hash === "#/x/vehicle") return vehicleView();
  if (hash === "#/x/fuel") return fuelView();
  if (hash === "#/p/software") { const p = schema.panels.find((x) => x.id === "software"); if (p) softwareView(p); }
}
// a tapped notification (sw.js): its message, or the copy it leaves in the cache, since iOS can drop the message.
// Each tap opens once (t), not when the page already opened on that link (deep), and only once the app has loaded.
let lastOpenT = 0;
function openOnce(hash, t, deep) {
  if (!hash || t === lastOpenT || Date.now() - t > 60000 || (lastLink.hash === hash && Date.now() - lastLink.at < 60000)) return; // not twice
  lastOpenT = t; if (hash !== deep) openLink(hash);
}
async function takeOpen(deep) {
  if (!schema || !window.caches) return; // caches: https only
  try { const c = await caches.open("c4-open"), r = await c.match("/__open"); if (!r) return; const j = await r.json(); await c.delete("/__open"); openOnce(j.hash, j.t, deep); } catch (e) {}
}
document.addEventListener("visibilitychange", () => { if (!document.hidden) { takeOpen(); setTimeout(takeOpen, 1000); } });
const tellC4 = (body) => fetch("/api/push", { method: "POST", credentials: "same-origin", keepalive: true, headers: { "Content-Type": "application/json", "X-C4": "1" }, body: JSON.stringify(body) }).catch(() => {}); // keepalive: a reload right after doesn't drop it
const pageTrace = (ev, hash) => tellC4({ action: "trace", ev, hash });
// ---------- a notification whose link iOS dropped ----------
// A tap opens its page through its link (linkNavigated, or boot with the app closed), but iOS often only brings the app from the
// background to the front, without the link (WebKit bug 268797). The C4 keeps each notification unread until its page was opened
// (push.py Notes; the newest comes with every state): when the app comes up without a link, a new one that came in the last
// minutes opens by itself, and an older one is offered in a bar. The app can't tell a lost tap from its icon.
// iPhone's app only: other browsers deliver the tap, and would take the phone's notification.
const LINK_WAIT_MS = 800, RECOVER_S = 300, RECOVER_MS = 15000;
let cameUp = Date.now(), upPending = true, touched = 0; // upPending: back in view and not decided yet
const notesDone = new Set(); // opened or dismissed here: a state already on its way can still carry them
document.addEventListener("pointerdown", () => { touched = Date.now(); }, true);
const lookOnly = () => $("#sheet").classList.contains("show") && $("#sheet").dataset.look === "1"; // a drive report: nothing to lose under it
const noteSeen = (id) => { try { if (id === undefined) return +localStorage.getItem("c4noteSeen") || 0; localStorage.setItem("c4noteSeen", id); } catch (e) {} return 0; };
document.addEventListener("visibilitychange", () => { if (!document.hidden) { cameUp = Date.now(); upPending = true; } });
function noteOpened(link, tapped) { // tapped: a link, which can be an older notification's than the one in the state
  const n = state.note, mine = n && (n.url === link || n.id === link);
  if (mine) { notesDone.add(n.id); state.note = null; noteBar(); }
  if (mine || tapped) tellC4({ action: "read", link });
}
function noteBar() {
  const n = state.note, top = stack[stack.length - 1], el = $("#notebar");
  const show = !!n && !upPending && !(top && top.route === "#/d/notify") && !document.body.classList.contains("fullframe");
  if (show && el.dataset.id !== String(n.id)) {
    const text = h("button", { class: "nt" }, h("b", {}, n.title), h("span", {}, n.body)), open = h("button", { class: "no" }, "Open"), x = h("button", { class: "nx", "aria-label": "Dismiss" }, "✕");
    for (const b of [text, open]) b.addEventListener("click", () => openLink(n.url));
    x.addEventListener("click", () => noteOpened(n.id, false));
    el.replaceChildren(text, open, x); el.dataset.id = n.id;
  }
  el.classList.toggle("show", show); document.body.classList.toggle("hasnote", show);
}
function noteTick() { // with every state from the C4
  if (state.note && notesDone.has(state.note.id)) state.note = null;
  const n = state.note;
  if (document.hidden || stack.length < 1 || (uiVersion && state.ui && state.ui !== uiVersion && !busyUI())) return; // about to reload: the new page decides
  if (upPending) {
    if (Date.now() - cameUp < LINK_WAIT_MS) return; // the link comes first when iOS sends it
    upPending = false;
    if (IOS_APP && n && n.id !== noteSeen() && n.age < RECOVER_S && lastLink.at < cameUp - 1000 && touched < cameUp && Date.now() - cameUp < RECOVER_MS && (!busyUI() || lookOnly())) {
      const link = n.fresh > 1 ? "#/d/notify" : n.url; // several just came: any of them can be the tapped one
      noteSeen(n.id); pageTrace("recover", link); openLink(link); return;
    }
  }
  if (n) noteSeen(n.id); // it came while the app was in view, or it is in the bar now
  noteBar();
}
// for the trace: iOS may list the notifications still on the phone (a tapped one is gone then), which would tell a tap for sure
const listedNotes = async () => { try { const l = await (await navigator.serviceWorker.getRegistration()).getNotifications(); return `listed=${l.length} ${l.map((x) => x.tag).join(",")}`.slice(0, 90); } catch (e) { return "listed=?"; } };

// last schema + state, so the app opens with them when the C4 can't be reached
let fromCache = false, cacheT = 0;
function saveCache() {
  if (Date.now() - cacheT < 30000 || !schema) return; cacheT = Date.now();
  try { localStorage.setItem("c4data", JSON.stringify({ schema, state: { ...state, live: null }, t: lastOk })); } catch (e) {}
}
document.addEventListener("visibilitychange", () => { if (document.hidden && online) { cacheT = 0; saveCache(); } if (document.hidden) saveSnap(); });
// the Drive screen as it looks now: index.html draws it at the next cold open before this code has loaded
function saveSnap() {
  if (!tabs.drive || !schema) return;
  try {
    const v = tabs.drive.el.cloneNode(true); v.classList.remove("tabhide", "below", "anim"); v.removeAttribute("style"); // as a cold open shows it, not pushed aside by an open page
    // what a cold open shows before the C4 answers (statusCard with fromCache): no old engaged state, speed or alert
    const st = v.querySelector(".status");
    if (st) { const r = st.querySelector(".ring"); r.style.background = "#8e8e93"; r.innerHTML = ICONS.vehicle; st.querySelector(".st-main").textContent = "Connecting…"; st.querySelector(".st-sub").textContent = CACHE_SUB; }
    v.querySelectorAll(".lv").forEach((x) => { x.hidden = true; });
    const bar = $("#tabbar").cloneNode(true), tb = bar.querySelectorAll(".tab"); // Drive selected, as a cold open shows it
    tb.forEach((x, i) => x.classList.toggle("on", i === 0));
    localStorage.setItem("c4snap", JSON.stringify({ html: v.outerHTML, bar: bar.innerHTML, t: Date.now() }));
  } catch (e) {}
}
function loadCache() { try { const c = JSON.parse(localStorage.getItem("c4data")); return c && c.schema && c.state ? c : null; } catch (e) { return null; } }

async function boot() {
  const st = $("#stack");
  // opens at once with the last data; the first poll brings the live state (setOnline reloads if the settings list changed)
  const quick = loadCache();
  if (quick) { schema = quick.schema; state = quick.state; fromCache = true; online = false; }
  else st.replaceChildren(h("div", { class: "view", style: "padding-top:calc(env(safe-area-inset-top) + 60px)" },
    h("h1", {}, "C4"), ...Array.from({ length: 7 }, () => h("div", { class: "skeleton" }))));
  if (quick) {
    const c = quick, shown = () => { if (fromCache) { $("#banner").textContent = c.t ? `Your C4 is offline · last update ${ageText((Date.now() - c.t) / 1000)}` : "Your C4 is offline · showing its last data"; setTimeout(shown, 30000); } };
    shown(); // the banner itself shows only once a poll fails
  } else try {
    const [sc, s] = await Promise.all([api("/api/schema"), api("/api/state")]);
    schema = sc; state = s; setOnline(true); cacheT = 0; saveCache();
  } catch (e) {
    const c = loadCache();
    if (!c) {
      st.replaceChildren(h("div", { class: "view" }, h("div", { class: "empty", style: "padding-top:40vh" }, "Can't reach your C4.", h("br"), h("small", {}, "Join its hotspot or the same Wi-Fi. Retrying…"))));
      setTimeout(boot, 3000); return;
    }
    schema = c.schema; state = c.state; fromCache = true; online = false;
    const shown = () => { if (fromCache) { $("#banner").textContent = c.t ? `Your C4 is offline · last update ${ageText((Date.now() - c.t) / 1000)}` : "Your C4 is offline · showing its last data"; setTimeout(shown, 30000); } };
    shown();
  }
  (function walk(x) { if (Array.isArray(x)) x.forEach(walk); else if (x && typeof x === "object") { if (x.key && x.widget && x.title) keyTitles[x.key] ??= x.title; Object.values(x).forEach(walk); } })(schema);
  const deep = location.hash || "";
  if (deep && !/[?&]here=1/.test(location.search)) { lastLink = { hash: deep, at: Date.now() }; if (!/^#\/r\//.test(deep)) noteOpened(deep, true); } // opened by a tap with the app closed: not opened again below (a reload's own page: freshHere)
  st.replaceChildren(); stack.length = 0; updaters.clear(); swListeners.clear(); cloudListeners.clear(); netListeners.clear();
  for (const [id, make] of [["drive", driveTab], ["settings", settingsTab], ["c4", deviceTab], ["health", healthTab]]) {
    const t = make(); tabs[id] = { el: t.v }; st.append(t.v); t.fns.forEach((f) => { updaters.add(f); f(null); });
  }
  const m = deep.match(/^#\/(p|v|c|n|x|d)\/(\w+)/);
  let first = null; try { first = sessionStorage.getItem("tab"); } catch (e) {}
  if (deep === "#/t/drive") first = "drive";
  if (!first) first = !m ? "drive" : m[1] === "d" && m[2] === "battery" ? "health" : "cnd".includes(m[1]) ? "c4" : "settings";
  curTab = tabs[first] ? first : "drive"; tabs[curTab].el.classList.remove("tabhide"); stack.push({ el: tabs[curTab].el, fns: [] });
  buildTabBar();
  if (fromCache && !quick) setOnline(false);
  history.replaceState({ depth: 1 }, "", location.pathname);
  let fwd = false; try { fwd = !!sessionStorage.getItem("c4fwd"); } catch (e) {}
  // that forward entry is the older load's (a Forward swipe onto it would load it): replaced by one of this load, which popstate steps off
  if (IOS_APP && fwd) { history.pushState({ fwd: 1 }, "", location.pathname); ignorePopUntil = Date.now() + 1500; history.back(); }
  baseLen = Math.max(1, history.length - (IOS_APP && fwd ? 1 : 0)); // a link's forward entry left (linkNavigated): the next link replaces it, not adds
  if (IOS_APP && baseLen > 1) pageTrace("histlen", String(baseLen)); // > 1: entries from before (force-close once)
  // restore deep link
  if (m && m[1] === "p") { const p = schema.panels.find((x) => x.id === m[2]); if (p) (p.id === "software" ? softwareView(p) : p.id === "models" ? modelsView(p) : openPanel(p, `#/p/${p.id}`)); }
  if (m && m[1] === "c" && (m[2] === "konik" || m[2] === "comma")) cloudView(m[2]);
  if (m && m[1] === "n") networkView();
  if (m && m[1] === "x") m[2] === "fuel" ? fuelView() : vehicleView();
  if (m && m[1] === "d") ({ history: historyView, backup: backupView, notify: notifyView, battery: batteryView, cardmaps: cardMapsView, epsflash: epsFlashView, raceprobe: raceProbeView, zoompilot: zoompilotView, jetlink: jetlinkView }[m[2]] || logsView)();
  if (/^#\/(r|drive)\//.test(deep)) openLink(deep);
  swReg().then(() => navigator.serviceWorker.ready).then((r) => r.active && r.active.postMessage({ resync: 1 })).catch(() => {}); // sw.js resync: a new push address
  if (m && m[1] === "v" && schema.vehicle_settings[m[2]]) openVehicle(m[2], schema.vehicle_settings[m[2]], `#/v/${m[2]}`);
  takeOpen(deep);
  poll();
}
if ("serviceWorker" in navigator) navigator.serviceWorker.addEventListener("message", (e) => {
  if (!schema || !e.data || !e.data.open) return; // not loaded yet: boot() takes the cached copy
  openOnce(e.data.open, e.data.t || Date.now());
  if (window.caches) caches.open("c4-open").then((c) => c.delete("/__open")).catch(() => {});
});
boot();
