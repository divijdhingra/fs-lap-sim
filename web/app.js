// FS Lap Sim front end. Plain JavaScript, no build step, no external libraries.
// The physics runs in Python inside a web worker (see worker.js).

import { readLayouts, writeLayouts, layoutId, geometry, openBuilder, CONE } from "./builder.js";
import { BACKENDS, CAPS, LOCAL_SERVER, probe, toRunFile, runFileCsv } from "./backends.js";
import { rate } from "./correlation.js";
import { stamp, badge, status } from "./status.js";
import { info, QUICK, onTime } from "./viewer.js";
import { corner, pose, angles, links, linkForces, motionRatio, genericLayout, tbre26Layout, POINTS, LINKS, LINKS_REAR } from "./suspension.js";
import { derive, wheelLoads, muAt, magic, powertrain, cellOcv, tempGrip, battDerate, motorDerate, ymd, tiltLift, aeroMap, rideHeights, TYRE, G } from "./carmaps.js";

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const COL = { A: css("--a"), B: css("--b"), ink: css("--ink"), ink2: css("--ink2"), ink3: css("--ink3"), line: css("--line"), bg: css("--bg"), surface: css("--surface") };
const SEQ = ["#27446f", "#3987E5", "#cfe6ff"];          // one hue, dark to light
const DIV = ["#e8704a", "#6f746d", "#4aa3ff"];          // negative, neutral, positive

const state = {
  schema: null, tracks: {}, order: [], trackId: "fsuk_autocross", dist: "lap", layouts: readLayouts(),
  setups: { A: null, B: null }, active: "A", compare: false,
  results: { A: null, B: null }, cursor: null, corner: 1, colour: "v",
};
let workers = {}, ready = 0, reqId = 0, pending = {}, runTimer = null, mapGeom = null;

// ---------- helpers ----------
const kmh = (v) => v * 3.6;
const fmt = (x, d = 1) => (x == null || isNaN(x) ? "–" : x.toFixed(d));
const fmtTime = (t) => (t >= 100 ? `${Math.floor(t / 60)}:${(t % 60).toFixed(2).padStart(5, "0")}` : t.toFixed(2));
const signed = (x, d = 2) => (x > 0 ? "+" : x < 0 ? "−" : "±") + Math.abs(x).toFixed(d);
const lerp = (a, b, t) => a + (b - a) * t;
function hex(c) { return [1, 3, 5].map((i) => parseInt(c.slice(i, i + 2), 16)); }
function ramp(stops, t) {
  t = Math.min(1, Math.max(0, t)) * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(t)), f = t - i, a = hex(stops[i]), b = hex(stops[i + 1]);
  return `rgb(${a.map((v, k) => Math.round(lerp(v, b[k], f))).join(",")})`;
}
function setupCanvas(cv) {
  const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}
const shown = () => state.results[state.compare ? state.active : "A"] || state.results.A;
const shownKey = () => (state.compare && state.results[state.active] ? state.active : "A");

// ---------- colour channels for the map ----------
const CHANNELS = {
  v: { label: "Speed", unit: "km/h", get: (c, i) => kmh(c.v[i]), div: false, d: 0 },
  ay: { label: "Cornering", unit: "g", get: (c, i) => Math.abs(c.ay[i]), div: false, zero: true, d: 2 },
  ax: { label: "Braking (−) / acceleration (+)", unit: "g", get: (c, i) => c.ax[i], div: true, d: 2 },
  p: { label: "Battery power, regen (−) / drive (+)", unit: "kW", get: (c, i) => c.p[i], div: true, d: 0 },
  slip: { label: "Front tyre slip angle", unit: "deg", get: (c, i) => Math.abs(c.slip_f[i]), div: false, zero: true, d: 1 },
  grip: { label: "Share of tyre grip in use", unit: "%", get: (c, i) => 100 * Math.min(1, Math.max(c.uf[i], c.ur[i])), div: false, zero: true, d: 0 },
};
function channelScale(res, key) {
  const ch = CHANNELS[key], n = res.ch.v.length;
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < n; i++) { const x = ch.get(res.ch, i); if (x < lo) lo = x; if (x > hi) hi = x; }
  if (ch.div) { const m = Math.max(Math.abs(lo), Math.abs(hi)) || 1; lo = -m; hi = m; }
  else if (ch.zero) lo = 0;
  if (hi - lo < 1e-9) hi = lo + 1;
  return { lo, hi, colour: (x) => ramp(ch.div ? DIV : SEQ, (x - lo) / (hi - lo)) };
}

// ---------- track map ----------
function drawMap() {
  const cv = $("map"), { ctx, w, h } = setupCanvas(cv);
  const tr = state.tracks[state.trackId], res = shown();
  if (!tr) return;
  const xs = tr.x, ys = tr.y, n = xs.length, pad = 34;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (let i = 0; i < n; i++) { x0 = Math.min(x0, xs[i]); x1 = Math.max(x1, xs[i]); y0 = Math.min(y0, ys[i]); y1 = Math.max(y1, ys[i]); }
  const cones = tr.cones ? ["left", "right", "orange"].flatMap((k) => (tr.cones[k] || []).map((p) => [p[0], p[1], k])) : [];
  for (const c of cones) { x0 = Math.min(x0, c[0]); x1 = Math.max(x1, c[0]); y0 = Math.min(y0, c[1]); y1 = Math.max(y1, c[1]); }
  // lay long, narrow tracks (the acceleration strip) on their side
  const rot = (y1 - y0) > 1.4 * (x1 - x0 + 1) && w > h;
  // a true 90 degree turn (not a mirror image), so left stays left
  const gx = (i) => (rot ? ys[i] : xs[i]), gy = (i) => (rot ? -xs[i] : ys[i]);
  const [a0, a1, b0, b1] = rot ? [y0, y1, -x1, -x0] : [x0, x1, y0, y1];
  const sc = Math.min((w - 2 * pad) / Math.max(a1 - a0, 1), (h - 2 * pad) / Math.max(b1 - b0, 1));
  const ox = (w - sc * (a1 - a0)) / 2, oy = (h - sc * (b1 - b0)) / 2;
  const px = (i) => ox + (gx(i) - a0) * sc, py = (i) => h - oy - (gy(i) - b0) * sc;
  const P = new Array(n);
  for (let i = 0; i < n; i++) P[i] = [px(i), py(i)];
  mapGeom = { P, closed: tr.closed, labels: [] };

  ctx.lineCap = "round"; ctx.lineJoin = "round";
  ctx.strokeStyle = "#2a2c2a"; ctx.lineWidth = 11;
  ctx.beginPath(); P.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
  if (tr.closed) ctx.closePath();
  ctx.stroke();
  // cone layouts: the cones themselves, to scale (blue on the driver's left, yellow on the right)
  const cr = Math.max(1.6, 0.16 * sc);
  for (const c of cones) {
    const a = rot ? c[1] : c[0], b = rot ? -c[0] : c[1];
    ctx.fillStyle = CONE[c[2]]; ctx.beginPath(); ctx.arc(ox + (a - a0) * sc, h - oy - (b - b0) * sc, c[2] === "orange" ? cr * 1.4 : cr, 0, 7); ctx.fill();
  }
  if (!res) return;

  const ch = CHANNELS[state.colour], scale = channelScale(res, state.colour), m = res.ch.v.length;
  ctx.lineWidth = 4.5;
  for (let i = 0; i < m; i++) {
    const a = P[i], b = P[(i + 1) % n];
    ctx.strokeStyle = scale.colour(ch.get(res.ch, i));
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  }
  // start line marker
  ctx.fillStyle = COL.ink; ctx.beginPath(); ctx.arc(P[0][0], P[0][1], 4, 0, 7); ctx.fill();
  ctx.font = "11px Inter, system-ui, sans-serif"; ctx.fillStyle = COL.ink2; ctx.textAlign = "left"; ctx.textBaseline = "middle";
  ctx.fillText("Start", P[0][0] + 9, P[0][1] - 9);

  // selected corner highlight + numbered labels pushed to the outside of the bend
  const sel = res.corners.find((c) => c.n === state.corner);
  if (sel) {
    ctx.strokeStyle = COL.ink; ctx.lineWidth = 9; ctx.globalAlpha = 0.28;
    ctx.beginPath();
    for (let i = sel.start_i; i <= sel.end_i + 1; i++) { const p = P[i % n]; i === sel.start_i ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]); }
    ctx.stroke(); ctx.globalAlpha = 1;
  }
  ctx.textAlign = "center";
  for (const c of res.corners) {
    const i = c.apex_i, a = P[(i - 2 + n) % n], b = P[(i + 2) % n];
    let nx = -(b[1] - a[1]), ny = b[0] - a[0];
    const len = Math.hypot(nx, ny) || 1; nx /= len; ny /= len;
    // canvas y points down: this normal points right of travel. Outside of a left turn is the right-hand side.
    const out = c.dir === "left" ? 1 : -1;
    const lx = P[i][0] + nx * out * 15, ly = P[i][1] + ny * out * 15, on = c.n === state.corner;
    ctx.beginPath(); ctx.arc(lx, ly, 8, 0, 7);
    ctx.fillStyle = on ? COL.ink : COL.surface; ctx.fill();
    ctx.strokeStyle = on ? COL.ink : COL.ink3; ctx.lineWidth = 1; ctx.stroke();
    ctx.fillStyle = on ? COL.bg : COL.ink2; ctx.font = (on ? "600 " : "") + "10px Inter, system-ui, sans-serif";
    ctx.fillText(c.n, lx, ly + 0.5);
    mapGeom.labels.push({ x: lx, y: ly, n: c.n });
  }
  // cursor
  if (state.cursor != null && state.cursor < m) {
    const p = P[state.cursor];
    ctx.beginPath(); ctx.arc(p[0], p[1], 7, 0, 7); ctx.fillStyle = COL.bg; ctx.fill();
    ctx.beginPath(); ctx.arc(p[0], p[1], 5, 0, 7); ctx.fillStyle = COL.ink; ctx.fill();
  }
  $("legend").innerHTML = `<span>${fmt(scale.lo, ch.d)}</span><div class="bar" style="background:linear-gradient(90deg,${(ch.div ? DIV : SEQ).join(",")})"></div><span>${fmt(scale.hi, ch.d)} ${ch.unit}</span><span>· ${ch.label}</span>`;
}

function mapPointer(e, click) {
  if (!mapGeom || !shown()) return;
  const r = $("map").getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top;
  if (click) {
    const hit = mapGeom.labels.find((l) => Math.hypot(l.x - x, l.y - y) < 12);
    if (hit) return selectCorner(hit.n);
  }
  let best = -1, bd = 1e9;
  const m = shown().ch.v.length;
  for (let i = 0; i < m; i++) { const p = mapGeom.P[i], d = (p[0] - x) ** 2 + (p[1] - y) ** 2; if (d < bd) { bd = d; best = i; } }
  if (bd > 40 * 40) { setCursor(null); return; }
  if (click) {
    const c = shown().corners.find((c) => best >= c.start_i - 4 && best <= c.end_i + 4);
    if (c) selectCorner(c.n);
  } else setCursor(best, { x, y });
}

function setCursor(i, at) {
  state.cursor = i;
  const tip = $("tip"), res = shown();
  if (i == null || !res || !at) tip.hidden = true;
  else {
    const c = res.ch, k = shownKey(), other = state.compare && state.results[k === "A" ? "B" : "A"];
    tip.innerHTML = `<span>Distance</span> <b>${fmt(i * res.ds, 0)} m</b><br><span>Speed</span> <b>${fmt(kmh(c.v[i]), 1)} km/h</b>` +
      (other ? ` <span>(${k === "A" ? "B" : "A"}: ${fmt(kmh(other.ch.v[i]), 1)})</span>` : "") +
      `<br><span>Cornering</span> <b>${fmt(Math.abs(c.ay[i]), 2)} g</b> <span>${c.ay[i] > 0.05 ? "left" : c.ay[i] < -0.05 ? "right" : ""}</span>` +
      `<br><span>${c.ax[i] >= 0 ? "Accelerating" : "Braking"}</span> <b>${fmt(Math.abs(c.ax[i]), 2)} g</b>` +
      `<br><span>Battery power</span> <b>${fmt(c.p[i], 1)} kW</b><br><span>Grip in use</span> <b>${fmt(100 * Math.max(c.uf[i], c.ur[i]), 0)}%</b>`;
    tip.hidden = false;
    const wrap = $("map").clientWidth;
    tip.style.left = Math.min(at.x + 14, wrap - tip.offsetWidth - 4) + "px";
    tip.style.top = Math.max(4, at.y - tip.offsetHeight - 10) + "px";
  }
  drawMap(); drawCharts();
}

// ---------- line charts ----------
const CHARTS = [
  { key: "v", title: "Speed", unit: "km/h", get: (c) => c.v.map(kmh), d: 1 },
  { key: "ay", title: "Cornering acceleration (left +, right −)", unit: "g", get: (c) => c.ay, d: 2, zero: true },
  { key: "ax", title: "Acceleration (+) and braking (−)", unit: "g", get: (c) => c.ax, d: 2, zero: true },
  { key: "p", title: "Battery power (negative = regen charging)", unit: "kW", get: (c) => c.p, d: 1, zero: true },
  { key: "dt", title: "Time gained or lost by B relative to A (above zero = B is behind)", unit: "s", cmp: true, d: 2, zero: true,
    get: (c, all) => all.A.ch.t.map((t, i) => (all.B.ch.t[i] ?? NaN) - t), single: true },
];
const TYRE_CHARTS = [
  { key: "steer", title: "Steering angle at the front wheels (left +, right −)", unit: "deg", get: (c) => c.steer, d: 1, zero: true },
  { key: "slip_f", title: "Front tyre slip angle", unit: "deg", get: (c) => c.slip_f, d: 1, zero: true },
  { key: "slip_r", title: "Rear tyre slip angle", unit: "deg", get: (c) => c.slip_r, d: 1, zero: true },
  { key: "slip_ratio", title: "Wheel slip on the harder-worked axle (spinning +, braking −)", unit: "%", get: (c) => c.slip_ratio, d: 1, zero: true },
  { key: "tv", title: "Torque vectoring turning moment (turning left +, right −; zero unless torque vectoring is selected)", unit: "N·m", get: (c) => c.tv, d: 0, zero: true },
  { key: "temp_f", title: "Front tyre temperature", unit: "°C", get: (c) => c.temp_f, d: 1 },
  { key: "temp_r", title: "Rear tyre temperature", unit: "°C", get: (c) => c.temp_r, d: 1 },
];
const HEAT_CHARTS = [
  { key: "batt_temp", title: "Battery temperature", unit: "°C", get: (c) => c.batt_temp, d: 1 },
  { key: "motor_temp", title: "Motor and inverter temperature", unit: "°C", get: (c) => c.motor_temp, d: 1 },
];
const RIDE_CHARTS = [
  { key: "roll_dyn", title: "Body roll (leaning right +, left −)", unit: "deg", get: (c) => c.roll_dyn, d: 2, zero: true },
  { key: "pitch", title: "Pitch (nose down under braking +, nose up under power −)", unit: "deg", get: (c) => c.pitch, d: 2, zero: true },
  { key: "dv_fl", title: "Front-left damper speed (compressing +, extending −)", unit: "mm/s", get: (c) => c.dv_fl, d: 0, zero: true },
  { key: "dfz", title: "Front-left tyre load: time-based model minus settled model", unit: "N", get: (c) => c.dfz_fl, d: 0, zero: true },
];
function niceTicks(lo, hi, n = 4) {
  const span = hi - lo || 1, step0 = span / n, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => span / s <= n + 0.5) || mag * 10;
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}
function drawLineChart(cv, o) {
  const { ctx, w, h } = setupCanvas(cv);
  const L = 44, R = 10, T = 6, B = o.xlabels ? 20 : 6, n = o.n;
  let lo = Infinity, hi = -Infinity;
  for (const s of o.series) for (const v of s.data) { if (v < lo) lo = v; if (v > hi) hi = v; }
  if (o.zero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
  if (!isFinite(lo)) { lo = 0; hi = 1; }
  const padv = (hi - lo) * 0.08 || 0.5; lo -= padv; hi += padv;
  const X = (i) => L + (i / Math.max(1, n - 1)) * (w - L - R), Y = (v) => T + (1 - (v - lo) / (hi - lo)) * (h - T - B);
  // corner bands
  for (const b of o.bands || []) {
    ctx.fillStyle = b.on ? "rgba(236,238,233,0.13)" : "rgba(236,238,233,0.04)";
    ctx.fillRect(X(b.a), T, Math.max(1, X(b.b) - X(b.a)), h - T - B);
  }
  ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.textBaseline = "middle"; ctx.textAlign = "right";
  for (const t of niceTicks(lo, hi)) {
    ctx.strokeStyle = t === 0 && o.zero ? "#4a4d4a" : "#262826"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(L, Math.round(Y(t)) + 0.5); ctx.lineTo(w - R, Math.round(Y(t)) + 0.5); ctx.stroke();
    ctx.fillStyle = COL.ink3; ctx.fillText(String(t), L - 6, Y(t));
  }
  if (o.xlabels) {
    ctx.textAlign = "center"; ctx.textBaseline = "top";
    for (const t of niceTicks(0, (n - 1) * o.dx, 8)) { ctx.fillText(o.xfmt ? o.xfmt(t) : String(t), X(t / o.dx), h - B + 5); }
  }
  ctx.lineJoin = "round"; ctx.lineWidth = 2;
  for (const s of o.series) {
    ctx.strokeStyle = s.colour; ctx.beginPath();
    let pen = false;
    if (s.dash) ctx.setLineDash(s.dash);
    s.data.forEach((v, i) => { if (isNaN(v)) { pen = false; return; } pen ? ctx.lineTo(X(i), Y(v)) : ctx.moveTo(X(i), Y(v)); pen = true; });
    ctx.stroke(); ctx.setLineDash([]);
    if (o.dots) { ctx.fillStyle = s.colour; s.data.forEach((v, i) => { ctx.beginPath(); ctx.arc(X(i), Y(v), 2.5, 0, 7); ctx.fill(); }); }
  }
  if (o.cursor != null && o.cursor < n) {
    const x = X(o.cursor);
    ctx.strokeStyle = COL.ink3; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, h - B); ctx.stroke();
    for (const s of o.series) {
      const v = s.data[o.cursor]; if (v == null || isNaN(v)) continue;
      ctx.beginPath(); ctx.arc(x, Y(v), 5, 0, 7); ctx.fillStyle = COL.surface; ctx.fill();
      ctx.beginPath(); ctx.arc(x, Y(v), 3.5, 0, 7); ctx.fillStyle = s.colour; ctx.fill();
    }
  }
  cv._idx = (clientX) => { const r = cv.getBoundingClientRect(); return Math.round(((clientX - r.left - L) / (r.width - L - R)) * (n - 1)); };
}

function chartBlock(host, id, title) {
  let el = host.querySelector(`[data-id="${id}"]`);
  if (!el) {
    el = document.createElement("div"); el.className = "chart"; el.dataset.id = id;
    el.innerHTML = `<div class="ct"><span></span><em></em></div><canvas></canvas>`;
    host.appendChild(el);
  }
  el.querySelector("span").textContent = title;
  return el;
}

function drawSet(host, defs) {
  const all = state.results, A = all.A;
  const both = state.compare && all.B, n = A.ch.v.length;
  const bands = A.corners.map((c) => ({ a: c.start_i, b: c.end_i, on: c.n === state.corner }));
  const list = defs.filter((c) => !c.cmp || both);
  host.querySelectorAll(".chart").forEach((el) => { if (!list.some((c) => c.key === el.dataset.id)) el.remove(); });
  list.forEach((c, idx) => {
    const el = chartBlock(host, c.key, `${c.title}, ${c.unit}`), cv = el.querySelector("canvas");
    const series = c.single ? [{ data: c.get(null, all), colour: COL.ink2 }]
      : [{ data: c.get(A.ch), colour: COL.A }].concat(both ? [{ data: c.get(all.B.ch), colour: COL.B }] : []);
    drawLineChart(cv, { n, series, bands, cursor: state.cursor, zero: c.zero, xlabels: idx === list.length - 1, dx: A.ds });
    const i = state.cursor;
    el.querySelector("em").textContent = i == null || i >= n ? "" :
      `${fmt(i * A.ds, 0)} m:  ` + series.map((s, k) => (c.single ? "" : both ? (k ? "B " : "A ") : "") + fmt(s.data[i], c.d)).join("   ") + ` ${c.unit}`;
    if (!cv._wired) {
      cv._wired = true;
      cv.addEventListener("mousemove", (e) => { const j = cv._idx(e.clientX); state.cursor = j >= 0 && j < state.results.A.ch.v.length ? j : null; $("tip").hidden = true; drawMap(); drawCharts(); });
      cv.addEventListener("mouseleave", () => setCursor(null));
      cv.addEventListener("click", (e) => { const j = cv._idx(e.clientX), cc = state.results.A.corners.find((q) => j >= q.start_i && j <= q.end_i); if (cc) selectCorner(cc.n); });
    }
  });
}

function drawCharts() {
  const all = state.results, A = all.A;
  if (!A) return;
  const both = state.compare && all.B;
  drawSet($("charts"), CHARTS);
  drawSet($("rideCharts"), RIDE_CHARTS);
  drawSet($("tyreCharts"), TYRE_CHARTS);
  drawSet($("heatCharts"), HEAT_CHARTS);
  $("chartLegend").innerHTML = both ? `<span><i class="sw a"></i>Setup A</span><span><i class="sw b"></i>Setup B</span>` : "";

  // endurance lap-by-lap
  const lapsCard = $("lapsCard"), lh = $("lapCharts");
  lapsCard.hidden = !(A.lap_rows && A.lap_rows.length);
  if (!lapsCard.hidden) {
    const mk = (key, title, get) => {
      const el = chartBlock(lh, key, title), nl = A.laps;
      const padTo = (rows) => Array.from({ length: nl }, (_, i) => (rows[i] ? get(rows[i]) : NaN));
      const series = [{ data: padTo(A.lap_rows), colour: COL.A }].concat(both && all.B.lap_rows.length ? [{ data: padTo(all.B.lap_rows), colour: COL.B }] : []);
      drawLineChart(el.querySelector("canvas"), { n: nl, series, dots: true, xlabels: true, dx: 1, xfmt: (t) => "Lap " + (t + 1), zero: key === "soc" });
    };
    mk("lapt", "Lap time, s (lap 1 is from a standing start)", (r) => r.time);
    mk("soc", "Battery charge at the end of each lap, %", (r) => r.soc_end);
    mk("lbt", "Battery temperature at the end of each lap, °C", (r) => r.batt_temp);
    mk("lmt", "Motor and inverter temperature at the end of each lap, °C", (r) => r.motor_temp);
    mk("lpa", "Battery power available at the start of each lap, kW", (r) => r.p_avail);
    mk("ltf", "Front tyre temperature at the end of each lap, °C", (r) => r.temp_f);
    mk("ltr", "Rear tyre temperature at the end of each lap, °C", (r) => r.temp_r);
    mk("lwf", "Front tyre wear at the start of each lap, %", (r) => r.wear_f);
    mk("lwr", "Rear tyre wear at the start of each lap, %", (r) => r.wear_r);
  }
}

// ---------- tyre panel ----------
function drawTyres() {
  const A = state.results.A, B = state.compare ? state.results.B : null;
  if (!A || !A.tyres) return;
  const t = A.tyres, tb = B && B.tyres, multi = A.lap_rows && A.lap_rows.length;
  const tiles = [
    ["Tyre temperature at finish, front / rear", (q) => `${fmt(q.temp_f_end, 0)} / ${fmt(q.temp_r_end, 0)}`, "°C", `Tread temperature when the run ends. It started at ${fmt(t.temp_start, 0)} °C and the tyres grip best at ${fmt(t.temp_opt, 0)} °C.`],
    ["Average on the lap shown, front / rear", (q) => `${fmt(q.temp_f_mean, 0)} / ${fmt(q.temp_r_mean, 0)}`, "°C", "Average tread temperature over the lap in the charts. For a single lap this is the temperature used to set tyre grip."],
    ["Grip available at that temperature, front / rear", (q) => `${fmt(q.grip_f, 1)} / ${fmt(q.grip_r, 1)}`, "%", "Share of full grip the tyres give at their average temperature. 100 means they are at their best temperature."],
    ["Energy lost to sliding per lap, front / rear", (q) => `${fmt(q.slide_kj_f, 0)} / ${fmt(q.slide_kj_r, 0)}`, "kJ", "Work done by the tyres sliding against the road on the lap shown. This is what heats and wears them."],
  ].concat(multi ? [["Tyre wear at finish, front / rear", (q) => `${fmt(q.wear_f, 1)} / ${fmt(q.wear_r, 1)}`, "%", "Share of tyre life used by the end of the run. Wear follows the energy lost to sliding, and rises faster when the tyres are hotter than their best temperature."]] : []);
  $("tyreKpis").innerHTML = tiles.map(([l, f, u, tip]) => `<div class="kpi small" title="${tip}"><div class="l">${l}</div><div class="v">${f(t)}<small>${u}</small></div>` +
    `<div class="d">${tb ? `<i class="sw b"></i>B ${f(tb)}` : ""}</div></div>`).join("");
}

// ---------- battery and motor heat panel ----------
function drawHeat() {
  const A = state.results.A, B = state.compare ? state.results.B : null;
  if (!A || !A.heat) return;
  const h = A.heat, hb = B && B.heat;
  const tiles = [
    ["Battery temperature, start / finish", (q) => `${fmt(q.batt_start, 0)} / ${fmt(q.batt_end, 0)}`, "°C", "Pack temperature at the start and end of the run. The current limit is cut from 50 °C and the rules stop the car at 60 °C."],
    ["Motor temperature, start / peak", (q) => `${fmt(q.motor_start, 0)} / ${fmt(q.motor_peak, 0)}`, "°C", "Motor and inverter temperature at the start and at its hottest. Torque is cut from 100 °C."],
    ["Lowest battery current limit", (q) => fmt(q.batt_cut_min, 0), "%", "Share of the normal current limit the controller allowed at the hottest point of the run. 100 means the pack never got hot enough to be cut back. Applied at the start of each lap."],
    ["Lowest motor torque limit", (q) => fmt(q.motor_cut_min, 0), "%", "Share of peak torque the controller allowed at the hottest point of the run. 100 means no cut-back. Applied at the start of each lap."],
  ];
  $("heatKpis").innerHTML = tiles.map(([l, f, u, tip]) => `<div class="kpi small" title="${tip}"><div class="l">${l}</div><div class="v">${f(h)}<small>${u}</small></div>` +
    `<div class="d">${hb ? `<i class="sw b"></i>B ${f(hb)}` : ""}</div></div>`).join("");
}

// ---------- suspension and damper panel ----------
function drawBars(cv, labels, series, unit) {
  const { ctx, w, h } = setupCanvas(cv);
  const L = 8, R = 8, T = 18, B = 22, n = labels.length, k = series.length;
  const hi = Math.max(1, ...series.flatMap((s) => s.data)) * 1.12;
  const gw = (w - L - R) / n, bw = Math.min(34, (gw - 14) / k - 2);
  ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.textAlign = "center";
  ctx.strokeStyle = "#4a4d4a"; ctx.beginPath(); ctx.moveTo(L, h - B + 0.5); ctx.lineTo(w - R, h - B + 0.5); ctx.stroke();
  labels.forEach((lab, i) => {
    const cx = L + gw * (i + 0.5);
    ctx.fillStyle = COL.ink3; ctx.textBaseline = "top"; ctx.fillText(lab, cx, h - B + 6);
    series.forEach((s, j) => {
      const v = s.data[i], bh = (v / hi) * (h - T - B), x = cx - (k * (bw + 2)) / 2 + j * (bw + 2) + 1, y = h - B - bh;
      ctx.fillStyle = s.colour; ctx.beginPath(); ctx.roundRect(x, y, bw, bh, [4, 4, 0, 0]); ctx.fill();
      ctx.fillStyle = COL.ink2; ctx.textBaseline = "bottom"; ctx.fillText(v.toFixed(v < 10 ? 1 : 0) + unit, x + bw / 2, y - 3);
    });
  });
}
function drawRide() {
  const A = state.results.A, B = state.compare ? state.results.B : null;
  if (!A || !A.ride) return;
  const r = A.ride, rb = B && B.ride;
  const tiles = [
    ["Time lost to body movement", (q) => signed(q.time_cost, 2), "s", "Lap time with the time-based tyre loads fed back into grip, minus lap time if the body settled instantly. For endurance this is for one flying lap."],
    ["Lap if the body settled instantly", (q) => fmtTime(q.time_settled), "s", "The lap time from the settled model alone, with no spring and damper effects."],
    ["Tyre load flutter over bumps, front / rear", (q) => `${fmt(q.flutter_f, 1)} / ${fmt(q.flutter_r, 1)}`, "%", "Typical variation in tyre load caused by the road surface, as a share of the standing load, at this lap's average speed. Less is better: a tyre with a steady load grips more."],
    ["Wheel hop frequency, front / rear", (q) => `${fmt(q.hop_f, 1)} / ${fmt(q.hop_r, 1)}`, "Hz", "How fast a wheel bounces between the tyre and the suspension spring."],
    ["Ride frequency, front / rear", (q) => `${fmt(q.freq_f, 2)} / ${fmt(q.freq_r, 2)}`, "Hz", "How fast the body bounces on its springs. FS cars with wings usually sit between 3 and 4.5 Hz."],
    ["Damping ratio, front / rear", (q) => `${fmt(q.zeta_f, 2)} / ${fmt(q.zeta_r, 2)}`, "", "1.0 is the least damping that stops bouncing with no overshoot. 0.6 to 0.8 is a common target."],
    ["Roll damping ratio", (q) => fmt(q.zeta_roll, 2), "", "Below 1 the body overshoots its lean on turn-in, then settles."],
    ["Roll per g of cornering", (q) => fmt(q.roll_gradient, 2), "deg/g", "Roll gradient: how far the body leans for each g of cornering."],
    ["Peak roll", (q) => fmt(q.roll_max, 2), "deg", "Largest lean angle reached on this lap."],
    ["Peak dive / squat", (q) => `${fmt(q.dive_max, 2)} / ${fmt(q.squat_max, 2)}`, "deg", "Nose down under braking, nose up under power."],
    ["Peak damper speed, front / rear", (q) => `${fmt(q.dv_f_max, 0)} / ${fmt(q.dv_r_max, 0)}`, "mm/s", "Fastest suspension movement caused by the driver's inputs."],
    ["Most suspension travel used, front / rear", (q) => `${fmt(q.sus_f_max, 1)} / ${fmt(q.sus_r_max, 1)}`, "mm", "Compression from the standing ride height, from downforce, braking and squat."],
  ];
  $("rideKpis").innerHTML = tiles.map(([l, f, u, tip]) => `<div class="kpi small" title="${tip}"><div class="l">${l}</div><div class="v">${f(r)}<small>${u}</small></div>` +
    `<div class="d">${rb ? `<i class="sw b"></i>B ${f(rb)}` : ""}</div></div>`).join("");
  const sw = r.sweep, bc = $("bumpChart");
  drawLineChart(bc, { n: sw.mult.length, dots: true, xlabels: true, dx: 1, xfmt: (t) => "×" + sw.mult[t],
    series: [{ data: sw.var_f, colour: COL.A }].concat(rb ? [{ data: rb.sweep.var_f, colour: COL.B }] : []) });
  const best = (q) => q.sweep.mult[q.sweep.var_f.indexOf(Math.min(...q.sweep.var_f))];
  $("bumpNote").textContent = r.flutter_f > 0
    ? `Lowest at ×${best(r)} of the current front damper rate` + (rb ? ` (B: ×${best(rb)})` : "") + ". Softer than that and the body and wheel bounce; stiffer and bumps are passed straight into the tyre."
    : "Track roughness is 0, so there is no load flutter to show.";
  const labels = r.bins.map((b, i) => `${i ? r.bins[i - 1] : 0} to ${b}`).concat([`over ${r.bins[r.bins.length - 1]}`]);
  for (const [id, key] of [["histF", "hist_f"], ["histR", "hist_r"]])
    drawBars($(id), labels, [{ data: r[key], colour: COL.A }].concat(rb ? [{ data: rb[key], colour: COL.B }] : []), "%");
}

// ---------- KPI tiles ----------
function drawKpis() {
  const A = state.results.A, B = state.compare ? state.results.B : null;
  if (!A) return;
  const kind = A.kind;
  const timeLabel = { accel: "75 m time", skidpad: "Skidpad lap", autocross: "Lap time (standing start)", endurance: `Total time, ${A.laps} laps`, circuit: "Lap time (flying)" }[kind];
  const tiles = [
    [timeLabel, (r) => fmtTime(r.time), "s", (r) => r.time, 2, true],
    ["Top speed", (r) => fmt(kmh(r.v_max), 1), "km/h", (r) => kmh(r.v_max), 1],
    ["Peak cornering", (r) => fmt(r.ay_max, 2), "g", (r) => r.ay_max, 2],
    ["Peak braking", (r) => fmt(-r.ax_min, 2), "g", (r) => -r.ax_min, 2],
    ["Energy used (net)", (r) => fmt(r.energy_kwh, 2), "kWh", (r) => r.energy_kwh, 2],
    ["Battery at finish", (r) => fmt(r.soc_end, 1), "%", (r) => r.soc_end, 1],
  ];
  if (kind === "endurance") tiles.splice(1, 0, ["Flying lap", (r) => fmtTime(r.lap_time), "s", (r) => r.lap_time, 2]);
  $("kpis").innerHTML = tiles.map(([l, f, u, raw, d]) => `<div class="kpi"><div class="l">${l}</div><div class="v">${f(A)}<small>${u}</small></div>` +
    `<div class="d">${B ? `<i class="sw b"></i>B ${f(B)} (${signed(raw(B) - raw(A), d)})` : ""}</div></div>`).join("");
  const msgs = [];
  for (const [k, r] of [["A", A], ["B", B]]) if (r && !r.finished)
    msgs.push(`Setup ${k} runs out of battery after ${r.laps_done} of ${r.laps} laps, so the total time is not a finishing time. Lower the power limit under Conditions (teams commonly run 25 to 45 kW in endurance), raise regen, or fit a bigger battery.`);
  $("notice").hidden = !msgs.length; $("notice").innerHTML = msgs.join("<br>");
}

// ---------- corner details ----------
function selectCorner(n) {
  const A = state.results.A; if (!A || !A.corners.length) return;
  state.corner = ((n - 1 + A.corners.length) % A.corners.length) + 1;
  drawCorner(); drawMap(); drawCharts(); drawTable();
}
function drawCorner() {
  const A = state.results.A, B = state.compare ? state.results.B : null, host = $("corner");
  if (!A) return;
  $("cornerCard").hidden = $("tableCard").hidden = false;
  if (!A.corners.length) {
    $("cornerTitle").textContent = "Corner details";
    host.innerHTML = `<div class="empty">${A.kind === "accel" ? "The acceleration run is a straight line, so there are no corners to show." : "Skidpad is one constant-radius circle each way. Use the map and charts to read the steady cornering state."}</div>`;
    $("tableCard").hidden = true; return;
  }
  if (state.corner > A.corners.length) state.corner = 1;
  const a = A.corners[state.corner - 1], b = B && B.corners[state.corner - 1];
  $("cornerTitle").textContent = `Corner ${a.n}: ${a.dir}-hander, ${fmt(a.radius, 1)} m radius at its tightest`;
  const lim = (c) => (c.limit === "front" ? "Front (understeer)" : "Rear (oversteer)");
  const rows = [
    ["Entry speed", "km/h", (c) => kmh(c.v_entry), 1], ["Minimum speed", "km/h", (c) => kmh(c.v_apex), 1], ["Exit speed", "km/h", (c) => kmh(c.v_exit), 1],
    ["Peak cornering", "g", (c) => c.ay_peak, 2], ["Peak braking on approach", "g", (c) => c.brake_peak, 2], ["Peak acceleration on exit", "g", (c) => c.accel_exit, 2],
    ["Time in corner", "s", (c) => c.time, 2],
    ["Front tyre grip used at slowest point", "%", (c) => 100 * Math.min(c.uf, 1), 0], ["Rear tyre grip used at slowest point", "%", (c) => 100 * Math.min(c.ur, 1), 0],
    ["Front tyre slip angle at slowest point", "deg", (c) => c.slip_f, 1], ["Rear tyre slip angle at slowest point", "deg", (c) => c.slip_r, 1],
    ["Steering angle at slowest point", "deg", (c) => c.steer, 1],
    ["Body roll", "deg", (c) => Math.abs(c.roll), 2],
    ["Outside front tyre camber to the road", "deg", (c) => c.cam_fo, 2], ["Outside rear tyre camber to the road", "deg", (c) => c.cam_ro, 2], ["Battery power at exit", "kW", (c) => c.p_exit, 1], ["Motor torque at exit", "N·m", (c) => c.torque_exit, 0],
  ];
  let html = `<p class="sub">Starts ${fmt(a.s_start, 0)} m into the lap, slowest point at ${fmt(a.s_apex, 0)} m. Axle nearest its grip limit: <b>${lim(a)}</b>${b ? `, B: <b>${lim(b)}</b>` : ""}.</p>`;
  html += `<table class="ctab"><thead><tr><th></th><th>${b ? '<i class="sw a"></i> A' : ""}</th>${b ? '<th><i class="sw b"></i> B</th><th>B − A</th>' : ""}</tr></thead><tbody>`;
  for (const [l, u, f, d] of rows) html += `<tr><td>${l}, ${u}</td><td>${fmt(f(a), d)}</td>${b ? `<td>${fmt(f(b), d)}</td><td class="delta">${signed(f(b) - f(a), d)}</td>` : ""}</tr>`;
  html += `</tbody></table><div class="loads">`;
  const tyres = (c, k) => {
    const mx = Math.max(...c.fz, 1), names = ["Front left", "Front right", "Rear left", "Rear right"];
    return `<div class="car"><div class="t">${b ? `<i class="sw ${k.toLowerCase()}"></i>` : ""}Tyre loads at slowest point${b ? ", " + k : ""}, N</div>` +
      c.fz.map((f, i) => `<div class="tyre ${k}"><div class="n">${names[i]}</div><div class="x">${f}</div><i style="width:${(100 * f) / mx}%"></i></div>`).join("") + `</div>`;
  };
  html += tyres(a, "A") + (b ? tyres(b, "B") : "") + `</div>`;
  host.innerHTML = html;
}
function drawTable() {
  const A = state.results.A, B = state.compare ? state.results.B : null, t = $("ctable");
  if (!A || !A.corners.length) { t.innerHTML = ""; return; }
  const head = ["#", "Turn", "Radius, m", "Entry, km/h", "Min, km/h", "Exit, km/h", "Cornering, g", "Braking, g", "Time, s"].concat(B ? ["B − A time, s"] : []);
  t.innerHTML = `<thead><tr>${head.map((h) => `<th>${h}</th>`).join("")}</tr></thead><tbody>` + A.corners.map((c, i) =>
    `<tr data-n="${c.n}" class="${c.n === state.corner ? "on" : ""}"><td>${c.n}</td><td>${c.dir}</td><td>${fmt(c.radius, 1)}</td><td>${fmt(kmh(c.v_entry), 1)}</td><td>${fmt(kmh(c.v_apex), 1)}</td><td>${fmt(kmh(c.v_exit), 1)}</td><td>${fmt(c.ay_peak, 2)}</td><td>${fmt(c.brake_peak, 2)}</td><td>${fmt(c.time, 2)}</td>${B && B.corners[i] ? `<td>${signed(B.corners[i].time - c.time, 2)}</td>` : ""}</tr>`).join("") + "</tbody>";
}

// ---------- validation against logged data ----------
let validation = null;
fetch(new URL("../data/validation.json", import.meta.url)).then((r) => r.json()).then((v) => { validation = v; drawValidation(); }).catch(() => {});
function drawValidation() {
  const A = state.results.A, B = state.compare ? state.results.B : null, card = $("valCard"), L = validation;
  card.hidden = !(L && A && A.track_id === "fsuk_endurance" && A.shown_lap === 2);
  if (card.hidden) return;
  const n = Math.min(A.ch.v.length, L.v.length), lv = L.v.slice(0, n).map(kmh), sv = A.ch.v.slice(0, n).map(kmh);
  const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length;
  const ms = mean(sv), ml = mean(lv);
  let sxy = 0, sxx = 0, syy = 0, se = 0;
  for (let i = 0; i < n; i++) { sxy += (sv[i] - ms) * (lv[i] - ml); sxx += (sv[i] - ms) ** 2; syy += (lv[i] - ml) ** 2; se += (sv[i] - lv[i]) ** 2; }
  const eLog = L.lap_energy_kwh[L.best_lap - 1], eSim = A.lap_rows[1].e_kwh;
  const pct = (sim, log) => `${signed(100 * (sim - log) / log, 1)}%`;
  const tiles = [
    ["Lap time", `${fmt(A.lap_time, 2)}`, "s", `logged ${fmt(L.best_time, 2)} s, error ${pct(A.lap_time, L.best_time)}`],
    ["Energy per lap", `${fmt(eSim, 3)}`, "kWh", `logged ${fmt(eLog, 3)} kWh, error ${pct(eSim, eLog)}`],
    ["Speed error (RMS)", fmt(Math.sqrt(se / n), 1), "km/h", `average ${signed(ms - ml, 1)} km/h, correlation ${fmt(sxy / Math.sqrt(sxx * syy), 2)}`],
    ["Top speed", fmt(Math.max(...sv), 1), "km/h", `logged ${fmt(Math.max(...lv), 1)} km/h`],
    ["Peak cornering", fmt(A.ay_max, 2), "g", `logged ${fmt(L.peak_lat_g, 2)} g`],
    ["Peak braking", fmt(-A.ax_min, 2), "g", `logged ${fmt(L.peak_brake_g, 2)} g`],
    ["Peak power", fmt(A.p_max, 1), "kW", `logged ${fmt(L.peak_power_kw, 1)} kW`],
  ];
  $("valKpis").innerHTML = tiles.map(([l, v, u, d]) => `<div class="kpi small"><div class="l">${l}</div><div class="v">${v}<small>${u}</small></div><div class="d err">${d}</div></div>`).join("");
  $("valIntro").textContent = `Logged data: ${L.source} The grey line is the fastest logged lap (lap ${L.best_lap}, ${fmt(L.best_time, 2)} s). The logged laps ranged from ${fmt(Math.min(...L.lap_times), 1)} to ${fmt(Math.max(...L.lap_times), 1)} s. Peak g figures from the log are the level exceeded 1% of the time, from GPS.`;
  $("valLegend").innerHTML = `<span><i class="sw log"></i>Logged</span><span><i class="sw a"></i>Setup A</span>` + (B ? `<span><i class="sw b"></i>Setup B</span>` : "");
  const bands = A.corners.map((c) => ({ a: c.start_i, b: c.end_i, on: c.n === state.corner }));
  const mk = (id, log, get, last) => drawLineChart($(id), { n, bands, cursor: state.cursor, xlabels: last, dx: A.ds, zero: !last ? false : true,
    series: [{ data: log, colour: COL.ink2 }, { data: get(A), colour: COL.A }].concat(B && B.shown_lap === 2 ? [{ data: get(B), colour: COL.B }] : []) });
  mk("valSpeed", lv, (r) => r.ch.v.slice(0, n).map(kmh), false);
  mk("valPower", L.p.slice(0, n), (r) => r.ch.p.slice(0, n), true);
}

// ---------- correlation rating (ISO/TS 18571 method, see correlation.js) ----------
function drawCorrelation() {
  const A = state.results.A, L = validation, card = $("corrCard");
  card.hidden = !(L && A && A.track_id === "fsuk_endurance" && A.shown_lap === 2);
  if (card.hidden) return;
  const n = Math.min(A.ch.v.length, L.v.length);
  const rows = [
    ["Speed", "vCar", L.v.slice(0, n), A.ch.v.slice(0, n)],
    ["Battery power", "PBatt", L.p.slice(0, n), A.ch.p.slice(0, n)],
  ].map(([label, ch, log, sim]) => [label, ch, rate(log, sim)]);
  const bar = (x) => `<span class="subbar"><i style="width:${(100 * x).toFixed(0)}%"></i></span>${fmt(x, 2)}`;
  const worst = rows.reduce((w, r) => (r[2].R < w.R ? r[2] : w), rows[0][2]);
  $("corrOverall").innerHTML = `Run grade <span class="grade ${worst.grade.cls}">${worst.grade.name}</span>`;
  $("corrOut").innerHTML = `<table class="ctab"><thead><tr><th>Channel (Setup A vs fastest logged lap)</th><th>Corridor</th><th>Phase</th><th>Magnitude</th><th>Slope</th><th>R</th><th>Grade</th></tr></thead><tbody>` +
    rows.map(([label, ch, r]) => `<tr><td>${label} <span class="delta">${ch}</span></td><td>${bar(r.Z)}</td><td>${bar(r.P)}</td><td>${bar(r.M)}</td><td>${bar(r.S)}</td><td><b>${fmt(r.R, 3)}</b></td><td><span class="grade ${r.grade.cls}">${r.grade.name}</span></td></tr>`).join("") +
    `</tbody></table>`;
}

// ---------- grip envelope (g-g-v) ----------
function drawGgv() {
  const res = shown(), other = state.compare ? state.results[shownKey() === "A" ? "B" : "A"] : null;
  if (!res || !res.ggv) return;
  const cv = $("ggv"), { ctx, w, h } = setupCanvas(cv), g = res.ggv, both = !!(other && other.ggv);
  const L = 44, R = 12, T = 10, B = 30;
  let ayM = 0.5, axHi = 0.5, axLo = -0.5;
  const sets = [g].concat(both ? [other.ggv] : []);
  for (const q of sets) for (const c of q.curves) { ayM = Math.max(ayM, ...c.ay); axHi = Math.max(axHi, ...c.acc); axLo = Math.min(axLo, ...c.brake); }
  for (let i = 0; i < res.ch.v.length; i++) { ayM = Math.max(ayM, Math.abs(res.ch.ay[i])); axHi = Math.max(axHi, res.ch.ax[i]); axLo = Math.min(axLo, res.ch.ax[i]); }
  ayM *= 1.06; axHi *= 1.08; axLo *= 1.06;
  const X = (a) => L + ((a + ayM) / (2 * ayM)) * (w - L - R), Y = (a) => T + ((axHi - a) / (axHi - axLo)) * (h - T - B);
  ctx.font = "10.5px Inter, system-ui, sans-serif";
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const t of niceTicks(axLo, axHi, 6)) {
    ctx.strokeStyle = t === 0 ? "#4a4d4a" : "#262826"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(L, Math.round(Y(t)) + 0.5); ctx.lineTo(w - R, Math.round(Y(t)) + 0.5); ctx.stroke();
    ctx.fillStyle = COL.ink3; ctx.fillText(String(t), L - 6, Y(t));
  }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const t of niceTicks(-ayM, ayM, 8)) {
    ctx.strokeStyle = t === 0 ? "#4a4d4a" : "#262826"; ctx.beginPath(); ctx.moveTo(Math.round(X(t)) + 0.5, T); ctx.lineTo(Math.round(X(t)) + 0.5, h - B); ctx.stroke();
    ctx.fillStyle = COL.ink3; ctx.fillText(String(t), X(t), h - B + 5);
  }
  ctx.fillText("Cornering, g (right −, left +)", (L + w - R) / 2, h - 13);
  ctx.save(); ctx.translate(11, (T + h - B) / 2); ctx.rotate(-Math.PI / 2); ctx.textBaseline = "middle"; ctx.fillText("Braking (−) / acceleration (+), g", 0, 0); ctx.restore();
  // the lap's operating points, coloured by speed on the same scale as the outlines
  const vLo = g.speeds[0] || 10, vHi = g.speeds[g.speeds.length - 1] || 30, col = (v) => ramp(SEQ, (v - vLo) / Math.max(1, vHi - vLo));
  const n = res.ch.v.length, stride = Math.max(1, Math.floor(n / 2500));
  ctx.globalAlpha = 0.55;
  for (let i = 0; i < n; i += stride) { ctx.fillStyle = both ? COL[shownKey()] : col(res.ch.v[i]); ctx.beginPath(); ctx.arc(X(res.ch.ay[i]), Y(res.ch.ax[i]), 1.6, 0, 7); ctx.fill(); }
  ctx.globalAlpha = 1;
  const outline = (c, colour, width) => {
    ctx.strokeStyle = colour; ctx.lineWidth = width; ctx.lineJoin = "round"; ctx.beginPath();
    const m = c.ay.length, pts = [];
    for (let i = 0; i < m; i++) pts.push([c.ay[i], c.acc[i]]);
    for (let i = m - 1; i >= 0; i--) pts.push([c.ay[i], c.brake[i]]);
    for (let i = 0; i < m; i++) pts.push([-c.ay[i], c.brake[i]]);
    for (let i = m - 1; i >= 0; i--) pts.push([-c.ay[i], c.acc[i]]);
    pts.forEach((p, i) => (i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1]))));
    ctx.closePath(); ctx.stroke();
  };
  if (both) { for (const c of other.ggv.curves) outline(c, COL[shownKey() === "A" ? "B" : "A"], 1.4); for (const c of g.curves) outline(c, COL[shownKey()], 1.4); }
  else for (const c of g.curves) outline(c, col(c.v), 2);
  $("ggvLegend").innerHTML = both
    ? `<span><i class="sw a"></i>Setup A</span><span><i class="sw b"></i>Setup B</span><span>one outline per speed, ${g.speeds.map((v) => fmt(kmh(v), 0)).join(", ")} km/h (inner to outer at the sides)</span>`
    : g.curves.map((c) => `<span><i class="sw" style="background:${col(c.v)}"></i>${fmt(kmh(c.v), 0)} km/h</span>`).join("");
  const lo = g.curves[0], hi = g.curves[g.curves.length - 1], ob = both ? other.ggv : null, last = (a) => a[a.length - 1];
  const tiles = lo ? [
    [`Cornering limit at ${fmt(kmh(lo.v), 0)} km/h`, (q) => last(q.curves[0].ay), "g", "The widest point of the slowest outline: tyre grip with almost no downforce."],
    [`Cornering limit at ${fmt(kmh(hi.v), 0)} km/h`, (q) => last(last(q.curves).ay), "g", "The widest point of the fastest outline. The gain over the slow figure is what downforce adds."],
    [`Straight-line braking at ${fmt(kmh(hi.v), 0)} km/h`, (q) => -last(q.curves).brake[0], "g", "The bottom of the fastest outline: tyre grip, downforce, drag and the brake bias."],
    [`Straight-line acceleration at ${fmt(kmh(lo.v), 0)} km/h`, (q) => q.curves[0].acc[0], "g", "The top of the slowest outline: rear tyre grip or motor torque, whichever is lower."],
    [`Straight-line acceleration at ${fmt(kmh(hi.v), 0)} km/h`, (q) => last(q.curves).acc[0], "g", "The top of the fastest outline: here the motor's power is the limit, less air drag."],
    ["Lap points using over 95% of the envelope", (q) => q === g ? used(res) : used(other), "%", "Share of the lap spent within 5% of the outline for its speed. Higher means the car is being driven closer to its limit."],
  ] : [];
  $("ggvKpis").innerHTML = tiles.map(([l, f, u, tip]) => `<div class="kpi small" title="${tip}"><div class="l">${l}</div><div class="v">${fmt(f(g), u === "%" ? 0 : 2)}<small>${u}</small></div>` +
    `<div class="d">${ob && ob.curves.length ? `<i class="sw ${shownKey() === "A" ? "b" : "a"}"></i>${shownKey() === "A" ? "B" : "A"} ${fmt(f(ob), u === "%" ? 0 : 2)}` : ""}</div></div>`).join("");
}
// Share of lap points within 5% of the outline for their speed (outline found by blending the two nearest speeds).
function used(res) {
  const cs = res.ggv.curves; if (!cs.length) return NaN;
  const at = (c, ay, key) => { const a = c.ay, m = a.length; if (ay >= a[m - 1]) return null; let i = 0; while (a[i + 1] < ay) i++; const f = (ay - a[i]) / (a[i + 1] - a[i] || 1); return c[key][i] + f * (c[key][i + 1] - c[key][i]); };
  let hit = 0, n = res.ch.v.length;
  for (let i = 0; i < n; i++) {
    const v = res.ch.v[i], ay = Math.abs(res.ch.ay[i]), ax = res.ch.ax[i], key = ax >= 0 ? "acc" : "brake";
    let j = 0; while (j < cs.length - 2 && cs[j + 1].v < v) j++;
    const c0 = cs[j], c1 = cs[Math.min(cs.length - 1, j + 1)], f = c1 === c0 ? 0 : Math.min(1, Math.max(0, (v - c0.v) / (c1.v - c0.v)));
    const l0 = at(c0, ay, key), l1 = at(c1, ay, key);
    if (l0 == null || l1 == null) { hit++; continue; }                    // beyond the cornering limit of an outline: at the limit
    const lim = l0 + f * (l1 - l0), ayLim = c0.ay[c0.ay.length - 1] + f * (c1.ay[c1.ay.length - 1] - c0.ay[c0.ay.length - 1]);
    if (Math.abs(lim) < 0.05 || ax / lim > 0.95 || ay / ayLim > 0.95) hit++;
  }
  return (100 * hit) / n;
}

// ---------- sensitivity sweep ----------
const sweepParams = () => { const g = state.schema.groups; return [{ ...g.cond, scope: "cond" }].concat(g.car.map((x) => ({ ...x, scope: "car" }))).map((grp) => ({ ...grp, params: grp.params.filter((p) => !p.options) })); };
const sweepDef = () => { const [scope, key] = $("swParam").value.split("."); return { scope, key, p: sweepParams().find((g) => g.scope === scope && g.params.some((q) => q.key === key)).params.find((q) => q.key === key) }; };
function sweepRange() {
  const { scope, key, p } = sweepDef(), cur = +state.setups[state.active][scope][key];
  const dec = Math.max(0, -Math.floor(Math.log10(p.step || 1))), r = (x) => +Math.min(p.max, Math.max(p.min, x)).toFixed(dec);
  let lo = r(cur - 0.2 * Math.abs(cur)), hi = r(cur + 0.2 * Math.abs(cur));
  if (hi - lo < 4 * (p.step || 1)) { lo = r(cur - 0.25 * (p.max - p.min)); hi = r(cur + 0.25 * (p.max - p.min)); }
  for (const id of ["swFrom", "swTo"]) { $(id).min = p.min; $(id).max = p.max; $(id).step = p.step; }
  $("swFrom").value = lo; $("swTo").value = hi;
}
function initSweep() {
  $("swParam").innerHTML = sweepParams().map((g) => `<optgroup label="${g.name}">${g.params.map((p) => `<option value="${g.scope}.${p.key}">${p.label}${p.unit ? ", " + p.unit : ""}</option>`).join("")}</optgroup>`).join("");
  $("swParam").value = "car.mass_car"; if (!$("swParam").value) $("swParam").selectedIndex = 0;
  sweepRange();
  $("swParam").onchange = sweepRange;
  $("swRun").onclick = () => runSweep().catch((err) => { $("swOut").innerHTML = `<div class="empty">Sweep stopped: ${esc(err.message)}</div>`; $("swRun").disabled = false; });
}
let sweepData = null;
async function runSweep() {
  const { scope, key, p } = sweepDef(), track = state.trackId, setup = clone(state.setups[state.active]), which = state.active;
  let lo = Math.min(p.max, Math.max(p.min, parseFloat($("swFrom").value))), hi = Math.min(p.max, Math.max(p.min, parseFloat($("swTo").value)));
  if (isNaN(lo) || isNaN(hi) || lo === hi) throw new Error("give two different numbers for the range");
  if (lo > hi) [lo, hi] = [hi, lo];
  const steps = +$("swSteps").value, dec = Math.max(0, -Math.floor(Math.log10(p.step || 1))) + 1;
  const vals = Array.from({ length: steps }, (_, i) => +(lo + ((hi - lo) * i) / (steps - 1)).toFixed(dec));
  $("swRun").disabled = true; let done = 0;
  $("swOut").innerHTML = `<div class="empty">Running ${steps} simulations… 0 of ${steps}</div>`;
  const runs = await Promise.all(vals.map((v) => { const c = clone(setup); c[scope][key] = v; return ask(track, c).then((r) => { $("swOut").firstChild.textContent = `Running ${steps} simulations… ${++done} of ${steps}`; return r; }); }));
  sweepData = { p, vals, runs, which, track: state.tracks[track].name, cur: +setup[scope][key], laps: runs[0].laps, trackId: track, scope, key, st: stamp(sweepDeps(which, track, scope, key)) };
  $("swRun").disabled = false; drawSweep(); drawBadges();
}
function drawSweep() {
  const d = sweepData; if (!d) return;
  const { p, vals, runs } = d, n = vals.length, unit = p.unit ? " " + p.unit : "", lab = p.label.charAt(0).toLowerCase() + p.label.slice(1);
  const time = runs.map((r) => (r.finished ? r.time : NaN)), energy = runs.map((r) => r.energy_kwh);
  const ok = time.map((t, i) => (isNaN(t) ? -1 : i)).filter((i) => i >= 0), dnf = n - ok.length;
  let note = "";
  if (ok.length >= 2) {
    const a = ok[0], b = ok[ok.length - 1], per = (time[b] - time[a]) / (vals[b] - vals[a]), perE = (energy[b] - energy[a]) / (vals[b] - vals[a]);
    const best = ok.reduce((m, i) => (time[i] < time[m] ? i : m), ok[0]);
    const big = Math.abs(per) < 0.005 ? 100 : Math.abs(per) < 0.05 ? 10 : 1;
    note = `On <b>${esc(d.track)}</b>${d.laps > 1 ? ` (${d.laps} laps)` : ""}, Setup ${d.which}: across this range each extra <b>${big}${unit}</b> of ${lab} changes the time by <b>${signed(per * big, 3)} s</b> and the energy used by <b>${signed(perE * big * 1000, 1)} Wh</b> on average. ` +
      `Fastest in the range: <b>${vals[best]}${unit}</b> (${fmtTime(time[best])} s), ${fmt(Math.max(...ok.map((i) => time[i])) - time[best], 2)} s quicker than the slowest. Current value: ${d.cur}${unit}.` +
      (dnf ? ` ${dnf} of the ${n} runs did not finish (battery empty) and are left out of the time curve.` : "");
  } else note = "Fewer than two runs finished the event, so there is no time curve to show. Lower the power limit under Conditions and try again.";
  $("swOut").innerHTML = `<p class="sw-note">${note}</p>` +
    `<div class="chart"><div class="ct"><span>${d.laps > 1 ? "Total time" : "Lap time"}, s, against ${lab}${p.unit ? ", " + p.unit : ""}</span></div><canvas id="swT"></canvas></div>` +
    `<div class="chart"><div class="ct"><span>Energy used (net of regen), kWh, against ${lab}${p.unit ? ", " + p.unit : ""}</span></div><canvas id="swE"></canvas></div>`;
  const colour = COL[d.which];
  for (const [id, data] of [["swT", time], ["swE", energy]]) drawLineChart($(id), { n, dots: true, xlabels: true, dx: 1, xfmt: (t) => String(vals[t]), series: [{ data, colour }] });
}

// ---------- current or out of date (see status.js) ----------
// What each stored result was worked out from, written as "label, unit" -> value.
function setupDeps(setup, tag = "") {
  const out = {}, u = (p) => (p.unit && p.unit !== "-" ? `, ${p.unit}` : "");
  for (const g of state.schema.groups.car) for (const p of g.params) out[`${tag}${p.label}${u(p)}`] = setup.car[p.key];
  for (const p of state.schema.groups.cond.params) out[`${tag}${p.label}${u(p)}`] = setup.cond[p.key];
  return out;
}
const trackDeps = (id) => ({ Track: state.tracks[id] ? state.tracks[id].name : id, Distance: lapsFor(id).laps ? `${lapsFor(id).laps} laps` : "one lap" });
const sweepDeps = (which, track, scope, key) => ({ ...trackDeps(track), "Swept figure": `${scope}.${key}`, ...setupDeps(state.setups[which], `Setup ${which}: `) });
const optDeps = (track, setup) => ({ ...trackDeps(track), ...setupDeps(setup, "Setup A: ") });
const pointsDeps = (keys) => Object.assign({}, ...keys.map((k) => setupDeps(state.setups[k], `Setup ${k}: `)));
const costDeps = () => ({ ...setupDeps(state.setups.A, "Setup A: "), "Upgrade list": JSON.stringify(UPGRADES.map(({ id, ...u }) => u)) });
// Every badge on the page: where it goes, the stamp, and today's inputs for that result.
// A sweep or the optimiser is tied to the event it was run on, so moving to another track makes it out of date.
const BADGES = [
  ["stSweep", () => sweepData && [sweepData.st, sweepDeps(sweepData.which, state.trackId, sweepData.scope, sweepData.key)]],
  ["stOpt", () => optSt && [optSt, optDeps(state.trackId, state.setups.A)]],
  ["stPoints", () => pointsSt && [pointsSt, pointsDeps(Object.keys(pointRuns))]],
  ["stCost", () => costSt && [costSt, costDeps()]],
];
function drawBadges() {
  if (!state.schema) return;
  for (const [id, get] of BADGES) {
    const el = $(id); if (!el) continue;
    const r = get();
    el.innerHTML = r ? badge(r[0], r[1], esc) : "";
  }
  drawLibrary();
  drawDataStatus();
}

function renderAll() { drawKpis(); drawCorner(); drawTable(); drawMap(); drawCharts(); drawRide(); drawTyres(); drawHeat(); drawGgv(); drawValidation(); drawCorrelation(); drawBadges(); drawBaseline(); drawConfig(); drawCar(); drawYmd(); drawStiff(); drawSusp(); drawViewer(); }

// ---------- running the simulation ----------
function schedule(delay = 300) { clearTimeout(runTimer); runTimer = setTimeout(runNow, delay); }
// Answers already worked out, keyed by the exact question, so nothing is simulated twice
// (Setup A when only B changed, "Copy A into B", going back to an earlier tab).
const seen = new Map(), SEEN_MAX = 16;
function remember(key, result) { seen.set(key, result); if (seen.size > SEEN_MAX) seen.delete(seen.keys().next().value); }
function finishBatch() {
  const st = $("status");
  if (!state.compare) state.results.B = null;
  st.classList.remove("busy"); st.textContent = `Simulated in ${((performance.now() - pending.t0) / 1000).toFixed(2)} s`;
  renderAll();
  if (!warmed) {
    // Warm up the second engine once the first answer is on screen, so the first A against B comparison is not slow.
    warmed = true;
    workers.B.postMessage({ id: "x:warm", req: { track: "accel", car: state.schema.car, cond: state.schema.cond } });
  }
}
let warmed = false;
function runNow() {
  if (!state.tracks[state.trackId]) return;      // a drawn layout that is still being built
  const want = state.compare ? ["A", "B"] : ["A"];
  const batch = ++reqId; pending = { batch, left: want.length, t0: performance.now(), keys: {} };
  const st = $("status"); st.textContent = "Simulating…"; st.classList.add("busy");
  for (const k of want) {
    const req = { track: state.trackId, car: state.setups[k].car, cond: state.setups[k].cond, ...lapsFor(state.trackId) }, key = JSON.stringify(req);
    pending.keys[k] = key;
    if (seen.has(key)) { state.results[k] = seen.get(key); pending.left--; }
    else workers[k].postMessage({ id: `${batch}:${k}`, req });
  }
  if (pending.left === 0) finishBatch();
}
function onWorker(e) {
  const m = e.data, st = $("status");
  if (m.type === "ready") {
    state.schema = m.schema;
    for (const t of m.tracks) state.tracks[t.id] = t;
    for (const k of ["A", "B"]) state.setups[k] = { car: { ...m.schema.car }, cond: { ...m.schema.cond } };
    state.order = m.tracks.map((t) => t.id);
    buildPicker(); buildForm(); initSweep(); drawUpgradeEditor();
    $("preset").innerHTML = `<option value="">Choose…</option>` + m.schema.presets.map((p) => `<option value="${p.id}">${p.name}</option>`).join("");
    if ($("sources")) $("sources").innerHTML = m.tracks.map((t) => `<b>${t.name}:</b> ${t.source}`).join(" ");
    runNow();
  } else if (asks[m.id]) {                 // a background run for the optimiser or points calculator
    const f = asks[m.id]; delete asks[m.id];
    m.type === "result" ? f.ok(m.result) : m.type === "track" ? f.ok(m.track) : f.fail(new Error(m.message));
  } else if (m.type === "result") {
    const [batch, k] = m.id.split(":");
    if (+batch !== pending.batch) return;
    state.results[k] = m.result;
    remember(pending.keys[k], m.result);
    if (--pending.left === 0) finishBatch();
  } else { st.classList.remove("busy"); st.textContent = "Error: " + m.message; console.error(m.message); }
}

// Background runs: returns a promise for one simulation, shared between the two engines.
const asks = {};
let askN = 0;
function ask(track, setup) {
  const id = `x:${++askN}`;
  return new Promise((ok, fail) => { asks[id] = { ok, fail }; workers[askN % 2 ? "A" : "B"].postMessage({ id, req: { track, car: setup.car, cond: setup.cond, ...lapsFor(track) } }); });
}
const clone = (o) => JSON.parse(JSON.stringify(o));
const paramDef = (key) => state.schema.groups.car.flatMap((g) => g.params).find((p) => p.key === key);
// What "better" means for an event: time, with a heavy penalty for not finishing endurance.
const score = (r) => (r.finished ? r.time : r.time + 1e5 * (r.laps - r.laps_done + 1));

// ---------- setup optimiser ----------
const OPT_PARAMS = ["gear_ratio", "wheel_rate_f", "wheel_rate_r", "damper_f", "damper_r"];
let optSt = null;
const OPT_MIN_GAIN = 0.03;      // s; smaller differences are within the solver's rounding
async function optimise() {
  const btn = $("optRun"), out = $("optOut"), track = state.trackId;
  btn.disabled = true;
  const setup = clone(state.setups.A), before = clone(setup.car);
  let done = 0;
  const total = 1 + OPT_PARAMS.length * 6;
  const tick = () => { out.innerHTML = `<p class="sub">Trying setups: ${++done} of about ${total}…</p>`; };
  const tryCar = async (key, val) => { const c = clone(setup); c.car[key] = val; const r = await ask(track, c); tick(); return [val, score(r)]; };
  let best = score(await ask(track, setup)); tick();
  const start = best, log = [];
  for (const key of OPT_PARAMS) {
    const d = paramDef(key), cur = setup.car[key];
    const snap = (v) => +Math.min(d.max, Math.max(d.min, Math.round(v / d.step) * d.step)).toFixed(4);
    // coarse: four values either side of the current one, then two finer ones near the best
    const coarse = [...new Set([0.6, 0.8, 1.25, 1.6].map((m) => snap(cur * m)))].filter((v) => v !== cur);
    let pts = [[cur, best]].concat(await Promise.all(coarse.map((v) => tryCar(key, v))));
    pts.sort((a, b) => a[0] - b[0]);
    let bi = pts.reduce((m, p, i) => (p[1] < pts[m][1] ? i : m), 0);
    const fine = [pts[bi - 1], pts[bi + 1]].filter(Boolean).map((p) => snap((p[0] + pts[bi][0]) / 2)).filter((v) => !pts.some((p) => p[0] === v));
    pts = pts.concat(await Promise.all(fine.map((v) => tryCar(key, v))));
    done += 2 - fine.length + 4 - coarse.length;
    const top = pts.reduce((m, p) => (p[1] < m[1] ? p : m), pts[0]);
    if (top[1] < best - OPT_MIN_GAIN) { setup.car[key] = top[0]; log.push([d, cur, top[0], best - top[1]]); best = top[1]; }
    else log.push([d, cur, cur, 0]);
  }
  optSt = stamp(optDeps(track, state.setups.A));
  const fin = (x) => (x > 1e5 ? "did not finish" : fmtTime(x) + " s");
  out.innerHTML = `<table class="ctab"><thead><tr><th></th><th>Setup A</th><th>Suggested</th><th>Time gained, s</th></tr></thead><tbody>` +
    log.map(([d, a, b, g]) => `<tr><td>${d.label}, ${d.unit}</td><td>${a}</td><td>${b === a ? "no change" : b}</td><td>${g ? fmt(g, 2) : "–"}</td></tr>`).join("") +
    `<tr><td><b>${state.tracks[track].name}</b></td><td>${fin(start)}</td><td>${fin(best)}</td><td>${start - best > 0 && start < 1e5 ? fmt(start - best, 2) : "–"}</td></tr></tbody></table>` +
    `<p class="hint">${best < start - OPT_MIN_GAIN ? "The suggested setup has been loaded into Setup B, so every panel now compares it with Setup A." : "Nothing beat Setup A by more than the solver's rounding of 0.03 s, so Setup A is already close to the best for this event."}</p>`;
  if (best < start - OPT_MIN_GAIN && track === state.trackId) {
    state.setups.B = { car: setup.car, cond: clone(state.setups.A.cond) };
    state.compare = true; $("compare").checked = true; fillForm(); runNow();
  }
  btn.disabled = false; drawBadges();
}

// ---------- Formula Student points ----------
// Structure of the FS Rules 2024 dynamic event scoring (max points from rules table 3):
// most points scale with how close you are to the fastest car, a few are for finishing.
const EVENTS = [
  { id: "skidpad", track: "skidpad", name: "Skidpad", max: 50, tmaxK: 1.25, base: 0.05, f: (x) => (x * x - 1) / 0.5625, best: 4.9 },
  { id: "accel", track: "accel", name: "Acceleration", max: 50, tmaxK: 1.5, base: 0.05, f: (x) => (x - 1) / 0.5, best: 3.5 },
  { id: "autox", track: "fsuk_autocross", name: "Autocross (sprint)", max: 100, tmaxK: 1.25, base: 0.05, f: (x) => (x - 1) / 0.25, best: 51.3 },
  { id: "endu", track: "fsuk_endurance", name: "Endurance", max: 250, tmaxK: 1.333, base: 0.1, f: (x) => (x - 1) / 0.333, best: 1430 },
];
function eventPoints(ev, t, best, finished) {
  if (!finished) return 0;
  const tmax = ev.tmaxK * best, tt = Math.min(Math.max(t, best), tmax);    // capped at the slowest scoring time
  return ev.max * (ev.base + (1 - ev.base) * Math.min(1, ev.f(tmax / tt)));
}
// Endurance strategy: a car that runs flat out may empty its battery before 22 km and score
// nothing. Teams turn the power limit down until the battery lasts, so the points tools do the
// same: keep the setup's own limit if it finishes, otherwise find (to 1 kW) the highest limit
// that does. Only the power limit changes; lift-and-coast and regen stay as set.
async function runEvent(ev, setup) {
  const r = await ask(ev.track, setup);
  if (ev.id !== "endu" || r.finished) return r;
  let hi = Math.round(setup.cond.power_cap), lo = 5, best = null;      // hi does not finish
  const at = async (kw) => { const s = clone(setup); s.cond.power_cap = kw; const q = await ask(ev.track, s); q.capKw = kw; return q; };
  const floor = await at(lo);
  if (!floor.finished) return r;                                          // cannot finish at any limit
  best = floor;
  while (hi - lo > 1) {
    const mid = Math.round((lo + hi) / 2), q = await at(mid);
    if (q.finished) { lo = mid; best = q; } else hi = mid;
  }
  return best;
}
let pointRuns = null, pointsSt = null;
async function runPoints() {
  const btn = $("ptsRun"); btn.disabled = true; $("ptsOut").innerHTML = `<p class="sub">Running all four events…</p>`;
  const keys = state.compare ? ["A", "B"] : ["A"];
  const res = await Promise.all(keys.flatMap((k) => EVENTS.map((ev) => runEvent(ev, state.setups[k]).then((r) => [k, ev.id, r]))));
  pointRuns = {}; for (const [k, id, r] of res) (pointRuns[k] ||= {})[id] = r;
  pointsSt = stamp(pointsDeps(keys));
  btn.disabled = false; drawPoints(); drawBadges();
}
function drawPoints() {
  if (!pointRuns) return;
  const keys = Object.keys(pointRuns), tot = Object.fromEntries(keys.map((k) => [k, 0]));
  let html = `<table class="ctab"><thead><tr><th></th><th>Fastest car in the field, s</th>${keys.map((k) => `<th><i class="sw ${k.toLowerCase()}"></i> ${k} time, s</th><th>${k} points</th>`).join("")}<th>Maximum</th></tr></thead><tbody>`;
  for (const ev of EVENTS) {
    html += `<tr><td>${ev.name}</td><td><input class="best" type="number" step="0.01" data-ev="${ev.id}" value="${ev.best}"></td>`;
    for (const k of keys) { const r = pointRuns[k][ev.id], p = eventPoints(ev, r.time, ev.best, r.finished); tot[k] += p; html += `<td>${r.finished ? fmtTime(r.time) : "did not finish"}${r.capKw ? `<br><span class="delta">at ${r.capKw} kW</span>` : ""}</td><td>${fmt(p, 1)}</td>`; }
    html += `<td>${ev.max}</td></tr>`;
  }
  html += `<tr><td><b>Total</b></td><td></td>${keys.map((k) => `<td></td><td><b>${fmt(tot[k], 1)}</b></td>`).join("")}<td>450</td></tr></tbody></table>`;
  $("ptsOut").innerHTML = html;
}

// ---------- points for the money ----------
// Each upgrade is a set of changes to Setup A's car figures (added to the current value), with
// two costs: money (£) and build time (person-hours). Mass is not a cost here: a mass change
// is one of the upgrade's changes, so its effect on lap time is simulated, not assumed.
// The examples are made up and are meant to be replaced with the team's own quotes.
const UPG_KEY = "fslap.upgrades.v1";
const UPG_EXAMPLES = [
  { name: "Carbon wheel rims", cost: 2400, hours: 10, dcar: { mass_car: -4 } },
  { name: "Bigger aero package", cost: 3000, hours: 120, dcar: { cl_a: 0.6, cd_a: 0.15, mass_car: 2 } },
  { name: "Lower centre of gravity", cost: 1500, hours: 60, dcar: { cg_height: -0.02 } },
  { name: "Stiffer anti-roll bars", cost: 400, hours: 15, dcar: { arb_f: 50, arb_r: 50 } },
];
let UPGRADES = (() => { try { const u = JSON.parse(localStorage.getItem(UPG_KEY)); if (Array.isArray(u)) return u; } catch {} return clone(UPG_EXAMPLES); })();
let upgId = 0; UPGRADES.forEach((u) => (u.id = ++upgId));
const saveUpgrades = () => { try { localStorage.setItem(UPG_KEY, JSON.stringify(UPGRADES.map(({ id, ...u }) => u))); } catch {} };
const RANK_BY = {
  money: { label: "points per £1,000", per: (u) => u.cost / 1000, unit: "£1,000" },
  hours: { label: "points per 10 build hours", per: (u) => u.hours / 10, unit: "10 h" },
};
let costRows = null, costSt = null, rankBy = "money";
const costStale = () => !!costRows && status(costSt, costDeps()).state === "stale";
const totalPoints = (runs) => EVENTS.reduce((s, ev) => s + eventPoints(ev, runs[ev.id].time, ev.best, runs[ev.id].finished), 0);
const changeText = (dcar) => Object.entries(dcar).map(([k, d]) => { const p = paramDef(k); return p ? `${p.label} ${signed(d, Math.max(0, -Math.floor(Math.log10(p.step))))} ${p.unit}` : k; }).join(", ");
function applyUpgrade(base, dcar) {
  const s = clone(base);
  for (const [k, d] of Object.entries(dcar)) { const p = paramDef(k); if (p) s.car[k] = +Math.min(p.max, Math.max(p.min, s.car[k] + d)).toFixed(4); }
  return s;
}
function drawUpgradeEditor() {
  const opts = state.schema.groups.car.map((g) => `<optgroup label="${esc(g.name || g.title || "")}">${g.params.filter((p) => !p.options).map((p) => `<option value="${p.key}">${esc(p.label)}, ${esc(p.unit)}</option>`).join("")}</optgroup>`).join("");
  $("upgEdit").innerHTML = `<table class="ctab upg"><thead><tr><th>Upgrade</th><th>What it changes on the car (added to Setup A)</th><th>Cost, £</th><th>Build time, h</th><th></th></tr></thead><tbody>` +
    UPGRADES.map((u, i) => `<tr data-i="${i}"><td><input class="uname" value="${esc(u.name)}"></td><td>` +
      Object.entries(u.dcar).map(([k, d]) => `<span class="chg"><select data-k="${k}">${opts.replace(`value="${k}"`, `value="${k}" selected`)}</select><input class="dval" type="number" step="any" value="${d}" data-k="${k}"><button class="x" data-del-chg="${k}" title="Remove this change">×</button></span>`).join("") +
      `<button class="ghost small" data-add-chg>+ change</button></td><td><input class="cost" type="number" min="0" step="50" data-f="cost" value="${u.cost}"></td><td><input class="cost" type="number" min="0" step="1" data-f="hours" value="${u.hours}"></td><td><button class="x" data-del-upg title="Remove this upgrade">×</button></td></tr>`).join("") +
    `</tbody></table><div class="upg-ctl"><button class="ghost small" id="upgAdd">+ Add an upgrade</button><button class="ghost small" id="upgReset">Back to the examples</button></div>`;
}
function editUpgrades(e) {
  const tr = e.target.closest("tr[data-i]"), t = e.target;
  if (t.id === "upgAdd") { UPGRADES.push({ id: ++upgId, name: "New upgrade", cost: 1000, hours: 20, dcar: { mass_car: -1 } }); }
  else if (t.id === "upgReset") { UPGRADES = clone(UPG_EXAMPLES); UPGRADES.forEach((u) => (u.id = ++upgId)); }
  else if (!tr) return;
  else {
    const u = UPGRADES[+tr.dataset.i];
    if (t.matches("[data-del-upg]")) UPGRADES.splice(+tr.dataset.i, 1);
    else if (t.matches("[data-add-chg]")) { const k = paramDef("mass_car") && !("mass_car" in u.dcar) ? "mass_car" : state.schema.groups.car.flatMap((g) => g.params).find((p) => !p.options && !(p.key in u.dcar)).key; u.dcar[k] = paramDef(k).step; }
    else if (t.matches("[data-del-chg]")) delete u.dcar[t.dataset.delChg];
    else if (t.matches(".uname")) { u.name = t.value; saveUpgrades(); drawCost(); return; }
    else if (t.matches("[data-f]")) { if (+t.value >= 0) u[t.dataset.f] = +t.value; saveUpgrades(); drawCost(); return; }      // costs re-rank without re-running
    else if (t.matches("select[data-k]")) { const d = u.dcar[t.dataset.k]; delete u.dcar[t.dataset.k]; u.dcar[t.value] = d; }
    else if (t.matches(".dval")) { u.dcar[t.dataset.k] = +t.value || 0; }
    else return;
  }
  saveUpgrades(); drawUpgradeEditor(); drawCost(); drawBadges();
}
async function runCost() {
  const btn = $("costRun"), out = $("costOut");
  btn.disabled = true;
  const base = clone(state.setups.A), all = [{ name: "Setup A as it is", setup: base }].concat(UPGRADES.map((u) => ({ id: u.id, setup: applyUpgrade(base, u.dcar) })));
  let done = 0; const total = all.length * EVENTS.length;
  out.innerHTML = `<p class="sub">Running ${total} event simulations…</p>`;
  const res = await Promise.all(all.flatMap((u, i) => EVENTS.map((ev) => runEvent(ev, u.setup).then((r) => { out.innerHTML = `<p class="sub">Running event simulations: ${++done} of ${total}…</p>`; return [i, ev.id, r]; }))));
  const runs = all.map(() => ({})); for (const [i, id, r] of res) runs[i][id] = r;
  costRows = all.map((u, i) => ({ ...u, runs: runs[i] }));
  costSt = stamp(costDeps());
  btn.disabled = false; drawCost(); drawBadges();
}
function costResults() {
  if (!costRows) return null;
  const base = costRows[0], p0 = totalPoints(base.runs), rb = RANK_BY[rankBy];
  const rows = costRows.slice(1).map((c) => {
    const u = UPGRADES.find((x) => x.id === c.id); if (!u) return null;
    const dp = totalPoints(c.runs) - p0, dt = EVENTS.map((ev) => c.runs[ev.id].time - base.runs[ev.id].time);
    const dpe = EVENTS.map((ev) => eventPoints(ev, c.runs[ev.id].time, ev.best, c.runs[ev.id].finished) - eventPoints(ev, base.runs[ev.id].time, ev.best, base.runs[ev.id].finished));
    return { u, c, dp, dt, dpe, per: rb.per(u) > 0 ? dp / rb.per(u) : 0 };
  }).filter(Boolean).sort((a, b) => b.per - a.per);
  return { base, p0, rows, rb };
}
function drawCost() {
  const R = costResults(); if (!R) return;
  const { p0, rows, rb } = R, top = Math.max(1e-9, ...rows.map((r) => r.per));
  $("costOut").innerHTML = (costStale() ? `<p class="warn">The upgrade list or Setup A has changed since these results were run. Press <b>Rank these upgrades</b> again.</p>` : "") +
    `<table class="ctab"><thead><tr><th>Upgrade</th><th>Cost, £</th><th>Build, h</th>${EVENTS.map((ev) => `<th>${ev.name}, Δs</th>`).join("")}<th>Δ points</th><th>${rb.label[0].toUpperCase() + rb.label.slice(1)}</th></tr></thead><tbody>` +
    rows.map(({ u, c, dp, dt, per }) => `<tr><td>${esc(u.name)}<br><span class="delta">${esc(changeText(u.dcar))}</span></td><td>${u.cost}</td><td>${u.hours}</td>${dt.map((d, k) => { const q = c.runs[EVENTS[k].id]; return `<td>${q.finished ? signed(d, 2) : "did not finish"}${q.capKw ? `<br><span class="delta">at ${q.capKw} kW</span>` : ""}</td>`; }).join("")}<td>${signed(dp, 1)}</td><td><b>${fmt(per, 2)}</b><span class="vbar" style="width:${per > 0 ? Math.round(90 * per / top) : 0}px"></span></td></tr>`).join("") +
    `</tbody></table><p class="hint">Setup A scores ${fmt(p0, 1)} of 450 dynamic points with the fastest-car times above. Negative Δs means faster. Efficiency (75 points) is not counted yet.</p>` +
    `<div class="cost-split">${costChart(R)}<div class="pkg"><h3 class="lsub">Budget planner</h3><div class="sweep-ctl"><label>Money £ <input id="budMoney" type="number" min="0" step="250" value="${budget.money}"></label><label>Build time h <input id="budHours" type="number" min="0" step="5" value="${budget.hours}"></label></div><div id="pkgOut"></div></div></div>`;
  drawPackage();
}
const budget = { money: 4000, hours: 100 };

// Points vs cost chart: one dot per upgrade; dashed lines join every cost/points pair
// with the same value (points per unit of cost), so dots above a line beat that value.
function costChart(R) {
  const rows = R.rows, rb = R.rb, W = 560, H = 300, L = 52, Rm = 16, T = 26, B = 42;
  if (!rows.length) return "";
  const xmax = Math.max(1, ...rows.map((r) => rb.per(r.u))) * 1.15;
  const ylo = Math.min(0, ...rows.map((r) => r.dp)), yhi = Math.max(0.5, ...rows.map((r) => r.dp)) * 1.2;
  const X = (v) => L + (v / xmax) * (W - L - Rm), Y = (v) => T + (1 - (v - ylo) / (yhi - ylo)) * (H - T - B);
  const nice = (m) => { const e = 10 ** Math.floor(Math.log10(m)); return [1, 2, 5, 10].map((k) => k * e).find((k) => m / k <= 5); };
  const xs = nice(xmax), ys = nice(yhi - ylo);
  let g = "";
  for (let v = 0; v <= xmax; v += xs) g += `<line x1="${X(v)}" x2="${X(v)}" y1="${T}" y2="${H - B}" class="grid"/><text x="${X(v)}" y="${H - B + 16}" text-anchor="middle">${+(v * (rankBy === "money" ? 1000 : 10)).toFixed(0)}</text>`;
  for (let v = Math.ceil(ylo / ys) * ys; v <= yhi; v += ys) g += `<line x1="${L}" x2="${W - Rm}" y1="${Y(v)}" y2="${Y(v)}" class="grid${Math.abs(v) < 1e-9 ? " zero" : ""}"/><text x="${L - 6}" y="${Y(v) + 4}" text-anchor="end">${+v.toFixed(1)}</text>`;
  const best = Math.max(...rows.map((r) => r.per));
  const vals = [best, best / 2, best / 4].filter((v) => v > 0);
  for (const v of vals) { const x2 = Math.min(xmax, yhi / v), y2 = v * x2; g += `<line x1="${X(0)}" y1="${Y(0)}" x2="${X(x2)}" y2="${Y(y2)}" class="iso"/><text x="${X(x2) + 3}" y="${Y(y2) - 4}" text-anchor="${X(x2) > W - 80 ? "end" : "start"}" class="isol">${fmt(v, 2)}</text>`; }
  const boxes = [];
  const dots = rows.map((r) => {
    const x = X(rb.per(r.u)), y = Y(r.dp), w = 6.4 * r.u.name.length, left = x + 10 + w > W - Rm;
    const x0 = left ? x - 10 - w : x + 10;
    // simple label placement: beside the dot, else above it, else below it, whichever is clear
    let ly = [y + 4, y - 12, y + 20].find((cy) => !boxes.some((q) => x0 < q[2] && x0 + w > q[0] && Math.abs(cy - q[1]) < 13)) ?? y + 4;
    boxes.push([x0, ly, x0 + w]);
    return `<g class="dot"><circle cx="${x}" cy="${y}" r="6"/><circle cx="${x}" cy="${y}" r="14" class="hit"><title>${esc(r.u.name)}: ${signed(r.dp, 1)} points for £${r.u.cost} and ${r.u.hours} h (${fmt(r.per, 2)} per ${rb.unit})</title></circle><text x="${x0}" y="${ly}" class="dl">${esc(r.u.name)}</text></g>`;
  }).join("");
  return `<figure class="cchart"><svg viewBox="0 0 ${W} ${H}" role="img" aria-label="Points gained against cost for each upgrade">${g}${dots}
    <text x="${(L + W - Rm) / 2}" y="${H - 6}" text-anchor="middle" class="ax">${rankBy === "money" ? "Cost, £" : "Build time, h"}</text>
    <text x="14" y="${(T + H - B) / 2}" text-anchor="middle" class="ax" transform="rotate(-90 14 ${(T + H - B) / 2})">Points gained</text></svg>
    <figcaption>Higher and further left is better value. Dashed lines join equal value, labelled in points per ${rb.unit}: the steepest goes through the best upgrade, the others are half and a quarter of it.</figcaption></figure>`;
}

// Budget planner: the set of upgrades that gains the most points without going over either
// budget. Chosen by adding up each upgrade's own gain (every combination is tried, so it is
// exact for that sum), then the whole package is simulated together, because upgrades can
// help or undercut each other (for example less mass and more downforce both use the same
// battery energy budget in endurance).
let pkgRun = null;
function bestPackage(R, money, hours) {
  const rows = R.rows.slice(0, 14);                                      // 2^14 combinations at most
  let best = { pts: 0, mask: 0 };
  for (let m = 1; m < 1 << rows.length; m++) {
    let c = 0, h = 0, p = 0;
    rows.forEach((r, i) => { if (m & (1 << i)) { c += r.u.cost; h += r.u.hours; p += r.dp; } });
    if (c <= money && h <= hours && p > best.pts) best = { pts: p, mask: m, cost: c, hours: h };
  }
  best.items = rows.filter((_, i) => best.mask & (1 << i));
  return best;
}
function drawPackage() {
  const R = costResults(), el = $("pkgOut"); if (!R || !el) return;
  const money = +$("budMoney").value, hours = +$("budHours").value, pk = bestPackage(R, money, hours);
  const key = pk.items.map((r) => r.u.id).join(",");
  if (!pk.items.length) { el.innerHTML = `<p class="hint">No upgrade fits inside £${money} and ${hours} h while gaining points.</p>`; return; }
  const sim = pkgRun && pkgRun.key === key && !costStale() ? pkgRun : null;
  const capped = sim ? EVENTS.filter((ev) => sim.runs[ev.id].finished && sim.runs[ev.id].time < ev.best).map((ev) => ev.name.toLowerCase()).join(" and ") : "";
  el.innerHTML = `<table class="ctab"><thead><tr><th>Best package within £${money.toLocaleString("en-GB")} and ${hours} h</th><th>Cost, £</th><th>Build, h</th><th>Δ points</th></tr></thead><tbody>` +
    pk.items.map((r) => `<tr><td>${esc(r.u.name)}</td><td>${r.u.cost}</td><td>${r.u.hours}</td><td>${signed(r.dp, 1)}</td></tr>`).join("") +
    `<tr><td><b>Sum of the parts</b></td><td><b>${pk.cost}</b></td><td><b>${pk.hours}</b></td><td><b>${signed(pk.pts, 1)}</b></td></tr>` +
    `<tr><td><b>Simulated together</b>${sim ? `<br><span class="delta">${EVENTS.map((ev, k) => `${ev.name} ${signed(sim.dt[k], 2)} s`).join(", ")}</span>` : ""}</td><td></td><td></td><td>${sim ? `<b>${signed(sim.dp, 1)}</b>` : `<button class="ghost small" id="pkgRun">Simulate this package</button>`}</td></tr></tbody></table>` +
    (sim ? `<p class="hint">Together the package gains ${fmt(sim.dp, 1)} points against ${fmt(pk.pts, 1)} from adding up the parts, ${capped ? "but part of the difference is the points formula, not physics: the package beats the fastest-car time typed above in " + capped + ", and no event pays more than full points for that" : "so the upgrades " + (Math.abs(sim.dp - pk.pts) < 0.15 ? "barely interact" : sim.dp > pk.pts ? "help each other" : "partly cancel each other out")}. That is ${fmt(sim.dp / (pk.cost / 1000), 2)} points per £1,000 and ${fmt(sim.dp / (pk.hours / 10), 2)} per 10 build hours.</p>` : "");
}
async function runPackage() {
  const R = costResults(), pk = bestPackage(R, +$("budMoney").value, +$("budHours").value), btn = $("pkgRun");
  if (btn) { btn.disabled = true; btn.textContent = "Simulating…"; }
  const dcar = {}; for (const r of pk.items) for (const [k, d] of Object.entries(r.u.dcar)) dcar[k] = (dcar[k] || 0) + d;
  const setup = applyUpgrade(costRows[0].setup, dcar), runs = {};
  await Promise.all(EVENTS.map((ev) => runEvent(ev, setup).then((r) => (runs[ev.id] = r))));
  const base = costRows[0].runs;
  pkgRun = { key: pk.items.map((r) => r.u.id).join(","), runs, dp: totalPoints(runs) - totalPoints(base), dt: EVENTS.map((ev) => runs[ev.id].time - base[ev.id].time) };
  drawPackage();
}

// ---------- tracks: picker, distance, drawn layouts ----------
const GROUPS = [
  { id: "events", name: "Formula Student events", note: "The rulebook events, and the FS UK 2025 course rebuilt from logged GPS." },
  { id: "cones", name: "Real competition cone layouts", note: "Cone positions from past competitions. These are the driverless-class courses, the only ones whose cone positions are published." },
  { id: "gp", name: "Grand Prix circuits", note: "Full circuits, for comparison only. Formula Student cars do not race these." },
  { id: "mine", name: "My layouts", note: "Draw your own cone layout. Layouts are saved in this browser." },
];
const groupOf = (t) => t.group || (t.kind === "circuit" ? "gp" : "events");
const isCones = (id) => { const t = state.tracks[id]; return !!t && (groupOf(t) === "cones" || groupOf(t) === "mine"); };
const enduLaps = (len) => Math.ceil(22000 / len);
// Cone layouts are one lap long. "Endurance 22 km" runs as many laps as it takes to cover 22 km.
const lapsFor = (id) => (state.dist === "endu" && isCones(id) ? { laps: enduLaps(state.tracks[id].length) } : {});
const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
function thumb(xs, ys, closed) {
  const n = xs.length, step = Math.max(1, Math.floor(n / 90));
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (let i = 0; i < n; i += step) { x0 = Math.min(x0, xs[i]); x1 = Math.max(x1, xs[i]); y0 = Math.min(y0, ys[i]); y1 = Math.max(y1, ys[i]); }
  const tall = y1 - y0 > 1.4 * (x1 - x0 + 1);                  // lay tall, thin shapes on their side, as the map does
  const W = 100, H = 60, pad = 6, a0 = tall ? y0 : x0, a1 = tall ? y1 : x1, b0 = tall ? -x1 : y0, b1 = tall ? -x0 : y1;
  const sc = Math.min((W - 2 * pad) / Math.max(a1 - a0, 1), (H - 2 * pad) / Math.max(b1 - b0, 1));
  const ox = (W - sc * (a1 - a0)) / 2, oy = (H - sc * (b1 - b0)) / 2;
  let d = "";
  for (let i = 0; i < n; i += step) { const a = tall ? ys[i] : xs[i], b = tall ? -xs[i] : ys[i]; d += `${i ? "L" : "M"}${(ox + (a - a0) * sc).toFixed(1)} ${(H - oy - (b - b0) * sc).toFixed(1)}`; }
  return `<svg viewBox="0 0 ${W} ${H}" aria-hidden="true"><path d="${d}${closed ? "Z" : ""}" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linejoin="round" stroke-linecap="round"/></svg>`;
}
const lenText = (m) => (m >= 1000 ? (m / 1000).toFixed(2) + " km" : m.toFixed(0) + " m");
function buildPicker() {
  const card = (id, name, len, svg, extra = "") => `<div class="tcard"><button data-id="${id}" class="${id === state.trackId ? "on" : ""}"><span class="thumb">${svg}</span><b>${esc(name)}</b><span class="len">${len}</span></button>${extra}</div>`;
  $("tracks").innerHTML = GROUPS.map((g) => {
    let cards = state.order.map((id) => state.tracks[id]).filter((t) => groupOf(t) === g.id)
      .map((t) => card(t.id, t.name, lenText(t.length) + (t.laps > 1 ? ` · ${t.laps} laps` : ""), thumb(t.x, t.y, t.closed))).join("");
    if (g.id === "mine") cards = state.layouts.map((l, i) => {
      const geo = geometry(l);
      return card(layoutId(l), l.name, lenText(geo.length), thumb(geo.centre.map((p) => p[0]), geo.centre.map((p) => p[1]), true),
        `<div class="tacts"><button data-edit="${i}">Edit</button><button data-del="${i}">Delete</button></div>`);
    }).join("") + `<div class="tcard"><button class="tnew" id="newLayout"><span class="plus">+</span><b>Draw a new layout</b><span class="len">Place points, get cones</span></button></div>`;
    return `<section><h3>${g.name}</h3><p>${g.note}</p><div class="tgrid">${cards}</div></section>`;
  }).join("");
  showTrack();
}
function showTrack() {
  const t = state.tracks[state.trackId], l = state.layouts.find((q) => layoutId(q) === state.trackId);
  const cones = isCones(state.trackId) || !!l;
  $("distSeg").hidden = !cones;
  $("distSeg").querySelectorAll("button").forEach((b) => b.classList.toggle("on", b.dataset.d === state.dist));
  $("trackName").textContent = t ? t.name : l ? l.name : "";
  if (t) {
    const laps = cones && state.dist === "endu" ? enduLaps(t.length) : t.laps || 1;
    $("trackMeta").textContent = lenText(t.length) + (laps > 1 ? ` · ${laps} laps, ${(laps * t.length / 1000).toFixed(1)} km` : "");
    $("trackThumb").innerHTML = thumb(t.x, t.y, t.closed);
  }
  $("tracks").querySelectorAll("button[data-id]").forEach((b) => b.classList.toggle("on", b.dataset.id === state.trackId));
}
function togglePanel(open) { $("tracks").hidden = !open; document.body.classList.toggle("picking", open);      // the picker gets the screen to itself
  $("trackBtn").setAttribute("aria-expanded", open ? "true" : "false"); }
// Ask one engine to turn a drawn layout into a track, then hand the finished track to the other.
function ensureTrack(l) {
  const id = layoutId(l);
  if (state.tracks[id]) return Promise.resolve(state.tracks[id]);
  const geo = geometry(l), aid = `x:${++askN}`;
  const spec = { id, name: l.name, centre: geo.centre.map((p) => [+p[0].toFixed(2), +p[1].toFixed(2)]), width: l.width, cones: geo.cones,
    source: `Drawn in the track builder. Lane ${l.width} m wide, cones about every 4 m.` };
  return new Promise((ok, fail) => { asks[aid] = { ok, fail }; workers.A.postMessage({ id: aid, op: "make", spec }); })
    .then((t) => { workers.B.postMessage({ id: "x:add", op: "add", track: t }); state.tracks[id] = t; return t; });
}
async function selectTrack(id) {
  togglePanel(false);
  state.trackId = id; state.cursor = null; state.corner = 1; state.results = { A: null, B: null };
  showTrack();
  if (!state.tracks[id]) {
    const l = state.layouts.find((q) => layoutId(q) === id), st = $("status");
    if (!l) return selectTrack("fsuk_autocross");
    st.textContent = "Building the layout…"; st.classList.add("busy");
    try { await ensureTrack(l); } catch (err) { st.classList.remove("busy"); st.textContent = "Error: " + String(err.message || err).split("\n").filter(Boolean).pop(); return; }
    if (state.trackId !== id) return;
    showTrack();
  }
  drawMap(); runNow();
}
function saveLayout(l, original) {
  const i = original == null ? -1 : state.layouts.findIndex((q) => q.name === original);
  if (i >= 0) state.layouts[i] = l; else state.layouts.push(l);
  if (!writeLayouts(state.layouts)) $("status").textContent = "This browser would not store the layout. It will work until you close the page.";
  buildPicker(); selectTrack(layoutId(l));
}
function wirePicker() {
  $("trackBtn").onclick = () => togglePanel($("tracks").hidden);
  document.addEventListener("mousedown", (e) => { if (!$("tracks").hidden && !e.target.closest("#tracks, #trackBtn")) togglePanel(false); });
  window.addEventListener("keydown", (e) => { if (e.key === "Escape") togglePanel(false); });
  $("tracks").onclick = (e) => {
    const b = e.target.closest("button"); if (!b) return;
    const names = state.layouts.map((q) => q.name);
    if (b.id === "newLayout") { togglePanel(false); openBuilder(null, names, saveLayout); }
    else if (b.dataset.edit) { togglePanel(false); openBuilder(state.layouts[+b.dataset.edit], names, saveLayout); }
    else if (b.dataset.del) {
      const gone = layoutId(state.layouts[+b.dataset.del]);
      state.layouts.splice(+b.dataset.del, 1); writeLayouts(state.layouts); buildPicker();
      if (state.trackId === gone) selectTrack("fsuk_autocross");
    } else if (b.dataset.id) selectTrack(b.dataset.id);
  };
  $("distSeg").onclick = (e) => {
    const b = e.target.closest("button"); if (!b || b.dataset.d === state.dist) return;
    state.dist = b.dataset.d; state.cursor = null; state.results = { A: null, B: null };
    showTrack(); drawMap(); runNow();
  };
}

// ---------- form ----------
function buildForm() {
  const g = state.schema.groups, form = $("form"), groups = [{ ...g.cond, scope: "cond" }].concat(g.car.map((x) => ({ ...x, scope: "car" })));
  form.innerHTML = groups.map((grp, gi) => `<details ${gi < 2 ? "open" : ""}><summary>${grp.name}</summary>` + grp.params.map((p) =>
    `<div class="row"><label for="in_${p.key}" title="Click for an explanation">${p.label}</label>` +
    (p.options ? `<select id="in_${p.key}" data-scope="${grp.scope}" data-key="${p.key}">${p.options.map((o) => `<option>${o}</option>`).join("")}</select>`
      : `<input id="in_${p.key}" type="number" data-scope="${grp.scope}" data-key="${p.key}" min="${p.min}" max="${p.max}" step="${p.step}"><span class="unit">${p.unit}</span>`) +
    `<div class="help">${p.help}</div></div>`).join("") + `</details>`).join("");
  form.addEventListener("click", (e) => { if (e.target.tagName === "LABEL") { e.preventDefault(); e.target.parentElement.classList.toggle("show"); } });
  form.addEventListener("input", (e) => {
    const el = e.target, key = el.dataset.key; if (!key) return;
    let v = el.tagName === "SELECT" ? el.value : parseFloat(el.value);
    if (el.tagName !== "SELECT") { if (isNaN(v)) return; v = Math.min(+el.max, Math.max(+el.min, v)); }
    state.setups[state.active][el.dataset.scope][key] = v;
    markChanged(el);
    if (state.active === "B" && !state.compare) { state.compare = true; $("compare").checked = true; }
    schedule();
  });
  form.addEventListener("submit", (e) => e.preventDefault());
  fillForm();
}
function markChanged(el) { el.classList.toggle("changed", String(state.setups[state.active][el.dataset.scope][el.dataset.key]) !== String(state.schema[el.dataset.scope][el.dataset.key])); }
// ---------- saving, exporting and importing setups ----------
// Saved setups live in this browser only (localStorage). A file export is the way to keep
// one for good or pass it to someone else.
const SAVE_KEY = "fslap.setups.v1";
function readSaves() { try { return JSON.parse(localStorage.getItem(SAVE_KEY)) || {}; } catch { return {}; } }
function writeSaves(all) { try { localStorage.setItem(SAVE_KEY, JSON.stringify(all)); return true; } catch { return false; } }
function note(msg) { $("saveNote").textContent = msg; }
// Build a full, valid setup from whatever was stored: unknown inputs are dropped, missing
// ones take the default, numbers are held inside their allowed range.
function cleanSetup(raw) {
  const out = { car: { ...state.schema.car }, cond: { ...state.schema.cond } };
  let used = 0;
  const groups = [[state.schema.groups.cond.params, "cond"]].concat(state.schema.groups.car.map((g) => [g.params, "car"]));
  for (const [params, scope] of groups) for (const p of params) {
    const v = raw && raw[scope] ? raw[scope][p.key] : undefined;
    if (v === undefined || v === null) continue;
    if (p.options) { if (p.options.includes(v)) { out[scope][p.key] = v; used++; } }
    else if (typeof v === "number" && isFinite(v)) { out[scope][p.key] = Math.min(p.max, Math.max(p.min, v)); used++; }
  }
  return used ? out : null;
}
function listSaves(pick) {
  const names = Object.keys(readSaves()).sort((a, b) => a.localeCompare(b));
  $("saved").innerHTML = names.length ? names.map((n) => `<option></option>`).join("") : `<option value="">No saved setups yet</option>`;
  names.forEach((n, i) => { const o = $("saved").options[i]; o.value = n; o.textContent = n; });   // textContent: names are shown as plain text
  if (pick && names.includes(pick)) $("saved").value = pick;
  $("loadBtn").disabled = $("delBtn").disabled = !names.length;
}
function applySetup(setup, msg) {
  state.setups[state.active] = setup; $("presetNote").textContent = "";
  fillForm(); note(msg);
  if (state.active === "B" && !state.compare) { state.compare = true; $("compare").checked = true; }
  runNow();
}
function initSaves() {
  listSaves();
  $("saveBtn").onclick = () => {
    const name = $("saveName").value.trim();
    if (!name) return note("Type a name first.");
    const all = readSaves(), existed = name in all;
    all[name] = clone(state.setups[state.active]);
    if (!writeSaves(all)) return note("This browser would not store the setup (private window or storage blocked). Use Export to file instead.");
    listSaves(name); note(`${existed ? "Updated" : "Saved"} "${name}" from Setup ${state.active}. It is kept in this browser on this computer.`);
  };
  $("saveName").addEventListener("keydown", (e) => { if (e.key === "Enter") { e.preventDefault(); $("saveBtn").click(); } });
  $("loadBtn").onclick = () => {
    const name = $("saved").value, setup = cleanSetup(readSaves()[name]);
    if (!setup) return note("That saved setup could not be read.");
    $("saveName").value = name; applySetup(setup, `Loaded "${name}" into Setup ${state.active}.`);
  };
  $("delBtn").onclick = () => {
    const name = $("saved").value, all = readSaves(); if (!(name in all)) return;
    delete all[name]; writeSaves(all); listSaves(); note(`Deleted "${name}".`);
  };
  $("exportBtn").onclick = () => {
    const name = $("saveName").value.trim() || `Setup ${state.active}`;
    const file = { app: "fs-lap-sim", version: 1, name, saved: new Date().toISOString(), ...clone(state.setups[state.active]) };
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([JSON.stringify(file, null, 2)], { type: "application/json" }));
    a.download = (name.replace(/[^a-z0-9]+/gi, "-").replace(/^-|-$/g, "").toLowerCase() || "setup") + ".fslap.json";
    document.body.appendChild(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
    note(`Exported Setup ${state.active} as ${a.download}.`);
  };
  $("importBtn").onclick = () => $("importFile").click();
  $("importFile").onchange = async (e) => {
    const f = e.target.files[0]; e.target.value = ""; if (!f) return;
    let raw = null;
    try { raw = JSON.parse(await f.text()); } catch { return note("That file is not a setup file (it is not valid JSON)."); }
    const setup = cleanSetup(raw);
    if (!setup) return note("That file has no setup inputs in it.");
    if (typeof raw.name === "string") $("saveName").value = raw.name.slice(0, 40);
    applySetup(setup, `Imported "${f.name}" into Setup ${state.active}. Press Save to keep it in this browser.`);
  };
}
function fillForm() {
  $("form").querySelectorAll("[data-key]").forEach((el) => { el.value = state.setups[state.active][el.dataset.scope][el.dataset.key]; markChanged(el); });
  $("tabA").classList.toggle("on", state.active === "A"); $("tabB").classList.toggle("on", state.active === "B");
}
// ---------- simulator (backend) picker, see backends.js ----------
const engine = { id: "python", live: { python: true } };
function drawEngines() {
  $("engines").innerHTML = BACKENDS.map((b) => `<button class="engine${b.id === engine.id ? " on" : ""}" data-b="${b.id}" role="radio" aria-checked="${b.id === engine.id}"><b>${b.name}</b><span>${b.where}</span><span class="st${engine.live[b.id] ? " live" : ""}"><i></i>${engine.live[b.id] ? "Connected" : "Not connected"} · ${b.stage}</span></button>`).join("");
  const b = BACKENDS.find((q) => q.id === engine.id), py = BACKENDS[0];
  $("engineCaps").innerHTML = `<div class="caps">` + Object.entries(CAPS).map(([k, label]) =>
    b.caps.includes(k) ? `<div>${label}</div>` : py.caps.includes(k) ? `<div class="chain">${label}: borrowed from the Python engine</div>` : `<div class="no">${label}</div>`).join("") + `</div>` +
    (engine.live[b.id] ? (b.local ? `<p class="hint">${b.name} is connected on this PC. Use the card below to run it. The rest of the page still shows the Python engine.</p>` : "")
      : `<p class="hint">${b.name} is not connected, so the results on this page are still from the Python engine. When its local server is running on this PC, it will be picked up here.</p>`);
  showLocal();
}

// ---------- running a simulator on this PC (local server, see backends.js) ----------
// The page sends the same run request to whichever local simulator is picked and
// gets the shared run file back. Nothing here knows which sim produced it, so the
// team's Simulink model will appear here without changing this code.
// Views follow the agreed comparison design: linked plots sharing one cursor
// (traces, track map coloured by any channel, g-g plot), time gained or lost
// against a reference run, a per-corner table, a results library with a
// reference run and overlays, a job panel, and a differences-only car compare.
const local = { tracks: [], jobs: [], runs: [], ref: null, overlay: new Set(), view: null, cursor: null, corner: null, colourBy: "vCar" };
const LCOL = () => ({ a: COL.A, b: COL.B, c: "#00a888", d: "#d28e05", e: "#e24d8b", f: "#9887ef", bad: css("--bad") });
const RUNS_KEY = "fslap.localRuns.v1", RUNS_MAX = 12;
async function localGet(path) { const r = await fetch(LOCAL_SERVER + path); if (!r.ok) throw new Error(`${r.status} ${await r.text()}`); return r.json(); }
async function localTracks() {
  try {
    const d = await localGet("/matlab/describe");
    // the lap a run will use: the newest "fastest lap" solve for each track (runs arrive newest first)
    const pick = new Map();
    for (const r of d.stored_runs || []) if (!pick.has(r.track) && r.objective === "fastest") pick.set(r.track, r);
    local.tracks = [...pick].map(([id, r]) => ({ id, t: r.lap_time_s, created: r.created || "" })).sort((a, b) => a.id.localeCompare(b.id));
    local.car = d.car || ""; local.matlab = d.matlab || {}; local.described = true;
  } catch { local.tracks = []; local.described = false; }
}
function loadRuns() {
  try { const s = JSON.parse(localStorage.getItem(RUNS_KEY) || "{}"); local.runs = s.runs || []; local.ref = s.ref || null; } catch { local.runs = []; }
  local.view = local.runs.length ? local.runs[0].id : null;
}
function saveRuns() {
  for (;;) {
    try { localStorage.setItem(RUNS_KEY, JSON.stringify({ runs: local.runs, ref: local.ref })); return; }
    catch { if (local.runs.length <= 1) return; local.runs.pop(); }      // browser storage full: drop the oldest
  }
}
const runById = (id) => local.runs.find((r) => r.id === id);
// A team-sim run is out of date when the team sim now holds a different solve of that
// track (re-run after a car change), or a different car is active. The inputs typed on
// the run card are not part of it: a run with another battery size is a different run, not an old one.
function localDeps(track) {
  if (!local.described) return null;
  const t = local.tracks.find((q) => q.id === track);
  return { "Team car": local.car || "unknown", [`Team sim's stored lap for ${track}`]: t ? `${t.t.toFixed(3)} s, solved ${t.created || "date unknown"}` : "none" };
}
const shownRun = () => runById(local.view);
const isChain = (rf) => rf && "rSoC" in rf.channels;
function runLabel(r) {
  const rf = r.rf, laps = (rf.laps || []).length;
  return `${rf.header.track}${laps > 1 ? `, ${laps} laps` : ""} · ${r.backendName}`;
}

function showLocal() {
  const b = BACKENDS.find((q) => q.id === engine.id);
  const on = !!(b && b.local && engine.live[b.id]);
  $("localCard").hidden = !on;
  if (!on) return;
  const chain = b.caps.includes("energy");
  $("localTitle").textContent = `Run on this PC: ${b.name}`;
  $("localIntro").textContent = (chain
    ? "Takes the team sim's fastest lap and drives it, lap after lap, through the Python battery, heat and tyre models. Charge, temperatures and tyre wear carry from lap to lap."
    : "Shows the team sim's fastest lap as it stored it: speed, racing line and power. Its energy has no drivetrain losses and it has no battery or heat model; pick the combined simulator for those.")
    + ` Car: ${local.car || "from the team sim"}. ${local.matlab && local.matlab.status === "ready" ? "MATLAB is ready for new solves." : "MATLAB is not running on this PC, so the laps the team sim has already solved are used."}`;
  document.querySelector(".chain-only").hidden = !chain;
  const cur = $("lTrack").value;
  $("lTrack").innerHTML = local.tracks.map((t) => `<option value="${esc(t.id)}">${esc(t.id)} (${t.t.toFixed(2)} s)</option>`).join("") || "<option>No stored laps found</option>";
  if (cur && local.tracks.some((t) => t.id === cur)) $("lTrack").value = cur;
  const c = state.schema ? state.setups.A : null;
  if (c && !$("lBatt").value) {
    $("lBatt").value = c.car.batt_kwh; $("lSoc").value = c.cond.soc_start; $("lCap").value = c.cond.power_cap;
    $("lEff").value = c.car.drive_eff; $("lAir").value = c.cond.air_temp;
  }
  $("lLaps").disabled = !chain; $("lEndu").hidden = !chain;
  drawLocal();
}

// ---- jobs: every run goes to the local server as a background job ----
async function localRun() {
  const b = BACKENDS.find((q) => q.id === engine.id);
  const chain = b.caps.includes("energy");
  const req = { track: $("lTrack").value, laps: chain ? +$("lLaps").value || 1 : 1 };
  if (chain) {
    req.car = { batt_kwh: +$("lBatt").value, drive_eff: +$("lEff").value };
    req.cond = { soc_start: +$("lSoc").value, power_cap: +$("lCap").value, air_temp: +$("lAir").value };
  }
  const job = { id: null, backend: b.id, backendName: b.name, req, state: "sending", error: "", started: new Date() };
  local.jobs.unshift(job); drawJobs();
  try {
    const r = await fetch(`${LOCAL_SERVER}/${b.id}/run`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(req) });
    if (!r.ok) throw new Error(await r.text());
    job.id = (await r.json()).job; job.state = "queued"; drawJobs();
    pollJob(job);
  } catch (err) { job.state = "failed"; job.error = `Could not start: ${err.message}`; drawJobs(); }
}
async function pollJob(job) {
  try {
    const j = await localGet(`/jobs/${job.id}`);
    job.state = j.state; job.error = j.error || "";
    if (j.state === "queued" || j.state === "running") { drawJobs(); setTimeout(() => pollJob(job), 400); return; }
    if (j.state === "done") {
      const run = { id: job.id, backend: job.backend, backendName: job.backendName, created: new Date().toISOString(), rf: j.result };
      const deps = localDeps(job.req.track); if (deps) run.st = stamp(deps);
      local.runs.unshift(run); local.runs = local.runs.slice(0, RUNS_MAX);
      if (!local.ref || !runById(local.ref)) local.ref = run.id;
      local.view = run.id; local.cursor = null; local.corner = null;
      saveRuns(); drawLocal(); drawViewer();
    }
    drawJobs();
  } catch (err) { job.state = "failed"; job.error = `Lost contact with the local server: ${err.message}`; drawJobs(); }
}
function drawJobs() {
  const el = $("lJobs"); if (!el) return;
  const busy = local.jobs.some((j) => ["sending", "queued", "running"].includes(j.state));
  $("localState").textContent = busy ? "Running…" : local.jobs[0] ? `Last job: ${local.jobs[0].state}` : "";
  $("localState").classList.toggle("bad", !busy && local.jobs[0] && local.jobs[0].state === "failed");
  el.innerHTML = local.jobs.length ? `<h3 class="lsub">Jobs</h3><div class="jobs">` + local.jobs.slice(0, 8).map((j, i) =>
    `<div class="job ${j.state}"><span class="dot"></span><b>${esc(j.req.track)}${j.req.laps > 1 ? `, ${j.req.laps} laps` : ""}</b><span>${esc(j.backendName)}</span><span>${j.started.toLocaleTimeString()}</span><span class="jst">${j.state}${j.error ? ": " + esc(j.error) : ""}</span>${["queued", "running"].includes(j.state) ? `<button class="ghost" data-cancel="${i}">Cancel</button>` : ""}</div>`).join("") + `</div>` : "";
}

// ---- helpers for comparing runs along the lap ----
function resampleTo(arr, n) {                // by share of lap distance, so laps of slightly different length line up
  const m = arr.length, out = new Array(n);
  for (let i = 0; i < n; i++) { const x = (i / n) * m, j = Math.floor(x), f = x - j, a = arr[j % m], b = arr[(j + 1) % m]; out[i] = a == null || b == null ? NaN : a + (b - a) * f; }
  return out;
}
function cumTime(v, ds) { const t = [0]; for (let i = 1; i < v.length; i++) t.push(t[i - 1] + ds / Math.max(0.5, 0.5 * (v[i] + v[i - 1]))); return t; }
let loggedCache = null;
function loggedLap(rf, n) {
  // The fastest logged FS UK 2025 lap, lined up with this lap. The two start lines differ,
  // so the logged trace is shifted round the lap to where it best matches this speed trace.
  if (!validation || !/fsuk/i.test(rf.header.track) || /autox/i.test(rf.header.track)) return null;
  const key = rf.header.track + n;
  if (loggedCache && loggedCache.key === key) return loggedCache;
  const v = resampleTo(validation.v, n), ref = rf.channels.vCar;
  const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length, mv = mean(v), mr = mean(ref);
  let best = 0, bestC = -Infinity;
  for (let k = 0; k < n; k += 2) { let c = 0; for (let i = 0; i < n; i += 3) c += (v[(i + k) % n] - mv) * (ref[i] - mr); if (c > bestC) { bestC = c; best = k; } }
  const vs = v.map((_, i) => v[(i + best) % n]);
  loggedCache = { key, v: vs, t: cumTime(vs, rf.channels.sLap[1] - rf.channels.sLap[0]), shift: best };
  return loggedCache;
}
function findCorners(rf) {
  // a corner is a stretch where the racing line bends tighter than a 60 m radius
  const k = rf.channels.cRaceLine; if (!k) return [];
  const ds = rf.channels.sLap[1] - rf.channels.sLap[0], n = k.length, on = k.map((x) => Math.abs(x) > 1 / 60);
  const segs = [];
  for (let i = 0; i < n; i++) if (on[i] && (i === 0 || !on[i - 1])) { let j = i; while (j + 1 < n && on[j + 1]) j++; segs.push([i, j]); }
  const merged = [];
  for (const s of segs) { const last = merged[merged.length - 1]; if (last && (s[0] - last[1]) * ds < 6) last[1] = s[1]; else merged.push([...s]); }
  return merged.filter(([a, b]) => (b - a) * ds >= 4).map(([a, b], i) => ({ n: i + 1, a, b, dir: k.slice(a, b + 1).reduce((s, x) => s + x, 0) > 0 ? "L" : "R" }));
}

// ---- drawing ----
const MAP_CHANNELS = [
  ["vCar", "Speed", "km/h", (x) => x * 3.6, SEQ], ["PBatt", "Battery power", "kW", (x) => x / 1000, DIV], ["rGripUsedF", "Front grip used", "%", (x) => 100 * x, SEQ],
  ["rGripUsedR", "Rear grip used", "%", (x) => 100 * x, SEQ], ["gLat", "Cornering", "g", (x) => Math.abs(x) / 9.81, SEQ], ["gLong", "Braking / accelerating", "g", (x) => x / 9.81, DIV],
  ["TTyreR", "Rear tyre temperature", "°C", (x) => x, SEQ], ["TMotor", "Motor temperature", "°C", (x) => x, SEQ], ["dtPython", "Time lost by the Python lap", "s", (x) => x, DIV],
];
function drawLocal() {
  const out = $("localOut"); if (!out) return;
  drawJobs();
  const run = shownRun();
  if (!run) { out.innerHTML = `<p class="hint">No runs yet. Pick a track and press Run.</p>`; drawLibrary(); return; }
  const rf = run.rf, C = LCOL(), ch = rf.channels, sc = rf.scalars, laps = rf.laps || [], chain = isChain(rf);
  const kp = chain ? [
    [fmtTime(sc.tbresim_lap_time_s) + " s", "Team sim lap time"],
    [fmtTime(sc.python_own_lap_time_s) + " s", "Python's own lap on the same line"],
    [`${sc.laps_done}${sc.finished ? "" : " (battery empty)"}`, "Laps completed"],
    [fmt(sc.energy_kwh, 2) + " kWh", "Energy used"],
    [fmt(sc.soc_end_pct, 1) + " %", "Charge left"],
    [laps[0] && laps[0].shortfall_peak_w ? `${fmt(laps[0].shortfall_peak_w / 1000, 1)} kW` : "None", "Lap 1 asks for more than the limit by"],
    [sc.first_derated_lap ? `Lap ${sc.first_derated_lap}` : "None", "Power first cut back (low or hot battery)"],
    [`${fmt(sc.batt_temp_peak_c, 0)} / ${fmt(sc.motor_temp_peak_c, 0)} °C`, "Peak battery / motor temperature"],
  ] : [
    [fmtTime(sc.lap_time_s) + " s", "Lap time"], [fmt(sc.length_m, 0) + " m", "Lap length (racing line)"],
    [fmt(sc.energy_kwh.net, 3) + " kWh", "Energy per lap (no drivetrain losses)"],
  ];
  const opts = MAP_CHANNELS.filter(([k]) => k === "dtPython" ? "tLapPython" in ch : k in ch);
  if (!opts.some(([k]) => k === local.colourBy)) local.colourBy = "vCar";
  out.innerHTML = `<p class="lnow">Showing: <b>${esc(runLabel(run))}</b>${local.ref === run.id ? " (reference)" : ""}</p>
    <div class="local-kpis">${kp.map(([v, t]) => `<div><b>${v}</b><span>${t}</span></div>`).join("")}</div>
    <div class="lviews">
      <div class="lpanel"><div class="ct"><span>Track map, coloured by</span> <select id="lColour">${opts.map(([k, t]) => `<option value="${k}"${k === local.colourBy ? " selected" : ""}>${t}</option>`).join("")}</select><em id="lMapRead"></em></div><canvas id="lMap"></canvas><div id="lMapKey" class="lmapkey"></div></div>
      <div class="lpanel"><div class="ct"><span>Grip used: g-g plot</span><em id="lGgRead"></em></div><canvas id="lGg"></canvas></div>
    </div>
    <div id="lLapCharts"></div>
    <h3 class="lsub">Corners</h3><div id="lCorners"></div>
    ${chain && laps.length > 1 ? `<h3 class="lsub">Lap by lap</h3><div id="lEnduCharts"></div><div id="lLapTable"></div>` : ""}
    <p class="local-notes">${(rf.header.notes || []).map(esc).join(" ")} ${loggedLap(rf, ch.vCar.length) ? "The logged lap is the fastest lap of the FS UK 2025 endurance stint (probably a different car), shifted round the lap to line up with this one." : ""} <a href="${LOCAL_SERVER}/jobs/${run.id}.csv" download>Download this run (CSV)</a></p>`;
  $("lColour").onchange = (e) => { local.colourBy = e.target.value; drawLocalCharts(); };
  for (const id of ["lMap", "lGg"]) {
    const cv = $(id);
    cv.addEventListener("mousemove", (e) => { const i = cv._pick && cv._pick(e); if (i != null) { local.cursor = i; drawLocalCharts(); } });
    cv.addEventListener("mouseleave", () => { local.cursor = null; drawLocalCharts(); });
  }
  if (chain && laps.length > 1) drawLapTable(rf);
  drawCornerTable();
  drawLibrary();
  drawLocalCharts();
}
function lapSeries(run) {
  // every line drawn along the lap, on the shown run's distance grid
  const rf = run.rf, ch = rf.channels, n = ch.vCar.length, C = LCOL(), out = [];
  const nm = isChain(rf) ? "Team sim lap" : "Team sim";
  out.push({ name: nm, v: ch.vCar, t: ch.tLap, colour: C.a });
  if (ch.vCarPython) out.push({ name: "Python's own lap", v: ch.vCarPython, t: ch.tLapPython, colour: C.b });
  const lg = loggedLap(rf, n);
  if (lg) out.push({ name: "Logged lap (FS UK 2025)", v: lg.v, t: lg.t, colour: C.c });
  const extra = [C.f, C.e, C.d];
  [...local.overlay].filter((id) => id !== run.id && runById(id)).slice(0, 3).forEach((id, i) => {
    const o = runById(id).rf.channels;
    out.push({ name: runLabel(runById(id)), v: resampleTo(o.vCar, n), t: resampleTo(o.tLap, n), colour: extra[i] });
  });
  return out;
}
function drawLocalCharts() {
  const run = shownRun(); if (!run || $("localCard").hidden || !$("lLapCharts")) return;
  const rf = run.rf, C = LCOL(), ch = rf.channels, n = ch.vCar.length, ds = ch.sLap[1] - ch.sLap[0];
  const chain = isChain(rf), kW = (a) => a.map((x) => x / 1000);
  const corners = findCorners(rf), bands = corners.map((c) => ({ a: c.a, b: c.b, on: c.n === local.corner }));
  const lines = lapSeries(run);
  // reference for time gained or lost: the reference run if it is a different run, otherwise the team sim lap
  const refRun = local.ref && local.ref !== run.id && runById(local.ref);
  const baseT = refRun ? resampleTo(refRun.rf.channels.tLap, n) : ch.tLap;
  const baseName = refRun ? runLabel(refRun) : lines[0].name;
  const deltas = (refRun ? lines : lines.slice(1)).map((l) => ({ name: l.name, colour: l.colour, data: l.t.map((t, i) => t - baseT[i]) }));
  const defs = [{ key: "v", title: "Speed along the lap, km/h", unit: "km/h", d: 1, series: lines.map((l) => ({ data: l.v.map(kmh), colour: l.colour })), keys: lines.map((l) => l.name) }];
  if (deltas.length) defs.push({ key: "dt", title: `Time gained or lost against ${baseName}, s (above zero = slower)`, unit: "s", d: 2, zero: true,
    series: deltas.map((x) => ({ data: x.data, colour: x.colour })), keys: deltas.map((x) => x.name) });
  defs.push({ key: "p", title: chain ? `Battery power, lap ${rf.scalars.shown_lap}, kW` : "Power at the wheels, kW", unit: "kW", d: 1, zero: true,
    series: chain ? [{ data: kW(ch.PBatt), colour: C.a }, { data: kW(ch.PBattTBReSim), colour: C.b }, { data: kW(ch.PBattAvail), colour: C.c }] : [{ data: kW(ch.PBatt), colour: C.a }],
    keys: chain ? ["Python model, with drivetrain losses", "Team sim, no drivetrain losses", "Most the battery can give"] : null });
  if (ch.rGripUsedF) defs.push({ key: "g", title: "Share of tyre grip in use, % (100 = at the limit)", unit: "%", d: 0,
    series: [{ data: ch.rGripUsedF.map((x) => 100 * x), colour: C.a }, { data: ch.rGripUsedR.map((x) => 100 * x), colour: C.b }], keys: ["Front tyres", "Rear tyres"] });
  if (chain) defs.push({ key: "t", title: "Temperatures through the lap, °C", unit: "°C", d: 1,
    series: [{ data: ch.TBatt, colour: C.a }, { data: ch.TMotor, colour: C.b }, { data: ch.TTyreR, colour: C.c }], keys: ["Battery", "Motors", "Rear tyres"] });
  const host = $("lLapCharts");
  host.querySelectorAll(".chart").forEach((el) => { if (!defs.some((c) => c.key === el.dataset.id)) el.remove(); });
  defs.forEach((c, idx) => {
    const el = chartBlock(host, c.key, c.title), cv = el.querySelector("canvas");
    chartKeys(el, c);
    drawLineChart(cv, { n, series: c.series, bands, cursor: local.cursor, zero: c.zero, xlabels: idx === defs.length - 1, dx: ds });
    const i = local.cursor;
    el.querySelector("em").textContent = i == null || i >= n ? "" : `${fmt(i * ds, 0)} m:  ` + c.series.map((s) => fmt(s.data[i], c.d)).join("   ") + ` ${c.unit}`;
    if (!cv._wired) {
      cv._wired = true;
      cv.addEventListener("mousemove", (e) => { const j = cv._idx(e.clientX); local.cursor = j >= 0 && j < n ? j : null; drawLocalCharts(); });
      cv.addEventListener("mouseleave", () => { local.cursor = null; drawLocalCharts(); });
      cv.addEventListener("click", (e) => { const j = cv._idx(e.clientX), cc = findCorners(shownRun().rf).find((q) => j >= q.a && j <= q.b); if (cc) { local.corner = cc.n; drawCornerTable(); drawLocalCharts(); } });
    }
  });
  drawLocalMap(rf, corners, lines);
  drawGg(rf);
  const eh = $("lEnduCharts"), laps = rf.laps || [];
  if (!eh || laps.length < 2) return;
  const lapDefs = [
    { key: "soc", title: "Charge left at the end of each lap (x axis: lap number), %", series: [{ data: laps.map((r) => r.soc_end_pct), colour: C.a }] },
    { key: "avail", title: "Most battery power available, kW", series: [{ data: laps.map((r) => r.p_avail_w / 1000), colour: C.c }] },
    { key: "temps", title: "Temperatures at the end of each lap, °C", keys: ["Battery", "Motors", "Rear tyres"], series: [{ data: laps.map((r) => r.batt_temp_c), colour: C.a }, { data: laps.map((r) => r.motor_temp_c), colour: C.b }, { data: laps.map((r) => r.tyre_temp_r_c), colour: C.c }] },
  ];
  lapDefs.forEach((c, idx) => {
    const el = chartBlock(eh, c.key, c.title), cv = el.querySelector("canvas");
    chartKeys(el, c);
    drawLineChart(cv, { n: laps.length, series: c.series, dots: true, xlabels: idx === lapDefs.length - 1, dx: 1, xfmt: (t) => String(t + 1) });
  });
}
function chartKeys(el, c) {
  let k = el.querySelector(".local-legend");
  if (!c.keys) { if (k) k.remove(); return; }
  if (!k) { k = document.createElement("div"); el.insertBefore(k, el.querySelector("canvas")); }
  k.className = "local-legend";
  k.innerHTML = c.keys.map((t, i) => `<span><i style="background:${c.series[i].colour}"></i>${esc(t)}</span>`).join("");
}
function drawLocalMap(rf, corners, lines) {
  const cv = $("lMap"); if (!cv) return;
  const { ctx, w, h } = setupCanvas(cv), ch = rf.channels, x = ch.xCar, y = ch.yCar, n = x.length;
  const pad = 18, xs = Math.min(...x), xe = Math.max(...x), ys = Math.min(...y), ye = Math.max(...y);
  const s = Math.min((w - 2 * pad) / (xe - xs || 1), (h - 2 * pad) / (ye - ys || 1));
  const ox = (w - s * (xe - xs)) / 2, oy = (h - s * (ye - ys)) / 2;
  const P = (i) => [ox + (x[i] - xs) * s, h - (oy + (y[i] - ys) * s)];
  const def = MAP_CHANNELS.find((m) => m[0] === local.colourBy);
  let vals = local.colourBy === "dtPython" ? ch.tLapPython.map((t, i) => t - ch.tLap[i]) : ch[local.colourBy];
  vals = vals.map((v) => (v == null ? NaN : def[3](v)));
  if (local.colourBy === "dtPython") { const d = vals.map((v, i) => (i ? v - vals[i - 1] : 0) / (rf.channels.sLap[1] - rf.channels.sLap[0])); vals = d; }   // time lost per metre, so the map shows WHERE it is lost
  const fin = vals.filter((v) => isFinite(v));
  let lo = Math.min(...fin), hi = Math.max(...fin);
  if (def[4] === DIV) { const m = Math.max(Math.abs(lo), Math.abs(hi)) || 1; lo = -m; hi = m; }
  ctx.lineWidth = 5; ctx.lineCap = "round";
  for (let i = 0; i < n; i++) {
    const [ax, ay] = P(i), [bx, by] = P((i + 1) % n);
    ctx.strokeStyle = isFinite(vals[i]) ? ramp(def[4], (vals[i] - lo) / (hi - lo || 1)) : "#444";
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  }
  ctx.font = "600 11px Inter, system-ui, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
  for (const c of corners) {
    const m = Math.round((c.a + c.b) / 2), [px, py] = P(m), [qx, qy] = P(Math.min(n - 1, m + 2));
    const nx = -(qy - py), ny = qx - px, L = Math.hypot(nx, ny) || 1, side = c.dir === "L" ? -1 : 1;
    const tx = px + side * 15 * nx / L, ty = py + side * 15 * ny / L;
    ctx.fillStyle = c.n === local.corner ? COL.ink : COL.ink3; ctx.fillText(String(c.n), tx, ty);
  }
  const [sx, sy] = P(0); ctx.fillStyle = COL.ink; ctx.fillRect(sx - 1.5, sy - 7, 3, 14);
  if (local.cursor != null) { const [cx, cy] = P(local.cursor); ctx.beginPath(); ctx.arc(cx, cy, 6, 0, 7); ctx.fillStyle = COL.surface; ctx.fill(); ctx.beginPath(); ctx.arc(cx, cy, 4, 0, 7); ctx.fillStyle = COL.ink; ctx.fill(); }
  $("lMapKey").innerHTML = `<span style="background:linear-gradient(90deg,${def[4].join(",")})"></span>${fmt(lo, 1)} to ${fmt(hi, 1)} ${local.colourBy === "dtPython" ? "s per m (time lost per metre; above 0 = Python slower)" : def[2]}`;
  const i = local.cursor;
  $("lMapRead").textContent = i == null ? "" : `${fmt(i * (ch.sLap[1] - ch.sLap[0]), 0)} m: ${fmt(vals[i], 2)}`;
  cv._pick = (e) => { const r = cv.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top; let best = null, bd = 400; for (let j = 0; j < n; j += 2) { const [px, py] = P(j), d = (px - mx) ** 2 + (py - my) ** 2; if (d < bd) { bd = d; best = j; } } return best; };
}
function drawGg(rf) {
  const cv = $("lGg"); if (!cv) return;
  const { ctx, w, h } = setupCanvas(cv), ch = rf.channels, ax = ch.gLat.map((x) => x / 9.81), ay = ch.gLong.map((x) => x / 9.81), n = ax.length;
  const m = Math.ceil(Math.max(...ax.map(Math.abs), ...ay.map(Math.abs)) * 2) / 2 || 1;
  const cx = w / 2, cy = h / 2, s = Math.min(w, h) / 2 / m * 0.9;
  ctx.strokeStyle = "#262826"; ctx.lineWidth = 1; ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.fillStyle = COL.ink3; ctx.textAlign = "left"; ctx.textBaseline = "bottom";
  for (let r = 0.5; r <= m + 1e-9; r += 0.5) { ctx.beginPath(); ctx.arc(cx, cy, r * s, 0, 7); ctx.stroke(); ctx.fillText(`${r} g`, cx + r * s * 0.71 + 2, cy - r * s * 0.71); }
  ctx.beginPath(); ctx.moveTo(cx - m * s, cy); ctx.lineTo(cx + m * s, cy); ctx.moveTo(cx, cy - m * s); ctx.lineTo(cx, cy + m * s); ctx.stroke();
  ctx.textAlign = "center"; ctx.fillText("accelerating", cx, cy - m * s - 2); ctx.textBaseline = "top"; ctx.fillText("braking", cx, cy + m * s + 2);
  ctx.fillStyle = COL.A; ctx.globalAlpha = 0.55;
  for (let i = 0; i < n; i++) { ctx.beginPath(); ctx.arc(cx + ax[i] * s, cy - ay[i] * s, 1.8, 0, 7); ctx.fill(); }
  ctx.globalAlpha = 1;
  const i = local.cursor;
  if (i != null) { ctx.beginPath(); ctx.arc(cx + ax[i] * s, cy - ay[i] * s, 6, 0, 7); ctx.fillStyle = COL.surface; ctx.fill(); ctx.beginPath(); ctx.arc(cx + ax[i] * s, cy - ay[i] * s, 4, 0, 7); ctx.fillStyle = COL.ink; ctx.fill(); }
  $("lGgRead").textContent = i == null ? "Team sim lap: cornering (sideways) against braking and accelerating" : `${fmt(ax[i], 2)} g sideways, ${fmt(ay[i], 2)} g along`;
  cv._pick = (e) => { const r = cv.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top; let best = null, bd = 200; for (let j = 0; j < n; j++) { const d = (cx + ax[j] * s - mx) ** 2 + (cy - ay[j] * s - my) ** 2; if (d < bd) { bd = d; best = j; } } return best; };
}
function drawCornerTable() {
  const el = $("lCorners"), run = shownRun(); if (!el || !run) return;
  const rf = run.rf, corners = findCorners(rf), lines = lapSeries(run).slice(0, 3);
  if (!corners.length) { el.innerHTML = `<p class="hint">This run has no racing-line curvature, so corners cannot be found.</p>`; return; }
  const k = (v) => fmt(v * 3.6, 0);
  el.innerHTML = `<table class="local-table corner-table"><tr><th>Corner</th>${lines.map((l) => `<th colspan="3"><i class="sw" style="background:${l.colour}"></i>${esc(l.name)}: entry / slowest / exit, km/h</th>`).join("")}${lines.slice(1).map((l) => `<th>${esc(l.name)}: time vs ${esc(lines[0].name)}, s</th>`).join("")}</tr>` +
    corners.map((c) => `<tr data-c="${c.n}" class="${c.n === local.corner ? "lsel" : ""}"><td>${c.n} (${c.dir === "L" ? "left" : "right"})</td>` +
      lines.map((l) => { const seg = l.v.slice(c.a, c.b + 1).filter(isFinite); return `<td>${k(l.v[c.a])}</td><td>${seg.length ? k(Math.min(...seg)) : "–"}</td><td>${k(l.v[c.b])}</td>`; }).join("") +
      lines.slice(1).map((l) => { const d = (l.t[c.b] - l.t[c.a]) - (lines[0].t[c.b] - lines[0].t[c.a]); return `<td class="${d > 0.02 ? "slow" : d < -0.02 ? "fast" : ""}">${signed(d, 2)}</td>`; }).join("") + `</tr>`).join("") + `</table>
    <p class="hint">A corner is any stretch where the racing line bends tighter than a 60 m radius. Click a row (or a corner on a trace) to highlight it everywhere.</p>`;
  el.onclick = (e) => { const tr = e.target.closest("tr[data-c]"); if (tr) { local.corner = +tr.dataset.c === local.corner ? null : +tr.dataset.c; drawCornerTable(); drawLocalCharts(); } };
}
function drawLapTable(rf) {
  const laps = rf.laps;
  $("lLapTable").innerHTML = `<table class="local-table"><tr><th>Lap</th><th>Charge left, %</th><th>Energy, kWh</th><th>Power available, kW</th><th>Over by, kW</th><th>Over for, m</th><th>Battery, °C</th><th>Motor, °C</th><th>Rear tyres, °C</th><th>Rear wear, %</th></tr>` +
    laps.map((r) => `<tr class="${r.shortfall_peak_w > laps[0].shortfall_peak_w + 500 ? "over" : ""}"><td>${r.lap}</td><td>${fmt(r.soc_end_pct, 1)}</td><td>${fmt(r.energy_kwh, 3)}</td><td>${fmt(r.p_avail_w / 1000, 1)}</td><td>${r.shortfall_peak_w ? fmt(r.shortfall_peak_w / 1000, 1) : "–"}</td><td>${r.shortfall_m ? fmt(r.shortfall_m, 0) : "–"}</td><td>${fmt(r.batt_temp_c, 1)}</td><td>${fmt(r.motor_temp_c, 1)}</td><td>${fmt(r.tyre_temp_r_c, 1)}</td><td>${fmt(r.wear_r_pct, 2)}</td></tr>`).join("") +
    `</table><p class="hint">Red rows: the lap needs more power than lap 1 did, because the battery is low or hot and the power has been cut back.</p>`;
}
function flatInputs(rf) {
  const i = rf.header.inputs || {}, out = { Track: rf.header.track, Simulator: rf.header.backend, Laps: (i.laps || (i.request || {}).laps || 1) };
  for (const scope of ["car", "cond"]) for (const [k, v] of Object.entries(i[scope] || (i.request || {})[scope] || {})) {
    const p = state.schema && state.schema.groups[scope === "car" ? "car" : "cond"];
    const def = scope === "car" ? (p || []).flatMap((g) => g.params).find((q) => q.key === k) : p && p.params.find((q) => q.key === k);
    out[def ? `${def.label}${def.unit ? ", " + def.unit : ""}` : k] = v;
  }
  return out;
}
function drawLibrary() {
  const el = $("lLibrary"); if (!el) return;
  if (!local.runs.length) { el.innerHTML = ""; return; }
  const ref = runById(local.ref), shown = shownRun();
  let html = `<h3 class="lsub">Results library <small>(saved in this browser, newest first, up to ${RUNS_MAX})</small></h3><table class="local-table lib"><tr><th>Show</th><th>Reference</th><th>Overlay</th><th>Run</th><th>Lap time, s</th><th>Energy, kWh</th><th>Status</th><th></th></tr>` +
    local.runs.map((r) => { const sc = r.rf.scalars, lt = sc.tbresim_lap_time_s ?? sc.lap_time_s, en = typeof sc.energy_kwh === "number" ? sc.energy_kwh : sc.energy_kwh && sc.energy_kwh.net;
      return `<tr class="${r.id === local.view ? "lsel" : ""}"><td><input type="radio" name="lview" data-view="${r.id}"${r.id === local.view ? " checked" : ""}></td><td><input type="radio" name="lref" data-ref="${r.id}"${r.id === local.ref ? " checked" : ""}></td><td><input type="checkbox" data-ov="${r.id}"${local.overlay.has(r.id) ? " checked" : ""}${r.id === local.view ? " disabled" : ""}></td><td>${esc(runLabel(r))}</td><td>${fmt(lt, 2)}</td><td>${fmt(en, 3)}</td><td class="rstat">${r.st ? badge(r.st, localDeps(r.rf.header.track), esc) : badge({ at: r.created, deps: {} }, null, esc)}</td><td><button class="ghost" data-del="${r.id}">Delete</button></td></tr>`; }).join("") + `</table>`;
  if (ref && shown && ref.id !== shown.id) {
    const a = flatInputs(ref.rf), b = flatInputs(shown.rf), keys = [...new Set([...Object.keys(a), ...Object.keys(b)])].filter((k) => JSON.stringify(a[k]) !== JSON.stringify(b[k]));
    html += `<h3 class="lsub">What is different: reference vs shown run</h3>` + (keys.length ? `<table class="local-table diff"><tr><th>Setting</th><th>Reference</th><th>Shown</th></tr>${keys.map((k) => `<tr><td>${esc(k)}</td><td>${esc(a[k] ?? "–")}</td><td>${esc(b[k] ?? "–")}</td></tr>`).join("")}</table>` : `<p class="hint">Same settings.</p>`);
  }
  el.innerHTML = html;
  el.onchange = (e) => {
    const t = e.target;
    if (t.dataset.view) { local.view = t.dataset.view; local.overlay.delete(local.view); local.cursor = null; local.corner = null; drawLocal(); }
    else if (t.dataset.ref) { local.ref = t.dataset.ref; saveRuns(); drawLocal(); }
    else if (t.dataset.ov) { t.checked ? local.overlay.add(t.dataset.ov) : local.overlay.delete(t.dataset.ov); drawCornerTable(); drawLocalCharts(); }
  };
  el.onclick = (e) => {
    const id = e.target.dataset && e.target.dataset.del; if (!id) return;
    local.runs = local.runs.filter((r) => r.id !== id); local.overlay.delete(id);
    if (local.ref === id) local.ref = local.runs[0] ? local.runs[0].id : null;
    if (local.view === id) local.view = local.runs[0] ? local.runs[0].id : null;
    saveRuns(); drawLocal();
  };
}
// ---------- views: Overview, Lap analysis, Studies, Simulators ----------
// One page with several workspaces, like the tabs of a desktop tool. Cards carry
// data-view; switching hides the others and redraws canvases at their new size.
let view = "overview";
function showView(v) {
  view = v;
  document.querySelectorAll("#views [data-v]").forEach((b) => b.classList.toggle("on", b.dataset.v === v));
  document.querySelectorAll(".main > [data-view]").forEach((el) => el.classList.toggle("offview", el.dataset.view !== v));
  $("kpis").classList.toggle("offview", v === "sims");
  if (v === "car") setCarTab(carTab);
  if (v === "handling") { drawYmd(); drawStiff(); }
  window.dispatchEvent(new Event("resize"));
}

// ---------- Car view: live plots beside the inputs (see carmaps.js) ----------
// Each subsystem tab opens the matching group of inputs in the side panel, and its
// plots redraw on every keystroke, before the lap has been simulated again.
const CAR_TABS = {
  chassis: { groups: ["Mass and geometry", "Brakes"], intro: "Where the weight sits and how it moves between the tyres. Drag the sliders to put the car in a corner, under braking or under power at any speed and watch each tyre's load change. Load transfer is the shift of weight between tyres caused by the car's centre of gravity sitting above the ground: braking pushes load onto the front tyres, cornering onto the outside ones." },
  tyres: { groups: ["Tyres"], intro: "The tyre force curves the lap solver uses. Slip angle is the angle between where a tyre points and where it travels; slip ratio is how much faster or slower it turns than the road. Force builds with slip, peaks, then falls (Pacejka Magic Formula). Load sensitivity means a tyre's grip coefficient falls as it is loaded harder." },
  aero: { groups: ["Aerodynamics", "Conditions"], intro: "Downforce and drag both grow with the square of speed. Downforce adds tyre load (more grip) without adding mass; drag costs top speed and energy. Air density comes from the air temperature under Conditions." },
  power: { groups: ["Motor and drivetrain", "Conditions"], intro: "The push the motor can put through the tyres at each speed. At low speed the motor's torque is the limit, then the power limit, then the motor's top speed. The tyres' traction is drawn as well: where it sits below the motor line, the driver cannot use the full torque." },
  battery: { groups: ["Battery", "Conditions"], intro: "Pack voltage falls as the battery empties, and the most power it can deliver falls with it, because the current is capped. When the pack or motor gets hot, the controller cuts current or torque back, as drawn on the right." },
  susp: { groups: ["Suspension"], intro: "Springs set how fast the body bounces (ride frequency) and how far it rolls; dampers set how quickly the bounce dies away (damping ratio). The split of roll stiffness between front and rear decides which axle takes more of the cornering load transfer, which tunes understeer and oversteer." },
};
const manv = { v: 50, ay: 1.2, ax: 0 };     // km/h, g, g
let carTab = "chassis";
function setCarTab(t, fromSide) {
  carTab = t;
  document.querySelectorAll("#carTabs [data-ct]").forEach((b) => b.classList.toggle("on", b.dataset.ct === t));
  if (!fromSide) document.querySelectorAll("#form details").forEach((d) => { d.open = CAR_TABS[t].groups.includes(d.querySelector("summary").textContent); });
  drawCar();
}
const kpiTile = ([l, v, u, tip]) => `<div class="kpi small"${tip ? ` title="${esc(tip)}"` : ""}><div class="l">${l}</div><div class="v">${v}<small>${u}</small></div></div>`;
function carChart(host, key, title, o) {
  const el = chartBlock(host, key, title), cv = el.querySelector("canvas");
  chartKeys(el, o);
  drawLineChart(cv, { n: o.n, series: o.series, xlabels: true, dx: o.dx, xfmt: o.xfmt, zero: o.zero });
  el.querySelector("em").textContent = o.read || "";
}
function sample(n, x0, x1, f) { return Array.from({ length: n }, (_, i) => f(x0 + ((x1 - x0) * i) / (n - 1))); }
function drawCar() {
  if (!state.schema || view !== "car") return;
  const S = state.setups[state.active], car = S.car, cond = S.cond, d = derive(car, cond), C = LCOL();
  $("carWhich").textContent = `Setup ${state.active}`;
  $("carIntro").textContent = CAR_TABS[carTab].intro;
  const body = $("carBody");
  if (body.dataset.tab !== carTab) { body.innerHTML = ""; body.dataset.tab = carTab; }
  let kp = [], note = "";
  if (carTab === "chassis") {
    if (!$("cvTop")) body.innerHTML = `<div class="manoeuvre"><span>Car doing:</span>
      <label>Speed <input type="range" id="mvV" min="0" max="130" step="1"><b id="mvVt"></b></label>
      <label>Cornering <input type="range" id="mvAy" min="-2.5" max="2.5" step="0.05"><b id="mvAyt"></b></label>
      <label>Braking / power <input type="range" id="mvAx" min="-2.5" max="1.5" step="0.05"><b id="mvAxt"></b></label>
      <span class="presets"><button class="ghost" data-mv="0,0,0">Standing</button><button class="ghost" data-mv="50,1.4,0">Corner</button><button class="ghost" data-mv="90,0,-1.8">Hard braking</button><button class="ghost" data-mv="30,0,1.0">Launch</button></span></div>
      <div class="car-grid"><div><div class="ct"><span>Top view: tyre loads (front to the right)</span></div><canvas class="view" id="cvTop"></canvas></div>
      <div><div class="ct"><span>Side view: centre of gravity and downforce</span></div><canvas class="view" id="cvSide"></canvas></div></div>`;
    $("mvV").value = manv.v; $("mvAy").value = manv.ay; $("mvAx").value = manv.ax;
    $("mvVt").textContent = `${manv.v} km/h`; $("mvAyt").textContent = `${signed(manv.ay, 2)} g`; $("mvAxt").textContent = `${signed(manv.ax, 2)} g`;
    const fz = wheelLoads(d, manv.v / 3.6, manv.ax * G, manv.ay * G);
    drawTopView($("cvTop"), car, d, fz); drawSideView($("cvSide"), car, d, fz);
    const tilt = (Math.atan(0.25 * (car.track_f + car.track_r) / d.h) * 180) / Math.PI;
    kp = [["Total mass with driver", fmt(d.m, 1), "kg"], ["CoG behind the front axle", fmt(d.cogX * 1000, 0), "mm"],
      ["Front share of cornering load transfer", fmt(100 * d.lltd, 1), "%", "Lateral load transfer distribution (LLTD): more at the front gives more understeer."],
      ["Body roll", fmt(d.rollPerG, 2), "deg/g"], ["Tip-over angle (rigid car)", fmt(tilt, 0), "°"],
      ["Inside tyres lift off at", fmt(Math.min((d.m * G * d.wf / 2) / (d.ltF * G), (d.m * G * (1 - d.wf) / 2) / (d.ltR * G)), 2), "g", "With no downforce: cornering g at which the more loaded-transfer axle's inside tyre reaches zero load."]];
    note = "Assumptions: steady state (the body has settled on its springs), no road bumps, tyre loads as the lap solver works them out. Turning left is positive cornering g.";
  } else if (carTab === "tyres") {
    const lat = magic(TYRE.C_LAT, TYRE.E_LAT, (car.peak_slip_angle * Math.PI) / 180), lon = magic(TYRE.C_LONG, TYRE.E_LONG, car.peak_slip_ratio / 100);
    const loads = [0.5, 1, 1.5, 2].map((k) => k * car.tyre_ref_load), cols = [C.c, C.a, C.b, C.e];
    const fy = loads.map((fz, i) => ({ data: sample(61, 0, 15, (a) => muAt(car.mu_y, fz, car) * fz * lat((a * Math.PI) / 180)), colour: cols[i] }));
    const fx = loads.map((fz, i) => ({ data: sample(61, 0, 30, (s) => muAt(car.mu_x, fz, car) * fz * lon(s / 100)), colour: cols[i] }));
    const keys = loads.map((l) => `${fmt(l, 0)} N load`);
    body.innerHTML ||= `<div class="car-grid"><div id="tyA"></div><div id="tyB"></div></div>`;
    carChart($("tyA"), "fy", "Cornering force against slip angle, N (x: deg)", { n: 61, dx: 0.25, series: fy, keys, xfmt: (t) => String(t) });
    carChart($("tyA"), "mu", "Peak grip coefficient against tyre load (x: N)", { n: 41, dx: 50, xfmt: (t) => String(t + 200), keys: ["Cornering", "Braking and drive"],
      series: [{ data: sample(41, 200, 2200, (fz) => muAt(car.mu_y, fz, car)), colour: C.a }, { data: sample(41, 200, 2200, (fz) => muAt(car.mu_x, fz, car)), colour: C.b }] });
    carChart($("tyB"), "fx", "Drive or brake force against slip ratio, N (x: %)", { n: 61, dx: 0.5, series: fx, keys, xfmt: (t) => String(t) });
    carChart($("tyB"), "tg", "Share of full grip against tyre temperature, % (x: °C)", { n: 61, dx: 2, xfmt: (t) => String(t), keys: ["Grip available"],
      series: [{ data: sample(61, 0, 120, (t) => 100 * tempGrip(t, car.tyre_temp_opt)), colour: C.c }] });
    kp = [["Peak cornering grip at reference load", fmt(car.mu_y, 2), "", ""], ["at twice the load", fmt(muAt(car.mu_y, 2 * car.tyre_ref_load, car), 2), ""],
      ["Slip angle at peak", fmt(car.peak_slip_angle, 1), "deg"], ["Slip ratio at peak", fmt(car.peak_slip_ratio, 1), "%"], ["Best temperature", fmt(car.tyre_temp_opt, 0), "°C"]];
    note = "Assumptions: curve shape factors fixed at typical racing-slick values (cornering C 1.5, E −0.5; drive and brake C 1.6, E −0.3); slip at peak does not change with load; camber and wear not drawn. Replace with a fitted tyre model once test data is available.";
  } else if (carTab === "aero") {
    const n = 66, sp = (i) => (i * 2) / 3.6;
    const down = Array.from({ length: n }, (_, i) => d.qcl * sp(i) ** 2), drag = Array.from({ length: n }, (_, i) => d.qcd * sp(i) ** 2);
    if (!$("aeMap")) body.innerHTML = `<div class="car-grid"><div id="aeA"></div><div id="aeB"></div></div>
      <h3 class="lsub">Aero map: how downforce changes as the car moves</h3>
      <p class="sub">Real wings and floors make more or less downforce as the car pitches, sits lower or higher, slides sideways (yaw: the angle between where the car points and the airflow) or rolls. An <b>aero map</b> measures that, usually in a wind tunnel or CFD, as a multiplier on the figures above (1.00 = the ClA in the setup). The map on the left is coloured by that multiplier against front and rear ride height (the gap between the floor and the ground). The dots are the car at different moments: on its springs, downforce pushes it down at speed, braking pitches the nose down and acceleration squats the rear.</p>
      <div class="ymd-ctl"><label>Map <select id="aeMapSel"><option value="tbre-monash">TBRe "Monash" map (private team data)</option><option value="none">None: fixed coefficients</option></select></label>
        <label>Static ride height front <input type="number" id="aeF0" min="10" max="60" step="1" class="num"> mm</label><label>rear <input type="number" id="aeR0" min="10" max="60" step="1" class="num"> mm</label></div>
      <div id="aeMapKpis" class="kpis car-kpis"></div>
      <div class="car-grid"><div><div class="ct"><span>Downforce multiplier against ride height (x: front, y: rear, mm)</span></div><div class="ymd-wrap"><canvas class="view" id="aeMap" style="height:380px"></canvas><div id="aeTip" class="tip" hidden></div></div></div><div id="aeC"></div></div>`;
    carChart($("aeA"), "df", "Downforce and drag against speed, N (x: km/h)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Downforce, front axle", "Downforce, rear axle", "Drag"],
      series: [{ data: down.map((x) => x * d.ab), colour: C.a }, { data: down.map((x) => x * (1 - d.ab)), colour: C.b }, { data: drag, colour: C.c }] });
    carChart($("aeB"), "dp", "Power to push through the air, kW (x: km/h)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Drag power"], series: [{ data: drag.map((f, i) => (f * sp(i)) / 1000), colour: C.c }] });
    carChart($("aeB"), "dw", "Downforce as a share of the car's weight, % (x: km/h)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Downforce / weight"], series: [{ data: down.map((f) => (100 * f) / (d.m * G)), colour: C.a }] });
    const vEq = d.qcl > 0 ? Math.sqrt((d.m * G) / d.qcl) * 3.6 : Infinity;
    kp = [["Downforce at 60 km/h", fmt(d.qcl * (60 / 3.6) ** 2, 0), "N"], ["Drag at 60 km/h", fmt(d.qcd * (60 / 3.6) ** 2, 0), "N"],
      ["Lift to drag ratio", car.cd_a > 0 ? fmt(car.cl_a / car.cd_a, 2) : "–", ""], ["Downforce equals weight at", isFinite(vEq) ? fmt(vEq, 0) : "never", isFinite(vEq) ? "km/h" : ""], ["Air density", fmt(d.rho, 3), "kg/m³"]];
    drawAeroMap(car, cond, d, C);
    note = aeroUI.map === "none" ? "Assumptions: fixed coefficients (no change with ride height, pitch, roll or yaw), fixed aero balance, still air." :
      "Aero map: TBReSim's Monash map (private team data; keep out of anything public): a 4 × 4 table of measured multipliers at 10 to 40 mm front and rear, smoothed with the same biquadratic fit TBReSim uses (outside 10 to 40 mm it is extrapolated), plus yaw and roll tables fitted with even quadratics. The map is for the TBRe car's aero package, drawn here on this setup's springs. Ride heights: linear springs and tyres in series, anti-dive and anti-squat carry their share of pitch transfer through the links, no bump stops, and ride height does not feed back into downforce. Shown for understanding only: the lap solver still uses fixed ClA and CdA, so the lap time does not include these losses yet.";
  } else if (carTab === "power") {
    const n = 71, sp = (i) => (i * 2) / 3.6, pt = powertrain(car, cond), lo = powertrain(car, cond, 0.2);
    const driven = car.drive === "AWD" ? [1, 1] : car.drive === "FWD" ? [1, 0] : [0, 1];
    const grip = (v) => { const fz = wheelLoads(d, v, 0, 0); return [0, 1, 2, 3].reduce((s, k) => s + (driven[k < 2 ? 0 : 1] ? muAt(car.mu_x, fz[k], car) * fz[k] : 0), 0) * cond.track_grip / 100; };
    const res = (v) => d.qcd * v * v + d.rr;
    body.innerHTML ||= `<div class="car-grid"><div id="ptA"></div><div id="ptB"></div></div>`;
    carChart($("ptA"), "fw", "Push at the wheels against speed, N (x: km/h)", { n, dx: 2, xfmt: (t) => String(t),
      keys: [`Motor, ${cond.soc_start}% charge`, "Motor, 20% charge", "Tyre traction (driven wheels)", "Drag and rolling resistance"],
      series: [{ data: sample(n, 0, 140, (k) => pt.force(k / 3.6)), colour: C.a }, { data: sample(n, 0, 140, (k) => lo.force(k / 3.6)), colour: C.f }, { data: sample(n, 0, 140, (k) => grip(k / 3.6)), colour: C.c }, { data: sample(n, 0, 140, (k) => res(k / 3.6)), colour: C.b }] });
    carChart($("ptB"), "pw", "Power against speed, kW (x: km/h)", { n, dx: 2, xfmt: (t) => String(t), keys: ["At the wheels", "From the battery"],
      series: [{ data: sample(n, 0, 140, (k) => (pt.force(k / 3.6) * k) / 3.6 / 1000), colour: C.a }, { data: sample(n, 0, 140, (k) => (pt.force(k / 3.6) * k) / 3.6 / 1000 / (car.drive_eff / 100)), colour: C.b }] });
    carChart($("ptB"), "rpm", "Motor speed against road speed, rpm (x: km/h)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Motor speed"],
      series: [{ data: sample(n, 0, 140, (k) => Math.min(((k / 3.6) / car.tyre_radius) * car.gear_ratio * 60 / (2 * Math.PI), (car.motor_rpm * pt.voc) / d.vNom)), colour: C.d }] });
    let vd = 0; for (let v = 0; v < 60; v += 0.05) if (pt.force(v) > res(v)) vd = v;
    const vCross = pt.fTorque > 0 ? pt.pWheel / pt.fTorque : 0;
    kp = [["Peak push at the wheels", fmt(pt.fTorque, 0), "N"], ["Power limit takes over at", fmt(vCross * 3.6, 0), "km/h"],
      ["Motor top speed", fmt(pt.vTop * 3.6, 0), "km/h"], ["Top speed on the flat", fmt(vd * 3.6, 0), "km/h"], ["Standing traction", fmt(grip(0) / (d.m * G), 2), "g"]];
    note = "Assumptions: traction drawn with the car standing level (no weight shift under acceleration, which adds load to the rear), track grip from Conditions; motor top speed scales with battery voltage; drivetrain efficiency constant.";
  } else if (carTab === "battery") {
    const n = 51;
    body.innerHTML ||= `<div class="car-grid"><div id="baA"></div><div id="baB"></div></div>`;
    const pw = (soc) => powertrain(car, cond, soc);
    carChart($("baA"), "ocv", "Pack voltage with no load against charge, V (x: %)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Open-circuit voltage"], series: [{ data: sample(n, 0, 1, (s) => d.ns * cellOcv(s)), colour: C.a }] });
    carChart($("baA"), "pmax", "Most battery power against charge, kW (x: %)", { n, dx: 2, xfmt: (t) => String(t), keys: ["Current limit with voltage sag", "Power limit used (with rules cap)"],
      series: [{ data: sample(n, 0, 1, (s) => pw(s).pBatt / 1000), colour: C.c }, { data: sample(n, 0, 1, (s) => pw(s).pElec / 1000), colour: C.a }] });
    carChart($("baB"), "der", "Limit allowed against temperature, % (x: °C)", { n: 71, dx: 2, xfmt: (t) => String(t), keys: ["Battery current", "Motor torque"],
      series: [{ data: sample(71, 0, 140, (t) => 100 * battDerate(t)), colour: C.a }, { data: sample(71, 0, 140, (t) => 100 * motorDerate(t)), colour: C.b }] });
    kp = [["Full / nominal voltage", `${fmt(d.ns * 4.2, 0)} / ${fmt(d.vNom, 0)}`, "V"], ["Capacity", fmt((car.batt_kwh * 1000) / d.vNom, 1), "Ah"],
      ["Most power at start charge", fmt(powertrain(car, cond).pBatt / 1000, 1), "kW"], ["Heat lost at 80 kW", fmt(((80000 / d.vNom) ** 2 * car.batt_res) / 1000, 2), "kW"], ["Cell mass (180 Wh/kg)", fmt((car.batt_kwh * 1000) / 180, 1), "kg"]];
    note = "Assumptions: typical NMC cell voltage curve, one internal resistance for the whole pack that does not change with charge or temperature, current limit cut in a straight line from 50 °C to zero at the 60 °C rules limit, motor torque from 100 °C down to 30% at 120 °C.";
  } else if (carTab === "susp") {
    body.innerHTML ||= `<div class="car-grid"><div id="suA"></div><div id="suB"></div></div>`;
    const step = (k, c, ms) => { const out = []; let x = 0, vel = 0, dt = 0.0025; const kt = car.tyre_kv * 1000, kr = (k * kt) / (k + kt); for (let i = 0; i <= 400; i++) { if (i % 4 === 0) out.push(1000 * x); const a = (kr * (0.01 - x) - c * vel) / ms; vel += a * dt; x += vel * dt; } return out; };
    carChart($("suA"), "step", "Body movement after a 10 mm step in the road, mm (x: s)", { n: 101, dx: 0.01, xfmt: (t) => String(+t.toFixed(2)), keys: ["Front corner", "Rear corner"],
      series: [{ data: step(car.wheel_rate_f * 1000, car.damper_f, d.msF), colour: C.a }, { data: step(car.wheel_rate_r * 1000, car.damper_r, d.msR), colour: C.b }] });
    const camOut = (cam, ay) => cam + ay * d.rollPerG * (1 - car.camber_gain);
    carChart($("suB"), "roll", "Body roll against cornering g, deg (x: g)", { n: 41, dx: 0.05, xfmt: (t) => String(+t.toFixed(2)), keys: ["Body roll"], series: [{ data: sample(41, 0, 2, (g) => g * d.rollPerG), colour: C.c }] });
    carChart($("suB"), "cam", "Outside tyre camber against cornering g, deg (x: g; negative = top leaning into the corner, about −1.5 is best)", { n: 41, dx: 0.05, xfmt: (t) => String(+t.toFixed(2)), keys: ["Front outside tyre", "Rear outside tyre"], zero: true,
      series: [{ data: sample(41, 0, 2, (g) => camOut(car.camber_f, g)), colour: C.a }, { data: sample(41, 0, 2, (g) => camOut(car.camber_r, g)), colour: C.b }] });
    kp = [["Ride frequency front / rear", `${fmt(d.fF, 2)} / ${fmt(d.fR, 2)}`, "Hz", "How many times a second the body bounces on its springs and tyres. Typical FS cars with wings: about 3 to 5 Hz."],
      ["Damping ratio front / rear", `${fmt(d.zF, 2)} / ${fmt(d.zR, 2)}`, "", "1 = just stops without overshoot. Many race cars run about 0.5 to 0.8."],
      ["Roll stiffness, front share", fmt(100 * d.rsd, 1), "%"], ["Front share of cornering load transfer", fmt(100 * d.lltd, 1), "%"], ["Body roll", fmt(d.rollPerG, 2), "deg/g"]];
    note = "Assumptions: each corner is a single mass on a spring and tyre in series with a linear damper (the unsprung mass is not simulated in the step); roll from springs and anti-roll bars about the roll axis; camber change only from roll. Typical ranges are common practice, not rules.";
  }
  $("carKpis").innerHTML = kp.map(kpiTile).join("");
  $("carNote").textContent = note;
}
// ---------- Car › Aerodynamics: aero map (see carmaps.aeroMap) ----------
const aeroUI = { map: "tbre-monash", f0: 30, r0: 30, pts: null };
function drawAeroMap(car, cond, d, C) {
  $("aeMapSel").value = aeroUI.map; if (document.activeElement !== $("aeF0")) $("aeF0").value = aeroUI.f0; if (document.activeElement !== $("aeR0")) $("aeR0").value = aeroUI.r0;
  const cv = $("aeMap"), on = aeroUI.map !== "none", am = aeroMap(aeroUI.f0, aeroUI.r0);
  const { ctx, w, h } = setupCanvas(cv), L = 46, R = 70, T = 10, B = 34, pw = w - L - R, ph = h - T - B, lo = 0, hi = 50;
  const X = (f) => L + ((f - lo) / (hi - lo)) * pw, Y = (r) => T + ph - ((r - lo) / (hi - lo)) * ph;
  const cmap = (m) => ramp(SEQ, Math.min(1, Math.max(0, (m - 0.75) / 0.35)));
  const N = 50, cw = pw / N, chh = ph / N;
  if (on) for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) { ctx.fillStyle = cmap(am.cl(lo + (j + 0.5) * (hi - lo) / N, lo + (i + 0.5) * (hi - lo) / N)); ctx.fillRect(L + j * cw, T + ph - (i + 1) * chh, cw + 1, chh + 1); }
  else { ctx.fillStyle = cmap(1); ctx.fillRect(L, T, pw, ph); }
  if (on) { // contour lines every 0.05
    const g = (i, j) => am.cl(lo + (j * (hi - lo)) / N, lo + (i * (hi - lo)) / N);
    for (let lv = 0.8; lv <= 1.101; lv += 0.05) { ctx.strokeStyle = Math.abs(lv - 1) < 1e-6 ? "rgba(255,255,255,.9)" : "rgba(255,255,255,.35)"; ctx.lineWidth = Math.abs(lv - 1) < 1e-6 ? 1.6 : 1; ctx.beginPath();
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) { const q = [[i, j], [i, j + 1], [i + 1, j + 1], [i + 1, j]], v = q.map(([a, b]) => g(a, b)), pts = [];
        for (let k = 0; k < 4; k++) { const [a1, b1] = q[k], [a2, b2] = q[(k + 1) % 4], va = v[k], vb = v[(k + 1) % 4]; if ((va - lv) * (vb - lv) < 0) { const f = (lv - va) / (vb - va); pts.push([X(lo + ((b1 + f * (b2 - b1)) * (hi - lo)) / N), Y(lo + ((a1 + f * (a2 - a1)) * (hi - lo)) / N)]); } }
        if (pts.length >= 2) { ctx.moveTo(...pts[0]); ctx.lineTo(...pts[1]); } }
      ctx.stroke(); }
    ctx.fillStyle = "rgba(255,255,255,.75)"; for (const f of am.table.frh) for (const r of am.table.rrh) { ctx.beginPath(); ctx.arc(X(f), Y(r), 2, 0, 7); ctx.fill(); }
  }
  ctx.fillStyle = COL.ink3; ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (let t = 0; t <= 50; t += 10) ctx.fillText(String(t), X(t), T + ph + 5);
  ctx.fillText("Front ride height, mm", L + pw / 2, h - 15); ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (let t = 0; t <= 50; t += 10) ctx.fillText(String(t), L - 6, Y(t));
  ctx.save(); ctx.translate(12, T + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = "center"; ctx.fillText("Rear ride height, mm", 0, 0); ctx.restore();
  const kx = L + pw + 14; ctx.textAlign = "left";
  for (let k = 0; k <= 40; k++) { ctx.fillStyle = cmap(1.1 - (k / 40) * 0.35); ctx.fillRect(kx, T + (k / 40) * ph * 0.8, 12, (ph * 0.8) / 40 + 1); }
  ctx.fillStyle = COL.ink3; [1.1, 1.0, 0.9, 0.8].forEach((m) => ctx.fillText(m.toFixed(2), kx + 16, T + ((1.1 - m) / 0.35) * ph * 0.8));
  // the car's ride heights: along a straight 0 to 120 km/h, and in key moments
  const rh = (v, ax) => rideHeights(car, cond, aeroUI.f0, aeroUI.r0, v / 3.6, ax * G);
  ctx.strokeStyle = "#f2c84b"; ctx.lineWidth = 2; ctx.beginPath();
  for (let v = 0; v <= 120; v += 5) { const [f, r] = rh(v, 0); v ? ctx.lineTo(X(f), Y(r)) : ctx.moveTo(X(f), Y(r)); } ctx.stroke();
  const moments = [["Standing", 0, 0, "#ffffff"], ["60 km/h", 60, 0, "#f2c84b"], ["110 km/h", 110, 0, "#f2c84b"], ["Braking 1.5 g at 80 km/h", 80, -1.5, C.e], ["Accelerating 1 g at 40 km/h", 40, 1, C.c]];
  aeroUI.pts = moments.map(([n, v, ax, col]) => { const [f, r] = rh(v, ax); return { n, v, ax, f, r, col, m: on ? am.cl(f, r) : 1 }; });
  ctx.font = "600 11px Inter, system-ui, sans-serif"; ctx.textBaseline = "middle";
  for (const p of aeroUI.pts) { ctx.fillStyle = p.col; ctx.strokeStyle = "#000"; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(X(p.f), Y(p.r), 5.5, 0, 7); ctx.fill(); ctx.stroke();
    ctx.fillStyle = COL.ink; ctx.textAlign = X(p.f) > L + pw * 0.6 ? "right" : "left"; ctx.fillText(p.n, X(p.f) + (ctx.textAlign === "right" ? -9 : 9), Y(p.r) + (p.ax > 0 ? 12 : -9)); }
  cv._map = { X, Y, L, T, pw, ph, lo, hi, am, on };
  // yaw and roll
  const keysY = ["Downforce", "Drag"], yawS = [{ data: sample(41, 0, 12, (y) => (on ? am.clYaw(y) : 1)), colour: C.a }, { data: sample(41, 0, 12, (y) => (on ? am.cdYaw(y) : 1)), colour: C.c }];
  carChart($("aeC"), "yaw", "Multiplier against yaw (car sliding sideways to the airflow), (x: deg)", { n: 41, dx: 0.3, xfmt: (t) => String(+t.toFixed(1)), keys: keysY, series: yawS });
  carChart($("aeC"), "rollm", "Multiplier against body roll, (x: deg)", { n: 31, dx: 0.1, xfmt: (t) => String(+t.toFixed(1)), keys: keysY,
    series: [{ data: sample(31, 0, 3, (r) => (on ? am.clRoll(r) : 1)), colour: C.a }, { data: sample(31, 0, 3, (r) => (on ? am.cdRoll(r) : 1)), colour: C.c }] });
  const pct = (m) => signed(100 * (m - 1), 1), byN = (n) => aeroUI.pts.find((p) => p.n === n);
  const roll15 = 1.5 * d.rollPerG;
  $("aeMapKpis").innerHTML = (on ? [
    ["Downforce at 110 km/h vs setup figure", pct(byN("110 km/h").m), "%", "The car sits lower at speed, which moves it across the map."],
    ["Under 1.5 g braking at 80 km/h", pct(byN("Braking 1.5 g at 80 km/h").m), "%", "The nose dives and the rear lifts."],
    ["In a 1.5 g corner (body roll)", pct(am.clRoll(roll15)), "%", `Body roll ${fmt(roll15, 2)}° at 1.5 g with this setup's springs.`],
    ["At 5° of yaw", pct(am.clYaw(5)), "%", "Yaw: when the car slides sideways the air meets it at an angle."],
    ["Front ride height at 110 km/h", fmt(byN("110 km/h").f, 1), "mm", "Static height less the spring and tyre squash from downforce."],
  ] : [["Aero map", "none", "", "Downforce is the same at every ride height, yaw and roll."]]).map(kpiTile).join("");
}
function wireAeroMap() {
  $("carCard").addEventListener("change", (e) => { if (e.target.id === "aeMapSel") { aeroUI.map = e.target.value; drawCar(); } });
  $("carCard").addEventListener("input", (e) => { const k = { aeF0: "f0", aeR0: "r0" }[e.target.id]; if (k) { const v = parseFloat(e.target.value); if (!isNaN(v) && v >= 5 && v <= 60) { aeroUI[k] = v; drawCar(); } } });
  $("carCard").addEventListener("mousemove", (e) => {
    const cv = e.target.id === "aeMap" ? e.target : null, tip = $("aeTip"); if (!tip) return; if (!cv || !cv._map) { tip.hidden = true; return; }
    const m = cv._map, rc = cv.getBoundingClientRect(), x = e.clientX - rc.left, y = e.clientY - rc.top;
    if (x < m.L || x > m.L + m.pw || y < m.T || y > m.T + m.ph) { tip.hidden = true; return; }
    const f = m.lo + ((x - m.L) / m.pw) * (m.hi - m.lo), r = m.lo + ((m.T + m.ph - y) / m.ph) * (m.hi - m.lo);
    tip.hidden = false; tip.style.left = `${x + 14}px`; tip.style.top = `${y + 10}px`;
    tip.innerHTML = `<b>Front ${fmt(f, 0)} mm, rear ${fmt(r, 0)} mm</b><br><span>Downforce</span> ×${fmt(m.on ? m.am.cl(f, r) : 1, 3)}<br><span>Drag</span> ×${fmt(m.on ? m.am.cd(f, r) : 1, 3)}`;
  });
}
// ---------- Handling maps: yaw moment diagram (see carmaps.ymd) ----------
const ymdS = { v: 15, b: 8, s: 12, hover: null };
let ymdRes = null;
function drawYmd() {
  if (!state.schema || view !== "handling") return;
  const S = state.setups[state.active], car = S.car, cond = S.cond, C = LCOL();
  $("ymdWhich").textContent = `Setup ${state.active}`;
  $("ymdV").value = ymdS.v; $("ymdB").value = ymdS.b; $("ymdS").value = ymdS.s;
  $("ymdVt").textContent = `${ymdS.v} m/s (${fmt(ymdS.v * 3.6, 0)} km/h)`; $("ymdBt").textContent = `±${ymdS.b}°`; $("ymdSt").textContent = `±${ymdS.s}°`;
  const sStep = ymdS.s > 14 ? 2 : 1;
  const r = (ymdRes = ymd(car, cond, ymdS.v, ymdS.b, ymdS.s, 1, sStep));
  const cv = $("ymd"), { ctx, w, h } = setupCanvas(cv);
  const L = 70, R = 14, T = 12, B = 34;
  let xM = 0.2, yM = 100;
  for (const row of r.grid) for (const p of row) { xM = Math.max(xM, Math.abs(p.ay / G)); yM = Math.max(yM, Math.abs(p.n)); }
  xM *= 1.05; yM *= 1.05;
  const X = (g) => L + ((g + xM) / (2 * xM)) * (w - L - R), Y = (n) => T + ((yM - n) / (2 * yM)) * (h - T - B);
  ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const t of niceTicks(-yM, yM, 7)) {
    ctx.strokeStyle = t === 0 ? "#6a6d6a" : "#262826"; ctx.lineWidth = t === 0 ? 1.5 : 1; ctx.beginPath(); ctx.moveTo(L, Math.round(Y(t)) + 0.5); ctx.lineTo(w - R, Math.round(Y(t)) + 0.5); ctx.stroke();
    ctx.fillStyle = COL.ink3; ctx.fillText(String(t), L - 6, Y(t));
  }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const t of niceTicks(-xM, xM, 9)) {
    ctx.strokeStyle = t === 0 ? "#4a4d4a" : "#262826"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(Math.round(X(t)) + 0.5, T); ctx.lineTo(Math.round(X(t)) + 0.5, h - B); ctx.stroke();
    ctx.fillStyle = COL.ink3; ctx.fillText(String(t), X(t), h - B + 5);
  }
  ctx.fillText("Cornering, g (turning right −, left +)", (L + w - R) / 2, h - 14);
  ctx.save(); ctx.translate(12, (T + h - B) / 2); ctx.rotate(-Math.PI / 2); ctx.textBaseline = "middle"; ctx.fillText("Yaw moment, N·m (+ turns the nose left)", 0, 0); ctx.restore();
  ctx.fillStyle = COL.ink3; ctx.textAlign = "left"; ctx.textBaseline = "top";
  ctx.fillText("↑ nose pulled into a left turn / out of a right turn", L + 6, T + 4);
  ctx.textBaseline = "bottom"; ctx.fillText("↓ nose pulled into a right turn / out of a left turn", L + 6, h - B - 4);
  // constant-sideslip lines (thin, orange) then constant-steer lines (blue)
  ctx.lineJoin = "round";
  r.betas.forEach((be, j) => {
    ctx.strokeStyle = C.b; ctx.globalAlpha = be === 0 ? 0.95 : 0.45; ctx.lineWidth = be === 0 ? 1.8 : 1; ctx.beginPath();
    r.grid.forEach((row, i) => { const p = row[j]; i ? ctx.lineTo(X(p.ay / G), Y(p.n)) : ctx.moveTo(X(p.ay / G), Y(p.n)); }); ctx.stroke();
  });
  r.steers.forEach((s, i) => {
    ctx.strokeStyle = C.a; ctx.globalAlpha = s === 0 ? 1 : 0.7; ctx.lineWidth = s === 0 ? 2.2 : 1.2; ctx.beginPath();
    r.grid[i].forEach((p, j) => (j ? ctx.lineTo(X(p.ay / G), Y(p.n)) : ctx.moveTo(X(p.ay / G), Y(p.n)))); ctx.stroke();
  });
  ctx.globalAlpha = 1;
  // balanced turns on the zero line, and the best one
  ctx.fillStyle = C.c; for (const t of r.trim) { ctx.beginPath(); ctx.arc(X(t.ay / G), Y(0), 2.6, 0, 7); ctx.fill(); }
  if (r.best) {
    const bx = X(r.best.ay / G), by = Y(0);
    ctx.strokeStyle = C.c; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(bx, by, 7, 0, 7); ctx.stroke();
    ctx.fillStyle = COL.ink; ctx.textAlign = "right"; ctx.textBaseline = "bottom"; ctx.font = "600 11.5px Inter, system-ui, sans-serif";
    ctx.fillText(`most balanced cornering ${fmt(r.best.ay / G, 2)} g`, bx - 10, by - 8);
  }
  if (ymdS.hover) { const p = ymdS.hover; ctx.strokeStyle = COL.ink; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(p.ay / G), Y(p.n), 5, 0, 7); ctx.stroke(); }
  cv._map = { X, Y };
  $("ymdLegend").innerHTML = `<span><i class="sw" style="background:${C.a}"></i>Same steering angle (every ${sStep}°, thick = straight ahead)</span><span><i class="sw" style="background:${C.b}"></i>Same sideslip (every 1°, thick = none)</span><span><i class="sw" style="background:${C.c}"></i>Balanced turns (yaw moment zero)</span>`;
  // what limits the car at its most balanced turn: whichever axle's tyres are past their peak slip angle
  let lim = "–", limTip = "";
  if (r.best) {
    const f = Math.abs(r.best.af) / r.peak, re = Math.abs(r.best.ar) / r.peak;
    lim = f >= re ? "front tyres" : "rear tyres";
    limTip = `At the balanced limit the front tyres are at ${fmt(100 * f, 0)}% and the rear at ${fmt(100 * re, 0)}% of the slip angle that gives peak grip. If the front gives up first the car runs wide at the limit (limit understeer); if the rear gives up first it spins (limit oversteer).`;
  }
  const kp = [
    ["Most cornering in balance", r.best ? fmt(r.best.ay / G, 2) : "–", "g", "The furthest-right point where the yaw moment is zero: the hardest steady turn the car can hold at this speed."],
    ["Most cornering at any balance", fmt(r.ayMax / G, 2), "g", "The furthest-right point on the whole diagram. If it is well beyond the balanced figure, the car has grip it cannot use without a yaw moment from elsewhere (for example torque vectoring)."],
    ["What gives up first", lim, "", limTip],
    ["Straight-line stability", `${fmt(r.stab, 0)}`, "N·m/deg", "Yaw moment for each degree of sideslip, driving straight, before the car has started to rotate. Positive means the car swings back in line by itself (stable); negative means it keeps turning (unstable)."],
    ["Steering response", fmt(r.ctrl, 0), "N·m/deg", "Yaw moment from each degree of front steer, driving straight, before the car has started to rotate. Bigger means the car turns in more eagerly."],
  ];
  $("ymdKpis").innerHTML = kp.map(kpiTile).join("");
  $("ymdNote").textContent = `Assumptions: steady turn at a constant ${ymdS.v} m/s (yaw rate = cornering acceleration / speed), tyre loads including downforce and load transfer as the lap solver works them out, the same tyre curves as the Car › Tyres tab, track grip from Conditions. Not included: drive or brake force, so no torque vectoring; camber, toe and Ackermann steering; tyre aligning moment; steering compliance. Steering angle is the angle of the front wheels on the road, not of the steering wheel. Hover the diagram to read any point.`;
}
function wireYmd() {
  const card = $("ymdCard"), cv = $("ymd"), tip = $("ymdTip");
  card.addEventListener("input", (e) => { const k = { ymdV: "v", ymdB: "b", ymdS: "s" }[e.target.id]; if (k) { ymdS[k] = +e.target.value; ymdS.hover = null; drawYmd(); } });
  cv.addEventListener("mousemove", (e) => {
    if (!ymdRes || !cv._map) return;
    const rc = cv.getBoundingClientRect(), mx = e.clientX - rc.left, my = e.clientY - rc.top; let best = null, bd = 400;
    for (const row of ymdRes.grid) for (const p of row) { const dx = cv._map.X(p.ay / G) - mx, dy = cv._map.Y(p.n) - my, dd = dx * dx + dy * dy; if (dd < bd) { bd = dd; best = p; } }
    ymdS.hover = best; drawYmd();
    if (!best) { tip.hidden = true; return; }
    tip.hidden = false; tip.style.left = `${mx + 14}px`; tip.style.top = `${my + 10}px`;
    tip.innerHTML = `<b>Steering ${signed(best.steer, 0)}°, sideslip ${signed(best.beta, 0)}°</b><br><span>Cornering</span> ${signed(best.ay / G, 2)} g<br><span>Yaw moment</span> ${signed(best.n, 0)} N·m<br><span>Slip angle front / rear</span> ${signed(best.af, 1)}° / ${signed(best.ar, 1)}°`;
  });
  cv.addEventListener("mouseleave", () => { tip.hidden = true; ymdS.hover = null; drawYmd(); });
}
// ---------- Handling maps: spring choice from the tilt test and load-transfer balance ----------
const stS = { target: null, max: 120, hover: null };
let stGrid = null;
function stiffGrid(car, cond, max) {
  const n = 36, lo = 10, rates = Array.from({ length: n }, (_, i) => lo + ((max - lo) * i) / (n - 1));
  const cells = rates.map((rr) => rates.map((rf) => { const t = tiltLift({ ...car, wheel_rate_f: rf, wheel_rate_r: rr }, cond); return { rf, rr, margin: t.angle - 60, lltd: 100 * t.lltd, first: t.first }; }));
  return { rates, cells, n, lo, max };
}
function drawStiff() {
  if (!state.schema || view !== "handling") return;
  const S = state.setups[state.active], car = S.car, cond = S.cond, C = LCOL();
  if (stS.target == null) stS.target = Math.round(2 * (car.weight_front + 5)) / 2;
  $("stWhich").textContent = `Setup ${state.active}`;
  $("stT").value = stS.target; $("stTt").textContent = `${fmt(stS.target, 1)} %`; $("stMax").value = stS.max; $("stMaxt").textContent = `${stS.max} N/mm`;
  const key = JSON.stringify([car, cond.track_grip, stS.max]);
  if (!stGrid || stGrid.key !== key) { stGrid = stiffGrid(car, cond, stS.max); stGrid.key = key; }
  const g = stGrid, cv = $("stMap"), { ctx, w, h } = setupCanvas(cv);
  const L = 62, R = 120, T = 12, B = 40, pw = w - L - R, ph = h - T - B;
  const X = (rf) => L + ((rf - g.lo) / (g.max - g.lo)) * pw, Y = (rr) => T + ph - ((rr - g.lo) / (g.max - g.lo)) * ph;
  const cw = pw / (g.n - 1), chh = ph / (g.n - 1);
  const pass = ["#173d2c", "#1f7a52", "#59c08a"], fail = ["#3a1c1c", "#7d3232", "#a94a4a"];
  const colour = (m) => (m >= 0 ? ramp(pass, Math.min(1, m / 6)) : ramp(fail, Math.min(1, -m / 6)));
  for (let i = 0; i < g.n; i++) for (let j = 0; j < g.n; j++) { const c = g.cells[i][j]; ctx.fillStyle = colour(c.margin); ctx.fillRect(X(c.rf) - cw / 2, Y(c.rr) - chh / 2, cw + 1, chh + 1); }
  // contour lines by marching squares on the cell centres
  const contour = (val, level, style, width, label) => {
    ctx.strokeStyle = style; ctx.lineWidth = width; ctx.beginPath(); let lp = null;
    for (let i = 0; i < g.n - 1; i++) for (let j = 0; j < g.n - 1; j++) {
      const q = [g.cells[i][j], g.cells[i][j + 1], g.cells[i + 1][j + 1], g.cells[i + 1][j]], v = q.map(val), pts = [];
      for (let k = 0; k < 4; k++) { const a = q[k], b = q[(k + 1) % 4], va = v[k], vb = v[(k + 1) % 4]; if ((va - level) * (vb - level) < 0) { const f = (level - va) / (vb - va); pts.push([X(a.rf + f * (b.rf - a.rf)), Y(a.rr + f * (b.rr - a.rr))]); } }
      if (pts.length >= 2) { ctx.moveTo(...pts[0]); ctx.lineTo(...pts[1]); if (!lp || pts[0][1] < lp[1]) lp = pts[0]; }
      if (pts.length === 4) { ctx.moveTo(...pts[2]); ctx.lineTo(...pts[3]); }
    }
    ctx.stroke();
    if (label && lp) { ctx.fillStyle = style; ctx.font = "600 11px Inter, system-ui, sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "bottom"; ctx.fillText(label, Math.min(lp[0] + 3, L + pw - 40), Math.max(lp[1] - 2, T + 12)); }
  };
  for (let lv = 30; lv <= 70; lv += 5) contour((c) => c.lltd, lv, "rgba(255,255,255,0.45)", 1, `${lv}%`);
  contour((c) => c.lltd, stS.target, C.d, 2.5, `target ${fmt(stS.target, 1)}%`);
  contour((c) => c.margin, 0, "#ffffff", 2.2, "");
  // axes
  ctx.fillStyle = COL.ink3; ctx.font = "10.5px Inter, system-ui, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const t of niceTicks(g.lo, g.max, 8)) if (t >= g.lo && t <= g.max) ctx.fillText(String(t), X(t), T + ph + 5);
  ctx.fillText("Front wheel rate, N/mm", L + pw / 2, h - 16);
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const t of niceTicks(g.lo, g.max, 8)) if (t >= g.lo && t <= g.max) ctx.fillText(String(t), L - 6, Y(t));
  ctx.save(); ctx.translate(14, T + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = "center"; ctx.fillText("Rear wheel rate, N/mm", 0, 0); ctx.restore();
  // colour key
  const kx = L + pw + 26; ctx.textAlign = "left"; ctx.textBaseline = "middle";
  for (let k = 0; k <= 60; k++) { const m = 6 - k / 5; ctx.fillStyle = colour(m); ctx.fillRect(kx, T + (k / 60) * ph * 0.8, 14, ph * 0.8 / 60 + 1); }
  ctx.fillStyle = COL.ink3; [6, 3, 0, -3, -6].forEach((m) => ctx.fillText(`${m > 0 ? "+" : ""}${m}°`, kx + 20, T + ((6 - m) / 12) * ph * 0.8));
  ctx.fillText("tilt margin", kx - 4, T + ph * 0.8 + 16);
  // current setup and hover
  const cx = X(car.wheel_rate_f), cy = Y(car.wheel_rate_r);
  ctx.fillStyle = "#f2c84b"; ctx.strokeStyle = "#000"; ctx.lineWidth = 1; ctx.beginPath();
  for (let k = 0; k < 10; k++) { const r = k % 2 ? 4 : 10, a = -Math.PI / 2 + (k * Math.PI) / 5; ctx.lineTo(cx + r * Math.cos(a), cy + r * Math.sin(a)); } ctx.closePath(); ctx.fill(); ctx.stroke();
  if (stS.hover) { ctx.strokeStyle = "#fff"; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(stS.hover.rf), Y(stS.hover.rr), 6, 0, 7); ctx.stroke(); }
  cv._map = { X, Y, L, T, pw, ph, g };
  const t = tiltLift(car, cond), d = derive(car, cond);
  $("stKpis").innerHTML = [
    ["Tilt test at 60°", t.angle >= 60 ? "pass" : "fail", "", "Pass = no wheel lifts at 60°."],
    ["First wheel lifts at", fmt(t.angle, 1), "°", `Margin ${signed(t.angle - 60, 1)}°. The uphill ${t.first} wheel lifts first.`],
    ["Lifts first", `${t.first} wheel`, "", "The end with the higher share of load transfer for its weight lifts first."],
    ["Front share of load transfer", fmt(100 * t.lltd, 1), "%", "Lateral load transfer distribution (LLTD). A common starting point is the static front weight share plus about 5 points, then tuned on track."],
    ["Front share of roll stiffness", fmt(100 * d.rsd, 1), "%", "How much of the springs' and anti-roll bars' resistance to body roll is at the front."],
  ].map(kpiTile).join("");
  $("stNote").textContent = `Assumptions: the table angle where the first uphill wheel reaches zero load, from the same load-transfer model as the lap solver (roll centres, spring and anti-roll bar roll stiffness, tyre stiffness), with the body rolling downhill (including the extra push from its own weight as it leans) and the springs extending as the load into the table falls. Not included: droop travel limits or spring preload (a wheel that runs out of droop travel lifts earlier), chassis twist, jacking forces, tyre sideways deflection, fluids moving. The anti-roll bars stay as set in the side panel. Car figures are the active setup's; the tilt test is done with the tallest driver aboard, so check the driver mass. Treat the margin as a design target, not a promise; leave a few degrees spare. The target line's starting value (static front weight + 5 points) is a common rule of thumb, not a rule.`;
}
function wireStiff() {
  const card = $("stiffCard"), cv = $("stMap"), tip = $("stTip");
  card.addEventListener("input", (e) => { if (e.target.id === "stT") { stS.target = +e.target.value; drawStiff(); } if (e.target.id === "stMax") { stS.max = +e.target.value; drawStiff(); } });
  const at = (e) => {
    const m = cv._map; if (!m) return null; const rc = cv.getBoundingClientRect(), x = e.clientX - rc.left, y = e.clientY - rc.top;
    if (x < m.L || x > m.L + m.pw || y < m.T || y > m.T + m.ph) return null;
    const i = Math.round(((m.T + m.ph - y) / m.ph) * (m.g.n - 1)), j = Math.round(((x - m.L) / m.pw) * (m.g.n - 1));
    return { cell: m.g.cells[i][j], x, y };
  };
  cv.addEventListener("mousemove", (e) => {
    const a = at(e); stS.hover = a ? a.cell : null; drawStiff();
    if (!a) { tip.hidden = true; return; } const c = a.cell;
    tip.hidden = false; tip.style.left = `${a.x + 14}px`; tip.style.top = `${a.y + 10}px`;
    tip.innerHTML = `<b>Front ${fmt(c.rf, 0)} N/mm, rear ${fmt(c.rr, 0)} N/mm</b><br><span>Tilt margin</span> ${signed(c.margin, 1)}° (${c.margin >= 0 ? "pass" : "fail"}, ${c.first} lifts first)<br><span>Front share of load transfer</span> ${fmt(c.lltd, 1)} %<br><span>Click to use these springs</span>`;
  });
  cv.addEventListener("mouseleave", () => { tip.hidden = true; stS.hover = null; drawStiff(); });
  cv.addEventListener("click", (e) => {
    const a = at(e); if (!a) return;
    for (const [k, v] of [["wheel_rate_f", a.cell.rf], ["wheel_rate_r", a.cell.rr]]) { const el = $(`in_${k}`); el.value = Math.round(v); el.dispatchEvent(new Event("input", { bubbles: true })); }
    setTimeout(drawStiff);
  });
}
function loadColour(f, lo, hi) { return ramp(SEQ, Math.min(1, Math.max(0, (f - lo) / (hi - lo || 1)))); }
function drawTopView(cv, car, d, fz) {
  const { ctx, w, h } = setupCanvas(cv);
  const span = car.wheelbase + 0.9, wid = Math.max(car.track_f, car.track_r) + 0.9, s = Math.min((w - 40) / span, (h - 40) / wid);
  const X = (x) => w / 2 + (x - car.wheelbase / 2) * s, Y = (y) => h / 2 - y * s;       // x from the rear axle forward, y to the left
  const tyres = [[car.wheelbase, car.track_f / 2, "FL"], [car.wheelbase, -car.track_f / 2, "FR"], [0, car.track_r / 2, "RL"], [0, -car.track_r / 2, "RR"]];
  const max = Math.max(...fz, 1), stat = d.m * G / 4;
  ctx.strokeStyle = COL.ink3; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(X(0), Y(car.track_r / 2)); ctx.lineTo(X(0), Y(-car.track_r / 2)); ctx.moveTo(X(car.wheelbase), Y(car.track_f / 2)); ctx.lineTo(X(car.wheelbase), Y(-car.track_f / 2));
  ctx.moveTo(X(0), Y(0)); ctx.lineTo(X(car.wheelbase), Y(0)); ctx.stroke();
  ctx.font = "600 12px Inter, system-ui, sans-serif"; ctx.textAlign = "center";
  tyres.forEach(([x, y, n], k) => {
    const tw = 0.42 * s, th = 0.2 * s, f = fz[k];
    ctx.fillStyle = loadColour(f, 0, Math.max(max, 2 * stat)); ctx.fillRect(X(x) - tw / 2, Y(y) - th / 2, tw, th);
    ctx.strokeStyle = COL.line; ctx.strokeRect(X(x) - tw / 2, Y(y) - th / 2, tw, th);
    const ty = y > 0 ? Y(y) - th / 2 - 22 : Y(y) + th / 2 + 14;
    ctx.fillStyle = COL.ink; ctx.textBaseline = "middle"; ctx.fillText(`${n}  ${fmt(f / G, 1)} kg`, X(x), ty);
    ctx.fillStyle = COL.ink3; ctx.font = "11px Inter, system-ui, sans-serif"; ctx.fillText(`${fmt(f, 0)} N`, X(x), ty + 14); ctx.font = "600 12px Inter, system-ui, sans-serif";
  });
  // centre of gravity and the direction the car is being pushed
  const cx = X(car.wheelbase - d.cogX), cy = Y(0);
  ctx.beginPath(); ctx.arc(cx, cy, 6, 0, 7); ctx.fillStyle = "#e8704a"; ctx.fill();
  const ax = manv.ax, ay = manv.ay, L = Math.hypot(ax, ay);
  if (L > 0.02) {
    const k = 0.25 * s; const ex = cx + ax * k, ey = cy - ay * k;
    ctx.strokeStyle = "#e8704a"; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(ex, ey); ctx.stroke();
    const an = Math.atan2(ey - cy, ex - cx); ctx.beginPath(); ctx.moveTo(ex, ey); ctx.lineTo(ex - 9 * Math.cos(an - 0.4), ey - 9 * Math.sin(an - 0.4)); ctx.lineTo(ex - 9 * Math.cos(an + 0.4), ey - 9 * Math.sin(an + 0.4)); ctx.fill();
    ctx.fillStyle = COL.ink2; ctx.font = "11px Inter, system-ui, sans-serif"; ctx.fillText(`${fmt(L, 2)} g`, ex + 18 * Math.cos(an), ey + 14 * Math.sin(an) + 4);
  }
  ctx.fillStyle = COL.ink3; ctx.font = "11px Inter, system-ui, sans-serif";
  ctx.fillText(`wheelbase ${fmt(car.wheelbase * 1000, 0)} mm`, X(car.wheelbase / 2), Y(0) + 16);
  ctx.textAlign = "left"; ctx.fillText(`front track ${fmt(car.track_f * 1000, 0)} mm`, X(car.wheelbase) + 0.25 * s, Y(0) - 4);
  ctx.textAlign = "right"; ctx.fillText(`rear track ${fmt(car.track_r * 1000, 0)} mm`, X(0) - 0.25 * s, Y(0) - 4);
  ctx.textAlign = "left"; ctx.fillText(`total ${fmt(fz.reduce((a, b) => a + b, 0) / G, 1)} kg-force · front ${fmt((100 * (fz[0] + fz[1])) / fz.reduce((a, b) => a + b, 0), 1)}% · CoG ${fmt(d.cogX * 1000, 0)} mm behind front axle`, 10, h - 10);
}
function drawSideView(cv, car, d, fz) {
  const { ctx, w, h } = setupCanvas(cv);
  const r = car.tyre_radius, s = Math.min((w - 60) / (car.wheelbase + 2 * r + 0.4), (h - 70) / 0.9);
  const g = h - 40, X = (x) => w / 2 + (x - car.wheelbase / 2) * s, Y = (z) => g - z * s;
  ctx.strokeStyle = COL.ink3; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(10, g); ctx.lineTo(w - 10, g); ctx.stroke();
  for (const [x, f, n] of [[0, fz[2] + fz[3], "rear"], [car.wheelbase, fz[0] + fz[1], "front"]]) {
    ctx.beginPath(); ctx.arc(X(x), Y(r), r * s, 0, 7); ctx.fillStyle = "#2a2c2a"; ctx.fill(); ctx.strokeStyle = COL.line; ctx.stroke();
    ctx.fillStyle = COL.ink2; ctx.font = "12px Inter, system-ui, sans-serif"; ctx.textAlign = "center"; ctx.fillText(`${n} axle ${fmt(f / G, 1)} kg`, X(x), g + 18);
  }
  const cx = X(car.wheelbase - d.cogX), cz = Y(d.h);
  ctx.setLineDash([4, 4]); ctx.strokeStyle = "#e8704a"; ctx.beginPath(); ctx.moveTo(cx, cz); ctx.lineTo(cx, g); ctx.stroke(); ctx.setLineDash([]);
  ctx.beginPath(); ctx.arc(cx, cz, 7, 0, 7); ctx.fillStyle = "#e8704a"; ctx.fill();
  ctx.fillStyle = COL.ink; ctx.textAlign = "left"; ctx.fillText(`CoG ${fmt(d.h * 1000, 0)} mm high`, cx + 12, cz - 4);
  // downforce on each axle at this speed, drawn as arrows pushing down
  const v = manv.v / 3.6, down = d.qcl * v * v, scale = (0.35 * s) / Math.max(1, d.m * G * 0.5);
  for (const [x, f] of [[car.wheelbase + 0.05, down * d.ab], [-0.05, down * (1 - d.ab)]]) {
    if (f < 1) continue;
    const top = Y(2 * r + 0.1) - f * scale, bot = Y(2 * r + 0.1);
    ctx.strokeStyle = COL.A; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(X(x), top); ctx.lineTo(X(x), bot); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(X(x), bot + 2); ctx.lineTo(X(x) - 6, bot - 8); ctx.lineTo(X(x) + 6, bot - 8); ctx.fillStyle = COL.A; ctx.fill();
    ctx.fillStyle = COL.ink2; ctx.textAlign = "center"; ctx.fillText(`${fmt(f, 0)} N`, X(x), top - 8);
  }
  ctx.fillStyle = COL.ink3; ctx.textAlign = "left"; ctx.font = "11px Inter, system-ui, sans-serif";
  ctx.fillText(`Blue arrows: downforce at ${manv.v} km/h (${fmt(down, 0)} N in total). Body pitch is not drawn.`, 10, 16);
}

// ---------- Suspension forces view (see suspension.js) ----------
// A 3D view of the four corners with sliders for wheel travel, steering and roll,
// the geometry figures of the chosen corner, and the force in every link at any
// point on the simulated lap (or for a load typed in), plus the worst case of each
// link over the whole lap.
const CORNER_NAMES = ["FL", "FR", "RL", "RR"];
const su = { corner: 0, bump: [0, 0, 0, 0], rack: 0, roll: 0, at: null, src: "lap", custom: [0, 1500, 1000], yaw: -0.9, pitch: 0.42, zoom: 1, key: "", geo: null, lapF: null };
// Hardpoint layout: generic (follows the setup), the TBRe26 car, or the user's edited copy (kept in this browser).
const HP_KEY = "fslap.hardpoints.v1";
su.layout = "generic"; su.mine = null;
try { const h = JSON.parse(localStorage.getItem(HP_KEY)); if (h && h.front && h.rear) { su.mine = h; su.layout = "custom"; } } catch { /* none saved */ }
function suLayout(car) { return su.layout === "tbre26" ? tbre26Layout() : su.layout === "custom" && su.mine ? su.mine : genericLayout(car); }
function suGeometry(car) {
  const lay = suLayout(car), key = JSON.stringify(lay);
  if (su.key !== key) { su.key = key; su.geo = { front: corner("front", car, lay), rear: corner("rear", car, lay) }; su.lapF = null; }
  return su.geo;
}
function drawHardpoints(car) {
  const lay = suLayout(car), axle = su.corner < 2 ? "front" : "rear", L = lay[axle];
  $("hpLayout").value = su.layout; $("hpAxle").textContent = axle; $("hpReset").hidden = su.layout !== "custom";
  const base = su.mine && su.mine.from ? (su.mine.from === "tbre26" ? tbre26Layout() : genericLayout(car))[axle] : null;
  const cell = (k, i) => { const v = L.pts[k][i], moved = base && Math.abs(base.pts[k][i] - v) > 1e-6;
    return `<td><input type="number" step="1" data-hp="${k}" data-i="${i}" value="${+v.toFixed(1)}" class="${moved ? "changed" : ""}"${moved ? ` title="was ${+base.pts[k][i].toFixed(1)}"` : ""}></td>`; };
  const html = `<table class="otable hp-table"><tr><th>Point</th><th>x, mm (forward)</th><th>y, mm (left)</th><th>z, mm (up)</th></tr>` +
    POINTS.map(([k, label]) => `<tr><td>${label}</td>${[0, 1, 2].map((i) => cell(k, i)).join("")}</tr>`).join("") +
    `<tr class="hp-fixed"><td>Wheel: half track / tyre radius / static camber</td><td colspan="3">${fmt(L.halfT, 0)} mm / ${fmt(L.R, 1)} mm / ${fmt(L.camber, 2)}°${su.layout === "generic" ? " (from the setup)" : ""}</td></tr></table>`;
  if (!$("hpTable").contains(document.activeElement)) $("hpTable").innerHTML = html;
}
function wireHardpoints() {
  const save = () => { try { localStorage.setItem(HP_KEY, JSON.stringify(su.mine)); } catch { /* storage full */ } };
  $("hpLayout").addEventListener("change", (e) => {
    const v = e.target.value, car = state.setups.A.car;
    if (v === "custom" && !su.mine) { su.mine = { ...JSON.parse(JSON.stringify(suLayout(car))), name: "custom", from: su.layout }; save(); }
    su.layout = v; drawSusp();
  });
  $("hpTable").addEventListener("change", (e) => {
    const t = e.target; if (!t.dataset.hp) return; const v = parseFloat(t.value); if (isNaN(v)) return;
    const car = state.setups.A.car, axle = su.corner < 2 ? "front" : "rear";
    if (su.layout !== "custom") su.mine = { ...JSON.parse(JSON.stringify(suLayout(car))), name: "custom", from: su.layout };
    su.layout = "custom"; su.mine[axle].pts[t.dataset.hp][+t.dataset.i] = v; save(); t.blur(); drawSusp();
  });
  $("hpReset").addEventListener("click", () => { const from = (su.mine && su.mine.from) || "generic"; su.mine = null; try { localStorage.removeItem(HP_KEY); } catch { /* ignore */ } su.layout = from; drawSusp(); });
  $("hpCsv").addEventListener("click", () => {
    const lay = suLayout(state.setups.A.car), rows = [["axle", "point", "x_mm_forward", "y_mm_left", "z_mm_up"]];
    for (const axle of ["front", "rear"]) for (const [k, label] of POINTS) rows.push([axle, label, ...lay[axle].pts[k].map((x) => +x.toFixed(3))]);
    const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([rows.map((r) => r.join(",")).join("\n")], { type: "text/csv" })); a.download = `hardpoints-${su.layout}.csv`; a.click();
  });
}
// Tyre force on each corner at lap point i: [Fx, Fy, Fz] in car axes (N), FL FR RL RR.
// Lateral force: axle share by static weight split, shared between the two tyres by load.
// Drive or brake force: total from the car's acceleration plus drag and rolling resistance;
// braking split by brake bias, drive to the driven axle(s) by load; within an axle by load.
function tyreForces(res, setup, i) {
  const c = res.ch, car = setup.car, m = car.mass_car + car.mass_driver, wf = car.weight_front / 100, d = derive(car, setup.cond);
  const fz = [c.fz_fl[i], c.fz_fr[i], c.fz_rl[i], c.fz_rr[i]], v = c.v[i];
  const fy = m * c.ay[i] * G, fx = m * c.ax[i] * G + d.qcd * v * v + d.rr;
  const axle = (k) => (k < 2 ? [fz[0], fz[1]] : [fz[2], fz[3]]), share = (k) => { const a = axle(k); return fz[k] / Math.max(1, a[0] + a[1]); };
  let xf, xr;
  if (fx < 0) { xf = fx * car.brake_bias / 100; xr = fx - xf; }
  else { const F = fz[0] + fz[1], R = fz[2] + fz[3]; if (car.drive === "AWD") { xf = fx * F / (F + R); xr = fx - xf; } else if (car.drive === "FWD") { xf = fx; xr = 0; } else { xf = 0; xr = fx; } }
  return [0, 1, 2, 3].map((k) => [(k < 2 ? xf : xr) * share(k), (k < 2 ? fy * wf : fy * (1 - wf)) * share(k), fz[k]]);
}
// A right-hand corner is the left one mirrored: y and the sideways force change sign.
const mirrorF = (F, k) => (k % 2 ? [F[0], -F[1], F[2]] : F);
function suPose(k, car) {
  const g = suGeometry(car), c = k < 2 ? g.front : g.rear, half = c.halfT;
  const rollBump = half * Math.tan((su.roll * Math.PI) / 180) * (k % 2 ? 1 : -1);          // body rolls right: right side compresses
  c.pose = { rv: [0, 0, 0], t: [0, 0, 0] };
  const p = pose(c, su.bump[k] + rollBump, k < 2 ? (k % 2 ? -su.rack : su.rack) : 0), a = angles(c, p);
  a.camberGround = a.camber + (k % 2 ? su.roll : -su.roll);
  return { c, p, a };
}
function suLapForces(res, setup) {
  if (su.lapF && su.lapF.res === res) return su.lapF;
  const car = setup.car, g = suGeometry(car), n = res.ch.v.length, out = [[], [], [], []];
  const stat = [0, 1, 2, 3].map((k) => { const c = k < 2 ? g.front : g.rear; c.pose = { rv: [0, 0, 0], t: [0, 0, 0] }; const p = pose(c, 0); return { c, p, cp: angles(c, p).cp }; });
  for (let i = 0; i < n; i++) { const F = tyreForces(res, setup, i); for (let k = 0; k < 4; k++) out[k].push(linkForces(stat[k].c, stat[k].p, mirrorF(F[k], k), stat[k].cp)); }
  su.lapF = { res, f: out };
  return su.lapF;
}
function suForceNow(k, car, P) {
  const res = state.results.A, setup = state.setups.A;
  const F = su.src === "lap" && res ? mirrorF(tyreForces(res, setup, su.at)[k], k) : mirrorF(su.custom, k);
  return { F, f: linkForces(P.c, P.p, F, P.a.cp) };
}
function drawSusp() {
  if (!state.schema || view !== "susp") return;
  const setup = state.setups.A, car = setup.car, res = state.results.A, C = LCOL();
  $("suWhich").textContent = "Setup A";
  if (!$("suBump0")) {
    $("suCtl").innerHTML = `<h3>Wheel travel, mm (+ = bump)</h3>` + CORNER_NAMES.map((n, k) => `<label>${n} <b id="suBumpT${k}"></b><input type="range" id="suBump${k}" min="-30" max="30" step="1" value="0"></label>`).join("") +
      `<h3>Steering and roll</h3><label>Rack travel, mm (+ = to the left) <b id="suRackT"></b><input type="range" id="suRack" min="-25" max="25" step="0.5" value="0"></label>
       <label>Body roll, deg (+ = rolls to the right) <b id="suRollT"></b><input type="range" id="suRoll" min="-3" max="3" step="0.1" value="0"></label>
       <button class="ghost" id="suReset">Back to static</button>`;
  }
  CORNER_NAMES.forEach((_, k) => { $("suBump" + k).value = su.bump[k]; $("suBumpT" + k).textContent = signed(su.bump[k], 0); });
  $("suRack").value = su.rack; $("suRackT").textContent = signed(su.rack, 1); $("suRoll").value = su.roll; $("suRollT").textContent = signed(su.roll, 1);
  document.querySelectorAll("#suCorner [data-c]").forEach((b) => b.classList.toggle("on", +b.dataset.c === su.corner));
  // load source
  const n = res ? res.ch.v.length : 0;
  if (su.at == null || su.at >= n) su.at = res ? res.corners.length ? res.corners[0].apex_i ?? Math.round((res.corners[0].start_i + res.corners[0].end_i) / 2) : 0 : 0;
  const poses = [0, 1, 2, 3].map((k) => suPose(k, car));
  const now = poses.map((P, k) => suForceNow(k, car, P));
  const k = su.corner, P = poses[k], A = P.a, N = now[k], names = k < 2 ? LINKS : LINKS_REAR;
  if (!$("suSrc")) $("suLoad").innerHTML = `<label>Tyre forces from <select id="suSrc"><option value="lap">a point on the lap (Setup A)</option><option value="custom">typed in (active corner)</option></select></label>
    <span id="suLapCtl"><input type="range" id="suAt" min="0" step="1"> <b id="suAtT"></b></span>
    <span id="suCustCtl"><label>Fx <input type="number" id="suFx" step="50"> N</label><label>Fy <input type="number" id="suFy" step="50"> N</label><label>Fz <input type="number" id="suFz" step="50"> N</label></span>`;
  $("suSrc").value = su.src; $("suLapCtl").hidden = su.src !== "lap"; $("suCustCtl").hidden = su.src === "lap";
  if (res) { $("suAt").max = n - 1; $("suAt").value = su.at; const c = res.ch;
    $("suAtT").textContent = `${fmt(su.at * res.ds, 0)} m on ${state.tracks[res.track_id] ? state.tracks[res.track_id].name : res.track_id}: ${fmt(kmh(c.v[su.at]), 0)} km/h, ${signed(c.ay[su.at], 2)} g cornering, ${signed(c.ax[su.at], 2)} g along`; }
  ["suFx", "suFy", "suFz"].forEach((id, j) => { if (document.activeElement !== $(id)) $(id).value = Math.round(su.custom[j]); });
  // side panel: geometry and link forces of the active corner
  const row = (l, v) => `<tr><td>${l}</td><td>${v}</td></tr>`;
  const mr = motionRatio(P.c, k < 2 ? (k % 2 ? -su.rack : su.rack) : 0);
  $("suSide").innerHTML = `<h3>Geometry: ${CORNER_NAMES[k]}</h3><table>` +
    row("Camber to the road, deg", fmt(A.camberGround, 2)) + row("Toe, deg (+ = toe in)", fmt(A.toe, 2)) + row("Kingpin inclination, deg", fmt(A.kpi, 1)) + row("Caster, deg", fmt(A.caster, 1)) +
    row("Scrub radius, mm", fmt(A.scrub, 0)) + row("Mechanical trail, mm", fmt(A.trail, 0)) + row("Roll centre height, mm", A.rc == null ? "–" : fmt(A.rc, 0)) + row("Half track, mm", fmt(A.halfTrack, 0)) + row("Pushrod motion ratio", fmt(mr, 2)) + `</table>` +
    `<h3>Link forces: ${CORNER_NAMES[k]}, N</h3><table>` + names.map((nm, j) => `<tr><td>${nm}</td><td class="${N.f && N.f[j] >= 0 ? "t" : "c"}">${N.f ? signed(N.f[j], 0) : "–"}</td></tr>`).join("") +
    row("Tyre force Fx / Fy / Fz", N.F.map((x) => fmt(x, 0)).join(" / ")) + `</table>`;
  drawSu3d(poses, now, car);
  drawHardpoints(car);
  // kinematic curves of the active corner against wheel travel (body-relative camber; rack as set)
  const rk = k < 2 ? (k % 2 ? -su.rack : su.rack) : 0, kin = { cam: [], toe: [], rc: [], mr: [] };
  P.c.pose = { rv: [0, 0, 0], t: [0, 0, 0] };
  for (let b = -30; b <= 30; b += 2) { const q = pose(P.c, b, rk), a = angles(P.c, q); kin.cam.push(a.camber); kin.toe.push(a.toe); kin.rc.push(a.rc ?? NaN); }
  for (let b = -30; b <= 30; b += 2) { const keep = P.c.pose, L = (x) => { const q = pose(P.c, x, rk); return Math.hypot(q.pro[0] - P.c.ch.pri[0], q.pro[1] - P.c.ch.pri[1], q.pro[2] - P.c.ch.pri[2]); }; kin.mr.push(2 / Math.abs(L(b + 1) - L(b - 1))); P.c.pose = keep; }
  const kh = $("suKin"), kx = { n: 31, dx: 2, xfmt: (t) => String(t - 30) };
  [["kc", `Camber against wheel travel, deg (x: mm, + = bump)`, kin.cam, C.a], ["kt", "Toe against wheel travel, deg (bump steer)", kin.toe, C.b], ["kr", "Roll centre height against wheel travel, mm", kin.rc, C.c], ["km", "Pushrod motion ratio against wheel travel", kin.mr, C.d]].forEach(([id, t, data, col]) => {
    const el = chartBlock(kh, id, `${CORNER_NAMES[k]}: ${t}`); drawLineChart(el.querySelector("canvas"), { ...kx, series: [{ data, colour: col }], xlabels: true, cursor: Math.round((su.bump[k] + 30) / 2) });
  });
  // along the lap, active corner
  const host = $("suCharts");
  if (res && su.src === "lap") {
    const L = suLapForces(res, setup).f[k], cols = [C.a, C.f, C.b, C.d, C.c, C.e];
    const el = chartBlock(host, "lf", `Link forces at ${CORNER_NAMES[k]} along the lap, N (+ = tension)`), cv = el.querySelector("canvas");
    const o = { keys: names, series: names.map((_, j) => ({ data: L.map((r) => (r ? r[j] : NaN)), colour: cols[j] })) };
    chartKeys(el, o);
    drawLineChart(cv, { n, series: o.series, zero: true, xlabels: true, dx: res.ds, cursor: su.at, bands: res.corners.map((c) => ({ a: c.start_i, b: c.end_i })) });
    el.querySelector("em").textContent = `${fmt(su.at * res.ds, 0)} m`;
    if (!cv._wired) { cv._wired = true; const pick = (e) => { const j = cv._idx(e.clientX); if (j >= 0 && j < state.results.A.ch.v.length) { su.at = j; drawSusp(); } }; cv.addEventListener("click", pick); cv.addEventListener("mousemove", (e) => { if (e.buttons) pick(e); }); }
    // worst case for every link on every corner
    const all = suLapForces(res, setup).f, ds = res.ds;
    const worst = (arr, j, sgn) => { let b = 0, at = 0; arr.forEach((r, i) => { if (r && sgn * r[j] > sgn * b) { b = r[j]; at = i; } }); return [b, at]; };
    $("suWorst").innerHTML = `<h3 class="lsub">Worst case over the lap, every corner (kN, at distance m). Click a cell to go there.</h3><table class="otable su-worst"><tr><th>Link</th>${CORNER_NAMES.map((c) => `<th>${c} most tension</th><th>${c} most compression</th>`).join("")}</tr>` +
      LINKS.map((nm, j) => `<tr><td>${j === 5 ? "Tie rod / toe link" : nm}</td>${all.map((arr) => [1, -1].map((sg) => { const [v, at] = worst(arr, j, sg); return Math.abs(v) < 1 ? `<td class="none">never</td>` : `<td data-at="${at}" class="${sg > 0 ? "t" : "c"}" style="cursor:pointer">${fmt(v / 1000, 2)} <small>@ ${fmt(at * ds, 0)}</small></td>`; }).join("")).join("")}</tr>`).join("") + `</table>`;
  } else { host.innerHTML = ""; $("suWorst").innerHTML = su.src === "lap" ? `<p class="hint">Waiting for the lap to be simulated.</p>` : ""; }
  $("suNote").textContent = (su.layout === "tbre26" ? "Layout: TBRe26 hardpoints from TBReSim (private team data; keep out of anything public). Its own half track, tyre radius and −0.5° static camber are used here, not the setup's. The real front pushrod sits on the lower wishbone and the rear on the upper wishbone; here both act on the upright at the same point, which slightly changes motion ratios and link forces. " : su.layout === "custom" ? "Layout: your edited points. " : "") + "Assumptions: unless TBRe26 is chosen, generic Formula Student hardpoints (not any team's car) scaled to the track width and tyre radius set on the page with static camber from Setup A; six two-force links with the pushrod acting on the upright near the lower ball joint (the rocker, spring and anti-roll bar beyond the pushrod are not modelled); no tyre aligning moment or rolling resistance moment. Along the lap, forces use the static geometry (wheel travel during the lap is not applied), the axle's sideways force split by the static weight distribution (torque vectoring ignored) and each axle's force shared between its tyres by load. Motion ratio here is wheel travel per unit of pushrod length change.";
}
function drawSu3d(poses, now, car) {
  const cv = $("su3d"), { ctx, w, h } = setupCanvas(cv), cy = Math.cos(su.yaw), sy = Math.sin(su.yaw), cp = Math.cos(su.pitch), sp = Math.sin(su.pitch);
  const L = car.wheelbase * 1000, s = (Math.min(w, h) / 2300) * su.zoom;
  // car axes: x forward (rear axle at -L), y left, z up; centred between the axles
  const P = ([x, y, z]) => { x += L / 2; const X = x * cy - y * sy, Y = x * sy + y * cy; return [w / 2 + X * s, h * 0.6 - (z * cp - Y * sp) * s, Y * cp + z * sp]; };
  const M = (q, k) => [q[0] - (k >= 2 ? L : 0), k % 2 ? -q[1] : q[1], q[2]];
  // ground grid
  ctx.strokeStyle = "#232523"; ctx.lineWidth = 1;
  for (let g = -1500; g <= 1500; g += 250) { let a = P([g - L / 2, -900, 0]), b = P([g - L / 2, 900, 0]); ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  for (let g = -900; g <= 900; g += 225) { let a = P([-1500 - L / 2, g, 0]), b = P([1500 - L / 2, g, 0]); ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  const segs = [], fmax = Math.max(500, ...now.flatMap((q) => (q.f || []).map(Math.abs)));
  poses.forEach(({ c, p }, k) => {
    // wheel: a circle in the wheel plane
    const a = p.axis, e1 = unit3(cross3(a, [0, 0, 1])), e2 = cross3(e1, a), pts = [];
    for (let i = 0; i <= 28; i++) { const t = (i / 28) * 2 * Math.PI; pts.push(M([p.wc[0] + c.R * (Math.cos(t) * e1[0] + Math.sin(t) * e2[0]), p.wc[1] + c.R * (Math.cos(t) * e1[1] + Math.sin(t) * e2[1]), p.wc[2] + c.R * (Math.cos(t) * e1[2] + Math.sin(t) * e2[2])], k)); }
    segs.push({ type: "wheel", pts: pts.map(P), on: k === su.corner, z: P(M(p.wc, k))[2] });
    links(c, p).forEach(([o, i], j) => { const f = now[k].f ? now[k].f[j] : 0; const A = P(M(o, k)), B = P(M(i, k)); segs.push({ type: "link", A, B, f, z: (A[2] + B[2]) / 2, on: k === su.corner }); });
    // upright: ball joints and tie rod end joined
    segs.push({ type: "up", pts: [p.ubj, p.lbj, p.tro, p.ubj].map((q) => P(M(q, k))), z: P(M(p.wc, k))[2] });
    // tyre force arrow at the contact patch
    const F = now[k].F, cp0 = angles(c, p).cp, Fm = k % 2 ? [F[0], -F[1], F[2]] : F, sc = 0.09;
    segs.push({ type: "force", A: P(M(cp0, k)), B: P(add3(M(cp0, k), [Fm[0] * sc, (k % 2 ? -1 : 1) * Fm[1] * sc, Fm[2] * sc])), z: 1e9 });
  });
  segs.sort((a, b) => b.z - a.z);
  for (const g of segs) {
    if (g.type === "wheel") { ctx.beginPath(); g.pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.fillStyle = g.on ? "rgba(57,135,229,0.10)" : "rgba(236,238,233,0.04)"; ctx.fill(); ctx.strokeStyle = g.on ? "#5b9be8" : "#555955"; ctx.lineWidth = g.on ? 2 : 1.4; ctx.stroke(); }
    else if (g.type === "link") { ctx.strokeStyle = Math.abs(g.f) < 1 ? "#777" : g.f > 0 ? "#3987E5" : "#e8704a"; ctx.globalAlpha = g.on ? 1 : 0.55; ctx.lineWidth = 1.5 + (5 * Math.abs(g.f)) / fmax; ctx.beginPath(); ctx.moveTo(g.A[0], g.A[1]); ctx.lineTo(g.B[0], g.B[1]); ctx.stroke(); ctx.globalAlpha = 1; for (const q of [g.A, g.B]) { ctx.beginPath(); ctx.arc(q[0], q[1], 2.6, 0, 7); ctx.fillStyle = "#c9ccc5"; ctx.fill(); } }
    else if (g.type === "up") { ctx.beginPath(); g.pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.strokeStyle = "#b4b8b0"; ctx.lineWidth = 2.5; ctx.stroke(); }
    else if (g.type === "force") { ctx.strokeStyle = "#e2c044"; ctx.fillStyle = "#e2c044"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(g.A[0], g.A[1]); ctx.lineTo(g.B[0], g.B[1]); ctx.stroke(); ctx.beginPath(); ctx.arc(g.B[0], g.B[1], 3, 0, 7); ctx.fill(); }
  }
  // axes key
  const o = [52, h - 40], ax = [[[160, 0, 0], "x forward"], [[0, 160, 0], "y left"], [[0, 0, 160], "z up"]];
  ctx.font = "11px Inter, system-ui, sans-serif"; ctx.fillStyle = COL.ink3;
  for (const [v, t] of ax) { const a = P([v[0] - L / 2, v[1], v[2]]), b = P([-L / 2, 0, 0]); ctx.strokeStyle = COL.ink3; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(o[0] + (a[0] - b[0]) / su.zoom, o[1] + (a[1] - b[1]) / su.zoom); ctx.stroke(); ctx.fillText(t, o[0] + (a[0] - b[0]) / su.zoom + 3, o[1] + (a[1] - b[1]) / su.zoom); }
  $("suHud").textContent = "Yellow arrows: force from the road on each tyre (0.09 mm per N)";
}
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit3 = (a) => { const l = Math.hypot(...a) || 1; return a.map((x) => x / l); };
const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
function wireSusp() {
  const card = $("suspCard");
  card.addEventListener("input", (e) => {
    const id = e.target.id, v = +e.target.value;
    if (id.startsWith("suBump")) su.bump[+id.slice(6)] = v; else if (id === "suRack") su.rack = v; else if (id === "suRoll") su.roll = v;
    else if (id === "suAt") su.at = v; else if (id === "suFx" || id === "suFy" || id === "suFz") { if (isNaN(v)) return; su.custom[{ suFx: 0, suFy: 1, suFz: 2 }[id]] = v; }
    else return;
    drawSusp();
  });
  card.addEventListener("change", (e) => { if (e.target.id === "suSrc") { su.src = e.target.value; drawSusp(); } });
  card.addEventListener("click", (e) => {
    const b = e.target.closest("[data-c]"); if (b && b.closest("#suCorner")) { su.corner = +b.dataset.c; drawSusp(); return; }
    if (e.target.id === "suReset") { su.bump = [0, 0, 0, 0]; su.rack = 0; su.roll = 0; drawSusp(); return; }
    const td = e.target.closest("td[data-at]"); if (td) { su.at = +td.dataset.at; su.src = "lap"; const tbl = td.closest("table"), col = [...td.parentElement.children].indexOf(td); su.corner = Math.floor((col - 1) / 2); drawSusp(); void tbl; }
  });
  const cv = $("su3d"); let drag = null;
  cv.addEventListener("mousedown", (e) => { drag = [e.clientX, e.clientY, su.yaw, su.pitch]; cv.style.cursor = "grabbing"; });
  window.addEventListener("mouseup", () => { drag = null; cv.style.cursor = "grab"; });
  window.addEventListener("mousemove", (e) => { if (!drag) return; su.yaw = drag[2] + (e.clientX - drag[0]) * 0.008; su.pitch = Math.max(-0.1, Math.min(1.45, drag[3] + (e.clientY - drag[1]) * 0.006)); drawSu3d([0, 1, 2, 3].map((k) => suPose(k, state.setups.A.car)), [0, 1, 2, 3].map((k) => suForceNow(k, state.setups.A.car, suPose(k, state.setups.A.car))), state.setups.A.car); });
  cv.addEventListener("wheel", (e) => { e.preventDefault(); su.zoom = Math.max(0.5, Math.min(3, su.zoom * (e.deltaY < 0 ? 1.1 : 0.9))); drawSusp(); }, { passive: false });
}

// ---------- Results Viewer ----------
// Any stored run, from any simulator, read only through the common run file:
// pick a run (and optionally a second to compare), pick channels or a quick set,
// and they are stacked one plot per unit on a shared distance or time axis.
const vw = { run: "now-A", cmp: "", x: "dist", chans: new Set(["vCar", "gLat", "gLong"]), group: "All", cursor: null };
const rfCache = new WeakMap(), blFull = {};
function pyRunFile(res, key) {
  if (!rfCache.has(res)) rfCache.set(res, toRunFile(res, { backend: "python (in-page engine)", car: state.setups[key].car, cond: state.setups[key].cond }));
  return rfCache.get(res);
}
function viewerRuns() {
  const out = [], tn = (id) => (state.tracks[id] ? state.tracks[id].name : id);
  for (const k of ["A", "B"]) { const r = state.results[k]; if (r && (k === "A" || state.compare)) out.push({ id: `now-${k}`, label: `Setup ${k} · ${tn(r.track_id)} · ${fmtTime(r.lap_time)} s (on screen now)`, rf: pyRunFile(r, k) }); }
  for (const ev of EVENTS) { const r = blFull[ev.id]; if (r) out.push({ id: `bl-${ev.id}`, label: `Baseline · ${ev.name} · Setup A · ${fmtTime(r.lap_time)} s`, rf: pyRunFile(r, "A") }); }
  for (const r of local.runs) out.push({ id: `lib-${r.id}`, label: `Team sims · ${runLabel(r)} · ${new Date(r.created).toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit", hourCycle: "h23" })}`, rf: r.rf });
  return out;
}
const fileUnit = (rf, name) => { const c = (rf.header.channels || []).find((q) => q.name === name); return c && c.unit; };
function drawViewer() {
  if (!state.schema || view !== "viewer") return;
  const runs = viewerRuns(), C = LCOL();
  if (!runs.some((r) => r.id === vw.run)) vw.run = runs[0] ? runs[0].id : "";
  if (vw.cmp && (!runs.some((r) => r.id === vw.cmp) || vw.cmp === vw.run)) vw.cmp = "";
  const main = runs.find((r) => r.id === vw.run), cmp = runs.find((r) => r.id === vw.cmp);
  const opt = (r, sel) => `<option value="${r.id}"${r.id === sel ? " selected" : ""}>${esc(r.label)}</option>`;
  $("vwRun").innerHTML = runs.map((r) => opt(r, vw.run)).join("") || `<option>No runs yet</option>`;
  $("vwCmp").innerHTML = `<option value="">None</option>` + runs.filter((r) => r.id !== vw.run).map((r) => opt(r, vw.cmp)).join("");
  document.querySelectorAll("#vwX [data-x]").forEach((b) => b.classList.toggle("on", b.dataset.x === vw.x));
  if (!main) { $("vwPlots").innerHTML = `<p class="hint">No runs yet: wait for the lap to finish, or run the baseline or a team sim.</p>`; return; }
  const rf = main.rf, have = Object.keys(rf.channels).filter((k) => !["sLap"].includes(k));
  const infos = have.map((k) => info(k, fileUnit(rf, k))), groups = ["All", ...new Set(infos.map((i) => i.group))];
  if (!groups.includes(vw.group)) vw.group = "All";
  $("vwQuick").innerHTML = QUICK.map(([nm, list]) => `<button class="ghost" data-q="${esc(nm)}"${list.some((c) => have.includes(c)) ? "" : " disabled"}>${nm}</button>`).join("");
  $("vwGroup").innerHTML = groups.map((g) => `<option${g === vw.group ? " selected" : ""}>${esc(g)}</option>`).join("");
  $("vwList").innerHTML = infos.filter((i) => vw.group === "All" || i.group === vw.group).map((i) => `<label><input type="checkbox" data-ch="${esc(i.name)}"${vw.chans.has(i.name) ? " checked" : ""}> ${esc(i.label)} <small>${esc(i.unit)}</small></label>`).join("");
  // x axis: distance (by share of the lap, so two laps of slightly different length line up) or time
  const n0 = rf.channels[have[0]].length, ds = rf.channels.sLap ? rf.channels.sLap[1] - rf.channels.sLap[0] : 1;
  const tMain = rf.channels.tLap, tCmp = cmp && cmp.rf.channels.tLap;
  const timeOk = !!tMain && (!cmp || !!tCmp);
  if (!timeOk) vw.x = "dist";
  const dt = 0.05, nT = timeOk ? Math.ceil(Math.max(tMain[tMain.length - 1], tCmp ? tCmp[tCmp.length - 1] : 0) / dt) + 1 : 0;
  const n = vw.x === "time" ? nT : n0, dx = vw.x === "time" ? dt : ds;
  const get = (r, name) => { const y = r.rf.channels[name]; if (!y) return null;
    if (vw.x === "time") return onTime(r.rf.channels.tLap, y, dt, nT);
    return r === main ? y : resampleTo(y, n0); };
  const sel = infos.filter((i) => vw.chans.has(i.name));
  const byUnit = new Map(); for (const i of sel) { if (!byUnit.has(i.unit)) byUnit.set(i.unit, []); byUnit.get(i.unit).push(i); }
  const palette = [C.a, C.b, C.c, C.d, C.e, C.f];
  const host = $("vwPlots"), defs = [...byUnit].map(([u, list]) => ({ key: "u_" + u, unit: u, list }));
  host.querySelectorAll(".chart").forEach((el) => { if (!defs.some((d) => d.key === el.dataset.id)) el.remove(); });
  if (!defs.length) host.insertAdjacentHTML("afterbegin", "");
  $("vwEmpty").hidden = defs.length > 0;
  defs.forEach((d, idx) => {
    const series = [], keys = [];
    d.list.forEach((i, j) => {
      const col = palette[(sel.indexOf(i)) % palette.length];
      const a = get(main, i.name); if (a) { series.push({ data: a.map((v) => v * i.k), colour: col }); keys.push(i.label); }
      if (cmp) { const b = get(cmp, i.name); if (b) { series.push({ data: b.map((v) => v * i.k), colour: col, dash: [5, 4] }); keys.push(`${i.label} (compare)`); } }
    });
    const el = chartBlock(host, d.key, `In ${d.unit || "no unit"}`), cv = el.querySelector("canvas");
    host.appendChild(el);          // keep the plots in the order of the channel list, so the last one carries the x axis
    chartKeys(el, { keys, series });
    drawLineChart(cv, { n, series, xlabels: idx === defs.length - 1, dx, cursor: vw.cursor, zero: series.some((s) => s.data.some((v) => v < 0)), xfmt: (t) => String(+t.toFixed(1)) });
    const i = vw.cursor;
    el.querySelector("em").textContent = i == null || i >= n ? "" : `${vw.x === "time" ? fmt(i * dt, 2) + " s" : fmt(i * ds, 0) + " m"}:  ` + series.map((s, k) => `${keys[k].replace(" (compare)", "′")} ${fmt(s.data[i], 2)}`).join("   ");
    if (!cv._wired) { cv._wired = true;
      cv.addEventListener("mousemove", (e) => { const j = cv._idx(e.clientX); vw.cursor = j >= 0 ? j : null; drawViewer(); });
      cv.addEventListener("mouseleave", () => { vw.cursor = null; drawViewer(); }); }
  });
  const h = rf.header, sc = rf.scalars || {};
  const lt = h.lap_time_s ?? sc.tbresim_lap_time_s ?? sc.lap_time_s;
  $("vwSum").innerHTML = `<b>${esc(state.tracks[h.track] ? state.tracks[h.track].name : h.track)}</b> · ${esc(h.backend)} · lap ${lt != null ? fmtTime(lt) + " s" : "–"} · ${have.length} channels` +
    (cmp ? ` · compared with <b>${esc(cmp.label)}</b> (dashed)${cmp.rf.header.track !== h.track ? ` <span class="bad">different track: traces line up by share of the lap only</span>` : ""}` : "") +
    (vw.x === "time" ? ` · x: time, s` : ` · x: distance, m`);
}
function wireViewer() {
  const card = $("viewerCard");
  card.addEventListener("change", (e) => {
    const t = e.target;
    if (t.id === "vwRun") { vw.run = t.value; vw.cursor = null; } else if (t.id === "vwCmp") vw.cmp = t.value; else if (t.id === "vwGroup") vw.group = t.value;
    else if (t.dataset.ch) t.checked ? vw.chans.add(t.dataset.ch) : vw.chans.delete(t.dataset.ch); else return;
    drawViewer();
  });
  card.addEventListener("click", (e) => {
    const q = e.target.closest("[data-q]"); if (q) { vw.chans = new Set(QUICK.find((x) => x[0] === q.dataset.q)[1]); drawViewer(); return; }
    const x = e.target.closest("[data-x]"); if (x) { vw.x = x.dataset.x; vw.cursor = null; drawViewer(); }
  });
}

// ---------- overview: baseline results ----------
// The four dynamic events on Setup A, kept in this browser with a stamp of the setup
// they were run on, so each row says whether it is current.
const BL_KEY = "fslap.baseline.v1";
let baseline = (() => { try { return JSON.parse(localStorage.getItem(BL_KEY)) || {}; } catch { return {}; } })();
const saveBaseline = () => { try { localStorage.setItem(BL_KEY, JSON.stringify(baseline)); } catch {} };
const blBusy = new Set();
async function runBaseline(ids) {
  const setup = clone(state.setups.A), deps = setupDeps(setup, "Setup A: ");
  ids.forEach((id) => blBusy.add(id)); drawBaseline();
  await Promise.all(ids.map(async (id) => {
    const ev = EVENTS.find((e) => e.id === id);
    try {
      const r = await runEvent(ev, setup);
      blFull[id] = r;
      baseline[id] = { time: r.time, finished: r.finished, capKw: r.capKw || null, energy: r.energy_kwh, laps: r.laps, st: stamp(deps) };
    } catch (err) { baseline[id] = { error: err.message, st: stamp(deps) }; }
    blBusy.delete(id); saveBaseline(); drawBaseline(); drawConfig(); drawDataStatus();
  }));
}
function drawBaseline() {
  if (!state.schema) return;
  const now = setupDeps(state.setups.A, "Setup A: ");
  let cur = 0;
  const rows = EVENTS.map((ev) => {
    const b = baseline[ev.id], st = b ? status(b.st, now).state : "missing";
    if (st === "current") cur++;
    const res = !b ? "–" : b.error ? `<span class="bad">${esc(b.error)}</span>` : b.finished ? `${fmtTime(b.time)} s${b.capKw ? `<br><small>power limit cut to ${b.capKw} kW to finish</small>` : ""}` : "did not finish";
    const pts = b && !b.error ? fmt(eventPoints(ev, b.time, ev.best, b.finished), 1) : "–";
    return `<tr><td>${ev.name}</td><td>${res}</td><td>${b && b.energy != null ? fmt(b.energy, 2) : "–"}</td><td>${pts} <small>/ ${ev.max}</small></td><td class="rstat">${blBusy.has(ev.id) ? `<span class="rbadge"><i></i>Running…</span>` : badge(b && b.st, now, esc)}</td><td><button class="ghost" data-bl="${ev.id}"${blBusy.size ? " disabled" : ""}>Run</button></td></tr>`;
  });
  $("blCount").textContent = `${cur} of ${EVENTS.length} current`;
  $("blRunAll").disabled = blBusy.size > 0;
  $("blTable").innerHTML = `<table class="otable bl"><tr><th>Event</th><th>Time</th><th>Energy, kWh</th><th>Points</th><th>Status</th><th></th></tr>${rows.join("")}</table>
    <p class="hint">Points use the fastest-car times on the Studies view (placeholders until a real results sheet is typed in).</p>`;
}

// ---------- overview: every stored result in one list (like a desktop tool's data status page) ----------
function dataItems() {
  const items = [], A = setupDeps(state.setups.A, "Setup A: ");
  for (const ev of EVENTS) { const b = baseline[ev.id];
    items.push({ name: `Baseline: ${ev.name}`, what: b && !b.error ? (b.finished ? `${fmtTime(b.time)} s` : "did not finish") : "–", st: b && b.st, now: A, kept: "browser", view: "overview", rerun: () => runBaseline([ev.id]), del: b ? () => { delete baseline[ev.id]; saveBaseline(); drawBaseline(); } : null }); }
  items.push({ name: "Sensitivity sweep", what: sweepData ? `${sweepData.p.label} on ${sweepData.track}` : "–", st: sweepData && sweepData.st, now: sweepData && sweepDeps(sweepData.which, state.trackId, sweepData.scope, sweepData.key), kept: "until reload", view: "studies", rerun: sweepData ? () => $("swRun").click() : null });
  items.push({ name: "Setup optimiser", what: optSt ? "faster setup found for one event" : "–", st: optSt, now: optSt && optDeps(state.trackId, state.setups.A), kept: "until reload", view: "studies", rerun: optSt ? () => $("optRun").click() : null });
  items.push({ name: "Formula Student points", what: pointRuns ? `${Object.keys(pointRuns).join(" and ")}` : "–", st: pointsSt, now: pointsSt && pointsDeps(Object.keys(pointRuns)), kept: "until reload", view: "studies", rerun: pointsSt ? () => $("ptsRun").click() : null });
  items.push({ name: "Points for the money", what: costRows ? `${costRows.length} upgrades ranked` : "–", st: costSt, now: costSt && costDeps(), kept: "until reload", view: "studies", rerun: costSt ? () => $("costRun").click() : null });
  for (const r of local.runs) items.push({ name: `Team sim run: ${runLabel(r)}`, what: (() => { const sc = r.rf.scalars, lt = sc.tbresim_lap_time_s ?? sc.lap_time_s; return lt != null ? `${fmt(lt, 2)} s` : "–"; })(), st: r.st || { at: r.created, deps: {} }, now: r.st ? localDeps(r.rf.header.track) : null, kept: "browser", view: "sims", del: () => { local.runs = local.runs.filter((q) => q.id !== r.id); saveRuns(); drawLibrary(); } });
  return items;
}
function drawDataStatus() {
  if (!state.schema || !$("dsTable")) return;
  const items = dataItems();
  let cur = 0, stale = 0, missing = 0;
  const rows = items.map((it, i) => {
    const s = status(it.st, it.now).state; if (s === "current") cur++; else if (s === "stale") stale++; else if (s === "missing") missing++;
    return `<tr><td>${esc(it.name)}</td><td>${esc(it.what)}</td><td class="rstat">${badge(it.st, it.now, esc)}</td><td>${it.kept === "browser" ? "this browser" : "until the page is reloaded"}</td>
      <td class="ds-act"><button class="ghost" data-dsview="${it.view}">Show</button>${it.rerun ? `<button class="ghost" data-dsrun="${i}">Run again</button>` : ""}${it.del ? `<button class="ghost" data-dsdel="${i}">Delete</button>` : ""}</td></tr>`;
  });
  $("dsCount").textContent = `${items.length} items · ${cur} current · ${stale} out of date · ${missing} not run yet`;
  $("dsRerun").disabled = !items.some((it, i) => it.rerun && status(it.st, it.now).state === "stale") || blBusy.size > 0;
  $("dsTable").innerHTML = `<table class="otable ds"><tr><th>Result</th><th>What it holds</th><th>Status</th><th>Kept in</th><th></th></tr>${rows.join("")}</table>
    <p class="hint">"Run again" repeats the result with today's inputs. Sweeps, the optimiser and the points tables use what is set on the Studies view now. Team sim runs are checked against the team sim's stored laps when it is connected, and are run again from the Simulators view.</p>`;
  $("dsTable")._items = items;
}
function wireDataStatus() {
  $("dsTable").addEventListener("click", (e) => {
    const t = e.target, items = $("dsTable")._items || [];
    if (t.dataset.dsview) { showView(t.dataset.dsview); window.scrollTo(0, 0); }
    else if (t.dataset.dsrun) items[+t.dataset.dsrun].rerun();
    else if (t.dataset.dsdel) { items[+t.dataset.dsdel].del(); drawDataStatus(); }
  });
  $("dsRerun").addEventListener("click", () => {
    const items = dataItems(), stale = items.filter((it) => it.rerun && status(it.st, it.now).state === "stale");
    const bl = EVENTS.filter((ev) => stale.some((it) => it.name === `Baseline: ${ev.name}`)).map((ev) => ev.id);
    if (bl.length) runBaseline(bl);
    stale.filter((it) => !it.name.startsWith("Baseline")).forEach((it) => it.rerun());
  });
}
// ---------- overview: configuration check ----------
// OK = passes, Check = breaks a rule or looks wrong, To do = cannot be judged yet.
// Rules checked against the Formula Student Rules 2026 v1.0 where a number is given.
const DEFAULT_KEYS = ["mass_car", "cg_height", "weight_front", "mu_x", "mu_y", "cl_a", "cd_a", "motor_torque", "gear_ratio", "batt_kwh"];
function configChecks(setup) {
  const c = setup.car, k = setup.cond, rows = [], add = (sec, check, st, det, key) => rows.push({ sec, check, st, det, key });
  const mm = (m) => `${Math.round(m * 1000)} mm`;
  add("Rules", "Wheelbase at least 1525 mm (T2.9.1)", c.wheelbase * 1000 >= 1525 - 1e-6 ? "ok" : "check", mm(c.wheelbase), "wheelbase");
  const tmin = Math.min(c.track_f, c.track_r), tmax = Math.max(c.track_f, c.track_r), tr = (100 * tmin) / tmax;
  add("Rules", "Smaller track at least 75% of the larger (T2.9.2)", tr >= 75 ? "ok" : "check", `${mm(c.track_f)} front, ${mm(c.track_r)} rear: ${fmt(tr, 1)}%`, c.track_f < c.track_r ? "track_f" : "track_r");
  add("Rules", "Power from the battery at most 80 kW", k.power_cap <= 80 ? "ok" : "check", `${k.power_cap} kW limit set`, "power_cap");
  const vmax = c.cells_series * 4.2;
  add("Rules", "Battery voltage at most 600 V", vmax <= 600 ? "ok" : "check", `${c.cells_series} cells × 4.2 V = ${fmt(vmax, 0)} V when full`, "cells_series");
  const h = c.cg_height, tilt = (Math.atan((0.5 * (c.track_f + c.track_r) / 2) / h) * 180) / Math.PI;
  add("Rules", "Tilt test: no tip-over at 60° (rough estimate)", tilt >= 63 ? "ok" : "check", `tips at about ${fmt(tilt, 0)}° (rigid car, half the mean track over CoG height${tilt < 63 ? "; under 63° leaves little margin for body roll" : ""})`, "cg_height");
  const wf = c.weight_front;
  add("Balance", "Static weight on the front 40 to 55%", wf >= 40 && wf <= 55 ? "ok" : "check", `${wf}% front`, "weight_front");
  const ab = c.cl_a > 0 ? c.aero_balance : null;
  if (ab != null) add("Balance", "Aero balance within 8 points of the static weight split", Math.abs(ab - wf) <= 8 ? "ok" : "check", `${ab}% aero front vs ${wf}% weight front: handling changes with speed by about this much`, "aero_balance");
  const ideal = 100 * (wf / 100 + (h * c.mu_x) / c.wheelbase);
  add("Brakes", "Brake bias within 7 points of ideal", Math.abs(c.brake_bias - ideal) <= 7 ? "ok" : "check", `${c.brake_bias}% set; ideal about ${fmt(ideal, 0)}% at ${fmt(c.mu_x, 2)} g with no downforce`, "brake_bias");
  const vtop = ((c.motor_rpm / c.gear_ratio) * 2 * Math.PI * c.tyre_radius) / 60 * 3.6;
  add("Powertrain", "Top speed at least 105 km/h", vtop >= 105 ? "ok" : "check", `${fmt(vtop, 0)} km/h at the motor's top speed (nominal voltage)`, "gear_ratio");
  const en = baseline.endu, enSt = en && status(en.st, setupDeps(state.setups.A, "Setup A: ")).state;
  if (setup !== state.setups.A || !en || enSt !== "current") add("Battery", "Enough energy for 22 km endurance", "todo", setup !== state.setups.A ? "Run on Setup A only: switch to Setup A" : "Run the endurance baseline to find out", "batt_kwh");
  else add("Battery", "Enough energy for 22 km endurance", en.finished && !en.capKw ? "ok" : "check", !en.finished ? "Battery runs flat even at 5 kW" : en.capKw ? `Only lasts if the power limit is cut to ${en.capKw} kW (set: ${k.power_cap} kW)` : `Finishes at ${k.power_cap} kW, ${fmt(en.energy, 2)} kWh used of ${c.batt_kwh}`, "batt_kwh");
  const still = DEFAULT_KEYS.filter((q) => c[q] === state.schema.car[q]).map((q) => paramDef(q).label);
  add("Data", "Car figures measured, not the example car", still.length ? "todo" : "ok", still.length ? `${still.length} of ${DEFAULT_KEYS.length} key figures are still the example values: ${still.join(", ")}` : "All key figures changed from the example car", still.length ? DEFAULT_KEYS.find((q) => c[q] === state.schema.car[q]) : null);
  return rows;
}
const PILL = { ok: "OK", check: "Check", todo: "To do" };
function drawConfig() {
  if (!state.schema) return;
  const rows = configChecks(state.setups[state.active]), n = (x) => rows.filter((r) => r.st === x).length;
  $("ovWhich").textContent = `Setup ${state.active}`;
  $("ovNote").textContent = `${n("ok")} OK · ${n("check")} to check · ${n("todo")} to do`;
  $("cfgTable").innerHTML = `<table class="otable cfg"><tr><th>Section</th><th>Check</th><th>Status</th><th>Detail</th></tr>` +
    rows.map((r) => `<tr${r.key ? ` data-key="${r.key}"` : ""}><td class="sec">${r.sec}</td><td>${esc(r.check)}</td><td><span class="pill ${r.st}">${PILL[r.st]}</span></td><td class="det">${esc(r.det)}</td></tr>`).join("") + `</table>
    <p class="hint">Assumptions: the tilt estimate treats the car as rigid (no body roll or tyre squash), so the real tip angle is a few degrees lower. Ideal brake bias is the front share of the load when braking at the tyres' grip coefficient, ignoring downforce. The 80 kW and 600 V limits are the long-standing Formula Student electric limits; their rule numbers have not been checked against the 2026 rulebook.</p>`;
}
function jumpTo(key) {
  const el = $("in_" + key); if (!el) return;
  const d = el.closest("details"); if (d) d.open = true;
  el.scrollIntoView({ block: "center", behavior: "smooth" }); el.focus();
  el.parentElement.classList.add("flash"); setTimeout(() => el.parentElement.classList.remove("flash"), 1500);
}

async function initEngines() {
  drawEngines();
  for (const b of BACKENDS) engine.live[b.id] = await probe(b);
  loadRuns();
  if (engine.live.matlab || engine.live.chain) await localTracks();
  drawEngines();
  $("lRun").onclick = () => localRun();
  $("lJobs").onclick = (e) => { const i = e.target.dataset && e.target.dataset.cancel; const j = i != null && local.jobs[+i]; if (j && j.id) fetch(`${LOCAL_SERVER}/jobs/${j.id}/cancel`, { method: "POST" }); };
  $("lEndu").onclick = async () => {
    try { const d = await localGet("/chain/track_length?track=" + encodeURIComponent($("lTrack").value)); $("lLaps").value = Math.ceil(22000 / d.length_m); }
    catch (err) { $("localState").textContent = "Could not read the track length: " + err.message; $("localState").classList.add("bad"); }
  };
  $("engines").onclick = (e) => { const el = e.target.closest("[data-b]"); if (el) { engine.id = el.dataset.b; drawEngines(); } };
  $("runFileBtn").onclick = () => {
    const A = state.results.A; if (!A) return;
    const rf = toRunFile(A, { backend: "python (in-page engine)", car: state.setups.A.car, cond: state.setups.A.cond });
    const url = URL.createObjectURL(new Blob([runFileCsv(rf)], { type: "text/csv" }));
    const a = document.createElement("a"); a.href = url; a.download = `run-${A.track_id}.csv`; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
}

function wire() {
  $("carTabs").onclick = (e) => { const b = e.target.closest("[data-ct]"); if (b) setCarTab(b.dataset.ct); };
  $("carCard").addEventListener("input", (e) => { const id = e.target.id; if (id === "mvV" || id === "mvAy" || id === "mvAx") { manv[{ mvV: "v", mvAy: "ay", mvAx: "ax" }[id]] = +e.target.value; drawCar(); } });
  $("carCard").addEventListener("click", (e) => { const b = e.target.closest("[data-mv]"); if (b) { [manv.v, manv.ay, manv.ax] = b.dataset.mv.split(",").map(Number); drawCar(); } });
  $("form").addEventListener("input", () => setTimeout(() => { drawCar(); drawYmd(); drawStiff(); }));
  wireYmd(); wireStiff(); wireHardpoints(); wireDataStatus(); wireAeroMap();      // after the form has stored the new value
  $("form").addEventListener("toggle", (e) => { if (view !== "car" || !e.target.open) return; const g = e.target.querySelector("summary").textContent; const t = Object.keys(CAR_TABS).find((k) => CAR_TABS[k].groups[0] === g); if (t && t !== carTab) setCarTab(t, true); }, true);
  wireSusp(); wireViewer();
  $("form").addEventListener("input", () => setTimeout(drawSusp));
  // fold the setup panel away (remembered in this browser); the views get the full width
  const setSide = (open) => { document.body.classList.toggle("noside", !open); $("sideBtn").textContent = open ? "◀ Hide setup" : "▶ Show setup"; $("sideBtn").setAttribute("aria-expanded", String(open)); try { localStorage.setItem("fslap.side", open ? "1" : "0"); } catch {} window.dispatchEvent(new Event("resize")); };
  $("sideBtn").onclick = (e) => { e.stopPropagation(); setSide(document.body.classList.contains("noside")); };
  // first visit on a narrow screen: start folded, as the panel would cover the views
  setSide((() => { try { const v = localStorage.getItem("fslap.side"); return v == null ? window.innerWidth > 1100 : v !== "0"; } catch { return true; } })());
  // the side panel sits just under the sticky header, whose height changes with the window width
  const topH = () => document.documentElement.style.setProperty("--toph", $("views").closest(".top").offsetHeight + "px");
  topH(); window.addEventListener("resize", topH);
  if (window.ResizeObserver) new ResizeObserver(topH).observe($("views").closest(".top"));
  $("views").onclick = (e) => { const b = e.target.closest("[data-v]"); if (b) showView(b.dataset.v); };
  $("blRunAll").onclick = () => runBaseline(EVENTS.map((e) => e.id));
  $("blTable").onclick = (e) => { const id = e.target.dataset && e.target.dataset.bl; if (id) runBaseline([id]); };
  $("cfgTable").onclick = (e) => { const tr = e.target.closest("tr[data-key]"); if (tr) jumpTo(tr.dataset.key); };
  $("preset").onchange = (e) => {
    const p = state.schema.presets.find((q) => q.id === e.target.value); if (!p) return;
    state.setups[state.active] = { car: { ...state.schema.car, ...p.car }, cond: { ...state.schema.cond, ...p.cond } };
    $("presetNote").textContent = p.note; e.target.value = "";
    fillForm(); runNow();
  };
  $("optRun").onclick = () => optimise().catch((err) => { $("optOut").textContent = "Optimiser stopped: " + err.message; $("optRun").disabled = false; });
  $("costRun").onclick = () => runCost().catch((err) => { $("costOut").textContent = "Could not calculate: " + err.message; $("costRun").disabled = false; });
  $("upgEdit").addEventListener("change", editUpgrades);
  $("upgEdit").addEventListener("click", (e) => { if (e.target.closest("button")) editUpgrades(e); });
  $("rankBy").onchange = (e) => { rankBy = e.target.value; drawCost(); };
  $("costOut").addEventListener("input", (e) => { if (e.target.id === "budMoney" || e.target.id === "budHours") { budget[e.target.id === "budMoney" ? "money" : "hours"] = +e.target.value || 0; drawPackage(); } });
  $("costOut").addEventListener("click", (e) => { if (e.target.id === "pkgRun") runPackage().catch((err) => { $("pkgOut").textContent = "Could not simulate: " + err.message; }); });
  $("ptsRun").onclick = () => runPoints().catch((err) => { $("ptsOut").textContent = "Could not calculate: " + err.message; $("ptsRun").disabled = false; });
  $("ptsOut").addEventListener("change", (e) => { const ev = EVENTS.find((q) => q.id === e.target.dataset.ev); if (ev && +e.target.value > 0) { ev.best = +e.target.value; drawPoints(); drawCost(); } });
  $("tabA").onclick = () => { state.active = "A"; fillForm(); renderAll(); };
  $("tabB").onclick = () => { state.active = "B"; fillForm(); if (!state.compare) { state.compare = true; $("compare").checked = true; runNow(); } else renderAll(); };
  $("compare").onchange = (e) => { state.compare = e.target.checked; if (!state.compare) { state.active = "A"; fillForm(); } runNow(); };
  initSaves();
  $("copy").onclick = () => { state.setups.B = JSON.parse(JSON.stringify(state.setups.A)); fillForm(); if (state.compare) runNow(); };
  $("reset").onclick = () => { state.setups[state.active] = { car: { ...state.schema.car }, cond: { ...state.schema.cond } }; fillForm(); runNow(); };
  $("colour").onchange = (e) => { state.colour = e.target.value; drawMap(); };
  $("prevC").onclick = () => selectCorner(state.corner - 1);
  $("nextC").onclick = () => selectCorner(state.corner + 1);
  const map = $("map");
  map.addEventListener("mousemove", (e) => mapPointer(e, false));
  map.addEventListener("mouseleave", () => setCursor(null));
  map.addEventListener("click", (e) => mapPointer(e, true));
  $("ctable").addEventListener("click", (e) => { const tr = e.target.closest("tr[data-n]"); if (tr) selectCorner(+tr.dataset.n); });
  window.addEventListener("resize", () => { drawCar(); drawYmd(); drawStiff(); drawSusp(); drawViewer(); drawMap(); drawCharts(); drawRide(); drawGgv(); drawSweep(); drawLocalCharts(); });
}

wire(); wirePicker(); initEngines(); showView("overview");
// One engine per setup, so A and B are simulated side by side rather than in turn.
for (const k of ["A", "B"]) {
  workers[k] = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  workers[k].onmessage = (e) => { if (e.data.type === "ready") { if (++ready === 2) onWorker(e); } else onWorker(e); };
  workers[k].onerror = (e) => { $("status").textContent = "Could not start the physics engine: " + (e.message || "worker error"); };
}
