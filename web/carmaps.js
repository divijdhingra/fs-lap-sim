// Car maps: the figures and curves that follow straight from the car's inputs,
// without running a lap. They redraw as you type, like the plots beside each
// input tab of a desktop vehicle-model tool.
//
// These are a JavaScript copy of the same equations in fslap/vehicle.py,
// fslap/tyre.py and fslap/thermal.py (load transfer, tyre curve, motor and
// battery limits). They are duplicated so the plots answer instantly while the
// Python engine is busy with the lap. If an equation changes there, change it here.
// All quantities SI unless named otherwise.

export const G = 9.81;
const OCV = [[0, 3.0], [0.05, 3.3], [0.1, 3.45], [0.2, 3.55], [0.3, 3.6], [0.5, 3.7], [0.7, 3.85], [0.8, 3.95], [0.9, 4.05], [1, 4.2]];
const CELL_NOMINAL_V = 3.7;
export const TYRE = { C_LAT: 1.5, E_LAT: -0.5, C_LONG: 1.6, E_LONG: -0.3, TEMP_WINDOW: 40, TEMP_LOSS: 0.1, TEMP_FLOOR: 0.6 };
export const THERMAL = { BATT_DERATE_START: 50, BATT_LIMIT: 60, MOTOR_DERATE_START: 100, MOTOR_LIMIT: 120, MOTOR_FLOOR: 0.3 };

export function cellOcv(soc) {
  soc = Math.min(1, Math.max(0, soc));
  for (let i = 1; i < OCV.length; i++) if (soc <= OCV[i][0]) { const [s0, v0] = OCV[i - 1], [s1, v1] = OCV[i]; return v0 + ((v1 - v0) * (soc - s0)) / (s1 - s0); }
  return 4.2;
}
export const airDensity = (tC) => (1.225 * 288.15) / (273.15 + tC);
export const tempGrip = (t, opt) => { const x = (t - opt) / TYRE.TEMP_WINDOW; return Math.max(TYRE.TEMP_FLOOR, 1 - TYRE.TEMP_LOSS * x * x); };
export const battDerate = (t) => Math.min(1, Math.max(0, (THERMAL.BATT_LIMIT - t) / (THERMAL.BATT_LIMIT - THERMAL.BATT_DERATE_START)));
export const motorDerate = (t) => THERMAL.MOTOR_FLOOR + (1 - THERMAL.MOTOR_FLOOR) * Math.min(1, Math.max(0, (THERMAL.MOTOR_LIMIT - t) / (THERMAL.MOTOR_LIMIT - THERMAL.MOTOR_DERATE_START)));

// Magic Formula shape with B set so the peak falls at peakSlip (as tyre.MagicCurve).
export function magic(c, e, peakSlip) {
  const solve = (phi) => { let lo = 0, hi = Math.max(1, 4 * phi); for (let k = 0; k < 50; k++) { const m = 0.5 * (lo + hi); if (m - e * (m - Math.atan(m)) < phi) lo = m; else hi = m; } return 0.5 * (lo + hi); };
  const b = solve(Math.tan(Math.PI / (2 * c))) / peakSlip;
  return (s) => { const x = b * s; return Math.sin(c * Math.atan(x - e * (x - Math.atan(x)))); };
}

// Everything that depends only on the inputs.
export function derive(car, cond) {
  const c = car, m = c.mass_car + c.mass_driver, L = c.wheelbase, h = c.cg_height, wf = c.weight_front / 100;
  const rho = airDensity(cond.air_temp), qcl = 0.5 * rho * c.cl_a, qcd = 0.5 * rho * c.cd_a, ab = c.aero_balance / 100;
  const kwf = c.wheel_rate_f * 1000, kwr = c.wheel_rate_r * 1000, kt = c.tyre_kv * 1000;
  const deg = 180 / Math.PI;
  const krollF = (kwf * c.track_f ** 2) / 2 + c.arb_f * deg, krollR = (kwr * c.track_r ** 2) / 2 + c.arb_r * deg;   // N·m/rad
  const rsd = krollF / (krollF + krollR);
  const hRoll = h - (wf * c.rc_f + (1 - wf) * c.rc_r);
  const ltF = (m * (wf * c.rc_f + hRoll * rsd)) / c.track_f, ltR = (m * ((1 - wf) * c.rc_r + hRoll * (1 - rsd))) / c.track_r;   // N per m/s²
  const kRollDeg = (krollF + krollR) / deg;                         // N·m/deg
  const rollPerG = (m * hRoll * G) / kRollDeg;                       // deg per g
  const msF = Math.max(5, (m * wf) / 2 - c.unsprung), msR = Math.max(5, (m * (1 - wf)) / 2 - c.unsprung);
  const ride = (k) => (k * kt) / (k + kt);                           // spring and tyre in series
  const fF = Math.sqrt(ride(kwf) / msF) / (2 * Math.PI), fR = Math.sqrt(ride(kwr) / msR) / (2 * Math.PI);
  const zF = c.damper_f / (2 * Math.sqrt(kwf * msF)), zR = c.damper_r / (2 * Math.sqrt(kwr * msR));
  const lltd = (wf * c.rc_f + hRoll * rsd) / h;
  const ns = c.cells_series, vNom = ns * CELL_NOMINAL_V;
  return { m, L, h, wf, rho, qcl, qcd, ab, rsd, hRoll, ltF, ltR, rollPerG, msF, msR, fF, fR, zF, zR, lltd, kRollDeg, ns, vNom,
    cogX: L * (1 - wf), rr: c.rolling_res * m * G };
}

// Tyre loads FL, FR, RL, RR (N) at speed v (m/s), ax and ay (m/s²; ay > 0 turning left). As vehicle.wheel_loads.
export function wheelLoads(d, v, ax, ay) {
  const down = d.qcl * v * v, lt = (d.m * ax * d.h) / d.L;
  const fzf = Math.max(0, d.m * G * d.wf + down * d.ab - lt), fzr = Math.max(0, d.m * G * (1 - d.wf) + down * (1 - d.ab) + lt);
  const df = Math.max(-fzf / 2, Math.min(fzf / 2, ay * d.ltF)), dr = Math.max(-fzr / 2, Math.min(fzr / 2, ay * d.ltR));
  return [fzf / 2 - df, fzf / 2 + df, fzr / 2 - dr, fzr / 2 + dr];
}

// Peak grip coefficient at a tyre load, with load sensitivity (as vehicle._axle_caps).
export const muAt = (mu, fz, car) => mu * Math.max(0.4, 1 - car.load_sens * (fz / car.tyre_ref_load - 1));

// Powertrain limits at a battery charge: wheel force (N) the motor can give at speed v.
export function powertrain(car, cond, soc = cond.soc_start / 100, battT = cond.batt_temp, motT = cond.motor_temp) {
  const ns = car.cells_series, voc = ns * cellOcv(soc), vNom = ns * CELL_NOMINAL_V;
  const iMax = car.batt_imax * battDerate(battT);
  const pBatt = iMax * (voc - iMax * car.batt_res);
  const pElec = soc > 0.05 ? Math.max(0, Math.min(cond.power_cap * 1000, pBatt)) : 0;
  const vTop = ((car.motor_rpm * 2 * Math.PI) / 60) * (voc / vNom) * car.tyre_radius / car.gear_ratio;
  const fTorque = (car.motor_torque * motorDerate(motT) * car.gear_ratio) / car.tyre_radius;
  const pWheel = Math.min(car.motor_power * 1000, pElec * car.drive_eff / 100);
  return { voc, pBatt, pElec, vTop, fTorque, pWheel, force: (v) => (v >= vTop ? 0 : Math.min(fTorque, pWheel / Math.max(v, 0.5))) };
}

// ---------- Yaw moment diagram (YMD) ----------
// For one speed, sweep body sideslip (beta) and front steer (delta). At every pair
// the car is held in a steady turn: yaw rate r = ay / v, tyre loads from wheelLoads,
// each tyre's slip angle from where it points and where it travels, and its sideways
// force from the same Magic Formula curve as the Tyres tab. Cornering g and the
// yaw moment about the centre of gravity are iterated until they agree.
// Conventions (SI): ay > 0 turning left; beta > 0 = the car travels to the left of
// where its nose points; delta > 0 = wheels steered left; yaw moment N > 0 turns the
// nose left. Assumed: parallel steer (no Ackermann), no camber or toe, no drive or
// brake force (so no torque vectoring), no aligning moment, rigid steering.
export function ymd(car, cond, v, betaMax = 10, steerMax = 12, betaStep = 1, steerStep = 1) {
  const d = derive(car, cond), a = d.cogX, b = d.L - a, grip = cond.track_grip / 100;
  const lat = magic(TYRE.C_LAT, TYRE.E_LAT, (car.peak_slip_angle * Math.PI) / 180), rad = Math.PI / 180;
  const point = (betaDeg, steerDeg, noYaw = false) => {
    const be = betaDeg * rad, de = steerDeg * rad;
    let ay = 0, out = null;
    for (let k = 0; k < 40; k++) {
      const r = noYaw ? 0 : ay / v, fz = wheelLoads(d, v, 0, ay);
      const af = Math.atan(Math.tan(be) + (a * r) / v) - de, ar = Math.atan(Math.tan(be) - (b * r) / v);
      const fy = fz.map((f, i) => -muAt(car.mu_y, f, car) * grip * f * lat(i < 2 ? af : ar));
      const fyf = (fy[0] + fy[1]) * Math.cos(de), fyr = fy[2] + fy[3];
      const ayNew = (fyf + fyr) / d.m;
      out = { beta: betaDeg, steer: steerDeg, ay: ayNew, n: a * fyf - b * fyr, af: af / rad, ar: ar / rad };
      if (Math.abs(ayNew - ay) < 1e-4) break;
      ay = 0.5 * ay + 0.5 * ayNew;
    }
    return out;
  };
  const betas = [], steers = [];
  for (let x = -betaMax; x <= betaMax + 1e-9; x += betaStep) betas.push(+x.toFixed(3));
  for (let x = -steerMax; x <= steerMax + 1e-9; x += steerStep) steers.push(+x.toFixed(3));
  const grid = steers.map((s) => betas.map((be) => point(be, s)));   // grid[steer][beta]
  // Balanced (trimmed) turns: along each constant-steer line, where the yaw moment crosses zero.
  const trim = [];
  for (const row of grid) for (let j = 1; j < row.length; j++) {
    const p = row[j - 1], q = row[j];
    if ((p.n <= 0 && q.n > 0) || (p.n >= 0 && q.n < 0)) { const f = p.n / (p.n - q.n); trim.push({ ay: p.ay + f * (q.ay - p.ay), steer: p.steer, beta: p.beta + f * (q.beta - p.beta), af: p.af + f * (q.af - p.af), ar: p.ar + f * (q.ar - p.ar) }); }
  }
  const best = trim.reduce((m, t) => (t.ay > (m ? m.ay : 0) ? t : m), null);
  let ayMax = 0; for (const row of grid) for (const p of row) ayMax = Math.max(ayMax, p.ay);
  const h = 0.5, o = point(0, 0);
  // Slopes at straight running, before the car has started to rotate (yaw rate held at 0):
  const stab = (point(h, 0, true).n - point(-h, 0, true).n) / (2 * h);   // N·m per deg of sideslip
  const ctrl = (point(0, h, true).n - point(0, -h, true).n) / (2 * h);   // N·m per deg of steer
  return { v, betas, steers, grid, trim, best, ayMax, stab, ctrl, origin: o, peak: car.peak_slip_angle };
}

// ---------- Tilt test (FS rules: no wheel may lift at a 60 degree table angle) ----------
// On a table tilted by theta the car feels g·cos(theta) into the table and g·sin(theta)
// sideways, the same as a steady turn at ay = g·tan(theta) with every load scaled by
// cos(theta). Load transfer uses derive()'s roll-centre and roll-stiffness split, plus two
// compliance effects: the body rolls downhill (CoG moves sideways, including the gravity
// roll couple) and the springs and tyres extend as the load into the table drops (CoG rises).
// Returns the table angle at which the first uphill wheel reaches zero load.
// Assumed: linear springs, no droop limit or bump stop, rigid chassis, no jacking, no
// downforce, unsprung mass moves with the body. These make the answer a design target.
export function tiltLift(car, cond) {
  const d0 = derive(car, cond), m = d0.m, kt = car.tyre_kv * 1000;
  const ride = (k) => (k * kt) / (k + kt);
  const kHeave = 2 * ride(car.wheel_rate_f * 1000) + 2 * ride(car.wheel_rate_r * 1000);
  const uphill = (th) => {
    const fn = m * G * Math.cos(th), fl = m * G * Math.sin(th);
    const rise = (m * G * (1 - Math.cos(th))) / kHeave;
    const d = derive({ ...car, cg_height: car.cg_height + rise }, cond);
    const kRoll = d.kRollDeg * (180 / Math.PI);                       // N·m/rad
    const phi = (fl * d.hRoll) / Math.max(1, kRoll - fn * d.hRoll);   // body roll, rad
    const shift = d.hRoll * Math.sin(phi);                            // CoG moves downhill, m
    const ay = G * Math.tan(th);
    const upF = (fn * d.wf) / 2 - d.ltF * ay * Math.cos(th) - (fn * d.wf * shift) / car.track_f;
    const upR = (fn * (1 - d.wf)) / 2 - d.ltR * ay * Math.cos(th) - (fn * (1 - d.wf) * shift) / car.track_r;
    return { upF, upR, phi, rise };
  };
  let lo = 0, hi = (85 * Math.PI) / 180;
  for (let k = 0; k < 40; k++) { const mid = 0.5 * (lo + hi), u = uphill(mid); if (Math.min(u.upF, u.upR) > 0) lo = mid; else hi = mid; }
  const at60 = uphill(Math.PI / 3), lift = uphill(lo);
  return { angle: (lo * 180) / Math.PI, first: lift.upF <= lift.upR ? "front" : "rear", at60, lltd: d0.lltd };
}

// ---------- Aero map: how downforce and drag change with ride height, yaw and roll ----------
// A map gives MULTIPLIERS on the car's ClA and CdA (1 = the figure in the setup).
// "tbre-monash" is TBReSim's Monash map (Cars/AeroMaps/Monash.m): PRIVATE TEAM DATA, keep
// out of anything made public. Ride height: 4 x 4 table at 10..40 mm front and rear, fitted
// as TBReSim does with a least-squares biquadratic about the static ride heights, pinned to 1
// there. Yaw and roll: even quadratics 1 + A·angle² through the table points (TBReSim fits a
// bounded logistic curve for yaw; the two agree within 0.01 up to 8°).
// Display only for now: the lap solver still uses fixed ClA and CdA.
const MONASH = {
  frh: [10, 20, 30, 40], rrh: [10, 20, 30, 40],
  cl: [[0.968, 1.005, 0.922, 0.796], [1.068, 1.020, 0.969, 0.881], [1.015, 1.080, 1.000, 0.922], [1.037, 1.015, 0.993, 0.948]],   // rows = rear, cols = front
  cd: [[0.949, 0.982, 0.932, 0.936], [0.967, 0.985, 0.972, 0.960], [0.987, 1.016, 1.000, 0.967], [1.007, 0.995, 1.010, 1.006]],
  yaw: [[0, 1, 1], [4, 0.92, 1.01], [8, 0.78, 1.09]], roll: [[0, 1, 1], [1, 0.9875, 1.012658], [2, 0.9625, 1.038961]],
};
const evenA = (tbl, col) => tbl.reduce((s, r) => s + r[0] ** 2 * (r[col] - 1), 0) / tbl.reduce((s, r) => s + r[0] ** 4, 0);
const design = (f, r) => [f, r, f * f, f * r, r * r, f * f * r, f * r * r, f * f * r * r];
function fitSurface(table, f0, r0) {
  const rows = [], y = [];
  MONASH.rrh.forEach((rr, i) => MONASH.frh.forEach((ff, j) => { rows.push(design((ff - f0) / 10, (rr - r0) / 10)); y.push(table[i][j] - 1); }));
  const n = 8, A = Array.from({ length: n }, (_, a) => Array.from({ length: n }, (_, b) => rows.reduce((s, r) => s + r[a] * r[b], 0)));
  const b = Array.from({ length: n }, (_, a) => rows.reduce((s, r, k) => s + r[a] * y[k], 0));
  for (let c = 0; c < n; c++) { let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r; [A[c], A[p]] = [A[p], A[c]]; [b[c], b[p]] = [b[p], b[c]];
    for (let r = c + 1; r < n; r++) { const f = A[r][c] / A[c][c]; for (let k = c; k < n; k++) A[r][k] -= f * A[c][k]; b[r] -= f * b[c]; } }
  const x = new Array(n); for (let r = n - 1; r >= 0; r--) { let s = b[r]; for (let k = r + 1; k < n; k++) s -= A[r][k] * x[k]; x[r] = s / A[r][r]; }
  return (frh, rrh) => 1 + design((frh - f0) / 10, (rrh - r0) / 10).reduce((s, d, k) => s + d * x[k], 0);
}
export function aeroMap(f0 = 30, r0 = 30) {
  const ay = evenA(MONASH.yaw, 1), dy = evenA(MONASH.yaw, 2), ar = evenA(MONASH.roll, 1), dr = evenA(MONASH.roll, 2);
  return { table: MONASH, f0, r0, cl: fitSurface(MONASH.cl, f0, r0), cd: fitSurface(MONASH.cd, f0, r0),
    clYaw: (y) => 1 + ay * y * y, cdYaw: (y) => 1 + dy * y * y, clRoll: (r) => 1 + ar * r * r, cdRoll: (r) => 1 + dr * r * r };
}

// Ride heights (mm) at speed v (m/s) and acceleration ax (m/s², + forward), from downforce and
// pitch load transfer on the springs and tyres. Anti-dive / anti-squat carry their share of the
// load transfer through the links, so it does not squash the springs. Assumed: linear springs and
// tyres, aero balance fixed, no bump stops, ride height changes do not feed back into downforce.
export function rideHeights(car, cond, f0, r0, v, ax, clMul = 1) {
  const d = derive(car, cond), kt = car.tyre_kv * 1000, ride = (k) => (k * kt) / (k + kt);
  const kf = 2 * ride(car.wheel_rate_f * 1000), kr = 2 * ride(car.wheel_rate_r * 1000);
  const down = d.qcl * clMul * v * v, lt = (d.m * ax * d.h) / d.L;
  const anti = ax < 0 ? 1 - car.anti_dive / 100 : 1 - car.anti_squat / 100;
  const dF = down * d.ab - lt * (ax < 0 ? anti : 1), dR = down * (1 - d.ab) + lt * (ax > 0 ? anti : 1);
  return [f0 - (1000 * dF) / kf, r0 - (1000 * dR) / kr];
}
