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
