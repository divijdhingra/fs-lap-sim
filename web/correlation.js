// Correlation rating: how closely a simulated trace matches a logged one.
//
// Method after ISO/TS 18571 ("Road vehicles: objective rating metric for
// non-ambiguous signals"). The overall rating R runs from 0 (no match) to 1
// (identical) and is a weighted mix of four sub-scores:
//   corridor  0.4  does the sim stay inside a band around the logged trace?
//   phase     0.2  is the sim early or late (shifted along the lap)?
//   magnitude 0.2  are the sizes right once the shift is removed?
//   slope     0.2  does it rise and fall the same way?
// Corridor widths (5% inner, 50% outer, of the logged peak, exponent 2) and the
// weights are from the 2023 draft's Tables 6.1 and 6.2. The phase, magnitude and
// slope limits below are the 2014 edition's published values.
//
// Simplifications (stated on the page too):
// - Magnitude and slope are compared after removing one overall shift, not
//   after the standard's dynamic time warping.
// - Grades use the cut-offs widely quoted for the 2014 edition. Check them
//   against the team's copy of the current edition before relying on them.

const P = { a0: 0.05, b0: 0.5, kZ: 2, epsP: 0.2, kP: 1, epsM: 0.5, kM: 1, epsS: 2.0, kS: 1, w: { Z: 0.4, P: 0.2, M: 0.2, S: 0.2 } };

export const GRADES = [
  { name: "Excellent", min: 0.94, cls: "g-ex" },
  { name: "Good", min: 0.80, cls: "g-good" },
  { name: "Okay", min: 0.58, cls: "g-ok" },
  { name: "Poor", min: -Infinity, cls: "g-poor" },
];
export const grade = (R) => GRADES.find((g) => R > g.min) || GRADES.at(-1);

const clamp01 = (x) => Math.max(0, Math.min(1, x));
const norm = (a) => Math.sqrt(a.reduce((s, x) => s + x * x, 0));
const diff = (a) => a.slice(1).map((x, i) => x - a[i]);

// Corridor score: 1 inside the inner band, 0 outside the outer one, a curve between.
function corridor(T, C) {
  const tn = Math.max(...T.map(Math.abs)) || 1, di = P.a0 * tn, dO = P.b0 * tn;
  let s = 0;
  for (let i = 0; i < T.length; i++) {
    const d = Math.abs(C[i] - T[i]);
    s += d <= di ? 1 : d >= dO ? 0 : ((dO - d) / (dO - di)) ** P.kZ;
  }
  return s / T.length;
}

// Best shift of C against T (in samples, within the allowed window), by cross-correlation.
function bestShift(T, C) {
  const n = T.length, maxLag = Math.floor(P.epsP * n);
  const mt = T.reduce((a, b) => a + b, 0) / n, mc = C.reduce((a, b) => a + b, 0) / n;
  let best = 0, bestR = -Infinity;
  for (let lag = -maxLag; lag <= maxLag; lag++) {
    let sxy = 0, sxx = 0, syy = 0;
    for (let i = Math.max(0, -lag); i < Math.min(n, n - lag); i++) {
      const x = T[i] - mt, y = C[i + lag] - mc;
      sxy += x * y; sxx += x * x; syy += y * y;
    }
    const r = sxy / Math.sqrt(sxx * syy || 1);
    if (r > bestR + 1e-12 || (Math.abs(r - bestR) <= 1e-12 && Math.abs(lag) < Math.abs(best))) { bestR = r; best = lag; }
  }
  return best;
}

// Rate sim trace C against logged trace T (same sampling). Returns R, grade and sub-scores.
export function rate(T, C) {
  const n = Math.min(T.length, C.length);
  T = T.slice(0, n); C = C.slice(0, n);
  const Z = corridor(T, C);
  const lag = bestShift(T, C);
  const Ep = clamp01(((P.epsP - Math.abs(lag) / n) / P.epsP) ** P.kP);
  // overlap after removing the shift
  const i0 = Math.max(0, -lag), i1 = Math.min(n, n - lag);
  const Ts = T.slice(i0, i1), Cs = C.slice(i0 + lag, i1 + lag);
  const eM = norm(Cs.map((c, i) => c - Ts[i])) / (norm(Ts) || 1);
  const Em = clamp01(((P.epsM - eM) / P.epsM) ** P.kM);
  const dT = diff(Ts), dC = diff(Cs);
  const eS = norm(dC.map((c, i) => c - dT[i])) / (norm(dT) || 1);
  const Es = clamp01(((P.epsS - eS) / P.epsS) ** P.kS);
  const R = P.w.Z * Z + P.w.P * Ep + P.w.M * Em + P.w.S * Es;
  return { R, grade: grade(R), Z, P: Ep, M: Em, S: Es, shift: lag };
}
