// Suspension forces and kinematics for a double-wishbone, pushrod corner.
//
// Geometry: a GENERIC Formula Student layout chosen for this tool (not any team's
// car). Points are in millimetres in car axes: x forward from that axle's line,
// y to the left from the car's centre line, z up from the ground. Outboard points
// are given relative to the wheel centre (dy measured inwards), so the layout
// follows the track width and tyre radius set on the page. Right-hand corners
// are mirror images of the left.
//
// Kinematics: the upright is a rigid body held by five links (two arms of each
// wishbone meet at a ball joint, plus the tie rod or toe link). For a given wheel
// travel and rack travel the upright's position is found by Newton's method.
//
// Forces: the tyre force at the contact patch is carried by six links, each a
// rod that can only pull or push along its length (a two-force member): upper
// wishbone front and rear arms, lower wishbone front and rear arms, pushrod, and
// tie rod / toe link. Six equations (forces and moments in x, y, z) give the six
// link forces. Assumed: the pushrod acts on the upright close to the lower ball
// joint (in a real car it often sits on the lower wishbone, which then also bends),
// joints have no friction, and the wheel bearing and upright are rigid.
// Positive force = tension (the link pulls), negative = compression (it pushes).

export const LINKS = ["UWB front", "UWB rear", "LWB front", "LWB rear", "Pushrod", "Tie rod"];
export const LINKS_REAR = ["UWB front", "UWB rear", "LWB front", "LWB rear", "Pushrod", "Toe link"];

export const GENERIC = {
  front: { ubj: [-8, 80, 310], lbj: [0, 60, 105], tro: [-70, 70, 150], pro: [0, 85, 125],
    uwbF: [150, 270, 295], uwbR: [-150, 280, 285], lwbF: [150, 220, 115], lwbR: [-150, 225, 110], tri: [-65, 230, 150], pri: [-10, 250, 470] },
  rear: { ubj: [5, 80, 300], lbj: [0, 60, 100], tro: [-80, 70, 160], pro: [0, 85, 120],
    uwbF: [150, 290, 290], uwbR: [-150, 300, 285], lwbF: [180, 230, 110], lwbR: [-150, 240, 105], tri: [-90, 250, 160], pri: [0, 260, 460] },
};

// ---- small vector helpers ----
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => mul(a, 1 / (norm(a) || 1));
function rot(rv) {                       // rotation matrix from a rotation vector (Rodrigues)
  const th = norm(rv); if (th < 1e-12) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const [x, y, z] = mul(rv, 1 / th), c = Math.cos(th), s = Math.sin(th), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s], [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
}
const apply = (R, p) => [dot(R[0], p), dot(R[1], p), dot(R[2], p)];
export function solve(A, b) {           // Gaussian elimination with partial pivoting
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    if (Math.abs(M[c][c]) < 1e-12) return null;
    for (let r = c + 1; r < n; r++) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
  }
  const x = new Array(n);
  for (let r = n - 1; r >= 0; r--) { let s = M[r][n]; for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k]; x[r] = s / M[r][r]; }
  return x;
}

// Build one left-hand corner at its static position from the car's figures (SI in, mm out).
export function corner(axle, car) {
  const g = GENERIC[axle], halfT = (axle === "front" ? car.track_f : car.track_r) * 500, R = car.tyre_radius * 1000;
  const cam = ((axle === "front" ? car.camber_f : car.camber_r) * Math.PI) / 180;      // negative = top leans in
  const wc = [0, halfT, R], cp0 = [0, halfT, 0];
  // outboard points: relative to the wheel centre, then leaned by the static camber about the contact patch
  // (negative camber moves a left wheel's top towards -y, the car's centre line)
  const lean = (p) => { const d = sub(p, cp0), c = Math.cos(-cam), s = Math.sin(-cam); return add(cp0, [d[0], d[1] * c - d[2] * s, d[1] * s + d[2] * c]); };
  const ob = (q) => lean([q[0], halfT - q[1], q[2]]);
  const up = { ubj: ob(g.ubj), lbj: ob(g.lbj), tro: ob(g.tro), pro: ob(g.pro), wc: lean(wc), axis: unit(sub(lean([0, halfT + 100, R]), lean(wc))) };
  const ch = { uwbF: g.uwbF, uwbR: g.uwbR, lwbF: g.lwbF, lwbR: g.lwbR, tri: g.tri, pri: g.pri };
  return { axle, R, halfT, up, ch, pose: { rv: [0, 0, 0], t: [0, 0, 0] } };
}

// Where the upright's points are for a pose (rotation about the static wheel centre, then a shift).
function placed(c, pose) {
  const Rm = rot(pose.rv), o = c.up.wc, P = (p) => add(add(apply(Rm, sub(p, o)), o), pose.t);
  return { ubj: P(c.up.ubj), lbj: P(c.up.lbj), tro: P(c.up.tro), pro: P(c.up.pro), wc: P(c.up.wc), axis: apply(Rm, c.up.axis) };
}

// Upright position for a wheel travel (mm, + = bump, wheel moves up towards the body) and rack travel (mm, + = left).
export function pose(c, bump, rack = 0) {
  const tri = add(c.ch.tri, [0, rack, 0]), L = (a, b) => norm(sub(a, b));
  const s0 = placed(c, { rv: [0, 0, 0], t: [0, 0, 0] });
  const len = [L(s0.ubj, c.ch.uwbF), L(s0.ubj, c.ch.uwbR), L(s0.lbj, c.ch.lwbF), L(s0.lbj, c.ch.lwbR), L(s0.tro, c.ch.tri)];
  const res = (q) => { const p = placed(c, { rv: q.slice(0, 3), t: q.slice(3) });
    return [L(p.ubj, c.ch.uwbF) - len[0], L(p.ubj, c.ch.uwbR) - len[1], L(p.lbj, c.ch.lwbF) - len[2], L(p.lbj, c.ch.lwbR) - len[3], L(p.tro, tri) - len[4], p.wc[2] - (s0.wc[2] + bump)]; };
  let q = [...c.pose.rv, ...c.pose.t];
  for (let it = 0; it < 30; it++) {
    const r = res(q); if (Math.max(...r.map(Math.abs)) < 1e-7) break;
    const J = r.map(() => new Array(6));
    for (let k = 0; k < 6; k++) { const h = k < 3 ? 1e-6 : 1e-4, qq = [...q]; qq[k] += h; const r2 = res(qq); for (let i = 0; i < 6; i++) J[i][k] = (r2[i] - r[i]) / h; }
    const dq = solve(J, r.map((x) => -x)); if (!dq) break;
    q = q.map((x, k) => x + dq[k]);
  }
  c.pose = { rv: q.slice(0, 3), t: q.slice(3) };
  return { ...placed(c, c.pose), tri };
}

// Wheel angles and steering-axis figures for a placed upright (left-hand corner).
export function angles(c, p) {
  const a = p.axis, deg = 180 / Math.PI;
  const down = unit(sub([0, 0, -1], mul(a, -a[2]))), cp = add(p.wc, mul(down, c.R));
  const k = sub(p.ubj, p.lbj), tg = p.lbj[2] / (p.lbj[2] - p.ubj[2]), gnd = add(p.lbj, mul(k, tg));
  // roll centre: front view, instant centre of the two wishbones, line from the contact patch through it to the centre line
  const yz = (q) => [q[1], q[2]], mid = (u, v) => [(u[1] + v[1]) / 2, (u[2] + v[2]) / 2];
  const l1 = [mid(c.ch.uwbF, c.ch.uwbR), yz(p.ubj)], l2 = [mid(c.ch.lwbF, c.ch.lwbR), yz(p.lbj)];
  const ic = intersect(l1, l2);
  let rc = null;
  if (ic) { const t = (0 - cp[1]) / (ic[0] - cp[1]); rc = cp[2] + t * (ic[1] - cp[2]); }
  return { camber: -Math.atan2(a[2], a[1]) * deg, toe: Math.atan2(a[0], a[1]) * deg, kpi: Math.atan2(p.lbj[1] - p.ubj[1], p.ubj[2] - p.lbj[2]) * deg,
    caster: Math.atan2(p.lbj[0] - p.ubj[0], p.ubj[2] - p.lbj[2]) * deg, scrub: cp[1] - gnd[1], trail: gnd[0] - cp[0], rc, ic, cp, halfTrack: cp[1] };
}
function intersect([a1, a2], [b1, b2]) {
  const d1 = [a2[0] - a1[0], a2[1] - a1[1]], d2 = [b2[0] - b1[0], b2[1] - b1[1]], den = d1[0] * d2[1] - d1[1] * d2[0];
  if (Math.abs(den) < 1e-9) return null;
  const t = ((b1[0] - a1[0]) * d2[1] - (b1[1] - a1[1]) * d2[0]) / den;
  return [a1[0] + t * d1[0], a1[1] + t * d1[1]];
}

// The six links as [outboard point, inboard point] for a placed upright.
export function links(c, p) {
  return [[p.ubj, c.ch.uwbF], [p.ubj, c.ch.uwbR], [p.lbj, c.ch.lwbF], [p.lbj, c.ch.lwbR], [p.pro, c.ch.pri], [p.tro, p.tri || c.ch.tri]];
}

// Link forces (N, + = tension) for a tyre force F = [Fx, Fy, Fz] (N, car axes) at the contact patch.
export function linkForces(c, p, F, cp) {
  const L = links(c, p), m = (v) => mul(v, 1e-3);          // lever arms in metres
  const A = [[], [], [], [], [], []];
  L.forEach(([o, i], k) => {
    const u = unit(sub(i, o)), M = cross(m(o), u);
    for (let r = 0; r < 3; r++) { A[r][k] = u[r]; A[r + 3][k] = M[r]; }
  });
  const Mt = cross(m(cp), F);
  return solve(A, [-F[0], -F[1], -F[2], -Mt[0], -Mt[1], -Mt[2]]);
}

// Pushrod motion ratio: wheel travel per mm of pushrod length change, by a small bump either way.
export function motionRatio(c, rack = 0) {
  const keep = { ...c.pose }, len = (b) => { const p = pose(c, b, rack); return norm(sub(p.pro, c.ch.pri)); };
  const mr = 2 / Math.abs(len(1) - len(-1));
  c.pose = keep;
  return mr;
}
