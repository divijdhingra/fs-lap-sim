// Backends: the simulators the page can run on.
//
// The page talks to every simulator through the same three calls, so a new
// simulator only needs a new adapter, never a new page:
//   describe()     -> { name, version, capabilities: [...] }
//   run(request)   -> a run file (see toRunFile below)
//   cancel(id)     -> stop a run
// The Python engine runs inside this page. The team's MATLAB sim and Simulink
// model will run behind a small server on the teammate's own PC
// (http://localhost:8765), which lives in a separate private repository so no
// team data reaches this public site.
//
// Capabilities say what a backend can work out. Views that need a capability
// the chosen backend lacks are greyed out with the reason, rather than showing
// numbers that do not exist. A missing capability can be borrowed from the
// Python engine by chaining (for example the MATLAB sim's speed trace through Python's
// battery and heat model).

export const CAPS = {
  lap: "Lap time and speed trace",
  corners: "Per-corner speeds and time",
  energy: "Battery energy and state of charge",
  thermal: "Battery and motor heating, power cut-back",
  tyre_temp: "Tyre temperature and wear",
  suspension: "Springs, dampers and road bumps",
  optimal_lap: "Optimal-control lap (driver line and inputs solved together)",
  realtime: "Real time, for the driver-in-the-loop simulator",
};

export const LOCAL_SERVER = "http://localhost:8765";

export const BACKENDS = [
  { id: "python", name: "Python engine", where: "Runs in this page", stage: "Available now", local: false,
    caps: ["lap", "corners", "energy", "thermal", "tyre_temp", "suspension"] },
  { id: "matlab", name: "Team MATLAB sim", where: "Local server on a team PC, private repo", stage: "Available on team PCs", local: true,
    caps: ["lap", "corners", "optimal_lap"] },
  { id: "chain", name: "Team MATLAB lap + Python energy", where: "Local server on a team PC, private repo", stage: "Available on team PCs", local: true,
    caps: ["lap", "corners", "optimal_lap", "energy", "thermal", "tyre_temp"] },
  { id: "simulink", name: "Team Simulink model", where: "Local server on a team PC, private repo", stage: "Later, first model due February", local: true,
    caps: ["lap", "corners", "suspension", "realtime"] },
];

// Is a local backend's server answering? Times out quickly so the page never waits on it.
export async function probe(b) {
  if (!b.local) return true;
  try {
    const ctl = new AbortController(), t = setTimeout(() => ctl.abort(), 800);
    const r = await fetch(`${LOCAL_SERVER}/${b.id}/describe`, { signal: ctl.signal });
    clearTimeout(t);
    return r.ok;
  } catch { return false; }
}

// ---------- the common run file ----------
// Every run, simulated or logged, is stored the same way: a header plus a table
// of channels sampled along the lap. Stored units are SI. The telemetry column
// is filled in once we have a sample of the car's telemetry workbook, so that
// export writes a sim run in exactly that layout.
export const CHANNELS = [
  { name: "sLap", from: "s", unit: "m", meaning: "Distance along the lap", telemetry: "" },
  { name: "tLap", from: "t", unit: "s", meaning: "Time since the start of the lap", telemetry: "" },
  { name: "vCar", from: "v", unit: "m/s", meaning: "Vehicle speed", telemetry: "" },
  { name: "gLat", from: "ay", unit: "m/s^2", scale: 9.81, meaning: "Lateral acceleration", telemetry: "" },
  { name: "gLong", from: "ax", unit: "m/s^2", scale: 9.81, meaning: "Longitudinal acceleration", telemetry: "" },
  { name: "PBatt", from: "p", unit: "W", scale: 1000, meaning: "Battery power", telemetry: "" },
  { name: "TBatt", from: "batt_temp", unit: "degC", meaning: "Battery temperature", telemetry: "" },
  { name: "TMotor", from: "motor_temp", unit: "degC", meaning: "Motor temperature", telemetry: "" },
  { name: "TTyreF", from: "temp_f", unit: "degC", meaning: "Front tyre temperature", telemetry: "" },
  { name: "TTyreR", from: "temp_r", unit: "degC", meaning: "Rear tyre temperature", telemetry: "" },
  { name: "MMotor", from: "torque", unit: "N.m", meaning: "Motor shaft torque (negative = regen)", telemetry: "" },
  { name: "rGripUsedF", from: "uf", unit: "-", meaning: "Share of front tyre grip in use", telemetry: "" },
  { name: "rGripUsedR", from: "ur", unit: "-", meaning: "Share of rear tyre grip in use", telemetry: "" },
  { name: "FzFL", from: "fz_fl", unit: "N", meaning: "Tyre load, front left", telemetry: "" },
  { name: "FzFR", from: "fz_fr", unit: "N", meaning: "Tyre load, front right", telemetry: "" },
  { name: "FzRL", from: "fz_rl", unit: "N", meaning: "Tyre load, rear left", telemetry: "" },
  { name: "FzRR", from: "fz_rr", unit: "N", meaning: "Tyre load, rear right", telemetry: "" },
  { name: "aSteer", from: "steer", unit: "deg", meaning: "Steering angle at the front wheels", telemetry: "" },
  { name: "aSlipF", from: "slip_f", unit: "deg", meaning: "Front tyre slip angle", telemetry: "" },
  { name: "aSlipR", from: "slip_r", unit: "deg", meaning: "Rear tyre slip angle", telemetry: "" },
  { name: "rSlipRatio", from: "slip_ratio", unit: "%", meaning: "Driven or braked tyre slip ratio", telemetry: "" },
  { name: "aRoll", from: "roll", unit: "deg", meaning: "Body roll", telemetry: "" },
  { name: "aCamberFO", from: "cam_fo", unit: "deg", meaning: "Front outside tyre camber", telemetry: "" },
  { name: "aCamberRO", from: "cam_ro", unit: "deg", meaning: "Rear outside tyre camber", telemetry: "" },
  { name: "MzTV", from: "tv", unit: "N.m", meaning: "Torque vectoring turning moment", telemetry: "" },
];

// Turn a Python engine result into a run file. Channels the result lacks are left out.
export function toRunFile(res, meta) {
  const n = res.ch.v.length, ch = {};
  const src = { ...res.ch, s: Array.from({ length: n }, (_, i) => i * res.ds) };
  for (const c of CHANNELS) if (src[c.from]) ch[c.name] = src[c.from].map((x) => x * (c.scale || 1));
  return {
    header: { format: "fs-lap-sim run file v0", backend: meta.backend, created: new Date().toISOString(),
      track: res.track_id, lap_shown: res.shown_lap, lap_time_s: res.lap_time, car: meta.car, conditions: meta.cond,
      channels: CHANNELS.filter((c) => ch[c.name]).map(({ name, unit, meaning, telemetry }) => ({ name, unit, meaning, telemetry })) },
    channels: ch,
  };
}

// The run file as CSV: header lines start with '#', then one row per sample.
export function runFileCsv(rf) {
  const names = Object.keys(rf.channels), n = rf.channels[names[0]].length;
  const head = [`# ${rf.header.format}`, `# backend: ${rf.header.backend}`, `# track: ${rf.header.track}`, `# lap time: ${rf.header.lap_time_s.toFixed(3)} s`,
    `# created: ${rf.header.created}`, `# setup: ${JSON.stringify({ car: rf.header.car, conditions: rf.header.conditions })}`];
  const units = rf.header.channels.map((c) => c.unit);
  const rows = [names.join(","), units.join(",")];
  for (let i = 0; i < n; i++) rows.push(names.map((k) => +rf.channels[k][i].toFixed(4)).join(","));
  return head.join("\n") + "\n" + rows.join("\n") + "\n";
}
