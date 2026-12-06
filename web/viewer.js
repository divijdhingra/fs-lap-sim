// Results Viewer: what each run-file channel is, and how to show it.
//
// A run file (backends.js) stores channels in SI units under short names
// (vCar, gLat, PBatt...). This table gives each a plain label, a group and the
// unit it is shown in. Any simulator, including a future Simulink model, only has
// to write a run file: channels it names here are labelled; channels this table
// does not know still appear, under "Other", in the unit their file states.

export const INFO = {
  vCar: ["Speed", "Vehicle", "km/h", 3.6], gLat: ["Cornering acceleration", "Vehicle", "g", 1 / 9.81], gLong: ["Braking (−) / accelerating (+)", "Vehicle", "g", 1 / 9.81],
  tLap: ["Lap time so far", "Vehicle", "s", 1], vCarPython: ["Speed, Python's own lap", "Vehicle", "km/h", 3.6], tLapPython: ["Lap time so far, Python's own lap", "Vehicle", "s", 1],
  cRaceLine: ["Racing line curvature", "Line", "1/m", 1], xCar: ["Position x", "Line", "m", 1], yCar: ["Position y", "Line", "m", 1],
  aSteer: ["Steering angle", "Steering and tyres", "deg", 1], aSlipF: ["Front slip angle", "Steering and tyres", "deg", 1], aSlipR: ["Rear slip angle", "Steering and tyres", "deg", 1],
  rSlipRatio: ["Slip ratio", "Steering and tyres", "%", 1], rGripUsedF: ["Front grip used", "Steering and tyres", "%", 100], rGripUsedR: ["Rear grip used", "Steering and tyres", "%", 100],
  FzFL: ["Tyre load FL", "Tyre loads", "N", 1], FzFR: ["Tyre load FR", "Tyre loads", "N", 1], FzRL: ["Tyre load RL", "Tyre loads", "N", 1], FzRR: ["Tyre load RR", "Tyre loads", "N", 1],
  PBatt: ["Battery power", "Power", "kW", 1e-3], PBattTBReSim: ["Power, team sim (no losses)", "Power", "kW", 1e-3], PBattAvail: ["Most battery power available", "Power", "kW", 1e-3],
  MMotor: ["Motor torque", "Power", "N·m", 1], rSoC: ["Battery charge", "Power", "%", 1],
  TBatt: ["Battery temperature", "Temperatures", "°C", 1], TMotor: ["Motor temperature", "Temperatures", "°C", 1], TTyreF: ["Front tyre temperature", "Temperatures", "°C", 1], TTyreR: ["Rear tyre temperature", "Temperatures", "°C", 1],
  aRoll: ["Body roll", "Body", "deg", 1], aCamberFO: ["Front outside camber", "Body", "deg", 1], aCamberRO: ["Rear outside camber", "Body", "deg", 1], MzTV: ["Torque vectoring moment", "Body", "N·m", 1],
};
const UNIT_TEXT = { "m/s": "m/s", "m/s^2": "m/s²", W: "W", degC: "°C", "N.m": "N·m", "-": "" };
export const info = (name, fileUnit) => INFO[name] ? { name, label: INFO[name][0], group: INFO[name][1], unit: INFO[name][2], k: INFO[name][3] }
  : { name, label: name, group: "Other", unit: UNIT_TEXT[fileUnit] ?? fileUnit ?? "", k: 1 };

export const QUICK = [
  ["Speed + g", ["vCar", "vCarPython", "gLat", "gLong"]],
  ["Power", ["PBatt", "PBattTBReSim", "PBattAvail", "MMotor"]],
  ["Tyre loads", ["FzFL", "FzFR", "FzRL", "FzRR"]],
  ["Grip used", ["rGripUsedF", "rGripUsedR"]],
  ["Steering + slip", ["aSteer", "aSlipF", "aSlipR", "rSlipRatio"]],
  ["Temperatures", ["TBatt", "TMotor", "TTyreF", "TTyreR"]],
  ["Body + camber", ["aRoll", "aCamberFO", "aCamberRO", "MzTV"]],
];

// Put a channel on an even time grid (step dt) using the run's own time channel.
export function onTime(t, y, dt, n) {
  const out = new Array(n).fill(NaN); let j = 0;
  for (let i = 0; i < n; i++) {
    const ti = i * dt; while (j < t.length - 2 && t[j + 1] < ti) j++;
    if (ti > t[t.length - 1]) break;
    const f = (ti - t[j]) / ((t[j + 1] - t[j]) || 1); out[i] = y[j] + (y[j + 1] - y[j]) * Math.min(1, Math.max(0, f));
  }
  return out;
}
