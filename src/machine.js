// Whole-route simulation of the two-section machine: sections ride the path as rigid
// chords, the hexapod pose is the transform between them, and an inchworm gait
// (rear grip → extend/cut, front grip → retract) advances it. World frame: x forward,
// y left, z up (inches).

import { buildPath } from './path.js';
import {
  v, m3, makeHexapod, neutralHeave, legLengths, legForces, jointAngles, ballConeLimitDeg, eulerZYX,
} from './hexapod.js';
import { legLimits } from './params.js';

const D2R = Math.PI / 180;
const SAMPLES_PER_STROKE = 16;


const pointAt = (path, s) => { const p = path.poseAt(s); return [p.x, 0, p.z]; };

// Rigid section whose axis is the chord between path points sTail and sHead.
// Returns its rotation (columns = section X, Y, Z in world) and the origin point.
export function sectionFrame(path, sTail, sHead, rollRad, originS) {
  const a = pointAt(path, sTail), b = pointAt(path, sHead);
  const z = v.unit(v.sub(b, a));
  const y0 = [-z[2], 0, z[0]];          // up-normal in the vertical plane
  const x0 = v.cross(y0, z);            // machine left
  const c = Math.cos(rollRad), s = Math.sin(rollRad);
  const x = v.add(v.scale(x0, c), v.scale(y0, s));
  const y = v.add(v.scale(y0, c), v.scale(x0, -s));
  return { R: m3.fromCols(x, y, z), origin: pointAt(path, originS) };
}

// Largest offset of the path centreline from a section's chord, versus diametral clearance.
export function sectionClearance(path, sTail, sHead, machine) {
  const a = pointAt(path, sTail), b = pointAt(path, sHead);
  const u = v.unit(v.sub(b, a));
  let dev = 0;
  for (let i = 1; i < 12; i++) {
    const q = v.sub(pointAt(path, sTail + (sHead - sTail) * i / 12), a);
    dev = Math.max(dev, v.norm(v.sub(q, v.scale(u, v.dot(q, u)))));
  }
  const clearance = machine.cutDiameter - machine.od;
  return { sagitta: dev, margin: clearance - dev };
}

// Section frames and hexapod pose with the rear plate at path station sB and the front
// plate at sP.
export function machinePose(path, hex, M, roll, sB, sP) {
  const rear = sectionFrame(path, sB - M.rearLength, sB, roll, sB);
  const front = sectionFrame(path, sP, sP + M.frontLength, roll, sP);
  const RrT = m3.T(rear.R);
  const pose = { R: m3.mul(RrT, front.R), D: m3.mulV(RrT, v.sub(front.origin, rear.origin)) };
  return { rear, front, pose, L: legLengths(hex, pose) };
}

export function simulate(cfg) {
  const path = buildPath(cfg.path);
  const hex = makeHexapod(cfg.hexapod);
  const lim = legLimits(cfg.actuator);
  const { machine: M, loads, gait, actuator: act } = cfg;
  const roll = gait.rollDeg * D2R;
  const coneLimit = ballConeLimitDeg(cfg.ballJoint);
  const lo = lim.min + gait.strokeMargin, hi = lim.max - gait.strokeMargin;
  const maxTravel = act.stroke;

  const posePair = (sB, sP) => machinePose(path, hex, M, roll, sB, sP);
  // Largest x in [a, b] with ok(x) true, assuming ok is true at a and monotone.
  const bisect = (a, b, ok) => {
    if (ok(b)) return b;
    for (let i = 0; i < 40; i++) { const m = (a + b) / 2; if (ok(m)) a = m; else b = m; }
    return a;
  };

  const samples = [];
  let t = 0, sP = path.entryS - M.frontLength;
  let sB = sP - bisect(neutralHeave(hex, lo), neutralHeave(hex, hi),
    (h) => Math.min(...posePair(sP - h, sP).L) <= lo) ;
  let cycle = 0, stuck = false;
  const strokes = [];

  const record = (phase, grips, on) => {
    const { rear, front, pose, L } = posePair(sB, sP);
    const zf = m3.col(pose.R, 2);
    let F = [0, 0, 0], Mo = [0, 0, 0];
    if (phase === 'extend') { F = v.scale(zf, loads.thrust); Mo = v.scale(zf, loads.cutterTorque * 12); }
    if (phase === 'retract') F = v.scale(zf, -loads.rearDrag);
    const forces = legForces(hex, pose, F, Mo);
    const ja = jointAngles(hex, pose);
    const zr = m3.col(rear.R, 2), zfw = m3.col(front.R, 2);
    const s = {
      t, phase, cycle, grips, actuatorsOn: on,
      sB, sP, head: sP + M.frontLength,
      rear, front, pose, euler: eulerZYX(pose.R),
      legs: L, forces,
      jointMax: Math.max(...ja.map((j) => Math.max(j.base, j.platform))),
      articulation: Math.acos(Math.min(1, v.dot(zr, zfw))) / D2R,
      clearRear: sectionClearance(path, sB - M.rearLength, sB, M),
      clearFront: sectionClearance(path, sP, sP + M.frontLength, M),
      curvature: path.poseAt(sP).curvature,
    };
    samples.push(s);
    return s;
  };

  const speedAt = (forceLb) => act.speedNoLoad
    - (act.speedNoLoad - act.speedFullLoad) * Math.min(1, Math.abs(forceLb) / act.ratedDynamic);

  record('start', { front: false, rear: true }, false);
  while (sP + M.frontLength < path.exitS - 1e-6) {
    cycle++;
    // Extend: rear gripped, front advances while cutting until the longest leg reaches its
    // limit. Steering differentials therefore shorten the usable stroke in the curves.
    const s0 = sP;
    const sEnd = bisect(s0, Math.min(s0 + maxTravel, path.exitS - M.frontLength),
      (x) => Math.max(...posePair(sB, x).L) <= hi);
    const travel = sEnd - s0;
    if (travel < 0.05) { stuck = true; break; }
    for (let k = 1; k <= SAMPLES_PER_STROKE; k++) {
      const prevP = sP;
      sP = s0 + travel * k / SAMPLES_PER_STROKE;
      const last = samples[samples.length - 1];
      const peak = Math.max(...last.forces.map(Math.abs));
      t += (sP - prevP) / Math.min(gait.cutAdvanceRate, speedAt(peak));
      record('extend', { front: false, rear: true }, true);
    }
    // Hand-off: front grips, rear releases.
    t += gait.gripperSwapTime;
    record('swap', { front: true, rear: false }, false);
    // Retract: front gripped, rear pulled up until the shortest leg reaches its limit.
    // Cubic Hermite ease (zero end slopes), per Kenny §III-A.
    const b0 = sB;
    const pull = bisect(b0, b0 + maxTravel, (x) => Math.min(...posePair(x, sP).L) >= lo) - b0;
    // The eased profile peaks at 1.5x its mean speed; size the phase so the peak is achievable.
    const dur = 1.5 * pull / speedAt(loads.rearDrag / 6);
    for (let k = 1; k <= SAMPLES_PER_STROKE; k++) {
      const u = k / SAMPLES_PER_STROKE;
      sB = b0 + pull * (3 * u * u - 2 * u * u * u);
      t += dur / SAMPLES_PER_STROKE;
      record('retract', { front: true, rear: false }, true);
    }
    t += gait.gripperSwapTime;
    record('swap', { front: false, rear: true }, false);
    strokes.push({ cycle, s: s0 + M.frontLength, advance: travel });
  }

  // Rolling actuator duty over the datasheet window.
  const W = act.dutyWindow;
  const onCum = [0];
  for (let i = 1; i < samples.length; i++) {
    onCum.push(onCum[i - 1] + (samples[i].actuatorsOn ? samples[i].t - samples[i - 1].t : 0));
  }
  let j = 0;
  for (let i = 0; i < samples.length; i++) {
    while (samples[j].t < samples[i].t - W) j++;
    samples[i].duty = (onCum[i] - onCum[j]) / W;
  }

  const legsMin = Math.min(...samples.map((s) => Math.min(...s.legs)));
  const legsMax = Math.max(...samples.map((s) => Math.max(...s.legs)));
  // Competition-rule quantities.
  const depths = Array.from({ length: 400 }, (_, i) => -path.poseAt(path.entryS + (path.exitS - path.entryS) * i / 399).z);
  const crownDepth = Math.max(...depths) - M.cutDiameter / 2;
  const maxTurn = Math.max(0, ...path.segs.filter((g) => g.k !== 0).map((g) => g.len * g.k)) / D2R;

  const summary = {
    crownDepth, maxTurn, chainage: path.exitS - path.entryS,
    cycles: cycle,
    totalTime: t,
    activeTime: onCum[onCum.length - 1],
    routeLength: path.exitS - path.entryS,
    strokes, stuck,
    minStroke: Math.min(...strokes.map((x) => x.advance)),
    maxStroke: Math.max(...strokes.map((x) => x.advance)),
    peakArticulation: Math.max(...samples.map((s) => s.articulation)),
    peakLegForce: Math.max(...samples.map((s) => Math.max(...s.forces.map(Math.abs)))),
    minClearRear: Math.min(...samples.map((s) => s.clearRear.margin)),
    minClearFront: Math.min(...samples.map((s) => s.clearFront.margin)),
    maxJoint: Math.max(...samples.map((s) => s.jointMax)),
    coneLimit,
    legsMin, legsMax, legLimits: lim,
    peakDuty: Math.max(...samples.map((s) => s.duty)),
  };
  return { path, hex, samples, summary, cfg, roll };
}
