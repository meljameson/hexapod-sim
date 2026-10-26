import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as P from '../src/params.js';
import { buildPath } from '../src/path.js';
import {
  makeHexapod, neutralHeave, legLengths, legForces, forwardKinematics, rotZYX, ballConeLimitDeg,
} from '../src/hexapod.js';
import { simulate, sectionClearance } from '../src/machine.js';
import { estimate } from '../src/sensors.js';

const D2R = Math.PI / 180;
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
const cfg = (over = {}) => ({
  path: P.PATH, hexapod: P.HEXAPOD_PRESETS.current, actuator: P.ACTUATOR, machine: P.MACHINE,
  loads: P.LOADS, gait: P.GAIT, ballJoint: P.BALL_JOINT, sensors: P.SENSORS, ...over,
});

test('Kenny original geometry: radius 0.25 m, 45°/75° base pairs', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.original2023);
  for (const b of hex.B) near(Math.hypot(b[0], b[1]) * 0.0254, 0.25, 1e-3, 'base radius');
  const [b0, b1] = [hex.B[0], hex.B[1]].map((b) => Math.atan2(b[1], b[0]) / D2R);
  near(b1 - b0, 75, 1e-9, 'pair gap');
});

test('IK at rest: six equal legs at the retracted length', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.current);
  const Lmin = P.legLimits().min;
  const h = neutralHeave(hex, Lmin);
  const L = legLengths(hex, { R: rotZYX(0, 0, 0), D: [0, 0, h] });
  for (const l of L) near(l, Lmin, 1e-3, 'leg');
});

test('current geometry leans ~10° off axis when retracted (propulsion review θ = 80°)', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.current);
  const Lmin = P.legLimits().min;
  near(Math.asin(hex.offsets[0] / Lmin) / D2R, 10.3, 0.2, 'tilt');
});

test('IK -> FK round trip within 0.1 mm', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.current);
  const truth = [0.3, -0.2, 23.5, 3 * D2R, -1 * D2R, 0.5 * D2R];
  const L = legLengths(hex, { R: rotZYX(truth[3], truth[4], truth[5]), D: truth.slice(0, 3) });
  const fk = forwardKinematics(hex, L, [0, 0, 23, 0, 0, 0]);
  assert.ok(fk.converged);
  for (let i = 0; i < 3; i++) near(fk.a[i], truth[i], 0.1 / 25.4, 'position');
  for (let i = 3; i < 6; i++) near(fk.a[i], truth[i], 1e-5, 'angle');
});

test('pure thrust splits equally across the legs', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.current);
  const pose = { R: rotZYX(0, 0, 0), D: [0, 0, neutralHeave(hex, 22)] };
  const f = legForces(hex, pose, [0, 0, 6000], [0, 0, 0]);
  for (const x of f) near(x, f[0], 1e-6, 'share');
  assert.ok(f[0] > 1000 && f[0] < 1020);
});

test('torque + thrust at full retraction: ~3.33 kip on three legs', () => {
  const hex = makeHexapod(P.HEXAPOD_PRESETS.current);
  const pose = { R: rotZYX(0, 0, 0), D: [0, 0, neutralHeave(hex, P.legLimits().min)] };
  const f = legForces(hex, pose, [0, 0, P.LOADS.thrust], [0, 0, P.LOADS.cutterTorque * 12]);
  near(Math.max(...f) / 1000, 3.33, 0.08, 'peak leg kip');
});

test('ball-joint cone limit ≈ 18°', () => near(ballConeLimitDeg(P.BALL_JOINT), 18.4, 0.3, 'cone'));

test('dig path matches PDB slide 27', () => {
  const path = buildPath(P.PATH);
  near(path.poseAt(path.entryS).z, 0, 1e-9, 'entry on reference line');
  near(path.poseAt(path.entryS).heading / D2R, -10, 1e-9, 'entry angle');
  near(path.poseAt(path.exitS).z, 0, 1e-6, 'exit on reference line');
  near(path.poseAt(path.exitS).heading / D2R, 15, 1e-9, 'exit angle');
  near(path.poseAt(path.exitS).x - path.poseAt(path.entryS).x, 1181.10, 1e-6, 'span');
  const minZ = Math.min(...Array.from({ length: 400 }, (_, i) => path.poseAt(path.length * i / 399).z));
  near(minZ, -50, 1e-6, 'bottom depth');
  near(1 / path.segs[1].k, 1200, 1e-9, 'radius');
});

test('rigid 13.7 ft machine needs R ≥ ~361 ft (≈2.2° over its length)', () => {
  const R = 4331;
  const path = buildPath({ ...P.PATH, radius: R, depth: 200, span: 6000 });
  const s0 = path.segs[1].s0 + 10;
  const c = sectionClearance(path, s0, s0 + P.MACHINE.totalLength, P.MACHINE);
  near(c.margin, 0, 0.02, 'clearance margin at the limit');
  near(P.MACHINE.totalLength / R / D2R, 2.17, 0.02, 'heading change over machine');
});

test('gait advances the head to the exit; duty and timing are tracked', () => {
  const sim = simulate(cfg());
  const last = sim.samples[sim.samples.length - 1];
  near(last.head, sim.path.exitS, 1e-6, 'head at exit');
  assert.ok(!sim.summary.stuck);
  near(sim.summary.maxStroke, P.ACTUATOR.stroke, 0.05, 'straight-run stroke');
  const timesOk = sim.samples.every((s, i) => i === 0 || s.t >= sim.samples[i - 1].t);
  assert.ok(timesOk, 'time monotone');
  for (const s of sim.samples) {
    for (const L of s.legs) assert.ok(L >= sim.summary.legLimits.min - 1e-6 && L <= sim.summary.legLimits.max + 1e-6);
  }
  assert.ok(sim.summary.peakDuty > P.ACTUATOR.dutyOnFraction, 'dig schedule exceeds 20 % duty');
  near(sim.summary.totalTime / 3600, 5.83, 0.5, 'close to PROP 5:50');
});

test('estimator: FK converges every step; sonde fixes bound lateral error', () => {
  const c = cfg({ sensors: { ...P.SENSORS, sonde: { ...P.SENSORS.sonde, enabled: true } } });
  const sim = simulate(c);
  const est = estimate(sim, c);
  assert.ok(est.per.every((p) => p.fkConverged));
  assert.ok(Math.max(...est.per.map((p) => Math.abs(p.navErr.lateral))) < 24);
});

test('happy path meets the competition rules with machine margin', () => {
  const sim = simulate(cfg({ path: P.PATH_PRESETS.happy }));
  const s = sim.summary;
  assert.ok(s.crownDepth > P.RULES.minCrownDepth, `crown ${s.crownDepth}`);
  assert.ok(s.chainage > P.RULES.turnAfterChainage && s.maxTurn >= P.RULES.minTurnDeg, `turn ${s.maxTurn}`);
  assert.ok(s.peakArticulation <= 2.05, `articulation ${s.peakArticulation}`);
  assert.ok(s.minClearRear > 0, `rear clearance ${s.minClearRear}`);
});

test('PDB slide 27 path: crown 0.96 m, 15° largest turn', () => {
  const s = simulate(cfg()).summary;
  near(s.crownDepth / 39.3701, 0.955, 0.01, 'crown m');
  near(s.maxTurn, 15, 1e-6, 'turn');
});
