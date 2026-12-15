// Sensor models and the on-board estimate built from them: fused leg lengths ->
// Newton–Raphson forward kinematics -> dead-reckoned head position. Compared
// against the simulated truth from machine.js.

import { forwardKinematics, rotZYX, v, m3 } from './hexapod.js';

const D2R = Math.PI / 180;

function rng(seed) {
  let a = seed >>> 0;
  const uni = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const gauss = () => Math.sqrt(-2 * Math.log(uni() + 1e-12)) * Math.cos(2 * Math.PI * uni());
  return { uni, gauss };
}

export function estimate(sim, cfg) {
  const { samples, hex, summary } = sim;
  const S = cfg.sensors, act = cfg.actuator, M = cfg.machine;
  const r = rng(S.seed);
  const Lmin = summary.legLimits.min;
  const cpi = act.hallCountsPerInch;

  // Fixed per-unit errors.
  const potShape = hex.legs.map(() => ({ period: 2 + 4 * r.uni(), phase: 2 * Math.PI * r.uni() }));
  const pitchBias = (2 * r.uni() - 1) * S.inclinometer.biasMax;
  const rollBias = (2 * r.uni() - 1) * S.inclinometer.biasMax;
  // Uncorrected yaw drift: average of the IMUs' gyro biases (independent, random sign).
  let yawRate = 0;
  for (let k = 0; k < S.imu.count; k++) yawRate += (r.uni() < 0.5 ? -1 : 1) * S.imu.gyroBiasDegPerHr;
  yawRate /= S.imu.count;
  // Time-varying gyro error, averaged over the IMUs (independent units, so sigma / sqrt(n)).
  // Separate random stream so turning these on doesn't reshuffle the other sensors' errors.
  const g = rng(S.seed ^ 0x9e3779b9);
  const rootN = Math.sqrt(S.imu.count);
  const wanderSigma = (S.imu.biasWanderDegPerHr || 0) / rootN;   // deg/hr, first-order Gauss-Markov
  const tau = S.imu.biasWanderTauS || 600;
  const arw = (S.imu.arwDegPerRtHr || 0) / rootN;                // deg/sqrt(hr)
  const Z = S.zupt || { enabled: false };
  let wander = wanderSigma * g.gauss();
  let biasEst = 0, yawErr = 0, prevT = null, zuptCount = 0;   // deg/hr, deg, s

  const hallLoss = hex.legs.map(() => 0);
  const fused = hex.legs.map(() => null);
  let guess = null, prevD = null, lastCycle = 0;
  let nav = null, lastFix = 0;
  const out = [];

  for (const s of samples) {
    if (s.cycle !== lastCycle) {
      lastCycle = s.cycle;
      for (let i = 0; i < hallLoss.length; i++) if (r.uni() < S.hall.countLossPerCycle) hallLoss[i] -= 1 / cpi;
    }
    // Leg sensors. Joint free play: in compression the screw reads long, in tension short.
    const meas = s.legs.map((L, i) => {
      const screw = L + Math.sign(s.forces[i]) * cfg.ballJoint.freePlay / 2;
      const hall = Lmin + Math.floor((screw - Lmin) * cpi) / cpi + hallLoss[i];
      const shape = potShape[i];
      const potTarget = S.stringPot.plateToPlate ? L : screw;
      const pot = Math.round((potTarget + S.stringPot.linearity * Math.sin(2 * Math.PI * (L - Lmin) / shape.period + shape.phase)
        + S.stringPot.noise * r.gauss()) / S.stringPot.resolution) * S.stringPot.resolution;
      // Complementary fusion: Hall for fine motion, string pot slowly corrects offset.
      fused[i] = fused[i] === null ? pot - hall : fused[i] + 0.02 * (pot - hall - fused[i]);
      return { hall, pot, fused: hall + fused[i] };
    });

    if (!guess) guess = [...s.pose.D, s.euler.phi, s.euler.theta, s.euler.psi];
    const fk = forwardKinematics(hex, meas.map((m) => m.fused), guess);
    if (fk.converged) guess = fk.a;
    const est = { D: fk.a.slice(0, 3), phi: fk.a[3], theta: fk.a[4], psi: fk.a[5] };

    // Front-section attitude from the inclinometers and gyros.
    const trueFrontPitch = Math.atan2(m3.col(s.front.R, 2)[2], Math.hypot(m3.col(s.front.R, 2)[0], m3.col(s.front.R, 2)[1]));
    const pitchF = trueFrontPitch + (pitchBias + S.inclinometer.noise * r.gauss()) * D2R;
    // Heading error from integrating the gyros since the last sample.
    if (prevT !== null && s.t > prevT) {
      const dt = s.t - prevT, dtH = dt / 3600;
      const still = s.phase === 'swap';
      if (still && Z.enabled) {
        // ZUPT/ZARU: the machine is stationary during a hand-off, so the gyros should read zero.
        // Average them over the window after the machine settles and take that as the new bias
        // estimate; hold heading while still. Disturbance models vibration or creep that the
        // averaging mistakes for bias.
        const win = Math.max(1, dt - (Z.settleS || 0)) / 3600;
        biasEst = yawRate + wander + (arw / Math.sqrt(win)) * g.gauss() + (Z.disturbanceDegPerHr || 0) * g.gauss();
        zuptCount++;
      } else {
        yawErr += (yawRate + wander - biasEst) * dtH + arw * Math.sqrt(dtH) * g.gauss();
      }
      const a = Math.exp(-dt / tau);
      wander = wander * a + wanderSigma * Math.sqrt(1 - a * a) * g.gauss();
    }
    prevT = s.t;
    const yaw = yawErr * D2R;

    // Dead reckoning of the front plate centre while it advances (rear gripped).
    const truth = s.front.origin;
    if (!nav) nav = [...truth];
    if (s.phase === 'extend' && prevD) {
      const step = v.norm(v.sub(est.D, prevD));
      // Path tangent at the front plate lies between the two section axes.
      const w = (M.frontLength / 2) / (M.frontLength / 2 + est.D[2] + M.rearLength / 2);
      const pitch = pitchF + w * est.phi;
      nav = v.add(nav, [step * Math.cos(pitch) * Math.cos(yaw), step * Math.cos(pitch) * Math.sin(yaw), step * Math.sin(pitch)]);
    }
    if (S.sonde.enabled && s.head - lastFix >= S.sonde.everyFt * 12) {
      lastFix = s.head;
      nav = [truth[0], truth[1] + S.sonde.sigma * r.gauss(), truth[2] + S.sonde.sigma * r.gauss()];
      // Successive fixes also give the heading; re-zero the gyro yaw to that accuracy.
      yawErr = Math.atan2(S.sonde.sigma * Math.SQRT2 * r.gauss(), S.sonde.everyFt * 12) / D2R;
    }
    prevD = est.D;

    const Rt = s.pose.R, Re = rotZYX(est.phi, est.theta, est.psi);
    const dR = m3.mul(m3.T(Rt), Re);
    out.push({
      meas, fkIterations: fk.iterations, fkConverged: fk.converged,
      fkAngleErr: Math.acos(Math.min(1, (dR[0][0] + dR[1][1] + dR[2][2] - 1) / 2)) / D2R,
      fkPosErr: v.norm(v.sub(est.D, s.pose.D)),
      articulation: Math.acos(Math.min(1, Re[2][2])) / D2R,
      nav, navErr: { depth: nav[2] - truth[2], lateral: nav[1] - truth[1], along: nav[0] - truth[0] },
      rollMeas: cfg.gait.rollDeg + rollBias,
    });
  }
  return { per: out, yawRate, pitchBias, zuptCount };
}
