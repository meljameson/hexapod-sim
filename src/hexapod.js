// Stewart-platform math, following Kenny (ASEN 6849) notation: l_i = R·p_i + D − b_i.
// Hexapod frame (right-handed): X = machine left, Y = up, Z = forward along the rear section's axis.
// Base = rear plate (z = 0), platform = front plate. Pure functions, no rendering.

const D2R = Math.PI / 180;

export const v = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  norm: (a) => Math.hypot(a[0], a[1], a[2]),
  unit: (a) => { const n = Math.hypot(a[0], a[1], a[2]); return [a[0] / n, a[1] / n, a[2] / n]; },
};

// 3x3 matrices stored row-major as [[r0],[r1],[r2]].
export const m3 = {
  mulV: (M, a) => [v.dot(M[0], a), v.dot(M[1], a), v.dot(M[2], a)],
  mul: (A, B) => A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j])),
  T: (A) => [0, 1, 2].map((i) => [A[0][i], A[1][i], A[2][i]]),
  col: (A, j) => [A[0][j], A[1][j], A[2][j]],
  fromCols: (a, b, c) => [[a[0], b[0], c[0]], [a[1], b[1], c[1]], [a[2], b[2], c[2]]],
};

// Kenny Eq. 3: R = Rz(ψ)·Ry(θ)·Rx(φ). φ about X (pitch here), θ about Y (yaw), ψ about Z (roll).
export function rotZYX(phi, theta, psi) {
  const cf = Math.cos(phi), sf = Math.sin(phi), ct = Math.cos(theta), st = Math.sin(theta);
  const cp = Math.cos(psi), sp = Math.sin(psi);
  return [
    [cp * ct, cp * st * sf - sp * cf, cp * st * cf + sp * sf],
    [sp * ct, sp * st * sf + cp * cf, sp * st * cf - cp * sf],
    [-st, ct * sf, ct * cf],
  ];
}

export function eulerZYX(R) {
  const theta = Math.asin(Math.max(-1, Math.min(1, -R[2][0])));
  return { phi: Math.atan2(R[2][1], R[2][2]), theta, psi: Math.atan2(R[1][0], R[0][0]) };
}

export function jointPoints(plate) {
  return plate.angles.map((a) => [plate.radius * Math.cos(a * D2R), plate.radius * Math.sin(a * D2R), 0]);
}

export function makeHexapod(preset) {
  const B = jointPoints(preset.rear), P = jointPoints(preset.front);
  const legs = preset.legs.map(([bi, pi]) => ({ b: B[bi], p: P[pi] }));
  // Neutral (zero-rotation) in-plane offset between paired joints; equal for symmetric layouts.
  const offsets = legs.map(({ b, p }) => Math.hypot(p[0] - b[0], p[1] - b[1]));
  return { preset, B, P, legs, offsets };
}

// Heave (plate-centre separation) at which all legs equal L with no rotation.
export function neutralHeave(hex, L) {
  const d = Math.max(...hex.offsets);
  return Math.sqrt(L * L - d * d);
}

// Inverse kinematics. pose = { R, D } in the base frame.
export function legVectors(hex, pose) {
  return hex.legs.map(({ b, p }) => v.sub(v.add(m3.mulV(pose.R, p), pose.D), b));
}

export function legLengths(hex, pose) {
  return legVectors(hex, pose).map(v.norm);
}

// Angle between each leg and its socket axis at both ends (sockets square to the plates).
export function jointAngles(hex, pose) {
  const zf = m3.col(pose.R, 2);
  return legVectors(hex, pose).map((l) => {
    const u = v.unit(l);
    return {
      base: Math.acos(Math.min(1, u[2])) / D2R,
      platform: Math.acos(Math.min(1, v.dot(u, zf))) / D2R,
    };
  });
}

// Ball-joint cone limit: neck (radius rn) touches the cap lip (radius rl at height hl).
export function ballConeLimitDeg(bj) {
  const rn = bj.neckDiameter / 2, rl = bj.capLipRadius, hl = bj.capLipHeight;
  const R = Math.hypot(rl, hl), phi = Math.atan2(hl, rl);
  return (Math.acos(rn / R) - phi) / D2R;
}

// Static leg forces (positive = compression/push) that give the platform the wrench
// [F; M] about the platform centre, expressed in the base frame.
export function legForces(hex, pose, F, M) {
  const L = legVectors(hex, pose);
  const cols = hex.legs.map(({ p }, i) => {
    const u = v.unit(L[i]);
    const r = m3.mulV(pose.R, p);
    return [...u, ...v.cross(r, u)];
  });
  const A = [0, 1, 2, 3, 4, 5].map((k) => cols.map((c) => c[k]));
  return solveLinear(A, [...F, ...M]);
}

export function solveLinear(A, b) {
  const n = b.length, a = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
    [a[c], a[p]] = [a[p], a[c]];
    if (Math.abs(a[c][c]) < 1e-12) throw new Error('Singular hexapod configuration');
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = a[r][c] / a[c][c];
      for (let k = c; k <= n; k++) a[r][k] -= f * a[c][k];
    }
  }
  return a.map((r, i) => r[n] / r[i]);
}

// Forward kinematics by Newton–Raphson (Kenny §IV) on a = [x, y, z, φ, θ, ψ].
export function forwardKinematics(hex, lengths, guess, { tol = 1e-6, maxIter = 30 } = {}) {
  let a = [...guess];
  const residual = (q) => {
    const L = legLengths(hex, { R: rotZYX(q[3], q[4], q[5]), D: [q[0], q[1], q[2]] });
    return L.map((l, i) => l - lengths[i]);
  };
  for (let it = 1; it <= maxIter; it++) {
    const f = residual(a);
    if (f.reduce((s, x) => s + Math.abs(x), 0) < tol) return { a, iterations: it - 1, converged: true };
    const J = f.map(() => new Array(6));
    for (let j = 0; j < 6; j++) {
      const h = j < 3 ? 1e-6 : 1e-8;
      const q = [...a]; q[j] += h;
      const fq = residual(q);
      for (let i = 0; i < 6; i++) J[i][j] = (fq[i] - f[i]) / h;
    }
    let da;
    try { da = solveLinear(J, f.map((x) => -x)); } catch { return { a, iterations: it, converged: false }; }
    a = a.map((x, i) => x + da[i]);
    if (da.reduce((s, x) => s + Math.abs(x), 0) < tol) return { a, iterations: it, converged: true };
  }
  return { a, iterations: maxIter, converged: false };
}
