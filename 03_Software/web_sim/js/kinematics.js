/**
 * kinematics.js - DH model, forward and inverse kinematics, Jacobian.
 *
 * A mirror of 03_Software/matlab_sim/robot_dh.m (standard DH, metres, radians).
 * Pure math, no three.js. check.html tests it against the generated URDF
 * (which verify_urdf.m in turn checks against robot_dh.m), so if robot_dh.m
 * changes, change DH / QLIM / QD_MAX here and re-open check.html.
 *
 * Matrices are plain arrays of rows: T[row][col], 4x4 homogeneous transforms.
 * Joint vectors q are DH angles J1..J6; q = 0 is the CAD pose (arm straight up).
 */

const PI = Math.PI;
const DEG = PI / 180;

/** Standard DH table: theta_i = q_i + offset_i. Same rows as robot_dh.m. */
export const DH = [
  { d: 0.185, a: 0,    alpha: -PI / 2, offset: 0 },       // J1 base yaw
  { d: 0,     a: 0.55, alpha: 0,       offset: -PI / 2 }, // J2 shoulder pitch
  { d: 0,     a: 0,    alpha: PI / 2,  offset: PI / 2 },  // J3 elbow pitch
  { d: 0.55,  a: 0,    alpha: PI / 2,  offset: 0 },       // J4 forearm roll
  { d: 0,     a: 0,    alpha: -PI / 2, offset: 0 },       // J5 wrist bend
  { d: 0.10,  a: 0,    alpha: 0,       offset: 0 },       // J6 flange roll
];

const D1 = DH[0].d; // shoulder height
const A2 = DH[1].a; // upper arm
const D4 = DH[3].d; // forearm (elbow to wrist centre)
const D6 = DH[5].d; // wrist centre to flange face

/** Joint limits [min, max] in rad (cfg.qlim, from the NEURA MAiRA datasheet). */
export const QLIM = [360, 120, 150, 270, 160, 360].map((r) => [-r * DEG, r * DEG]);
/** Target maximum joint speeds in rad/s (cfg.qdMaxRef). */
export const QD_MAX = [120, 120, 150, 200, 200, 360].map((v) => v * DEG);
export const JOINT_NAMES = ['Base yaw', 'Shoulder', 'Elbow', 'Forearm roll', 'Wrist bend', 'Flange roll'];

/** Largest possible |det J| (see manipulability below). */
export const W_MAX = A2 * D4 * Math.hypot(A2, D4);

// ---------------------------------------------------------------- matrices

export function eye4() {
  return [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
}

export function matMul(A, B) {
  const n = A.length, m = B[0].length, k = B.length;
  const C = [];
  for (let i = 0; i < n; i++) {
    C.push(new Array(m).fill(0));
    for (let j = 0; j < m; j++) {
      let s = 0;
      for (let l = 0; l < k; l++) s += A[i][l] * B[l][j];
      C[i][j] = s;
    }
  }
  return C;
}

export function transpose(A) {
  return A[0].map((_, j) => A.map((row) => row[j]));
}

/** 3x3 rotation part and position of a 4x4 transform. */
export const rotOf = (T) => [T[0].slice(0, 3), T[1].slice(0, 3), T[2].slice(0, 3)];
export const posOf = (T) => [T[0][3], T[1][3], T[2][3]];

/** Build a 4x4 transform from a 3x3 rotation and a position. */
export function makeT(R, p) {
  return [[...R[0], p[0]], [...R[1], p[1]], [...R[2], p[2]], [0, 0, 0, 1]];
}

/** Rotation R = Rz(yaw) * Ry(pitch) * Rx(roll), the same as URDF rpy. */
export function rpyToR(roll, pitch, yaw) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/** Inverse of rpyToR: [roll, pitch, yaw] in rad. */
export function rToRpy(R) {
  const pitch = Math.atan2(-R[2][0], Math.hypot(R[0][0], R[1][0]));
  if (Math.abs(Math.cos(pitch)) < 1e-9) {
    // gimbal lock (pitch = +/-90 deg): only roll -/+ yaw is defined; put it all in roll
    return [Math.atan2(-R[1][2], R[1][1]), pitch, 0];
  }
  return [Math.atan2(R[2][1], R[2][2]), pitch, Math.atan2(R[1][0], R[0][0])];
}

/** Rotation about a unit axis (Rodrigues), as 4x4. */
export function axisAngleT(axis, q) {
  const [x, y, z] = axis;
  const c = Math.cos(q), s = Math.sin(q), v = 1 - c;
  return [
    [x * x * v + c, x * y * v - z * s, x * z * v + y * s, 0],
    [x * y * v + z * s, y * y * v + c, y * z * v - x * s, 0],
    [x * z * v - y * s, y * z * v + x * s, z * z * v + c, 0],
    [0, 0, 0, 1],
  ];
}

// ---------------------------------------------------------------- forward kinematics

/** One DH link transform A_i = Rz(theta) Tz(d) Tx(a) Rx(alpha). */
export function dhLink(L, q) {
  const th = q + L.offset;
  const ct = Math.cos(th), st = Math.sin(th);
  const ca = Math.cos(L.alpha), sa = Math.sin(L.alpha);
  return [
    [ct, -st * ca, st * sa, L.a * ct],
    [st, ct * ca, -ct * sa, L.a * st],
    [0, sa, ca, L.d],
    [0, 0, 0, 1],
  ];
}

/** All DH frames {0}..{6} in the base frame: [T0 = I, T1, ..., T6]. */
export function fkineAll(q) {
  const T = [eye4()];
  for (let i = 0; i < 6; i++) T.push(matMul(T[i], dhLink(DH[i], q[i])));
  return T;
}

/** Tool frame {6} (centre of the flange face) in the base frame, like RTB fkine. */
export const fkine = (q) => fkineAll(q)[6];

// ---------------------------------------------------------------- inverse kinematics

/**
 * Angle a + 2*pi*k inside [lo, hi] nearest to the seed s, or null if none.
 * J1, J4 and J6 can turn more than a full turn, so one geometric solution
 * can be reached with several joint values; we take the nearest.
 */
function wrapNear(a, s, [lo, hi]) {
  let best = null;
  for (let k = -3; k <= 3; k++) {
    const v = a + 2 * PI * k;
    if (v < lo - 1e-9 || v > hi + 1e-9) continue;
    const dv = Math.abs(v - s), db = best === null ? Infinity : Math.abs(best - s);
    // ties (e.g. +180 vs -180 deg from a seed of 0) go to the larger angle, as in MATLAB's planner
    if (dv < db - 1e-9 || (Math.abs(dv - db) <= 1e-9 && v > best)) best = v;
  }
  return best;
}

/**
 * All closed-form IK solutions of a tool pose T (4x4, base frame).
 *
 * The wrist is spherical (J4, J5, J6 axes meet at the wrist centre), so the
 * problem splits in two (Pieper):
 *   1. Position: the wrist centre pc = p - d6 * z6 depends only on q1..q3.
 *      q1 points the arm plane at pc (or away from it: 2 choices); in that
 *      plane the upper arm (a2) and forearm (d4) form a triangle, solved with
 *      the law of cosines (elbow +/-: 2 choices).
 *   2. Orientation: R36 = R03' * R = Rz(q4) Ry(-q5) Rz(q6), a ZYZ Euler
 *      decomposition (wrist +/-: 2 choices).
 * So up to 8 solutions. Each is returned with its angles moved into the joint
 * limits as near the seed as possible (valid = false when that is impossible).
 *
 * @returns {Array<{q:number[], valid:boolean, shoulder:string, elbow:string, wrist:string}>}
 */
export function ikAll(T, seed = [0, 0, 0, 0, 0, 0]) {
  const R = rotOf(T);
  const p = posOf(T);
  // 1. wrist centre
  const pc = [p[0] - D6 * R[0][2], p[1] - D6 * R[1][2], p[2] - D6 * R[2][2]];
  const rho = Math.hypot(pc[0], pc[1]);
  const s = pc[2] - D1;
  // On the J1 axis (shoulder singularity) any q1 works: keep the seed's.
  const q1a = rho < 1e-9 ? seed[0] : Math.atan2(pc[1], pc[0]);

  const raw = [];
  for (const [q1, r, shoulder] of [[q1a, rho, 'front'], [q1a + PI, -rho, 'back']]) {
    // law of cosines: r^2 + s^2 = a2^2 + d4^2 + 2 a2 d4 cos(q3)
    const D = (r * r + s * s - A2 * A2 - D4 * D4) / (2 * A2 * D4);
    if (Math.abs(D) > 1 + 1e-9) continue; // out of reach
    const c3 = Math.max(-1, Math.min(1, D));
    for (const sign3 of [1, -1]) {
      const q3 = sign3 * Math.acos(c3);
      // r = a2 sin q2 + d4 sin(q2+q3),  s = a2 cos q2 + d4 cos(q2+q3)
      const k1 = A2 + D4 * Math.cos(q3), k2 = D4 * Math.sin(q3);
      const q2 = Math.atan2(r, s) - Math.atan2(k2, k1);
      // 2. wrist orientation
      const R03 = rotOf(fkineAll([q1, q2, q3, 0, 0, 0])[3]);
      const M = matMul(transpose(R03), R); // R36
      const s5 = Math.hypot(M[0][2], M[1][2]);
      const c5 = M[2][2];
      if (s5 > 1e-9) {
        for (const sign5 of [1, -1]) {
          const q5 = Math.atan2(sign5 * s5, c5);
          const q4 = Math.atan2(-sign5 * M[1][2], -sign5 * M[0][2]);
          const q6 = Math.atan2(-sign5 * M[2][1], sign5 * M[2][0]);
          raw.push({ q: [q1, q2, q3, q4, q5, q6], shoulder, elbow: sign3 > 0 ? '+' : '−', wrist: sign5 > 0 ? '+' : '−' });
        }
      } else {
        // wrist singularity (q5 = 0 or pi): only q4 + q6 (or q4 - q6) is defined; keep the seed's q4
        const q5 = c5 > 0 ? 0 : PI;
        const sum = Math.atan2(M[1][0], M[0][0]);
        const q4 = seed[3];
        const q6 = c5 > 0 ? sum - q4 : q4 - sum;
        raw.push({ q: [q1, q2, q3, q4, q5, q6], shoulder, elbow: sign3 > 0 ? '+' : '−', wrist: '0' });
      }
    }
  }
  return raw.map((sol) => {
    const q = sol.q.map((a, j) => wrapNear(a, seed[j], QLIM[j]));
    const valid = q.every((v) => v !== null);
    return { ...sol, q: valid ? q : sol.q, valid };
  });
}

/** Pose error between two transforms: [position (m), rotation angle (rad)]. */
export function poseError(Ta, Tb) {
  const dp = Math.hypot(Ta[0][3] - Tb[0][3], Ta[1][3] - Tb[1][3], Ta[2][3] - Tb[2][3]);
  const Rd = matMul(transpose(rotOf(Ta)), rotOf(Tb));
  // angle of Rd from atan2(sin, cos): accurate near 0, unlike acos
  const c = (Rd[0][0] + Rd[1][1] + Rd[2][2] - 1) / 2;
  const s = Math.hypot(Rd[2][1] - Rd[1][2], Rd[0][2] - Rd[2][0], Rd[1][0] - Rd[0][1]) / 2;
  return [dp, Math.atan2(s, c)];
}

/**
 * IK solution nearest the seed (inside the joint limits), or null when the
 * pose is out of reach or every solution breaks a limit. Plays the role of
 * ik_robust.m in MATLAB, but closed-form.
 */
export function ik(T, seed) {
  let best = null, bestD = Infinity;
  for (const sol of ikAll(T, seed)) {
    if (!sol.valid) continue;
    const [ep, er] = poseError(fkine(sol.q), T);
    if (ep > 1e-6 || er > 1e-6) continue;
    const d = sol.q.reduce((acc, v, j) => acc + (v - seed[j]) ** 2, 0);
    if (d < bestD) { bestD = d; best = sol.q; }
  }
  return best;
}

// ---------------------------------------------------------------- Jacobian

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

/**
 * Geometric Jacobian at the tool frame, base coordinates (like RTB jacob0):
 * column i = [z_{i-1} x (p6 - p_{i-1}); z_{i-1}], so [v; w] = J * qd.
 */
export function jacobian(q) {
  const Ts = fkineAll(q);
  const pe = posOf(Ts[6]);
  const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
  for (let i = 0; i < 6; i++) {
    const z = [Ts[i][0][2], Ts[i][1][2], Ts[i][2][2]];
    const o = posOf(Ts[i]);
    const v = cross(z, [pe[0] - o[0], pe[1] - o[1], pe[2] - o[2]]);
    for (let r = 0; r < 3; r++) { J[r][i] = v[r]; J[r + 3][i] = z[r]; }
  }
  return J;
}

/** Determinant by Gaussian elimination with partial pivoting. */
export function det(M) {
  const A = M.map((row) => row.slice());
  const n = A.length;
  let d = 1;
  for (let c = 0; c < n; c++) {
    let piv = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[piv][c])) piv = r;
    if (Math.abs(A[piv][c]) < 1e-15) return 0;
    if (piv !== c) { [A[piv], A[c]] = [A[c], A[piv]]; d = -d; }
    d *= A[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = A[r][c] / A[c][c];
      for (let k = c; k < n; k++) A[r][k] -= f * A[c][k];
    }
  }
  return d;
}

/**
 * Where the arm is singular. For this arm (spherical wrist, no offsets)
 *   |det J| = a2 * d4 * |sin q3| * r * |sin q5|
 * with r the wrist centre's distance from the J1 axis. Each factor is one
 * kind of singularity: elbow straight, wrist centre on the J1 axis
 * (shoulder), J4 and J6 in line (wrist). check.html tests the formula.
 */
export function singularity(q) {
  const r = Math.abs(A2 * Math.sin(q[1]) + D4 * Math.sin(q[1] + q[2]));
  const elbow = Math.abs(Math.sin(q[2]));
  const wrist = Math.abs(Math.sin(q[4]));
  return { elbow, shoulder: r, wrist, w: A2 * D4 * elbow * r * wrist };
}

/** Wrist-centre position (base frame) for q1..q3, used for the workspace cloud. */
export function wristCentre(q1, q2, q3) {
  const r = A2 * Math.sin(q2) + D4 * Math.sin(q2 + q3);
  const z = D1 + A2 * Math.cos(q2) + D4 * Math.cos(q2 + q3);
  return [r * Math.cos(q1), r * Math.sin(q1), z];
}

// ---------------------------------------------------------------- trajectories

/** Quintic time scaling: s(0)=0, s(1)=1, zero velocity and acceleration at both ends. */
export const quintic = (t) => t * t * t * (10 - 15 * t + 6 * t * t);
/** Peak of ds/dt for the quintic, at t = 0.5. */
export const QUINTIC_PEAK = 15 / 8;
