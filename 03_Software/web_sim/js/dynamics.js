/**
 * dynamics.js - rigid-body dynamics, stepper drives and the joint controller.
 *
 * JavaScript port of the MATLAB closed loop (arm_control.slx):
 *   rne            rne_dh.m       recursive Newton-Euler inverse dynamics
 *   linkParams     dyn_params.m   link data (+ tool / payload lumped into link 6)
 *   pullOut        motor_torque_limit.m
 *   friction       Simscape Rotational Friction (Stribeck + Coulomb + viscous)
 *   controlParams  control_params.m (pole placement, PID and computed torque)
 *   JointController joint_controller.m (encoder, velocity filter, PID / CTC)
 *
 * The numbers (masses, drives, gains' inertia range, work cell) come from
 * data/eduarm_params.json, written by matlab_sim/export_web_params.m, so MATLAB
 * stays the single source of truth. check.html compares the results with it.
 */

import { DH } from './kinematics.js';

const N = 6;

// ===================================================================== parameters

const zeros3 = () => [[0, 0, 0], [0, 0, 0], [0, 0, 0]];

/** Inertia of a solid box about its centre, axes along its edges. */
export function boxInertia(m, [a, b, c]) {
  return [[m * (b * b + c * c) / 12, 0, 0], [0, m * (a * a + c * c) / 12, 0], [0, 0, m * (a * a + b * b) / 12]];
}

/**
 * Link parameters for rne(), like dyn_params.m.
 *
 * @param D        the JSON data (D.dyn, D.act)
 * @param opts.massScale  factor on every link mass and inertia (controller belief)
 * @param opts.bodies     extra rigid bodies fixed to link 6, in the tool frame {6}:
 *                        [{ m, c: [x, y, z], I: 3x3 about own CoM }]; a point
 *                        mass is { m, c: [0, 0, z] } (I = 0). Lumped into link 6
 *                        with the parallel-axis theorem.
 * @param opts.rotor      include the rotor inertia Jr = Jm*G^2 (default true)
 * @param opts.gravity    default true
 */
export function linkParams(D, { massScale = 1, bodies = [], rotor = true, gravity = true } = {}) {
  const P = {
    a: DH.map((L) => L.a), d: DH.map((L) => L.d), alpha: DH.map((L) => L.alpha), offset: DH.map((L) => L.offset),
    m: D.dyn.m.map((m) => m * massScale),
    r: D.dyn.r.map((r) => r.slice()),
    I: D.dyn.I.map((I) => I.map((row) => row.map((v) => v * massScale))),
    g: gravity ? D.dyn.g.slice() : [0, 0, 0],
    Jr: rotor ? D.act.Jr.slice() : new Array(N).fill(0),
  };
  // Link 6's frame is the tool frame {6} (d6 is the last DH translation), so
  // the bodies' positions are already in link 6's frame.
  for (const b of bodies) {
    if (!(b.m > 0)) continue;
    const m6 = P.m[5], r6 = P.r[5], I6 = P.I[5];
    const mNew = m6 + b.m;
    const rNew = r6.map((v, k) => (m6 * v + b.m * b.c[k]) / mNew);
    const shift = (m, d) => {
      const dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
      return [0, 1, 2].map((i) => [0, 1, 2].map((j) => m * ((i === j ? dd : 0) - d[i] * d[j])));
    };
    const d1 = r6.map((v, k) => v - rNew[k]);
    const d2 = b.c.map((v, k) => v - rNew[k]);
    const S1 = shift(m6, d1), S2 = shift(b.m, d2), Ib = b.I || zeros3();
    P.I[5] = I6.map((row, i) => row.map((v, j) => v + S1[i][j] + S2[i][j] + Ib[i][j]));
    P.m[5] = mNew;
    P.r[5] = rNew;
  }
  // precomputed flat arrays for speed
  P._I = P.I.map((I) => Float64Array.from(I.flat()));
  P._r = P.r.map((r) => Float64Array.from(r));
  return P;
}

/** The tool as the plant sees it: palm block and two fingers (build_arm_control 2c). */
export function toolBodies(wc, fingerHalf = wc.tool.openHalf) {
  const t = wc.tool;
  const fx = fingerHalf + t.finger[0] / 2, fz = t.palm[2] + t.finger[2] / 2;
  return [
    { m: t.palmMass, c: [0, 0, t.palm[2] / 2], I: boxInertia(t.palmMass, t.palm) },
    { m: t.fingerMass, c: [fx, 0, fz], I: boxInertia(t.fingerMass, t.finger) },
    { m: t.fingerMass, c: [-fx, 0, fz], I: boxInertia(t.fingerMass, t.finger) },
  ];
}

// ===================================================================== inverse dynamics

const sc = {
  R: Array.from({ length: N }, () => new Float64Array(9)),
  ps: Array.from({ length: N }, () => new Float64Array(3)),
  F: Array.from({ length: N }, () => new Float64Array(3)),
  Nm: Array.from({ length: N }, () => new Float64Array(3)),
};

/**
 * Recursive Newton-Euler (rne_dh.m): joint torques for motion (q, qd, qdd).
 * Rigid body + rotor inertia P.Jr*qdd + friction P.B*qd + P.Tc*tanh(qd/P.wTc)
 * (B, Tc, wTc optional; absent = 0).
 */
export function rne(q, qd, qdd, P, tau = new Float64Array(N)) {
  const { R, ps, F, Nm } = sc;
  for (let i = 0; i < N; i++) {
    const th = q[i] + P.offset[i];
    const ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(P.alpha[i]), sa = Math.sin(P.alpha[i]);
    const r = R[i];
    r[0] = ct; r[1] = -st * ca; r[2] = st * sa;
    r[3] = st; r[4] = ct * ca; r[5] = -ct * sa;
    r[6] = 0; r[7] = sa; r[8] = ca;
    ps[i][0] = P.a[i]; ps[i][1] = P.d[i] * sa; ps[i][2] = P.d[i] * ca;
  }
  let w0 = 0, w1 = 0, w2 = 0, wd0 = 0, wd1 = 0, wd2 = 0;
  let vd0 = P.g[0], vd1 = P.g[1], vd2 = P.g[2];
  for (let i = 0; i < N; i++) {
    const r = R[i], p = ps[i], qdi = qd[i], qddi = qdd[i];
    // wd = R' (wd + z*qdd + w x z*qd);  w = R' (w + z*qd)
    const a0 = wd0 + w1 * qdi, a1 = wd1 - w0 * qdi, a2 = wd2 + qddi;
    const nwd0 = r[0] * a0 + r[3] * a1 + r[6] * a2;
    const nwd1 = r[1] * a0 + r[4] * a1 + r[7] * a2;
    const nwd2 = r[2] * a0 + r[5] * a1 + r[8] * a2;
    const b2 = w2 + qdi;
    const nw0 = r[0] * w0 + r[3] * w1 + r[6] * b2;
    const nw1 = r[1] * w0 + r[4] * w1 + r[7] * b2;
    const nw2 = r[2] * w0 + r[5] * w1 + r[8] * b2;
    wd0 = nwd0; wd1 = nwd1; wd2 = nwd2; w0 = nw0; w1 = nw1; w2 = nw2;
    // vd = wd x p + w x (w x p) + R' vd
    const c0 = w1 * p[2] - w2 * p[1], c1 = w2 * p[0] - w0 * p[2], c2 = w0 * p[1] - w1 * p[0];
    const rv0 = r[0] * vd0 + r[3] * vd1 + r[6] * vd2;
    const rv1 = r[1] * vd0 + r[4] * vd1 + r[7] * vd2;
    const rv2 = r[2] * vd0 + r[5] * vd1 + r[8] * vd2;
    vd0 = wd1 * p[2] - wd2 * p[1] + (w1 * c2 - w2 * c1) + rv0;
    vd1 = wd2 * p[0] - wd0 * p[2] + (w2 * c0 - w0 * c2) + rv1;
    vd2 = wd0 * p[1] - wd1 * p[0] + (w0 * c1 - w1 * c0) + rv2;
    // CoM acceleration, force and moment
    const rc = P._r[i], I = P._I[i], m = P.m[i];
    const e0 = w1 * rc[2] - w2 * rc[1], e1 = w2 * rc[0] - w0 * rc[2], e2 = w0 * rc[1] - w1 * rc[0];
    F[i][0] = m * (wd1 * rc[2] - wd2 * rc[1] + (w1 * e2 - w2 * e1) + vd0);
    F[i][1] = m * (wd2 * rc[0] - wd0 * rc[2] + (w2 * e0 - w0 * e2) + vd1);
    F[i][2] = m * (wd0 * rc[1] - wd1 * rc[0] + (w0 * e1 - w1 * e0) + vd2);
    const Iw0 = I[0] * w0 + I[1] * w1 + I[2] * w2;
    const Iw1 = I[3] * w0 + I[4] * w1 + I[5] * w2;
    const Iw2 = I[6] * w0 + I[7] * w1 + I[8] * w2;
    Nm[i][0] = I[0] * wd0 + I[1] * wd1 + I[2] * wd2 + (w1 * Iw2 - w2 * Iw1);
    Nm[i][1] = I[3] * wd0 + I[4] * wd1 + I[5] * wd2 + (w2 * Iw0 - w0 * Iw2);
    Nm[i][2] = I[6] * wd0 + I[7] * wd1 + I[8] * wd2 + (w0 * Iw1 - w1 * Iw0);
  }
  let f0 = 0, f1 = 0, f2 = 0, n0 = 0, n1 = 0, n2 = 0;
  for (let i = N - 1; i >= 0; i--) {
    const p = ps[i], rc = P._r[i], Fi = F[i];
    let x0, x1, x2;
    if (i === N - 1) {
      // R = I
      x0 = n0 + (p[1] * f2 - p[2] * f1); x1 = n1 + (p[2] * f0 - p[0] * f2); x2 = n2 + (p[0] * f1 - p[1] * f0);
    } else {
      const r = R[i + 1];
      // R' p
      const t0 = r[0] * p[0] + r[3] * p[1] + r[6] * p[2];
      const t1 = r[1] * p[0] + r[4] * p[1] + r[7] * p[2];
      const t2 = r[2] * p[0] + r[5] * p[1] + r[8] * p[2];
      const y0 = n0 + (t1 * f2 - t2 * f1), y1 = n1 + (t2 * f0 - t0 * f2), y2 = n2 + (t0 * f1 - t1 * f0);
      x0 = r[0] * y0 + r[1] * y1 + r[2] * y2;
      x1 = r[3] * y0 + r[4] * y1 + r[5] * y2;
      x2 = r[6] * y0 + r[7] * y1 + r[8] * y2;
      const g0 = r[0] * f0 + r[1] * f1 + r[2] * f2;
      const g1 = r[3] * f0 + r[4] * f1 + r[5] * f2;
      const g2 = r[6] * f0 + r[7] * f1 + r[8] * f2;
      f0 = g0; f1 = g1; f2 = g2;
    }
    const s0 = p[0] + rc[0], s1 = p[1] + rc[1], s2 = p[2] + rc[2];
    n0 = x0 + (s1 * Fi[2] - s2 * Fi[1]) + Nm[i][0];
    n1 = x1 + (s2 * Fi[0] - s0 * Fi[2]) + Nm[i][1];
    n2 = x2 + (s0 * Fi[1] - s1 * Fi[0]) + Nm[i][2];
    f0 += Fi[0]; f1 += Fi[1]; f2 += Fi[2];
    const r = R[i];   // tau = n . (R_i' z0) = n . (third row of R_i)
    tau[i] = n0 * r[6] + n1 * r[7] + n2 * r[8];
  }
  for (let i = 0; i < N; i++) {
    tau[i] += P.Jr[i] * qdd[i];
    if (P.B) tau[i] += P.B[i] * qd[i];
    if (P.Tc) tau[i] += P.Tc[i] * Math.tanh(qd[i] / P.wTc);
  }
  return tau;
}

const Z6 = new Float64Array(N);

/** Joint-space inertia matrix M(q) (rotor inertia included), row-major 6x6. */
export function massMatrix(q, P, M = new Float64Array(N * N)) {
  const P0 = P._noG || (P._noG = { ...P, g: [0, 0, 0], B: null, Tc: null });
  const e = new Float64Array(N), col = new Float64Array(N);
  for (let j = 0; j < N; j++) {
    e.fill(0); e[j] = 1;
    rne(q, Z6, e, P0, col);
    for (let i = 0; i < N; i++) M[i * N + j] = col[i];
  }
  return M;
}

/** Solve A x = b (n x n row-major, destroyed) by Gaussian elimination. */
export function solve(A, b, n = N) {
  for (let c = 0; c < n; c++) {
    let piv = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r * n + c]) > Math.abs(A[piv * n + c])) piv = r;
    if (piv !== c) {
      for (let k = 0; k < n; k++) { const t = A[c * n + k]; A[c * n + k] = A[piv * n + k]; A[piv * n + k] = t; }
      const t = b[c]; b[c] = b[piv]; b[piv] = t;
    }
    const d = A[c * n + c];
    for (let r = c + 1; r < n; r++) {
      const f = A[r * n + c] / d;
      if (f === 0) continue;
      for (let k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  for (let r = n - 1; r >= 0; r--) {
    let s = b[r];
    for (let k = r + 1; k < n; k++) s -= A[r * n + k] * b[k];
    b[r] = s / A[r * n + r];
  }
  return b;
}

// ===================================================================== drives

/** Available motor torque at motor speed w (motor_torque_limit.m). */
export function pullOut(w, Tpull0, wCorner, wMax) {
  const a = Math.abs(w);
  if (a >= wMax) return 0;
  const hyp = (Tpull0 * wCorner) / Math.max(a, wCorner);
  const fade = Math.max(0, (wMax - a) / (wMax - wCorner));
  return Math.min(hyp, Tpull0) * Math.min(1, fade);
}

/**
 * Simscape Rotational Friction: breakaway torque 1.1*Tc at speed wBrk,
 *   T = sqrt(2e)(Tbrk - Tc) exp(-(w/wSt)^2) w/wSt + Tc tanh(w/wCoul) + B w,
 *   wSt = wBrk*sqrt(2), wCoul = wBrk/10.
 * Returns [torque, dTorque/dw] (the slope lets the integrator treat it implicitly).
 */
export function friction(w, Tc, B, wBrk) {
  const Tbrk = 1.1 * Tc, wSt = wBrk * Math.SQRT2, wCoul = wBrk / 10;
  const x = w / wSt, ex = Math.exp(-x * x), th = Math.tanh(w / wCoul);
  const k = Math.sqrt(2 * Math.E) * (Tbrk - Tc);
  return [k * ex * x + Tc * th + B * w, (k * ex * (1 - 2 * x * x)) / wSt + (Tc * (1 - th * th)) / wCoul + B];
}

// ===================================================================== controller

/**
 * control_params.m. type 'pid' | 'ctc', bandwidth in Hz, model = the
 * controller's belief { massScale (1 = exact), payloadMass (kg, known payload) }.
 */
export function controlParams(D, type, bandwidthHz = 4, model = {}) {
  const massScale = model.massScale ?? 1, payloadMass = model.payloadMass ?? 0;
  const payloadOffset = model.payloadOffset ?? D.act.payloadOffset;
  const wc = D.wc;
  const pts = [{ m: wc.tool.mass, c: [0, 0, wc.tool.com] }, { m: payloadMass, c: [0, 0, payloadOffset] }];
  const C = {
    type, bandwidthHz,
    Ts: D.ctrl.Ts, qRes: D.act.qRes, alphaV: D.ctrl.alphaV,
    G: D.act.G, eta: D.act.eta, uMax: D.act.Tpull0,
    P: linkParams(D, { massScale, bodies: pts }),
    Pobj: linkParams(D, { massScale, bodies: [...pts, { m: wc.obj.mass, c: [0, 0, wc.tool.tcp] }] }),
    B: D.act.B, Tc: D.act.Tc, wTc: D.ctrl.wTc,
  };
  const w = 2 * Math.PI * bandwidthHz;
  if (type === 'pid') {
    // Jmin/Jmax: diagonal of M over random poses + Jr (control_params). A mass
    // belief s scales the link part: J(s) = s*(J - Jr) + Jr.
    const Jr = D.act.Jr;
    const Jmin = D.ctrl.Jmin.map((J, j) => massScale * (J - Jr[j]) + Jr[j]);
    const Jmax = D.ctrl.Jmax.map((J, j) => massScale * (J - Jr[j]) + Jr[j]);
    C.Kp = Jmin.map((J) => 3 * J * w * w);
    C.Kd = Jmin.map((J) => 3 * J * w);
    C.Ki = Jmin.map((J, j) => Math.min(J * w ** 3, (0.5 * C.Kp[j] * C.Kd[j]) / Jmax[j]));
  } else {
    C.Kp = new Array(N).fill(3 * w * w);
    C.Kd = new Array(N).fill(3 * w);
    C.Ki = new Array(N).fill(w ** 3);
  }
  return C;
}

/** joint_controller.m: one 1 kHz step. State is kept in the object; new object = reset. */
export class JointController {
  constructor(C) {
    this.C = C;
    this.qPrev = null;
    this.qdF = new Float64Array(N);
    this.eInt = new Float64Array(N);
    this.qMeas = new Float64Array(N);
    this.u = new Float64Array(N);
    this._t1 = new Float64Array(N); this._t2 = new Float64Array(N);
    this._v = new Float64Array(N); this._e = new Float64Array(N); this._ed = new Float64Array(N);
  }

  /** ref: { q, qd, qdd } (arrays of 6), qTrue, grip 0..1. Returns the motor torque command u. */
  step(ref, qTrue, grip) {
    const C = this.C, qm = this.qMeas;
    // 1. encoder
    for (let j = 0; j < N; j++) qm[j] = Math.round(qTrue[j] / C.qRes[j]) * C.qRes[j];
    if (!this.qPrev) this.qPrev = Float64Array.from(qm);
    // 2. velocity estimate: backward difference + first-order low-pass
    for (let j = 0; j < N; j++) {
      const raw = (qm[j] - this.qPrev[j]) / C.Ts;
      this.qPrev[j] = qm[j];
      this.qdF[j] += C.alphaV * (raw - this.qdF[j]);
    }
    // 3. control law
    const e = this._e, ed = this._ed, g = Math.min(Math.max(grip, 0), 1);
    for (let j = 0; j < N; j++) { e[j] = ref.q[j] - qm[j]; ed[j] = ref.qd[j] - this.qdF[j]; }
    const t1 = this._t1, t2 = this._t2, tau = this._v;
    if (C.type === 'pid') {
      rne(qm, Z6, Z6, C.P, t1);
      rne(qm, Z6, Z6, C.Pobj, t2);
      for (let j = 0; j < N; j++) {
        tau[j] = C.Kp[j] * e[j] + C.Kd[j] * ed[j] + C.Ki[j] * this.eInt[j] + (1 - g) * t1[j] + g * t2[j];
      }
    } else {
      const v = new Float64Array(N);
      for (let j = 0; j < N; j++) v[j] = ref.qdd[j] + C.Kd[j] * ed[j] + C.Kp[j] * e[j] + C.Ki[j] * this.eInt[j];
      rne(qm, this.qdF, v, C.P, t1);
      rne(qm, this.qdF, v, C.Pobj, t2);
      for (let j = 0; j < N; j++) {
        tau[j] = (1 - g) * t1[j] + g * t2[j] + C.B[j] * ref.qd[j] + C.Tc[j] * Math.tanh(ref.qd[j] / C.wTc);
      }
    }
    // 4. motor torque, current limit, anti-windup
    for (let j = 0; j < N; j++) {
      const uRaw = tau[j] / (C.G[j] * C.eta[j]);
      this.u[j] = Math.min(Math.max(uRaw, -C.uMax[j]), C.uMax[j]);
      if (Math.abs(uRaw) < C.uMax[j]) this.eInt[j] += e[j] * C.Ts;
    }
    return this.u;
  }
}
