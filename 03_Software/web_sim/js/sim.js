/**
 * sim.js - the closed loop: planned reference -> 1 kHz joint controller ->
 * stepper drives -> arm, gripper, cube and table. Port of arm_control.slx as
 * simulate_controller.m runs it (same signals, same result numbers).
 *
 * Plant (per joint, joint side):  G*eta*clamp(u, +/-Tpull(G*qd))  drives the
 * arm; rotor inertia Jr adds to M(q); friction is Simscape's Stribeck curve.
 *   (M(q) + Jr) qdd = tau_motor - h(q, qd) - friction(qd) + J_tcp' * wrench
 * The cube is a free rigid body: table penalty contact and, while the fingers
 * are closed, a spring-damper to the grasp pose (tool_object_forces.m), whose
 * reaction acts on the TCP.
 *
 * Integration: 0.1 ms steps (10 per controller period), semi-implicit Euler,
 * with the stiff friction slope treated implicitly. M(q) is refreshed every
 * controller period. Simscape uses a variable-step solver (ode23t), so small
 * differences to MATLAB are expected; check.html compares the results.
 */

import * as K from './kinematics.js';
import { linkParams, toolBodies, rne, massMatrix, solve, pullOut, friction, controlParams, JointController } from './dynamics.js';
import { makeGrid, sprayHits, deposit, paintStats } from './spray.js';

const N = 6;
const SUB = 10;      // integration steps per controller period
const GRAV = 9.80665;

/** tool_object_forces.m in the DH base frame (z up). Matrices row-major 3x3 arrays. */
function toolObjectForces(wc, grip, RO, wO, pO, vO, RT, wT, pT, vT, out) {
  const FO = out.FO, TO = out.TO, FT = out.FT, TT = out.TT;
  FO.fill(0); TO.fill(0); FT.fill(0); TT.fill(0);
  const pen = wc.tableZ - (pO[2] - wc.obj.size / 2);
  if (pen > 0) {
    const Fn = Math.max(wc.contact.k * pen - wc.contact.c * vO[2], 0);
    FO[0] = -wc.contact.ct * vO[0]; FO[1] = -wc.contact.ct * vO[1]; FO[2] = Fn;
    for (let i = 0; i < 3; i++) TO[i] = -wc.contact.cr * wO[i];
  }
  if (grip > 0) {
    // Rdes = RT * diag(1, -1, -1): cube upright under the tool-down gripper
    const Rd = [0, 1, 2].map((r) => [RT[r][0], -RT[r][1], -RT[r][2]]);
    const Re = [0, 1, 2].map((r) => [0, 1, 2].map((c) => Rd[r][0] * RO[c][0] + Rd[r][1] * RO[c][1] + Rd[r][2] * RO[c][2]));
    const eR = [0.5 * (Re[2][1] - Re[1][2]), 0.5 * (Re[0][2] - Re[2][0]), 0.5 * (Re[1][0] - Re[0][1])];
    const g = wc.grip;
    const Fg = [0, 1, 2].map((i) => grip * (g.k * (pT[i] - pO[i]) - g.c * (vO[i] - vT[i])));
    const Tg = [0, 1, 2].map((i) => grip * (g.kr * eR[i] - g.cr * (wO[i] - wT[i])));
    const d = [pO[0] - pT[0], pO[1] - pT[1], pO[2] - pT[2]];
    const dxF = [d[1] * Fg[2] - d[2] * Fg[1], d[2] * Fg[0] - d[0] * Fg[2], d[0] * Fg[1] - d[1] * Fg[0]];
    for (let i = 0; i < 3; i++) { FO[i] += Fg[i]; TO[i] += Tg[i]; FT[i] = -Fg[i]; TT[i] = -Tg[i] - dxF[i]; }
  }
}

/** Rotation matrix of the rotation vector a (Rodrigues), 3x3 arrays. */
function expRot(a) {
  const th = Math.hypot(a[0], a[1], a[2]);
  if (th < 1e-15) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const [x, y, z] = a.map((v) => v / th);
  const c = Math.cos(th), s = Math.sin(th), v = 1 - c;
  return [[x * x * v + c, x * y * v - z * s, x * z * v + y * s], [x * y * v + z * s, y * y * v + c, y * z * v - x * s], [x * z * v - y * s, y * z * v + x * s, z * z * v + c]];
}
const mul3 = (A, B) => [0, 1, 2].map((r) => [0, 1, 2].map((c) => A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c]));

/** Flange-bottom point (where MATLAB's Transform Sensor measures) for joint angles q. */
function sensorPoint(q) {
  const T = K.fkine(q);
  return [T[0][3] - 0.05 * T[0][2], T[1][3] - 0.05 * T[1][2], T[2][3] - 0.05 * T[2][2]];
}

/**
 * Run one closed-loop simulation.
 * @param D    data/eduarm_params.json
 * @param ref  planTask() output
 * @param opts { ctrl: 'pid'|'ctc', bandwidthHz = 4, model = { massScale, payloadMass },
 *               payloadMass = 0 (unknown payload really on the flange), settle = 0.5 s }
 */
export function simulate(D, ref, opts = {}, onProgress = null) {
  const wc = D.wc, act = D.act;
  const ctrlType = opts.ctrl || 'ctc', bw = opts.bandwidthHz || 4;
  const C = controlParams(D, ctrlType, bw, opts.model || {});
  const ctl = new JointController(C);
  const Ts = C.Ts, dt = Ts / SUB;
  const Pp = linkParams(D, { bodies: [...toolBodies(wc), { m: opts.payloadMass || 0, c: [0, 0, act.payloadOffset] }] });
  const nT = Math.round((ref.tEnd + (opts.settle ?? 0.5)) / Ts) + 1;

  // state
  const q = Float64Array.from(ref.q.subarray(0, 6)), qd = new Float64Array(N);
  const zCube = wc.tableZ + wc.obj.size / 2 - (wc.obj.mass * GRAV) / wc.contact.k;
  const pO = [...wc.obj.pickXY, zCube], vO = [0, 0, 0], wO = [0, 0, 0];
  const cy = Math.cos(wc.obj.pickYaw), sy = Math.sin(wc.obj.pickYaw);
  let RO = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]];
  const Icube = (wc.obj.mass * wc.obj.size * wc.obj.size) / 6;
  const uPrev = new Float64Array(N);          // one-sample computation delay, starts at 0
  const M = new Float64Array(N * N), A = new Float64Array(N * N), rhs = new Float64Array(N);
  const h = new Float64Array(N), dF = new Float64Array(N), tauExt = new Float64Array(N), ua = new Float64Array(N);
  const zero = new Float64Array(N);
  const forces = { FO: new Float64Array(3), TO: new Float64Array(3), FT: new Float64Array(3), TT: new Float64Array(3) };
  const qlim = K.QLIM;

  // logs at the controller rate
  const L = {
    n: nT, Ts, t: new Float64Array(nT), q: new Float64Array(nT * 6), u: new Float64Array(nT * 6),
    ua: new Float64Array(nT * 6), eTool: new Float64Array(nT), tcp: new Float32Array(nT * 3),
    cubeP: new Float32Array(nT * 3), cubeR: new Float32Array(nT * 9), grip: new Float32Array(nT),
  };
  const refAt = (k) => Math.min(k, ref.n - 1);
  const refK = { q: null, qd: null, qdd: null };
  let lastReport = 0;

  for (let k = 0; k < nT; k++) {
    const ri = refAt(k);
    refK.q = ref.q.subarray(ri * 6, ri * 6 + 6);
    refK.qd = ref.qd.subarray(ri * 6, ri * 6 + 6);
    refK.qdd = ref.qdd.subarray(ri * 6, ri * 6 + 6);
    const grip = ref.grip[ri];

    // controller (its output is applied in the NEXT period)
    const uNew = Float64Array.from(ctl.step(refK, q, grip));

    // log the state at t_k
    L.t[k] = k * Ts;
    L.q.set(q, k * 6);
    L.u.set(uPrev, k * 6);
    const ps = sensorPoint(q), pr = sensorPoint(refK.q);
    L.eTool[k] = Math.hypot(ps[0] - pr[0], ps[1] - pr[1], ps[2] - pr[2]);
    const T6 = K.fkine(q);
    for (let r = 0; r < 3; r++) L.tcp[k * 3 + r] = T6[r][3] + T6[r][2] * wc.tool.tcp;
    L.cubeP.set(pO, k * 3);
    L.cubeR.set(RO.flat(), k * 9);
    L.grip[k] = grip;

    // plant over one controller period
    massMatrix(q, Pp, M);
    for (let s = 0; s < SUB; s++) {
      // drives: pull-out limit at the current motor speed, gearbox
      for (let j = 0; j < N; j++) {
        const Tmax = pullOut(act.G[j] * qd[j], act.Tpull0[j], act.wCorner[j], act.wMax[j]);
        ua[j] = Math.min(Math.max(uPrev[j], -Tmax), Tmax);
      }
      if (s === 0) L.ua.set(ua, k * 6);
      rne(q, qd, zero, Pp, h);                 // gravity + Coriolis/centrifugal

      // TCP state and the cube forces
      tauExt.fill(0);
      let RT = null, pT = null, vT = null, wT = null, Ts6 = null;
      if (grip > 0) {
        Ts6 = K.fkineAll(q);
        const T = Ts6[6];
        RT = K.rotOf(T);
        pT = [0, 1, 2].map((r) => T[r][3] + T[r][2] * wc.tool.tcp);
        vT = [0, 0, 0]; wT = [0, 0, 0];
        for (let i = 0; i < N; i++) {
          const z = [Ts6[i][0][2], Ts6[i][1][2], Ts6[i][2][2]];
          const d = [pT[0] - Ts6[i][0][3], pT[1] - Ts6[i][1][3], pT[2] - Ts6[i][2][3]];
          const jv = [z[1] * d[2] - z[2] * d[1], z[2] * d[0] - z[0] * d[2], z[0] * d[1] - z[1] * d[0]];
          for (let r = 0; r < 3; r++) { vT[r] += jv[r] * qd[i]; wT[r] += z[r] * qd[i]; }
          Ts6[i]._jv = jv; Ts6[i]._z = z;
        }
      }
      toolObjectForces(wc, grip, RO, wO, pO, vO, RT, wT, pT, vT, forces);
      if (grip > 0) {
        for (let i = 0; i < N; i++) {
          const { _jv: jv, _z: z } = Ts6[i];
          tauExt[i] = jv[0] * forces.FT[0] + jv[1] * forces.FT[1] + jv[2] * forces.FT[2]
                    + z[0] * forces.TT[0] + z[1] * forces.TT[1] + z[2] * forces.TT[2];
        }
      }

      // arm: (M + dt*dF) dqd = dt * (tau_motor - h - F + tau_ext)
      for (let j = 0; j < N; j++) {
        const [F, dFj] = friction(qd[j], act.Tc[j], act.B[j], act.wTc);
        dF[j] = dFj;
        rhs[j] = dt * (act.G[j] * act.eta[j] * ua[j] - h[j] - F + tauExt[j]);
      }
      A.set(M);
      for (let j = 0; j < N; j++) A[j * N + j] += dt * dF[j];
      solve(A, rhs);
      for (let j = 0; j < N; j++) {
        qd[j] += rhs[j];
        q[j] += dt * qd[j];
        // hard stops at the joint limits
        if (q[j] < qlim[j][0]) { q[j] = qlim[j][0]; if (qd[j] < 0) qd[j] = 0; }
        if (q[j] > qlim[j][1]) { q[j] = qlim[j][1]; if (qd[j] > 0) qd[j] = 0; }
      }

      // cube: free rigid body
      for (let i = 0; i < 3; i++) {
        vO[i] += dt * (forces.FO[i] / wc.obj.mass - (i === 2 ? GRAV : 0));
        pO[i] += dt * vO[i];
        wO[i] += (dt * forces.TO[i]) / Icube;
      }
      RO = mul3(expRot([wO[0] * dt, wO[1] * dt, wO[2] * dt]), RO);
    }
    uPrev.set(uNew);

    if (onProgress && k - lastReport >= 500) { lastReport = k; onProgress(k / nT); }
  }
  return { log: L, metrics: metrics(D, ref, L, C), C: { Kp: C.Kp, Kd: C.Kd, Ki: C.Ki, uMax: C.uMax } };
}

/** The same summary numbers as simulate_controller / run_tasks. */
function metrics(D, ref, L, C) {
  const wc = D.wc, n = L.n;
  const m = { peakTorqueUse: new Array(N).fill(0), satPct: new Array(N).fill(0) };
  let maxE = 0, sumE2 = 0;
  for (let k = 0; k < n; k++) {
    maxE = Math.max(maxE, L.eTool[k]); sumE2 += L.eTool[k] ** 2;
    for (let j = 0; j < N; j++) {
      const u = L.u[k * 6 + j];
      m.peakTorqueUse[j] = Math.max(m.peakTorqueUse[j], Math.abs(u) / C.uMax[j]);
      if (Math.abs(L.ua[k * 6 + j] - u) > 1e-6) m.satPct[j] += 100 / n;
    }
  }
  m.maxToolErrMm = 1000 * maxE;
  m.rmsToolErrMm = 1000 * Math.sqrt(sumE2 / n);
  let maxJ = 0;
  for (let k = 0; k < n; k++) {
    const ri = Math.min(k, ref.n - 1);
    for (let j = 0; j < N; j++) maxJ = Math.max(maxJ, Math.abs(ref.q[ri * 6 + j] - L.q[k * 6 + j]));
  }
  m.maxJointErrDeg = (maxJ * 180) / Math.PI;

  if (ref.name === 'pick_place') {
    const zG = wc.tableZ + wc.obj.size / 2, e = (n - 1) * 3;
    m.cubePlaceErrMm = 1000 * Math.hypot(L.cubeP[e] - wc.obj.placeXY[0], L.cubeP[e + 1] - wc.obj.placeXY[1], L.cubeP[e + 2] - zG);
    const r = (n - 1) * 9;
    const yaw = Math.atan2(L.cubeR[r + 3], L.cubeR[r]);
    m.cubeYawErrDeg = Math.abs(yaw - wc.obj.placeYaw) * 180 / Math.PI;
    let slip = 0;
    for (let k = 0; k < n; k++) {
      if (L.grip[k] <= 0.99) continue;
      slip = Math.max(slip, Math.hypot(L.cubeP[k * 3] - L.tcp[k * 3], L.cubeP[k * 3 + 1] - L.tcp[k * 3 + 1], L.cubeP[k * 3 + 2] - L.tcp[k * 3 + 2]));
    }
    m.cubeSlipMm = 1000 * slip;
  }
  if (ref.name === 'paint') {
    const hits = sprayHits(wc, n, L.Ts, (k) => L.q.subarray(k * 6, k * 6 + 6), (k) => ref.spray[Math.min(k, ref.n - 1)]);
    const G = makeGrid(wc);
    deposit(G, hits);
    m.paint = paintStats(wc, G, hits);
    m.sprayHits = hits;
  }
  return m;
}

/** Paint layer of the planned path (no controller): the best the strokes can do. */
export function plannedPaint(D, ref) {
  const hits = sprayHits(D.wc, ref.n, 1e-3, (k) => ref.q.subarray(k * 6, k * 6 + 6), (k) => ref.spray[k]);
  const G = makeGrid(D.wc);
  deposit(G, hits);
  return { hits, stats: paintStats(D.wc, G, hits) };
}
