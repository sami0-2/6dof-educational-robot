/**
 * sim.js - the closed loop: planned reference -> 1 kHz joint controller ->
 * stepper drives -> arm, gripper, cube and table. Port of arm_control.slx as
 * simulate_controller.m runs it (same signals, same result numbers).
 *
 * Plant (per joint, joint side):  G*eta*clamp(u, +/-Tpull(G*qd))  drives the
 * arm; rotor inertia Jr adds to M(q); friction is Simscape's Stribeck curve.
 *   (M(q) + Jr) qdd = tau_motor - h(q, qd) - friction(qd) + J_tcp' * wrench
 * The loose objects (the cube, or the Tower of Hanoi blocks) are free rigid
 * bodies: table and block-on-block penalty contact and, while the fingers are
 * closed, a spring-damper from the held object to the grasp pose
 * (tool_object_forces.m), whose reaction acts on the TCP.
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

/**
 * tool_object_forces.m in the DH base frame (z up). Objects: O[i] = { p, v, w, R }
 * (R row-major 3x3 arrays), ob[i] = { dims, graspOff }. out.F / out.T: 3 per object.
 */
function toolObjectForces(wc, ob, grip, held, O, RT, wT, pT, vT, out) {
  const F = out.F, T = out.T, FT = out.FT, TT = out.TT;
  F.fill(0); T.fill(0); FT.fill(0); TT.fill(0);
  const n = O.length, c = wc.contact;
  // table
  for (let i = 0; i < n; i++) {
    const { p, v, w } = O[i];
    const pen = wc.tableZ - (p[2] - ob[i].dims[2] / 2);
    if (pen > 0) {
      const Fn = Math.max(c.k * pen - c.c * v[2], 0);
      F[i * 3] = -c.ct * v[0]; F[i * 3 + 1] = -c.ct * v[1]; F[i * 3 + 2] = Fn;
      for (let r = 0; r < 3; r++) T[i * 3 + r] = -c.cr * w[r];
    }
  }
  // object on object
  for (let i = 0; i < n - 1; i++) {
    for (let j = i + 1; j < n; j++) {
      const [a, b] = O[i].p[2] >= O[j].p[2] ? [i, j] : [j, i];   // a above b
      const pa = O[a].p, pb = O[b].p, da = ob[a].dims, db = ob[b].dims;
      const overlap = Math.abs(pa[0] - pb[0]) < (da[0] + db[0]) / 2 && Math.abs(pa[1] - pb[1]) < (da[1] + db[1]) / 2;
      const pen = (pb[2] + db[2] / 2) - (pa[2] - da[2] / 2);
      if (overlap && pen > 0 && pen < Math.min(da[2], db[2]) / 2) {
        const vr = [0, 1, 2].map((r) => O[a].v[r] - O[b].v[r]);
        const Fn = Math.max(c.k * pen - c.c * vr[2], 0);
        const Fab = [-c.ct * vr[0], -c.ct * vr[1], Fn];
        for (let r = 0; r < 3; r++) {
          const Tab = -c.cr * (O[a].w[r] - O[b].w[r]);
          F[a * 3 + r] += Fab[r]; T[a * 3 + r] += Tab;
          F[b * 3 + r] -= Fab[r]; T[b * 3 + r] -= Tab;
        }
      }
    }
  }
  // gripper hold on the held object
  const k = Math.round(held) - 1;
  if (grip > 0 && k >= 0 && k < n) {
    const { p: pO, v: vO, w: wO, R: RO } = O[k];
    const off = ob[k].graspOff;
    const dG = [RT[0][2] * off, RT[1][2] * off, RT[2][2] * off];
    const pG = [pT[0] + dG[0], pT[1] + dG[1], pT[2] + dG[2]];
    const vG = [vT[0] + wT[1] * dG[2] - wT[2] * dG[1], vT[1] + wT[2] * dG[0] - wT[0] * dG[2], vT[2] + wT[0] * dG[1] - wT[1] * dG[0]];
    // Rdes = RT * diag(1, -1, -1): object upright under the tool-down gripper
    const Rd = [0, 1, 2].map((r) => [RT[r][0], -RT[r][1], -RT[r][2]]);
    const Re = [0, 1, 2].map((r) => [0, 1, 2].map((cc) => Rd[r][0] * RO[cc][0] + Rd[r][1] * RO[cc][1] + Rd[r][2] * RO[cc][2]));
    const eR = [0.5 * (Re[2][1] - Re[1][2]), 0.5 * (Re[0][2] - Re[2][0]), 0.5 * (Re[1][0] - Re[0][1])];
    const g = wc.grip;
    const Fg = [0, 1, 2].map((i) => grip * (g.k * (pG[i] - pO[i]) - g.c * (vO[i] - vG[i])));
    const Tg = [0, 1, 2].map((i) => grip * (g.kr * eR[i] - g.cr * (wO[i] - wT[i])));
    const d = [pO[0] - pT[0], pO[1] - pT[1], pO[2] - pT[2]];
    const dxF = [d[1] * Fg[2] - d[2] * Fg[1], d[2] * Fg[0] - d[0] * Fg[2], d[0] * Fg[1] - d[1] * Fg[0]];
    for (let i = 0; i < 3; i++) { F[k * 3 + i] += Fg[i]; T[k * 3 + i] += Tg[i]; FT[i] = -Fg[i]; TT[i] = -Tg[i] - dxF[i]; }
  }
}

/** The loose objects of a run: ref.objects (task_hanoi), or the cube at the pick spot. */
export function runObjects(wc, ref) {
  if (ref.objects) return ref.objects;
  const s = wc.obj.size;
  return [{ dims: [s, s, s], mass: wc.obj.mass, color: [0.85, 0.2, 0.15], graspOff: 0,
    p0: [...wc.obj.pickXY, wc.tableZ + s / 2], yaw0: wc.obj.pickYaw }];
}

/**
 * simulate_controller.m settled(): start heights from the touching positions,
 * each contact spring compressed by the weight it carries.
 */
function settledZ(wc, ob) {
  const n = ob.length, below = new Array(n).fill(-1), carried = ob.map((o) => o.mass);
  for (let i = 0; i < n; i++) {
    let best = -Infinity;
    for (let j = 0; j < n; j++) {
      if (j === i) continue;
      const pi = ob[i].p0, pj = ob[j].p0;
      const over = [0, 1].every((r) => Math.abs(pi[r] - pj[r]) < (ob[i].dims[r] + ob[j].dims[r]) / 2);
      if (over && pj[2] < pi[2] && pj[2] > best) { best = pj[2]; below[i] = j; }
    }
  }
  for (let i = 0; i < n; i++) for (let j = below[i]; j >= 0; j = below[j]) carried[j] += ob[i].mass;
  return ob.map((o, i) => {
    let z = o.p0[2];
    for (let j = i; j >= 0; j = below[j]) z -= (carried[j] * GRAV) / wc.contact.k;
    return z;
  });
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
  const ob = runObjects(wc, ref), nO = ob.length;
  const z0 = settledZ(wc, ob);
  const O = ob.map((o, i) => {
    const cy = Math.cos(o.yaw0), sy = Math.sin(o.yaw0), [a, b, c] = o.dims, m = o.mass;
    // principal inertias of the box (the cube: m s^2 / 6, as before)
    const I = a === b && b === c ? [m * a * a / 6, m * a * a / 6, m * a * a / 6]
      : [(m / 12) * (b * b + c * c), (m / 12) * (a * a + c * c), (m / 12) * (a * a + b * b)];
    return { p: [o.p0[0], o.p0[1], z0[i]], v: [0, 0, 0], w: [0, 0, 0], R: [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], I };
  });
  const held = ref.held || null;
  const uPrev = new Float64Array(N);          // one-sample computation delay, starts at 0
  const M = new Float64Array(N * N), A = new Float64Array(N * N), rhs = new Float64Array(N);
  const h = new Float64Array(N), dF = new Float64Array(N), tauExt = new Float64Array(N), ua = new Float64Array(N);
  const zero = new Float64Array(N);
  const forces = { F: new Float64Array(3 * nO), T: new Float64Array(3 * nO), FT: new Float64Array(3), TT: new Float64Array(3) };
  const qlim = K.QLIM;

  // logs at the controller rate
  const L = {
    n: nT, Ts, t: new Float64Array(nT), q: new Float64Array(nT * 6), u: new Float64Array(nT * 6),
    ua: new Float64Array(nT * 6), eTool: new Float64Array(nT), tcp: new Float32Array(nT * 3),
    nObj: nO, objP: new Float32Array(nT * 3 * nO), objR: new Float32Array(nT * 9 * nO),
    grip: new Float32Array(nT), held: new Float32Array(nT),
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
    const hk = held ? held[ri] : 1, hi = Math.round(hk) - 1;
    // the controller's payload model: held mass / the cube's mass (joint_controller)
    const load = hi >= 0 && hi < nO ? (grip * ob[hi].mass) / wc.obj.mass : 0;

    // controller (its output is applied in the NEXT period)
    const uNew = Float64Array.from(ctl.step(refK, q, load));

    // log the state at t_k
    L.t[k] = k * Ts;
    L.q.set(q, k * 6);
    L.u.set(uPrev, k * 6);
    const ps = sensorPoint(q), pr = sensorPoint(refK.q);
    L.eTool[k] = Math.hypot(ps[0] - pr[0], ps[1] - pr[1], ps[2] - pr[2]);
    const T6 = K.fkine(q);
    for (let r = 0; r < 3; r++) L.tcp[k * 3 + r] = T6[r][3] + T6[r][2] * wc.tool.tcp;
    for (let i = 0; i < nO; i++) {
      L.objP.set(O[i].p, (k * nO + i) * 3);
      L.objR.set(O[i].R.flat(), (k * nO + i) * 9);
    }
    L.grip[k] = grip;
    L.held[k] = hk;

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
      toolObjectForces(wc, ob, grip, hk, O, RT, wT, pT, vT, forces);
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

      // objects: free rigid bodies (w' = R I^-1 R' T; gyroscopic term neglected)
      for (let b = 0; b < nO; b++) {
        const o = O[b], m = ob[b].mass, R = o.R;
        const Tb = [0, 1, 2].map((r) => forces.T[b * 3 + r]);
        const iso = o.I[0] === o.I[1] && o.I[1] === o.I[2];
        let dw;
        if (iso) dw = Tb.map((x) => x / o.I[0]);
        else {
          const tl = [0, 1, 2].map((c) => (R[0][c] * Tb[0] + R[1][c] * Tb[1] + R[2][c] * Tb[2]) / o.I[c]);
          dw = [0, 1, 2].map((r) => R[r][0] * tl[0] + R[r][1] * tl[1] + R[r][2] * tl[2]);
        }
        for (let i = 0; i < 3; i++) {
          o.v[i] += dt * (forces.F[b * 3 + i] / m - (i === 2 ? GRAV : 0));
          o.p[i] += dt * o.v[i];
          o.w[i] += dt * dw[i];
        }
        o.R = mul3(expRot([o.w[0] * dt, o.w[1] * dt, o.w[2] * dt]), R);
      }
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
    m.cubePlaceErrMm = 1000 * Math.hypot(L.objP[e] - wc.obj.placeXY[0], L.objP[e + 1] - wc.obj.placeXY[1], L.objP[e + 2] - zG);
    const r = (n - 1) * 9;
    const yaw = Math.atan2(L.objR[r + 3], L.objR[r]);
    m.cubeYawErrDeg = Math.abs(yaw - wc.obj.placeYaw) * 180 / Math.PI;
    let slip = 0;
    for (let k = 0; k < n; k++) {
      if (L.grip[k] <= 0.99) continue;
      slip = Math.max(slip, Math.hypot(L.objP[k * 3] - L.tcp[k * 3], L.objP[k * 3 + 1] - L.tcp[k * 3 + 1], L.objP[k * 3 + 2] - L.tcp[k * 3 + 2]));
    }
    m.cubeSlipMm = 1000 * slip;
  }
  if (ref.name === 'hanoi') {
    // run_hanoi.m hanoi_metrics: final block positions vs the tower on C, slip in the fingers
    const ob = ref.objects, nO = ob.length;
    m.blockPlaceErrMm = ob.map((o, i) => {
      const e = ((n - 1) * nO + i) * 3;
      return 1000 * Math.hypot(L.objP[e] - o.goal[0], L.objP[e + 1] - o.goal[1], L.objP[e + 2] - o.goal[2]);
    });
    m.blockSlipMm = ob.map((o, i) => {
      let s = 0;
      for (let k = 0; k < n; k++) {
        if (L.grip[k] <= 0.99 || Math.round(L.held[k]) !== i + 1) continue;
        const e = (k * nO + i) * 3;
        s = Math.max(s, Math.hypot(L.objP[e] - L.tcp[k * 3], L.objP[e + 1] - L.tcp[k * 3 + 1], L.objP[e + 2] - (L.tcp[k * 3 + 2] - o.graspOff)));
      }
      return 1000 * s;
    });
    m.blocksPlaceErrMm = Math.max(...m.blockPlaceErrMm);
    m.blocksSlipMm = Math.max(...m.blockSlipMm);
    m.towerSolved = m.blockPlaceErrMm.every((e) => e < 5);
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
