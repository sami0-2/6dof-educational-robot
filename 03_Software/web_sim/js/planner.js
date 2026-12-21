/**
 * planner.js - the task layer: pick-and-place, painting and the Tower of Hanoi
 * as lists of tool moves, turned into a 1 kHz joint reference. Port of
 * plan_task.m, task_pick_place.m, task_paint.m and task_hanoi.m (same steps,
 * same timing, same spline).
 *
 * Difference: the IK at each 100 Hz path sample is the closed-form solution
 * nearest the previous sample (kinematics.js) instead of Newton iterations.
 * Both are exact and stay on the same branch, so the references agree
 * (check.html compares them with MATLAB's).
 */

import * as K from './kinematics.js';

const DTC = 0.01;   // s, path sampling for IK
const DT = 1e-3;    // s, controller rate

/** Number of points of MATLAB's 0:d:b (it drops a last point that overshoots b by more than rounding). */
function colonCount(b, d) {
  let n = Math.round(b / d);
  if (n * d > b + 2 * Number.EPSILON * Math.abs(b)) n -= 1;
  return n + 1;
}

/** Rest-to-rest quintic 0 -> 1. */
const minjerk = (x) => { x = Math.min(Math.max(x, 0), 1); return x * x * x * (10 - 15 * x + 6 * x * x); };

/** Flange pose (DH {6}) for a tool-down TCP pose [x y z yaw]. */
export function flangeOf(p, wc) {
  // transl(p) * Rz(yaw) * Rx(pi) * transl(0, 0, -tcp)
  const c = Math.cos(p[3]), s = Math.sin(p[3]);
  const R = [[c, s, 0], [s, -c, 0], [0, 0, -1]];
  const t = wc.tool.tcp;
  return K.makeT(R, [p[0] - R[0][2] * t, p[1] - R[1][2] * t, p[2] - R[2][2] * t]);
}

// ===================================================================== the tasks

const step = (type, pose, dur, o = {}) => ({ type, pose, dur, profile: o.profile || 'minjerk', speed: o.speed || 0, grip: o.grip || 0, spray: o.spray || 0, obj: o.obj ?? 1 });

/** task_pick_place.m: cube from A to B, turned 90 deg. */
export function taskPickPlace(wc) {
  const zG = wc.tableZ + wc.obj.size / 2, zU = zG + wc.obj.lift;
  const [A, B] = [wc.obj.pickXY, wc.obj.placeXY], yA = wc.obj.pickYaw, yB = wc.obj.placeYaw;
  const ready = [...wc.readyTcp, 0];
  const steps = [
    step('joint', [...A, zU, yA], 2.0),
    step('line', [...A, zG, yA], 1.2),
    step('wait', null, 0.5, { grip: 1 }),
    step('line', [...A, zU, yA], 1.2, { grip: 1 }),
    step('line', [...B, zU, yB], 2.5, { grip: 1 }),
    step('line', [...B, zG, yB], 1.2, { grip: 1 }),
    step('wait', null, 0.5),
    step('line', [...B, zU, yB], 1.2),
    step('joint', ready, 2.0),
  ];
  return { name: 'pick_place', steps, tcp0: ready };
}

/** task_paint.m: raster strokes across the canvas at constant speed. */
export function taskPaint(wc) {
  const c = wc.canvas.center, sz = wc.canvas.size, sp = wc.spray;
  const zT = wc.canvas.z + sp.standoff - (wc.tool.tcp - wc.tool.nozzle);
  const zUp = zT + 0.10, yaw = 0;
  const x0 = c[0] - sz[0] / 2 - 2 * sp.sigma, x1 = c[0] + sz[0] / 2 + 2 * sp.sigma + 1e-9;
  const xs = [];
  for (let k = 0; x0 + k * sp.spacing <= x1; k++) xs.push(x0 + k * sp.spacing);
  const yOn = c[1] + sz[1] / 2 + sp.overrun, yEnd = yOn + sp.ramp;
  const ready = [...wc.readyTcp, 0];
  let dirn = -1;
  const steps = [step('joint', [xs[0], -dirn * yEnd, zUp, yaw], 2.5), step('line', [xs[0], -dirn * yEnd, zT, yaw], 1.0)];
  xs.forEach((x, i) => {
    steps.push(
      step('line', [x, -dirn * yOn, zT, yaw], 0, { profile: 'accel', speed: sp.speed }),
      step('line', [x, dirn * yOn, zT, yaw], 0, { profile: 'const', speed: sp.speed, spray: 1 }),
      step('line', [x, dirn * yEnd, zT, yaw], 0, { profile: 'decel', speed: sp.speed }),
    );
    if (i < xs.length - 1) steps.push(step('line', [xs[i + 1], dirn * yEnd, zT, yaw], 0.4));
    dirn = -dirn;
  });
  steps.push(step('line', [xs[xs.length - 1], -dirn * yEnd, zUp, yaw], 1.0), step('joint', ready, 2.5));
  return { name: 'paint', steps, tcp0: ready };
}

/** The moves [from, to] (spots 1..3) that carry the top m blocks from 'from' to 'to'. */
export function hanoiMoves(m, from, to, via) {
  if (m === 0) return [];
  return [...hanoiMoves(m - 1, from, via, to), [from, to], ...hanoiMoves(m - 1, via, to, from)];
}

/**
 * task_hanoi.m: move the stack of blocks from spot A to spot C, one block at a
 * time, never a larger block on a smaller one (block 1 is the largest).
 */
export function taskHanoi(wc, n = wc.hanoi.n) {
  const H = wc.hanoi, h = H.height, peg = H.pegXY;
  const tipDepth = wc.tool.palm[2] + wc.tool.finger[2] - wc.tool.tcp;
  const zTravel = wc.tableZ + H.n * h + H.clearance + tipDepth;
  const zCentre = (level) => wc.tableZ + (level - 0.5) * h;
  const ready = [...wc.readyTcp, 0];
  const from = H.from - 1, to = H.to - 1;

  // 1. solve the puzzle and follow the stacks
  const stack = [[], [], []];
  for (let k = 1; k <= n; k++) stack[from].push(k);
  const moves = [], stacks = [];
  for (const [a1, b1] of hanoiMoves(n, H.from, H.to, 6 - H.from - H.to)) {
    const a = a1 - 1, b = b1 - 1, k = stack[a][stack[a].length - 1];
    if (stack[b].length && stack[b][stack[b].length - 1] > k) throw new Error(`block ${k} would go on a smaller block`);
    stack[a].pop(); stack[b].push(k);
    moves.push([k, a1, b1]);
    stacks.push(stack.map((s) => s.slice()));
  }

  // 2. tool moves
  const vert = (dz) => 0.6 + 2 * Math.abs(dz), across = (L) => 0.8 + 2 * L;
  const dist = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]);
  const count = [0, 0, 0];
  count[from] = n;
  const steps = [step('joint', [...peg[from], zTravel, 0], 2.0, { obj: moves[0][0] })];
  let here = peg[from];
  for (const [k, a1, b1] of moves) {
    const a = a1 - 1, b = b1 - 1;
    const zPick = zCentre(count[a]) + H.graspOff, zPlace = zCentre(count[b] + 1) + H.graspOff;
    if (dist(here, peg[a]) > 1e-9) steps.push(step('line', [...peg[a], zTravel, 0], across(dist(here, peg[a])), { obj: k }));
    steps.push(
      step('line', [...peg[a], zPick, 0], vert(zTravel - zPick), { obj: k }),
      step('wait', null, 0.5, { grip: 1, obj: k }),
      step('line', [...peg[a], zTravel, 0], vert(zTravel - zPick), { grip: 1, obj: k }),
      step('line', [...peg[b], zTravel, 0], across(dist(peg[b], peg[a])), { grip: 1, obj: k }),
      step('line', [...peg[b], zPlace, 0], vert(zTravel - zPlace), { grip: 1, obj: k }),
      step('wait', null, 0.5, { obj: k }),
      step('line', [...peg[b], zTravel, 0], vert(zTravel - zPlace), { obj: k }),
    );
    count[a]--; count[b]++;
    here = peg[b];
  }
  steps.push(step('joint', ready, 2.0, { obj: moves[moves.length - 1][0] }));

  // 3. the blocks (the n largest) and the finished tower
  const objects = [];
  for (let k = 0; k < n; k++) {
    const w = H.width[k];
    objects.push({
      dims: [w, w, h], mass: H.mass[k], color: H.color[k], graspOff: H.graspOff,
      p0: [...peg[from], zCentre(k + 1)], yaw0: 0, goal: [...peg[to], zCentre(k + 1)],
    });
  }
  return { name: 'hanoi', steps, tcp0: ready, objects, hanoi: { moves, stacks, pegs: peg } };
}

// ===================================================================== plan_task

function pathFraction(s, tau, D, L) {
  let sl;
  switch (s.profile) {
    case 'minjerk': sl = minjerk(tau / D); break;
    case 'const': sl = tau / D; break;
    case 'accel': sl = (s.speed / 2) * (tau - (D / Math.PI) * Math.sin((Math.PI * tau) / D)) / L; break;
    case 'decel': { const r = D - tau; sl = 1 - ((s.speed / 2) * (r - (D / Math.PI) * Math.sin((Math.PI * r) / D))) / L; break; }
    default: throw new Error(`unknown profile ${s.profile}`);
  }
  return Math.min(Math.max(sl, 0), 1);
}

/**
 * Clamped ("complete") cubic spline through (x, y) with zero end slopes, the
 * same as MATLAB spline(x, [0 y 0]). Returns the slopes at the knots.
 */
function splineSlopes(x, y) {
  const n = x.length - 1;
  const m = new Float64Array(n + 1);
  if (n < 2) return m;
  const h = new Float64Array(n), del = new Float64Array(n);
  for (let i = 0; i < n; i++) { h[i] = x[i + 1] - x[i]; del[i] = (y[i + 1] - y[i]) / h[i]; }
  // interior equations i = 1..n-1:  h_i m_{i-1} + 2(h_{i-1}+h_i) m_i + h_{i-1} m_{i+1} = 3(h_i del_{i-1} + h_{i-1} del_i)
  const a = new Float64Array(n + 1), b = new Float64Array(n + 1), c = new Float64Array(n + 1), d = new Float64Array(n + 1);
  for (let i = 1; i < n; i++) {
    a[i] = h[i]; b[i] = 2 * (h[i - 1] + h[i]); c[i] = h[i - 1];
    d[i] = 3 * (h[i] * del[i - 1] + h[i - 1] * del[i]);
  }
  // m_0 = m_n = 0: Thomas algorithm on rows 1..n-1
  for (let i = 2; i < n; i++) {
    const w = a[i] / b[i - 1];
    b[i] -= w * c[i - 1];
    d[i] -= w * d[i - 1];
  }
  m[n - 1] = d[n - 1] / b[n - 1];
  for (let i = n - 2; i >= 1; i--) m[i] = (d[i] - c[i] * m[i + 1]) / b[i];
  return m;
}

/**
 * plan_task.m: steps + start pose -> reference at 1 kHz.
 * @returns {{ name, t: Float64Array, q, qd, qdd: Float64Array (N*6, row = sample),
 *   grip, spray, held: Float64Array, tcp: Float64Array (N*3), stepStart: number[],
 *   tEnd, n, warnings: string[], objects, hanoi (from the task, or null) }}
 */
export function planTask(task, wc, onProgress) {
  const { steps, tcp0, name } = task;
  const nS = steps.length;
  const dur = new Array(nS), pStart = [];
  let p = tcp0.slice();
  steps.forEach((s, i) => {
    pStart.push(p.slice());
    if (s.type === 'wait') dur[i] = s.dur;
    else if (s.type === 'joint') { dur[i] = s.dur; p = s.pose.slice(); } else {
      const L = Math.hypot(s.pose[0] - p[0], s.pose[1] - p[1], s.pose[2] - p[2]);
      dur[i] = s.profile === 'minjerk' ? s.dur : s.profile === 'const' ? L / s.speed : (2 * L) / s.speed;
      p = s.pose.slice();
    }
  });
  const tStart = [0];
  dur.forEach((d) => tStart.push(tStart[tStart.length - 1] + d));
  const tEnd = tStart[nS];

  // 1. sample the path at 100 Hz, IK per sample
  const tc = [];
  const nTc = colonCount(tEnd, DTC);
  for (let k = 0; k < nTc; k++) tc.push(k * DTC);
  if (tc[tc.length - 1] < tEnd - 1e-9) tc.push(tEnd);
  const nc = tc.length;
  const Qc = Array.from({ length: 6 }, () => new Float64Array(nc));
  let q = K.ik(flangeOf(tcp0, wc), [0, 0.4, 1.8, 0, -0.8, 0]);
  if (!q) throw new Error('start pose out of reach');
  let qStepStart = q, qStepEnd = q, iCur = -1;
  for (let k = 0; k < nc; k++) {
    let i = 0;
    for (let j = 0; j < nS; j++) if (tc[k] >= tStart[j]) i = j;
    const tau = Math.min(Math.max(tc[k] - tStart[i], 0), dur[i]);
    const s = steps[i];
    if (i !== iCur) {
      qStepStart = q; iCur = i;
      if (s.type === 'joint') {
        qStepEnd = K.ik(flangeOf(s.pose, wc), q);
        if (!qStepEnd) throw new Error(`step ${i + 1}: pose out of reach`);
      }
    }
    if (s.type === 'joint') {
      const sj = minjerk(tau / dur[i]);
      q = qStepStart.map((v, j) => v + (qStepEnd[j] - v) * sj);
    } else if (s.type === 'line') {
      const pa = pStart[i], pb = s.pose;
      const L = Math.hypot(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
      const sl = pathFraction(s, tau, dur[i], L);
      const qn = K.ik(flangeOf(pa.map((v, j) => v + (pb[j] - v) * sl), wc), q);
      if (!qn) throw new Error(`step ${i + 1}: no IK solution along the line`);
      q = qn;
    }
    for (let j = 0; j < 6; j++) Qc[j][k] = q[j];
    if (onProgress && k % 500 === 0) onProgress(k / nc);
  }

  // 2. clamped spline to 1 kHz: q, qd, qdd
  const n = colonCount(tEnd, DT);
  const t = new Float64Array(n);
  for (let k = 0; k < n; k++) t[k] = k * DT;
  const Q = new Float64Array(n * 6), Qd = new Float64Array(n * 6), Qdd = new Float64Array(n * 6);
  for (let j = 0; j < 6; j++) {
    const y = Qc[j], m = splineSlopes(tc, y);
    let seg = 0;
    for (let k = 0; k < n; k++) {
      while (seg < nc - 2 && t[k] >= tc[seg + 1]) seg++;
      const h = tc[seg + 1] - tc[seg], s = (t[k] - tc[seg]) / h;
      const y0 = y[seg], y1 = y[seg + 1], m0 = m[seg], m1 = m[seg + 1];
      // cubic Hermite
      const h00 = 2 * s ** 3 - 3 * s * s + 1, h10 = s ** 3 - 2 * s * s + s, h01 = -2 * s ** 3 + 3 * s * s, h11 = s ** 3 - s * s;
      Q[k * 6 + j] = h00 * y0 + h10 * h * m0 + h01 * y1 + h11 * h * m1;
      const d00 = 6 * s * s - 6 * s, d10 = 3 * s * s - 4 * s + 1, d01 = -6 * s * s + 6 * s, d11 = 3 * s * s - 2 * s;
      Qd[k * 6 + j] = (d00 * y0 + d01 * y1) / h + d10 * m0 + d11 * m1;
      const e00 = 12 * s - 6, e10 = 6 * s - 4, e01 = -12 * s + 6, e11 = 6 * s - 2;
      Qdd[k * 6 + j] = (e00 * y0 + e01 * y1) / (h * h) + (e10 * m0 + e11 * m1) / h;
    }
  }

  // 3. TCP along the reference, gripper and airbrush signals
  const tcp = new Float64Array(n * 3);
  for (let k = 0; k < n; k++) {
    const T = K.fkine(Q.subarray(k * 6, k * 6 + 6));
    for (let r = 0; r < 3; r++) tcp[k * 3 + r] = T[r][3] + T[r][2] * wc.tool.tcp;
  }
  const grip = new Float64Array(n), spray = new Float64Array(n), held = new Float64Array(n);
  let g = 0;
  for (let i = 0; i < nS; i++) {
    const last = i === nS - 1;
    for (let k = 0; k < n; k++) {
      if (!(t[k] >= tStart[i] && t[k] < tStart[i + 1] + (last ? DT : 0))) continue;
      const ramp = Math.min((t[k] - tStart[i]) / wc.grip.tRamp, 1);
      grip[k] = g + ((steps[i].grip - g) * (1 - Math.cos(Math.PI * ramp))) / 2;
      spray[k] = steps[i].spray;
      held[k] = steps[i].obj;
    }
    g = steps[i].grip;
  }

  // 4. checks (as plan_task)
  const warnings = [];
  for (let j = 0; j < 6; j++) {
    for (let k = 0; k < n; k++) {
      const v = Q[k * 6 + j];
      if (v < K.QLIM[j][0] || v > K.QLIM[j][1]) { warnings.push(`J${j + 1} leaves its joint limit`); break; }
    }
  }
  let fold = 180, wrist = 180, peak = 0;
  for (let k = 0; k < n; k++) {
    const q3 = Q[k * 6 + 2], q5 = Q[k * 6 + 4];
    fold = Math.min(fold, 180 - Math.abs(((q3 + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI) * 180 / Math.PI);
    wrist = Math.min(wrist, Math.abs(q5) * 180 / Math.PI);
    for (let j = 0; j < 6; j++) peak = Math.max(peak, Math.abs(Qd[k * 6 + j]));
  }
  if (fold < 45) warnings.push(`elbow folds to ${fold.toFixed(0)}°: upper arm and forearm may touch`);
  if (wrist < 5) warnings.push(`J5 within ${wrist.toFixed(1)}° of the wrist singularity`);
  return {
    name, t, q: Q, qd: Qd, qdd: Qdd, grip, spray, held, tcp, n, tEnd, stepStart: tStart.slice(0, nS), warnings,
    objects: task.objects || null, hanoi: task.hanoi || null,
    stats: { minElbowDeg: fold, minWristDeg: wrist, peakSpeedDeg: (peak * 180) / Math.PI },
  };
}
