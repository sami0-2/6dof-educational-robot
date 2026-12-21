/**
 * check.js - self-test of the web simulator's kinematics (opened by check.html).
 *
 * The page shows the CAD meshes placed by the URDF chain, while sliders, IK,
 * frames and readouts use the DH model in kinematics.js. This checks the two
 * agree, the same way verify_urdf.m checks the URDF against robot_dh.m:
 *   1. tool0 pose of the URDF chain == DH fkine, random q
 *   2. every URDF joint axis (world, sign included) == DH z_{i-1}
 *   3. URDF limits/speeds == QLIM / QD_MAX
 *   4. closed-form IK: every valid solution reproduces the pose, the seed's own
 *      q is found again, and an out-of-reach pose returns null
 *   5. |det J| == singularity().w (the closed-form manipulability)
 * and the task simulation against MATLAB (data/eduarm_params.json, written by
 * export_web_params.m):
 *   6. rne() of the controller's model == rne_dh.m (C.P and C.Pobj), gains
 *   7. planner == plan_task.m (joint angles, speeds, gripper, spray, held
 *      object), for all three tasks
 *   8. paint layer of the planned path == spray_deposit.m (task_results.csv)
 *   9. closed loop, both controllers, all three tasks == run_tasks.m and
 *      run_hanoi.m results (task_results.csv, hanoi_results.csv). These
 *      are loose: Simscape integrates with ode23t, this page with a fixed
 *      0.1 ms step, so the numbers agree to a few percent, not to rounding.
 * Prints PASS or FAIL; window.checkResult holds the numbers.
 */

import * as K from './kinematics.js';
import { parseURDF, urdfFK } from './urdf.js';
import { rne, controlParams } from './dynamics.js';
import { planTask, taskPickPlace, taskPaint, taskHanoi } from './planner.js';
import { simulate, plannedPaint } from './sim.js';

const URDF_URL = '../ros2_ws/src/eduarm_description/urdf/eduarm.urdf';
const N = 500;
const TOL_P = 1e-9, TOL_R = 1e-9;

const out = document.getElementById('out');
const log = (s) => { out.textContent += s + '\n'; };

// reproducible random numbers (mulberry32)
let seed = 12345;
function rand() {
  seed |= 0; seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
}
const randQ = () => K.QLIM.map(([lo, hi]) => lo + (hi - lo) * rand());

async function main() {
  const model = parseURDF(await (await fetch(URDF_URL)).text());
  const res = {};
  let ok = true;
  const report = (name, val, tol, unit = '') => {
    const pass = val <= tol;
    ok = ok && pass;
    res[name] = val;
    log(`${pass ? 'ok  ' : 'FAIL'}  ${name.padEnd(46)} ${val.toExponential(2)} ${unit} (tol ${tol.toExponential(0)})`);
  };

  // 1 + 2. URDF chain vs DH
  let eP = 0, eR = 0, eAx = 0;
  for (let n = 0; n < N; n++) {
    const q = randQ();
    const qByName = Object.fromEntries(q.map((v, i) => [`joint${i + 1}`, v]));
    const { T, axes } = urdfFK(model, qByName);
    const Ts = K.fkineAll(q);
    const [ep, er] = K.poseError(T.get('tool0'), Ts[6]);
    eP = Math.max(eP, ep); eR = Math.max(eR, er);
    for (let i = 0; i < 6; i++) {
      const a = axes.get(`joint${i + 1}`);
      const z = [Ts[i][0][2], Ts[i][1][2], Ts[i][2][2]];
      eAx = Math.max(eAx, Math.hypot(a[0] - z[0], a[1] - z[1], a[2] - z[2]));
    }
  }
  report('URDF tool0 vs DH fkine: position', eP, 1e-8, 'm');
  report('URDF tool0 vs DH fkine: rotation', eR, 1e-8, 'rad');
  report('URDF joint axes vs DH z axes', eAx, 1e-8);

  // 3. limits
  let eLim = 0, eVel = 0;
  for (let i = 0; i < 6; i++) {
    const j = model.joints.find((x) => x.name === `joint${i + 1}`);
    eLim = Math.max(eLim, Math.abs(j.limit.lower - K.QLIM[i][0]), Math.abs(j.limit.upper - K.QLIM[i][1]));
    eVel = Math.max(eVel, Math.abs(j.limit.velocity - K.QD_MAX[i]));
  }
  report('URDF limits vs QLIM', eLim, 1e-8, 'rad');
  report('URDF velocities vs QD_MAX', eVel, 1e-8, 'rad/s');

  // 4. inverse kinematics
  let ikP = 0, ikR = 0, ikSeed = 0, nSol = 0, nValid = 0;
  for (let n = 0; n < N; n++) {
    const q = randQ();
    const T = K.fkine(q);
    const sols = K.ikAll(T, q);
    nSol += sols.length;
    for (const s of sols) {
      const [ep, er] = K.poseError(K.fkine(s.q), T);   // invalid ones must still reach the pose
      ikP = Math.max(ikP, ep); ikR = Math.max(ikR, er);
      if (s.valid) {
        nValid++;
        s.q.forEach((v, j) => {
          if (v < K.QLIM[j][0] - 1e-9 || v > K.QLIM[j][1] + 1e-9) ikP = Infinity;
        });
      }
    }
    const back = K.ik(T, q);
    ikSeed = Math.max(ikSeed, back ? Math.max(...back.map((v, j) => Math.abs(v - q[j]))) : Infinity);
  }
  report('IK solutions reproduce the pose: position', ikP, 1e-9, 'm');
  report('IK solutions reproduce the pose: rotation', ikR, 1e-9, 'rad');
  report('IK nearest the seed returns the seed', ikSeed, 1e-7, 'rad');
  log(`      ${(nSol / N).toFixed(2)} solutions per pose on average, ${(nValid / N).toFixed(2)} inside the limits`);
  const far = K.makeT([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [2, 0, 0.5]);
  const unreachable = K.ik(far, [0, 0, 0, 0, 0, 0]) === null && K.ikAll(far).length === 0;
  report('IK of a pose 2 m away returns nothing', unreachable ? 0 : 1, 0);

  // 5. manipulability formula
  let eW = 0;
  for (let n = 0; n < N; n++) {
    const q = randQ();
    eW = Math.max(eW, Math.abs(Math.abs(K.det(K.jacobian(q))) - K.singularity(q).w));
  }
  report('|det J| vs a2*d4*|s3|*r*|s5|', eW, 1e-12);

  // ---------------------------------------------------------------- dynamics and tasks
  log('');
  log('Task simulation vs MATLAB (data/eduarm_params.json):');
  const D = await (await fetch('data/eduarm_params.json')).json();
  const yieldUI = () => new Promise((r) => setTimeout(r, 0));

  // 6. inverse dynamics of the controller's model, gains
  const Cc = controlParams(D, 'ctc'), Cp = controlParams(D, 'pid');
  let eTau = 0, tauScale = 0;
  D.check.q.forEach((q, k) => {
    const t1 = rne(q, D.check.qd[k], D.check.qdd[k], Cc.P), t2 = rne(q, D.check.qd[k], D.check.qdd[k], Cc.Pobj);
    for (let j = 0; j < 6; j++) {
      eTau = Math.max(eTau, Math.abs(t1[j] - D.check.tauP[k][j]), Math.abs(t2[j] - D.check.tauPobj[k][j]));
      tauScale = Math.max(tauScale, Math.abs(D.check.tauP[k][j]));
    }
  });
  report('rne (tool, tool + cube) vs rne_dh.m', eTau, 1e-9, 'N*m');
  log(`      largest torque in the test: ${tauScale.toFixed(1)} N*m`);
  let eGain = 0;
  for (const [C, ref] of [[Cp, D.check.gains.pid], [Cc, D.check.gains.ctc]]) {
    for (const f of ['Kp', 'Kd', 'Ki']) C[f].forEach((v, j) => { eGain = Math.max(eGain, Math.abs(v - ref[f][j]) / Math.abs(ref[f][j])); });
  }
  report('PID and CTC gains vs control_params.m (rel.)', eGain, 1e-12);

  // 7. planner
  const refs = {};
  for (const [name, fn] of [['pick_place', taskPickPlace], ['paint', taskPaint], ['hanoi', taskHanoi]]) {
    const ref = planTask(fn(D.wc), D.wc);
    refs[name] = ref;
    const R = D.check.plan[name];
    let eq = 0, eqd = 0, es = 0;
    R.t.forEach((t, i) => {
      const k = Math.round(t / 1e-3);
      for (let j = 0; j < 6; j++) {
        eq = Math.max(eq, Math.abs(ref.q[k * 6 + j] - R.q[i][j]));
        eqd = Math.max(eqd, Math.abs(ref.qd[k * 6 + j] - R.qd[i][j]));
      }
      es = Math.max(es, Math.abs(ref.grip[k] - R.grip[i]), Math.abs(ref.spray[k] - R.spray[i]),
        R.held ? Math.abs(ref.held[k] - R.held[i]) : 0);
    });
    report(`plan ${name}: duration`, Math.abs(ref.tEnd - R.tEnd), 1.5e-3, 's');
    report(`plan ${name}: joint angles`, eq, 1e-5, 'rad');
    report(`plan ${name}: joint speeds`, eqd, 1e-3, 'rad/s');
    report(`plan ${name}: gripper, spray and held-object commands`, es, 1e-9);
  }

  // 8. paint layer of the planned path
  const csv = (task, ctrl) => D.check.results.find((r) => r.task === task && r.controller === ctrl);
  const P0 = plannedPaint(D, refs.paint).stats, M0 = csv('paint', 'planned path');
  report('planned paint: unevenness (pct points)', Math.abs(P0.covPct - M0.paint_unevenness_pct), 0.02, '%');
  report('planned paint: thinnest (pct points)', Math.abs(P0.minPct - M0.paint_thinnest_pct), 0.02, '%');
  report('planned paint: overspray (pct points)', Math.abs(P0.oversprayPct - M0.overspray_pct), 0.02, '%');

  // 9. closed loop
  const rel = (a, b) => Math.abs(a - b) / Math.abs(b);
  for (const task of ['pick_place', 'paint', 'hanoi']) {
    for (const ctrl of ['pid', 'ctc']) {
      log(`      simulating ${task} ${ctrl.toUpperCase()} ...`);
      await yieldUI();
      const t0 = performance.now();
      const { metrics: m } = simulate(D, refs[task], { ctrl });
      const M = csv(task, ctrl.toUpperCase());
      const tag = `${task} ${ctrl.toUpperCase()}:`;
      log(`      (${((performance.now() - t0) / 1000).toFixed(1)} s) max tool error ${m.maxToolErrMm.toFixed(3)} mm, MATLAB ${M.max_tool_err_mm.toFixed(3)} mm`);
      report(`${tag} max tool error (rel.)`, rel(m.maxToolErrMm, M.max_tool_err_mm), 0.05);
      report(`${tag} peak torque use (rel.)`, rel(Math.max(...m.peakTorqueUse), M.peak_torque_use), 0.02);
      report(`${tag} time in saturation`, Math.max(...m.satPct), 0, '%');
      if (task === 'pick_place') {
        report(`${tag} cube place error (abs.)`, Math.abs(m.cubePlaceErrMm - M.cube_place_err_mm), 0.05, 'mm');
        report(`${tag} cube yaw error (abs.)`, Math.abs(m.cubeYawErrDeg - M.cube_yaw_err_deg), 0.03, 'deg');
        report(`${tag} cube slip (abs.)`, Math.abs(m.cubeSlipMm - M.cube_slip_mm), 0.005, 'mm');
      } else if (task === 'hanoi') {
        // PID lets go while the tool is still settling (0.3-0.9 mm off); the block then sticks to
        // the table by friction somewhere in that band, so the two integrators only agree to about
        // that much. CTC has settled when it lets go, and agrees to 1e-4 mm.
        report(`${tag} worst block place error (abs.)`, Math.abs(m.blocksPlaceErrMm - M.blocks_place_err_mm),
               ctrl === 'pid' ? 1 : 0.05, 'mm');
        report(`${tag} worst block slip (abs.)`, Math.abs(m.blocksSlipMm - M.blocks_slip_mm), 0.01, 'mm');
        report(`${tag} tower solved, as in MATLAB`, Number(m.towerSolved) === M.tower_solved ? 0 : 1, 0);
      } else {
        report(`${tag} coverage (pct points)`, Math.abs(m.paint.coveragePct - M.paint_coverage_pct), 1, '%');
        report(`${tag} unevenness (pct points)`, Math.abs(m.paint.covPct - M.paint_unevenness_pct), 0.5, '%');
        report(`${tag} thinnest (pct points)`, Math.abs(m.paint.minPct - M.paint_thinnest_pct), 1, '%');
      }
    }
  }

  log('');
  log(ok ? 'PASS' : 'FAIL');
  document.body.classList.add(ok ? 'pass' : 'fail');
  window.checkResult = { pass: ok, ...res };
}

main().catch((e) => {
  log('ERROR: ' + e.message);
  log('Serve the 03_Software folder over http (see web_sim/README.md); file:// cannot fetch the URDF.');
  log('The task checks need web_sim/data/eduarm_params.json (run export_web_params in MATLAB).');
  document.body.classList.add('fail');
  window.checkResult = { pass: false, error: e.message };
});
