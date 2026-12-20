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
 * Prints PASS or FAIL; window.checkResult holds the numbers.
 */

import * as K from './kinematics.js';
import { parseURDF, urdfFK } from './urdf.js';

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
    log(`${pass ? 'ok  ' : 'FAIL'}  ${name.padEnd(42)} ${val.toExponential(2)} ${unit} (tol ${tol.toExponential(0)})`);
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

  log('');
  log(ok ? 'PASS' : 'FAIL');
  document.body.classList.add(ok ? 'pass' : 'fail');
  window.checkResult = { pass: ok, ...res };
}

main().catch((e) => {
  log('ERROR: ' + e.message);
  log('Serve the 03_Software folder over http (see web_sim/README.md); file:// cannot fetch the URDF.');
  document.body.classList.add('fail');
  window.checkResult = { pass: false, error: e.message };
});
