/**
 * app.js - the interactive simulator page (index.html).
 *
 * The CAD meshes are placed by the URDF chain (urdf.js); every number on the
 * page (sliders, tool pose, IK, frames, Jacobian) comes from the DH model in
 * kinematics.js. check.html confirms the two agree.
 *
 * three.js is Y-up; the robot's base frame is Z-up, so everything robot-side
 * lives in robotRoot, rotated -90 deg about X (the same as Simscape's World).
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { CSS2DRenderer, CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import * as K from './kinematics.js';
import { parseURDF, originT } from './urdf.js';
import { initTasks } from './tasks_ui.js';

const PKG = '../ros2_ws/src/eduarm_description/';
const URDF_URL = PKG + 'urdf/eduarm.urdf';
const R2D = 180 / Math.PI, D2R = Math.PI / 180;
const $ = (id) => document.getElementById(id);

// Tool pointing down (q4 = 0): tool pitch = q2 + q3 - q5, so q5 = q2 + q3 - pi.
const toolDown = (q1, q2, q3, q6 = 0) => [q1, q2, q3, 0, q2 + q3 - Math.PI, q6];
// The poses of ros2_ws/.../eduarm_bringup/scripts/demo_trajectory.py
const POSES = {
  Home: [0, 0, 0, 0, 0, 0],
  Ready: toolDown(0, 0.4, 1.6),
  Left: toolDown(1.2, 0.6, 1.3),
  Right: toolDown(-1.2, 0.2, 1.9, 0.8),
};

const state = {
  q: POSES.Ready.slice(),
  qPrev: POSES.Ready.slice(),
  qd: [0, 0, 0, 0, 0, 0],
  dragging: false,
  tasks: null,      // the Tasks panel (tasks_ui.js), once loaded
  targetOK: true,
  anim: null,
  waypoints: [],
};

// ===================================================================== scene

const viewport = $('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
viewport.prepend(renderer.domElement);
const labelRenderer = new CSS2DRenderer();
labelRenderer.domElement.className = 'labels';
viewport.append(labelRenderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1e232a);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 50);
camera.position.set(2.2, 1.6, 2.4);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0, 0.65, 0);
orbit.enableDamping = true;
orbit.update();

scene.add(new THREE.HemisphereLight(0xdfe6f0, 0x2a3038, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 1.8);
sun.position.set(3, 5, 2);
scene.add(sun);
const fill = new THREE.DirectionalLight(0xbcd0ff, 0.8);
fill.position.set(-3, 2, -2);
scene.add(fill);
const grid = new THREE.GridHelper(4, 40, 0x56606e, 0x323943);
scene.add(grid);

const robotRoot = new THREE.Group();   // DH base frame {0}, Z up
robotRoot.rotation.x = -Math.PI / 2;
scene.add(robotRoot);

function resize() {
  const w = viewport.clientWidth, h = viewport.clientHeight;
  renderer.setSize(w, h);
  labelRenderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(viewport);

// 4x4 row arrays <-> THREE.Matrix4 (column-major inside)
function toM4(T) {
  return new THREE.Matrix4().set(...T[0], ...T[1], ...T[2], ...T[3]);
}
function fromM4(m) {
  const e = m.elements;
  return [[e[0], e[4], e[8], e[12]], [e[1], e[5], e[9], e[13]], [e[2], e[6], e[10], e[14]], [0, 0, 0, 1]];
}
function setFromT(obj, T) {
  toM4(T).decompose(obj.position, obj.quaternion, obj.scale);
}

// ===================================================================== robot (URDF + meshes)

const jointObjs = [];        // joint i -> { obj (child link group), axis }
const linkMaterials = [];    // joint i -> materials of the link it moves (for highlight)
let meshesGroup = [];        // every mesh, for the "CAD meshes" toggle

async function buildRobot() {
  const model = parseURDF(await (await fetch(URDF_URL)).text());
  const loader = new STLLoader();
  const geomCache = new Map();
  const loadGeom = (url) => {
    if (!geomCache.has(url)) geomCache.set(url, loader.loadAsync(url));
    return geomCache.get(url);
  };

  async function makeLink(name) {
    const g = new THREE.Group();
    g.name = name;
    const mats = [];
    for (const v of model.links.get(name).visuals) {
      const geom = await loadGeom(v.mesh.replace('package://eduarm_description/', PKG));
      const rgba = v.rgba || [0.8, 0.82, 0.9, 1];
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(rgba[0], rgba[1], rgba[2]).multiplyScalar(0.8), metalness: 0.35, roughness: 0.5,
      });
      const mesh = new THREE.Mesh(geom, mat);
      setFromT(mesh, originT(v.origin));
      g.add(mesh);
      meshesGroup.push(mesh);
      mats.push(mat);
    }
    return { g, mats };
  }

  const groups = new Map();
  const root = await makeLink(model.root);
  groups.set(model.root, root.g);
  robotRoot.add(root.g);
  let pending = model.joints.slice();
  while (pending.length) {
    const next = [];
    for (const j of pending) {
      if (!groups.has(j.parent)) { next.push(j); continue; }
      const originGroup = new THREE.Group();
      setFromT(originGroup, originT(j.origin));
      groups.get(j.parent).add(originGroup);
      const child = await makeLink(j.child);
      originGroup.add(child.g);
      groups.set(j.child, child.g);
      const m = /^joint(\d)$/.exec(j.name);
      if (m && j.type === 'revolute') {
        const i = Number(m[1]) - 1;
        jointObjs[i] = { obj: child.g, axis: new THREE.Vector3(...j.axis) };
        linkMaterials[i] = child.mats;
      }
    }
    if (next.length === pending.length) throw new Error('URDF tree is not connected');
    pending = next;
  }
  for (let i = 0; i < 6; i++) if (!jointObjs[i]) throw new Error(`joint${i + 1} not found in the URDF`);
}

function highlightLink(i, on) {
  for (const m of linkMaterials[i] || []) m.emissive.setHex(on ? 0x6a4a10 : 0x000000);
}

// ===================================================================== frames, target, path

function makeLabel(text) {
  const div = document.createElement('div');
  div.className = 'frame-label';
  div.textContent = text;
  return new CSS2DObject(div);
}

const dhFrames = [];
for (let i = 0; i <= 6; i++) {
  const g = new THREE.Group();
  g.add(new THREE.AxesHelper(i === 0 ? 0.2 : 0.12));
  const label = makeLabel(`{${i}}`);
  label.position.set(0.02, 0.02, 0.02);
  g.add(label);
  g.visible = false;
  robotRoot.add(g);
  dhFrames.push(g);
}

const toolFrame = new THREE.AxesHelper(0.14);
robotRoot.add(toolFrame);

// IK target: amber ball + axes, moved by the gizmo
const target = new THREE.Group();
const targetBall = new THREE.Mesh(
  new THREE.SphereGeometry(0.022, 24, 16),
  new THREE.MeshStandardMaterial({ color: 0xf0a030, emissive: 0x402000, transparent: true, opacity: 0.85 }),
);
target.add(targetBall, new THREE.AxesHelper(0.09));
robotRoot.add(target);

const gizmo = new TransformControls(camera, renderer.domElement);
gizmo.setSize(0.75);
gizmo.setSpace('world');
gizmo.attach(target);
scene.add(gizmo.getHelper ? gizmo.getHelper() : gizmo);
gizmo.addEventListener('dragging-changed', (e) => {
  orbit.enabled = !e.value;
  state.dragging = e.value;
  if (e.value) { stopAnim(); state.tasks?.pause(); }
  else if (!state.targetOK) { syncTarget(); setMsg('ikmsg', 'Out of reach or outside the joint limits: the target went back to the tool.', 'bad'); setTargetOK(true); }
});
gizmo.addEventListener('objectChange', () => {
  if (!state.dragging) return;
  target.updateMatrix();
  const sol = K.ik(fromM4(target.matrix), state.q);
  setTargetOK(!!sol);
  if (sol) { setQ(sol, { fromTarget: true }); setMsg('ikmsg', ''); }
  else setMsg('ikmsg', 'No IK solution here (out of reach or beyond a joint limit).', 'bad');
});

function setTargetOK(ok) {
  state.targetOK = ok;
  targetBall.material.color.setHex(ok ? 0xf0a030 : 0xe5534b);
}
function syncTarget() {
  setFromT(target, K.fkine(state.q));
}

// tool path trace
const PATH_MAX = 4000;
const pathGeom = new THREE.BufferGeometry();
pathGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(PATH_MAX * 3), 3));
pathGeom.setDrawRange(0, 0);
const pathLine = new THREE.Line(pathGeom, new THREE.LineBasicMaterial({ color: 0x5b9bf0 }));
pathLine.frustumCulled = false;
robotRoot.add(pathLine);
let pathN = 0;
function clearPath() { pathN = 0; pathGeom.setDrawRange(0, 0); }
function pushPath(p) {
  if (pathN >= PATH_MAX) return;
  pathGeom.attributes.position.setXYZ(pathN++, p[0], p[1], p[2]);
  pathGeom.attributes.position.needsUpdate = true;
  pathGeom.setDrawRange(0, pathN);
}

// ===================================================================== workspace cloud

let workspace = null;
function buildWorkspace() {
  const N = 40000;
  const pos = new Float32Array(N * 3), col = new Float32Array(N * 3);
  const lo = new THREE.Color(0xf28e2b), hi = new THREE.Color(0x1f6fd1), c = new THREE.Color();
  const wMaxPos = K.W_MAX; // with |sin q5| = 1
  for (let n = 0; n < N; n++) {
    const q1 = -Math.PI + 2 * Math.PI * Math.random();
    const q2 = K.QLIM[1][0] + (K.QLIM[1][1] - K.QLIM[1][0]) * Math.random();
    const q3 = K.QLIM[2][0] + (K.QLIM[2][1] - K.QLIM[2][0]) * Math.random();
    const p = K.wristCentre(q1, q2, q3);
    pos.set(p, n * 3);
    const w = K.singularity([q1, q2, q3, 0, Math.PI / 2, 0]).w / wMaxPos;
    c.copy(lo).lerp(hi, Math.sqrt(w));
    col.set([c.r, c.g, c.b], n * 3);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  workspace = new THREE.Points(g, new THREE.PointsMaterial({
    size: 0.008, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false,
  }));
  robotRoot.add(workspace);
}

// ===================================================================== joint panel

const jointUI = [];
function buildJointPanel() {
  const box = $('joints');
  K.JOINT_NAMES.forEach((name, i) => {
    const [lo, hi] = K.QLIM[i].map((v) => Math.round(v * R2D));
    const row = document.createElement('div');
    row.className = 'joint';
    row.innerHTML = `
      <span class="name"><b>J${i + 1}</b>${name}</span>
      <input type="range" min="${lo}" max="${hi}" step="0.1">
      <input type="number" min="${lo}" max="${hi}" step="1" title="degrees">
      <span></span><span class="speed"><i></i></span><span class="lim">±${hi}°</span>`;
    const [range, num] = row.querySelectorAll('input');
    const onInput = (v) => {
      stopAnim();
      state.tasks?.pause();
      const q = state.q.slice();
      q[i] = Math.max(lo, Math.min(hi, Number(v))) * D2R;
      setQ(q);
    };
    range.addEventListener('input', () => onInput(range.value));
    num.addEventListener('change', () => onInput(num.value));
    row.addEventListener('mouseenter', () => highlightLink(i, true));
    row.addEventListener('mouseleave', () => highlightLink(i, false));
    box.append(row);
    jointUI.push({ range, num, bar: row.querySelector('.speed i') });
  });

  for (const [name, q] of Object.entries(POSES)) {
    const b = document.createElement('button');
    b.textContent = name;
    b.title = 'Joint move to this pose (from the ROS 2 demo route)';
    b.addEventListener('click', () => moveJoint(q));
    $('presets').append(b);
  }
}

// ===================================================================== state update + readouts

function setQ(q, opts = {}) {
  state.q = q.slice();
  for (let i = 0; i < 6; i++) jointObjs[i].obj.quaternion.setFromAxisAngle(jointObjs[i].axis, q[i]);
  const Ts = K.fkineAll(q);
  Ts.forEach((T, i) => setFromT(dhFrames[i], T));
  setFromT(toolFrame, Ts[6]);
  if (!opts.fromTarget && !state.dragging) { syncTarget(); setTargetOK(true); }
  if (state.anim && $('showPath').checked) pushPath(K.posOf(Ts[6]));
  updateReadouts(Ts[6]);
  state.tasks?.onPose(q);
}

const fmt = (v, w = 7, d = 3) => v.toFixed(d).replace('-0.000', ' 0.000').padStart(w);

function updateReadouts(T) {
  const q = state.q;
  jointUI.forEach((u, i) => {
    const deg = q[i] * R2D;
    if (document.activeElement !== u.range) u.range.value = deg.toFixed(1);
    if (document.activeElement !== u.num) u.num.value = deg.toFixed(1);
  });

  $('tmatrix').textContent = T.map((row) => row.map((v) => fmt(v)).join(' ')).join('\n');

  const poseInputs = ['px', 'py', 'pz', 'rx', 'ry', 'rz'].map($);
  if (!poseInputs.includes(document.activeElement)) {
    const rpy = K.rToRpy(K.rotOf(T));
    [T[0][3] * 1000, T[1][3] * 1000, T[2][3] * 1000, ...rpy.map((a) => a * R2D)]
      .forEach((v, k) => { poseInputs[k].value = (Math.abs(v) < 0.05 ? 0 : v).toFixed(1); });
  }

  updateConfigs(T);
  updateBadges(T);
  updateDH();
}

function updateConfigs(T) {
  const sols = K.ikAll(T, state.q);
  const rows = ['<tr><th class="tag" title="wrist centre in front of / behind the shoulder">shoulder</th><th title="sign of q3">elb</th><th title="sign of q5">wr</th><th>q1</th><th>q2</th><th>q3</th><th>q4</th><th>q5</th><th>q6</th></tr>'];
  sols.forEach((s, k) => {
    const cur = s.valid && s.q.every((v, j) => Math.abs(v - state.q[j]) < 1e-6);
    const cls = !s.valid ? 'invalid' : cur ? 'current' : '';
    const title = !s.valid ? 'Breaks a joint limit' : cur ? 'Current configuration' : 'Click to move here';
    rows.push(`<tr class="${cls}" data-k="${k}" title="${title}"><td class="tag">${s.shoulder}</td><td>${s.elbow}</td><td>${s.wrist}</td>${
      s.q.map((v) => `<td>${(v * R2D).toFixed(0)}</td>`).join('')}</tr>`);
  });
  if (!sols.length) rows.push('<tr><td colspan="9">none</td></tr>');
  const table = $('configs');
  table.innerHTML = rows.join('');
  table.onclick = (e) => {
    const tr = e.target.closest('tr[data-k]');
    if (!tr || tr.classList.contains('invalid') || tr.classList.contains('current')) return;
    moveJoint(sols[Number(tr.dataset.k)].q);
  };
}

function updateBadges(T) {
  const s = K.singularity(state.q);
  const pct = (100 * s.w) / K.W_MAX;
  const out = [`<span class="badge" title="|det J| / its largest possible value. 0 = singular: the tool cannot move in some direction.">Manipulability ${pct.toFixed(0)} %<span class="meter"><i style="width:${pct}%"></i></span></span>`];
  if (s.wrist < 0.1) out.push('<span class="badge warn" title="J4 and J6 are in line: rotating either does the same thing">Near wrist singularity (q5 ≈ 0)</span>');
  if (s.elbow < 0.1) out.push('<span class="badge warn" title="Arm stretched straight: it cannot move further out">Near elbow singularity (arm straight)</span>');
  if (s.shoulder < 0.05) out.push('<span class="badge warn" title="Wrist centre on the J1 axis: q1 is undefined">Near shoulder singularity</span>');
  const Ts = K.fkineAll(state.q);
  const minZ = Math.min(...Ts.slice(2).map((t) => t[2][3]));
  if (minZ < 0) out.push('<span class="badge bad">Arm below the floor</span>');
  const reach = Math.hypot(T[0][3], T[1][3], T[2][3] - K.DH[0].d);
  out.push(`<span class="badge" title="Distance from the shoulder (J2 axis) to the tool frame">Tool ${(reach * 1000).toFixed(0)} mm from the shoulder</span>`);
  $('badges').innerHTML = out.join('');
}

function buildDHTable() {
  $('dhtable').innerHTML = '<tr><th>i</th><th>&theta; = q + off (&deg;)</th><th>d (m)</th><th>a (m)</th><th>&alpha; (&deg;)</th></tr>' +
    K.DH.map((L, i) => `<tr><td>${i + 1}</td><td class="live" id="dhth${i}"></td><td>${L.d.toFixed(3)}</td><td>${L.a.toFixed(3)}</td><td>${(L.alpha * R2D).toFixed(0)}</td></tr>`).join('');
}
function updateDH() {
  K.DH.forEach((L, i) => {
    const off = Math.round(L.offset * R2D);
    $(`dhth${i}`).textContent = `${(state.q[i] * R2D).toFixed(1)} ${off >= 0 ? '+' : '−'} ${Math.abs(off)}`;
  });
}

function setMsg(id, text, cls = '') {
  const el = $(id);
  el.textContent = text;
  el.className = 'msg ' + cls;
}

// ===================================================================== motion

const speedScale = () => Number($('speed').value) / 100;

/** Joint-space move: every joint follows a quintic, all start and stop together. */
function jointSegment(qa, qb) {
  const dur = Math.max(0.3, ...qa.map((v, j) => (K.QUINTIC_PEAK * Math.abs(qb[j] - v)) / (K.QD_MAX[j] * speedScale())));
  return { dur, qEnd: qb, f: (tau) => { const s = K.quintic(tau); return qa.map((v, j) => v + (qb[j] - v) * s); } };
}

/**
 * Straight-line tool move from fkine(qa) to Tb: position on a line, orientation
 * by slerp, closed-form IK at each step seeded with the previous step. Fails if
 * a step has no solution or a joint jumps (the line passes a singularity).
 */
function linearSegment(qa, Tb) {
  const Ta = K.fkine(qa);
  const pa = new THREE.Vector3(...K.posOf(Ta)), pb = new THREE.Vector3(...K.posOf(Tb));
  const qa4 = new THREE.Quaternion().setFromRotationMatrix(toM4(Ta));
  const qb4 = new THREE.Quaternion().setFromRotationMatrix(toM4(Tb));
  const dist = pa.distanceTo(pb), ang = qa4.angleTo(qb4);
  const N = Math.min(600, Math.max(30, Math.ceil(dist / 0.003), Math.ceil(ang / 0.01)));
  const path = [qa.slice()];
  const p = new THREE.Vector3(), quat = new THREE.Quaternion(), m = new THREE.Matrix4();
  for (let k = 1; k <= N; k++) {
    const s = k / N;
    p.lerpVectors(pa, pb, s);
    quat.slerpQuaternions(qa4, qb4, s);
    m.compose(p, quat, new THREE.Vector3(1, 1, 1));
    const qn = K.ik(fromM4(m), path[k - 1]);
    if (!qn) return { error: `no IK solution ${Math.round(s * 100)} % along the line (out of reach or a joint limit)` };
    if (qn.some((v, j) => Math.abs(v - path[k - 1][j]) > 0.25)) {
      return { error: `a joint jumps ${Math.round(s * 100)} % along the line: it passes through a singularity` };
    }
    path.push(qn);
  }
  // Timing along the line (path parameter s from 0 to 1). At each sample the
  // speed sd = ds/dt is capped so that every joint stays under its maximum
  // (|dq_j/ds| * sd <= qd_max_j) and the tool under LIN_V / LIN_W. Near a
  // singularity dq/ds grows, so the arm slows down there. A forward and a
  // backward pass then limit the path acceleration (start and stop at rest).
  const sc = speedScale();
  const ds = 1 / N;
  const sdCap = [], sd = [];
  for (let k = 0; k <= N; k++) {
    const a = path[Math.max(0, k - 1)], b = path[Math.min(N, k + 1)];
    const span = (Math.min(N, k + 1) - Math.max(0, k - 1)) * ds;
    let cap = Math.min(dist > 1e-9 ? (LIN_V * sc) / dist : Infinity, ang > 1e-9 ? (LIN_W * sc) / ang : Infinity);
    for (let j = 0; j < 6; j++) {
      const dqds = Math.abs(b[j] - a[j]) / span;
      if (dqds > 1e-12) cap = Math.min(cap, (K.QD_MAX[j] * sc) / dqds);
    }
    sdCap.push(Number.isFinite(cap) ? cap : 1 / 0.3);
  }
  const sdd = Math.min(dist > 1e-9 ? (LIN_A * sc) / dist : Infinity, ang > 1e-9 ? (LIN_ALPHA * sc) / ang : Infinity, 1e3);
  sd[0] = 0;
  for (let k = 1; k <= N; k++) sd[k] = Math.min(sdCap[k], Math.sqrt(sd[k - 1] ** 2 + 2 * sdd * ds));
  sd[N] = 0;
  for (let k = N - 1; k >= 0; k--) sd[k] = Math.min(sd[k], Math.sqrt(sd[k + 1] ** 2 + 2 * sdd * ds));
  const t = [0];
  for (let k = 1; k <= N; k++) t.push(t[k - 1] + (2 * ds) / Math.max(1e-9, sd[k - 1] + sd[k]));
  const dur = t[N];
  const f = (tau) => {
    const tt = tau * dur;
    let lo = 0, hi = N;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (t[mid] <= tt) lo = mid; else hi = mid; }
    const u = Math.min(1, Math.max(0, (tt - t[lo]) / (t[hi] - t[lo] || 1)));
    return path[lo].map((v, j) => v + (path[hi][j] - v) * u);
  };
  const slowest = Math.min(...sdCap) * dist;
  return { dur, qEnd: path[N], f, slowest };
}

// tool speed/acceleration limits of straight-line moves (at 100 % speed)
const LIN_V = 0.5, LIN_W = 1.5, LIN_A = 1.0, LIN_ALPHA = 3.0; // m/s, rad/s, m/s^2, rad/s^2

function startAnim(segments, loop = false) {
  const total = segments.reduce((a, s) => a + s.dur, 0);
  state.anim = { segments, total, t0: performance.now(), loop };
  clearPath();
}
function stopAnim() { state.anim = null; }

function moveJoint(qGoal) {
  stopAnim();
  state.tasks?.pause();
  setMsg('ikmsg', '');
  startAnim([jointSegment(state.q, qGoal)]);
}

function stepAnim(now) {
  const a = state.anim;
  if (!a) return;
  let t = (now - a.t0) / 1000;
  if (t >= a.total) {
    if (a.loop) { a.t0 = now; t = 0; clearPath(); } else {
      const last = a.segments[a.segments.length - 1];
      setQ(last.f(1));
      state.anim = null;
      return;
    }
  }
  for (const seg of a.segments) {
    if (t <= seg.dur) { setQ(seg.f(t / seg.dur)); return; }
    t -= seg.dur;
  }
}

// ===================================================================== trajectory panel

function renderWaypoints() {
  const ol = $('waypoints');
  ol.innerHTML = '';
  state.waypoints.forEach((q, k) => {
    const p = K.posOf(K.fkine(q)).map((v) => Math.round(v * 1000));
    const li = document.createElement('li');
    li.innerHTML = `[${p.join(', ')}] mm <button title="Joint move to this waypoint">go</button><button title="Remove">×</button>`;
    const [go, del] = li.querySelectorAll('button');
    go.onclick = () => moveJoint(q);
    del.onclick = () => { state.waypoints.splice(k, 1); renderWaypoints(); };
    ol.append(li);
  });
  $('btnPlay').disabled = state.waypoints.length < 2;
}

function playTrajectory() {
  const wps = state.waypoints;
  if (wps.length < 2) return;
  const linear = $('interp').value === 'linear';
  const loop = $('loop').checked;
  const segments = [jointSegment(state.q, wps[0])];   // get to the start with a joint move
  let q = wps[0];
  const route = loop ? [...wps.slice(1), wps[0]] : wps.slice(1);
  for (let k = 0; k < route.length; k++) {
    const seg = linear ? linearSegment(q, K.fkine(route[k])) : jointSegment(q, route[k]);
    if (seg.error) { setMsg('trajmsg', `Segment ${k + 1} → ${k + 2}: ${seg.error}. Try joint interpolation.`, 'bad'); return; }
    segments.push(seg);
    q = seg.qEnd;
  }
  const body = segments.slice(1);
  const total = body.reduce((a, s) => a + s.dur, 0);
  let text = `${body.length} segments, ${total.toFixed(1)} s at ${$('speed').value} % speed (${body.map((s) => s.dur.toFixed(1)).join(' + ')} s).`;
  if (linear) {
    const slow = Math.min(...body.map((s) => s.slowest));
    text += ` Tool speed limit drops to ${(slow * 1000).toFixed(0)} mm/s where the joints run at their maximum (near a singularity).`;
  }
  setMsg('trajmsg', text, 'ok');
  stopAnim();
  state.tasks?.pause();
  if (loop) {
    // run the lead-in once, then loop the route
    const lead = segments[0];
    startAnim([lead]);
    state.anim.onDone = () => startAnim(segments.slice(1), true);
  } else {
    startAnim(segments);
  }
}

// ===================================================================== wire up the controls

function wireControls() {
  $('btnMove').onclick = () => {
    const v = ['px', 'py', 'pz', 'rx', 'ry', 'rz'].map((id) => Number($(id).value));
    const T = K.makeT(K.rpyToR(v[3] * D2R, v[4] * D2R, v[5] * D2R), v.slice(0, 3).map((x) => x / 1000));
    const sol = K.ik(T, state.q);
    if (!sol) { setMsg('ikmsg', 'No IK solution for that pose (out of reach or beyond a joint limit).', 'bad'); return; }
    moveJoint(sol);
    setMsg('ikmsg', 'Solved: moving with a joint move.', 'ok');
  };
  for (const id of ['px', 'py', 'pz', 'rx', 'ry', 'rz']) {
    $(id).addEventListener('keydown', (e) => { if (e.key === 'Enter') $('btnMove').click(); });
  }
  $('btnDown').onclick = () => {
    const T = K.fkine(state.q);
    // keep position and the tool x axis' heading, z straight down
    const yaw = Math.atan2(T[1][0], T[0][0]);
    const Td = K.makeT(K.rpyToR(Math.PI, 0, yaw), K.posOf(T));
    const sol = K.ik(Td, state.q);
    if (!sol) { setMsg('ikmsg', 'Cannot point the tool down here.', 'bad'); return; }
    moveJoint(sol);
  };

  const gzButtons = { gzTranslate: 'translate', gzRotate: 'rotate' };
  for (const [id, mode] of Object.entries(gzButtons)) {
    $(id).onclick = () => {
      gizmo.setMode(mode);
      for (const other of Object.keys(gzButtons)) $(other).classList.toggle('on', other === id);
    };
  }
  $('gzSpace').onclick = () => {
    const local = gizmo.space === 'world';
    gizmo.setSpace(local ? 'local' : 'world');
    $('gzSpace').textContent = local ? 'Tool axes' : 'Base axes';
  };

  $('btnAddWp').onclick = () => { state.waypoints.push(state.q.slice()); renderWaypoints(); };
  $('btnClearWp').onclick = () => { state.waypoints = []; renderWaypoints(); clearPath(); };
  $('btnDemoWp').onclick = () => {
    state.waypoints = [POSES.Home, POSES.Ready, POSES.Left, POSES.Right, POSES.Ready].map((q) => q.slice());
    renderWaypoints();
  };
  $('btnPlay').onclick = playTrajectory;
  $('btnStop').onclick = stopAnim;
  $('speed').oninput = () => { $('speedVal').textContent = $('speed').value; };

  $('showFrames').onchange = (e) => dhFrames.forEach((f) => { f.visible = e.target.checked; });
  $('showMeshes').onchange = (e) => meshesGroup.forEach((m) => { m.visible = e.target.checked; });
  $('showGizmo').onchange = (e) => {
    target.visible = e.target.checked;
    gizmo.enabled = e.target.checked;
    (gizmo.getHelper ? gizmo.getHelper() : gizmo).visible = e.target.checked;
  };
  $('showWorkspace').onchange = (e) => {
    if (!workspace) buildWorkspace();
    workspace.visible = e.target.checked;
    $('wsLegend').hidden = !e.target.checked;
  };
  $('showCell').onchange = (e) => state.tasks?.setVisible(e.target.checked);
  $('showPath').onchange = (e) => { pathLine.visible = e.target.checked; };
}

// ===================================================================== main loop

let lastT = performance.now();
function frame(now) {
  const dt = Math.max(1e-3, (now - lastT) / 1000);
  lastT = now;
  const wasAnim = state.anim;
  stepAnim(now);
  state.tasks?.update(now);
  if (wasAnim && !state.anim && wasAnim.onDone) wasAnim.onDone();

  // joint speeds (smoothed), shown as a share of the target maximum
  for (let j = 0; j < 6; j++) {
    const qd = (state.q[j] - state.qPrev[j]) / dt;
    state.qd[j] += 0.3 * (qd - state.qd[j]);
    const pct = (100 * Math.abs(state.qd[j])) / K.QD_MAX[j];
    const bar = jointUI[j].bar;
    bar.style.width = `${Math.min(100, pct)}%`;
    bar.classList.toggle('over', pct > 100.5);
    bar.parentElement.title = `${(Math.abs(state.qd[j]) * R2D).toFixed(0)} °/s of ${(K.QD_MAX[j] * R2D).toFixed(0)} °/s`;
  }
  state.qPrev = state.q.slice();

  orbit.update();
  renderer.render(scene, camera);
  labelRenderer.render(scene, camera);
  requestAnimationFrame(frame);
}

async function main() {
  buildJointPanel();
  buildDHTable();
  wireControls();
  renderWaypoints();
  resize();
  try {
    await buildRobot();
  } catch (e) {
    const el = $('loading');
    el.classList.add('error');
    el.innerHTML = `Could not load the robot: ${e.message}<br><br>Serve the <code>03_Software</code> folder over http
      (see <code>web_sim/README.md</code>); opening the file directly (file://) cannot load the URDF.
      If the meshes fail, run <code>git lfs pull</code>.`;
    throw e;
  }
  $('loading').remove();
  setQ(state.q);
  // For the browser console (F12): e.g. eduarm.K.fkine(eduarm.state.q), eduarm.setQ([0, 0.5, 1, 0, 0, 0])
  // console access (also used to render video frames: see README "Recording")
  window.eduarm = { K, state, setQ, stepAnim, three: { renderer, scene, camera, orbit, resize } };
  requestAnimationFrame(frame);
  try {
    state.tasks = await initTasks({ robotRoot, setQ, stopKinematics: stopAnim });
    state.tasks.onPose(state.q);
  } catch (e) {
    $('tasks').innerHTML = `<p class="msg bad">Could not load the task simulation: ${e.message}.
      It needs <code>web_sim/data/eduarm_params.json</code> (run <code>export_web_params</code> in MATLAB).</p>`;
    console.error(e);
  }
}

main();
