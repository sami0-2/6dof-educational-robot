/**
 * tasks_ui.js - the "Tasks" panel: pick-and-place, painting and the Tower of
 * Hanoi with the PID or computed-torque controller, simulated in a worker
 * (sim_worker.js), then played back in the 3D view with the work cell,
 * gripper, cube or blocks, and paint.
 *
 * ctx (from app.js): { robotRoot, setQ, stopKinematics, setFromT }
 */

import * as THREE from 'three';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import * as K from './kinematics.js';
import { makeGrid, deposit } from './spray.js';
import { taskHanoi } from './planner.js';

const $ = (id) => document.getElementById(id);
// Categorical series colours (dataviz reference palette, dark steps), fixed order:
// one slot per run, kept for the run's life.
const SERIES = ['#338ced', '#e76624', '#00a888'];
const MAX_RUNS = 3;
// Paint thickness: one-hue sequential ramp (blue), off-white canvas = none
const PAINT_STOPS = [[0, [243, 241, 234]], [0.5, [157, 200, 247]], [1.0, [37, 125, 224]], [1.3, [14, 61, 126]]];

export async function initTasks(ctx) {
  const D = await (await fetch('data/eduarm_params.json')).json();
  const wc = D.wc;
  const worker = new Worker(new URL('./sim_worker.js', import.meta.url), { type: 'module' });
  let nextId = 1, busy = false;

  const ui = {
    task: 'pick_place', ctrl: 'ctc',
    runs: { pick_place: [], paint: [], hanoi: [] },
    planned: {},
    play: null,   // { run, t, playing, speed, lastNow, hitIdx }
  };

  // ================================================================= 3D work cell

  const cell = new THREE.Group();
  ctx.robotRoot.add(cell);
  const mat = (color, o = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.75, metalness: 0.05, ...o });

  const table = new THREE.Mesh(new THREE.BoxGeometry(0.6, 1.2, 0.02), mat(0xb08a62));
  table.position.set(0.6, 0, wc.tableZ - 0.01);
  cell.add(table);

  // canvas: board + paint texture
  const cv = wc.canvas, h = 0.002;
  const board = new THREE.Mesh(new THREE.BoxGeometry(cv.size[0], cv.size[1], 0.002), mat(0xf3f1ea));
  board.position.set(cv.center[0], cv.center[1], cv.z - 0.001);
  cell.add(board);
  const texW = Math.round(cv.size[0] / h) + 1, texH = Math.round(cv.size[1] / h) + 1;
  const texCanvas = document.createElement('canvas');
  texCanvas.width = texW; texCanvas.height = texH;
  const tex2d = texCanvas.getContext('2d');
  const paintTex = new THREE.CanvasTexture(texCanvas);
  paintTex.colorSpace = THREE.SRGBColorSpace;
  const paintPlane = new THREE.Mesh(new THREE.PlaneGeometry(cv.size[0], cv.size[1]), new THREE.MeshStandardMaterial({ map: paintTex, roughness: 0.9 }));
  paintPlane.position.set(cv.center[0], cv.center[1], cv.z + 0.0004);
  cell.add(paintPlane);

  // pick and place spots (A, B), Tower of Hanoi spots (A, B, C)
  const ppSpots = new THREE.Group(), hanoiSpots = new THREE.Group();
  cell.add(ppSpots, hanoiSpots);
  const spot = (xy, label, group, s = wc.obj.size * 0.6) => {
    const g = new THREE.BufferGeometry().setFromPoints([[-s, -s], [s, -s], [s, s], [-s, s]].map(([x, y]) => new THREE.Vector3(x, y, 0)));
    const loop = new THREE.LineLoop(g, new THREE.LineBasicMaterial({ color: 0x3a2a18 }));
    loop.position.set(xy[0], xy[1], wc.tableZ + 0.0005);
    const div = document.createElement('div');
    div.className = 'frame-label';
    div.textContent = label;
    const lab = new CSS2DObject(div);
    lab.position.set(0, -s - 0.02, 0);
    loop.add(lab);
    group.add(loop);
  };
  spot(wc.obj.pickXY, 'A', ppSpots);
  spot(wc.obj.placeXY, 'B', ppSpots);
  wc.hanoi.pegXY.forEach((xy, i) => spot(xy, 'ABC'[i], hanoiSpots, 0.05));

  // cube
  const cube = new THREE.Mesh(new THREE.BoxGeometry(wc.obj.size, wc.obj.size, wc.obj.size), mat(0xd9331f, { roughness: 0.5 }));
  cube.matrixAutoUpdate = false;
  cell.add(cube);
  function setCube(p, R) {
    cube.matrix.set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
    cube.matrixWorldNeedsUpdate = true;
  }
  const zCube = wc.tableZ + wc.obj.size / 2;
  const cy0 = Math.cos(wc.obj.pickYaw), sy0 = Math.sin(wc.obj.pickYaw);
  const cubeHome = () => setCube([...wc.obj.pickXY, zCube], [cy0, -sy0, 0, sy0, cy0, 0, 0, 0, 1]);
  cubeHome();

  // Tower of Hanoi blocks (block 1 = largest), stacked on A until a run is loaded
  const hanoiTask = taskHanoi(wc);
  const blocks = hanoiTask.objects.map((o) => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(...o.dims),
      mat(new THREE.Color().setRGB(...o.color, THREE.SRGBColorSpace), { roughness: 0.6 }));
    b.matrixAutoUpdate = false;
    cell.add(b);
    return b;
  });
  const setBox = (mesh, p, R) => {
    mesh.matrix.set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
    mesh.matrixWorldNeedsUpdate = true;
  };
  const blocksHome = () => hanoiTask.objects.forEach((o, i) => setBox(blocks[i], o.p0, [1, 0, 0, 0, 1, 0, 0, 0, 1]));
  blocksHome();
  /** Show the objects of a task: the cube, or the Hanoi blocks; spots to match. */
  function showObjects(task) {
    const h = task === 'hanoi';
    cube.visible = !h;
    for (const b of blocks) b.visible = h;
    ppSpots.visible = task === 'pick_place';
    hanoiSpots.visible = h;
  }

  // tool on the flange: palm (+ airbrush), two fingers, nozzle, spray cone
  const tool = new THREE.Group();
  tool.matrixAutoUpdate = false;
  cell.add(tool);
  const t = wc.tool, toolMat = mat(0x8a929c, { metalness: 0.4, roughness: 0.45 });
  const palm = new THREE.Mesh(new THREE.BoxGeometry(...t.palm), toolMat);
  palm.position.set(0, 0, t.palm[2] / 2);
  tool.add(palm);
  const fingers = [1, -1].map((sg) => {
    const f = new THREE.Mesh(new THREE.BoxGeometry(...t.finger), toolMat);
    f.userData.sg = sg;
    tool.add(f);
    return f;
  });
  const setFingers = (grip, closedHalf = t.closedHalf) => {
    const half = t.openHalf - grip * (t.openHalf - closedHalf);
    for (const f of fingers) f.position.set(f.userData.sg * (half + t.finger[0] / 2), 0, t.palm[2] + t.finger[2] / 2);
  };
  setFingers(0);
  const nozzle = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.006, 0.012, 16), mat(0x30343a));
  nozzle.rotation.x = Math.PI / 2;
  nozzle.position.set(0, 0, t.nozzle + 0.006);
  tool.add(nozzle);
  const coneH = wc.spray.standoff;
  const coneGeom = new THREE.ConeGeometry(2 * wc.spray.sigma, coneH, 32, 1, true);
  coneGeom.rotateX(-Math.PI / 2);
  coneGeom.translate(0, 0, coneH / 2);
  const cone = new THREE.Mesh(coneGeom, new THREE.MeshBasicMaterial({ color: 0x5b9bf0, transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false }));
  cone.position.z = t.nozzle;
  cone.visible = false;
  tool.add(cone);

  function onPose(q) {
    const T = K.fkine(q);
    tool.matrix.set(...T[0], ...T[1], ...T[2], ...T[3]);
    tool.matrixWorldNeedsUpdate = true;
  }

  // paths
  const plannedLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0xbfc6d0, dashSize: 0.01, gapSize: 0.008 }));
  const actualLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: SERIES[0] }));
  plannedLine.frustumCulled = actualLine.frustumCulled = false;
  cell.add(plannedLine, actualLine);
  function setLine(line, pts, stride, n) {
    const a = new Float32Array(Math.ceil(n / stride) * 3);
    let m = 0;
    for (let k = 0; k < n; k += stride) { a[m++] = pts[k * 3]; a[m++] = pts[k * 3 + 1]; a[m++] = pts[k * 3 + 2]; }
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry();
    line.geometry.setAttribute('position', new THREE.BufferAttribute(a.subarray(0, m), 3));
    if (line.computeLineDistances) line.computeLineDistances();
  }

  // ================================================================= paint texture

  let grid = makeGrid(wc);
  const ix0 = Math.round((cv.center[0] - cv.size[0] / 2 - grid.x0) / h);
  const iy0 = Math.round((cv.center[1] - cv.size[1] / 2 - grid.y0) / h);
  const img = tex2d.createImageData(texW, texH);
  function rampColor(v) {
    for (let i = 1; i < PAINT_STOPS.length; i++) {
      const [x1, c1] = PAINT_STOPS[i], [x0, c0] = PAINT_STOPS[i - 1];
      if (v <= x1 || i === PAINT_STOPS.length - 1) {
        const u = Math.min(1, Math.max(0, (v - x0) / (x1 - x0)));
        return [0, 1, 2].map((k) => c0[k] + (c1[k] - c0[k]) * u);
      }
    }
    return PAINT_STOPS[0][1];
  }
  function drawPaint() {
    const target = wc.spray.thickness;
    for (let r = 0; r < texH; r++) {
      const iy = iy0 + (texH - 1 - r);          // image row 0 = +y edge (texture flipY)
      for (let c = 0; c < texW; c++) {
        const v = grid.H[iy * grid.nx + ix0 + c] / target;
        const col = rampColor(v), o = (r * texW + c) * 4;
        img.data[o] = col[0]; img.data[o + 1] = col[1]; img.data[o + 2] = col[2]; img.data[o + 3] = 255;
      }
    }
    tex2d.putImageData(img, 0, 0);
    paintTex.needsUpdate = true;
  }
  function resetPaint() { grid = makeGrid(wc); drawPaint(); }
  resetPaint();

  // ================================================================= panel

  const box = $('tasks');
  box.innerHTML = `
    <div class="row buttons seg" id="tkTask">
      <button data-v="pick_place" class="toggle on">Pick-and-place</button>
      <button data-v="paint" class="toggle">Painting</button>
      <button data-v="hanoi" class="toggle">Tower of Hanoi</button>
    </div>
    <p class="note" id="tkTaskNote"></p>
    <div class="row buttons seg" id="tkCtrl">
      <button data-v="pid" class="toggle" title="Each joint on its own: PID + gravity compensation">PID + gravity</button>
      <button data-v="ctc" class="toggle on" title="Uses the full dynamic model M(q), C(q, qd), g(q)">Computed torque</button>
    </div>
    <p class="note" id="tkCtrlNote"></p>
    <div class="row"><label>Bandwidth <input id="tkBw" type="range" min="2" max="8" step="0.5" value="4"> <span id="tkBwVal">4.0</span> Hz</label></div>
    <details class="sub">
      <summary>Model errors (robustness)</summary>
      <div class="row"><label title="What the controller believes the link masses are, as a share of the real ones">Controller's link masses
        <input id="tkMass" type="range" min="70" max="130" step="5" value="100"> <span id="tkMassVal">100</span> %</label></div>
      <div class="row"><label title="A mass on the flange that the controller does not know about">Unknown payload
        <input id="tkPay" type="range" min="0" max="1.5" step="0.1" value="0"> <span id="tkPayVal">0.0</span> kg</label></div>
    </details>
    <div class="row buttons">
      <button id="tkRun" class="primary">Simulate</button>
      <div class="progress" id="tkProg" hidden><i></i></div>
    </div>
    <div id="tkStage" class="msg"></div>
    <div id="tkResults"></div>
    <div id="tkPlayer" hidden>
      <div class="row buttons">
        <button id="tkPlay">Play</button>
        <input id="tkTime" type="range" min="0" max="1" step="0.001" value="0">
        <span id="tkTimeVal" class="mono">0.0 s</span>
      </div>
      <div class="row">
        <label>Speed <select id="tkSpeed"><option>0.25</option><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select> &times;</label>
        <label class="check"><input id="tkPaths" type="checkbox" checked> Tool paths</label>
      </div>
      <div class="chart" id="tkChart">
        <div class="chart-title">Tool position error (mm, log scale)</div>
        <div class="legend-row" id="tkLegend"></div>
        <canvas id="tkCanvas" height="170"></canvas>
        <div class="tooltip" id="tkTip" hidden></div>
      </div>
      <div class="legend paint-legend" id="tkPaintLegend" hidden>
        <span>paint 0</span><span class="ramp paint"></span><span>${wc.spray.thickness} µm (target)</span><span>130 %</span>
      </div>
    </div>`;

  const notes = {
    pick_place: 'Move the 50 mm cube (0.2 kg) from A to B and turn it 90°. Straight vertical approach and retreat, the gripper closes and opens with the arm at rest.',
    hanoi: `Move the tower of ${wc.hanoi.n} wooden blocks (${wc.hanoi.width.map((w) => Math.round(w * 1000)).join(' / ')} mm) from A to C, one at a time, never a larger block on a smaller one: ${2 ** wc.hanoi.n - 1} moves, solved recursively. Each block is gripped 10 mm above its centre, carried above the tallest stack and set down on the stack below it.`,
    paint: `Spray the ${cv.size[0] * 1000} × ${cv.size[1] * 1000} mm canvas one colour: back-and-forth strokes at ${wc.spray.speed} m/s, ${wc.spray.standoff * 1000} mm above it. Constant speed makes an even coat.`,
    pid: 'τ = Kp·e + Kd·ė + Ki·∫e + g(q). Each joint is a separate loop; only gravity uses the model. Gains tuned for the smallest inertia, so it lags where the arm is stretched out.',
    ctc: 'τ = M(q)(q̈d + Kd·ė + Kp·e + Ki·∫e) + C(q,q̇)q̇ + g(q). The model cancels the arm\'s inertia and coupling at every pose, so every joint follows the same error dynamics.',
  };
  const seg = (id, key, after) => {
    $(id).onclick = (e) => {
      const b = e.target.closest('button[data-v]');
      if (!b) return;
      ui[key] = b.dataset.v;
      for (const x of $(id).querySelectorAll('button')) x.classList.toggle('on', x === b);
      after && after();
    };
  };
  const refreshNotes = () => { $('tkTaskNote').textContent = notes[ui.task]; $('tkCtrlNote').textContent = notes[ui.ctrl]; showObjects(ui.task); };
  seg('tkTask', 'task', () => { refreshNotes(); showTask(); });
  seg('tkCtrl', 'ctrl', refreshNotes);
  refreshNotes();
  for (const [id, fmt] of [['tkBw', (v) => Number(v).toFixed(1)], ['tkMass', (v) => v], ['tkPay', (v) => Number(v).toFixed(1)]]) {
    $(id).oninput = () => { $(id + 'Val').textContent = fmt($(id).value); };
  }

  // ================================================================= run

  $('tkRun').onclick = () => {
    if (busy) return;
    busy = true;
    $('tkRun').disabled = true;
    $('tkProg').hidden = false;
    const settings = {
      task: ui.task, ctrl: ui.ctrl, bandwidthHz: Number($('tkBw').value),
      model: { massScale: Number($('tkMass').value) / 100 }, payloadMass: Number($('tkPay').value),
    };
    const id = nextId++;
    const t0 = performance.now();
    worker.onmessage = (e) => {
      const m = e.data;
      if (m.id !== id) return;
      if (m.error) { finish(); setStage(`Simulation failed: ${m.error}`, 'bad'); return; }
      if (!m.done) {
        $('tkProg').firstElementChild.style.width = `${(100 * m.progress).toFixed(1)}%`;
        setStage(`${m.stage}… ${(100 * m.progress).toFixed(0)} %`);
        return;
      }
      finish();
      const secs = ((performance.now() - t0) / 1000).toFixed(1);
      if (m.planned) ui.planned[settings.task] = m.planned;
      addRun(settings, m.ref, m.result);
      setStage(`Simulated ${(m.ref.tEnd + 0.5).toFixed(1)} s of motion in ${secs} s.`, 'ok');
    };
    worker.postMessage({ id, ...settings });
  };
  function finish() { busy = false; $('tkRun').disabled = false; $('tkProg').hidden = true; $('tkProg').firstElementChild.style.width = '0'; }
  function setStage(text, cls = '') { $('tkStage').textContent = text; $('tkStage').className = 'msg ' + cls; }

  function runLabel(s) {
    let l = `${s.ctrl === 'pid' ? 'PID' : 'CTC'} ${s.bandwidthHz} Hz`;
    if (s.model.massScale !== 1) l += ` · masses ${Math.round(s.model.massScale * 100)} %`;
    if (s.payloadMass > 0) l += ` · +${s.payloadMass} kg`;
    return l;
  }

  function addRun(settings, ref, result) {
    const list = ui.runs[settings.task];
    let slot = 0;
    if (list.length >= MAX_RUNS) slot = list.shift().slot;   // the oldest run goes; its colour is free again
    else { const used = new Set(list.map((r) => r.slot)); while (used.has(slot)) slot++; }
    const run = { settings, label: runLabel(settings), ref, log: result.log, m: result.metrics, slot, color: SERIES[slot] };
    list.push(run);
    if (ui.task !== settings.task) {
      ui.task = settings.task;
      for (const x of $('tkTask').querySelectorAll('button')) x.classList.toggle('on', x.dataset.v === ui.task);
      refreshNotes();
    }
    showTask();
    loadRun(run);
  }

  // ================================================================= results table

  function matlabRow(task, s) {
    if (s.bandwidthHz !== 4 || s.model.massScale !== 1 || s.payloadMass !== 0) return null;
    return (D.check.results || []).find((r) => r.task === task && r.controller === s.ctrl.toUpperCase()) || null;
  }
  const f = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? '–' : Number(v).toFixed(d));
  const TOOL_TH = '<th title="Largest distance between the real and the planned flange position">tool err<br>mm</th>';
  const HEADS = {
    pick_place: `<tr><th class="tag">run</th>${TOOL_TH}<th title="Cube centre at the end vs spot B">place<br>mm</th><th title="Cube vs gripper while held">slip<br>mm</th><th title="Largest motor torque / its limit">torque<br>%</th></tr>`,
    paint: `<tr><th class="tag">run</th>${TOOL_TH}<th title="Canvas share with at least 90 % of the target thickness">covered<br>%</th><th title="Standard deviation / mean of the thickness">uneven<br>%</th><th title="Thinnest point, % of the target">thinnest<br>%</th></tr>`,
    hanoi: `<tr><th class="tag">run</th>${TOOL_TH}<th title="Worst block: final centre vs its place in the tower on C">place<br>mm</th><th title="Worst block vs the gripper while held">slip<br>mm</th><th title="Every block within 5 mm of its place in the tower">solved</th><th title="Largest motor torque / its limit">torque<br>%</th></tr>`,
  };
  const yes = (v) => (v === undefined || v === null || Number.isNaN(v) ? '–' : v ? '✓' : '✗');
  function cellsOf(task, m) {
    if (task === 'pick_place') return [f(m.maxToolErrMm), f(m.cubePlaceErrMm, 3), f(m.cubeSlipMm, 3), f(100 * Math.max(...m.peakTorqueUse), 0)];
    if (task === 'hanoi') return [f(m.maxToolErrMm), f(m.blocksPlaceErrMm, 3), f(m.blocksSlipMm, 3), yes(m.towerSolved), f(100 * Math.max(...m.peakTorqueUse), 0)];
    return [f(m.maxToolErrMm), f(m.paint.coveragePct, 1), f(m.paint.covPct, 2), f(m.paint.minPct, 1)];
  }
  function matlabCells(task, M) {
    if (task === 'pick_place') return [f(M.max_tool_err_mm), f(M.cube_place_err_mm, 3), f(M.cube_slip_mm, 3), f(100 * M.peak_torque_use, 0)];
    if (task === 'hanoi') return [f(M.max_tool_err_mm), f(M.blocks_place_err_mm, 3), f(M.blocks_slip_mm, 3), yes(M.tower_solved), f(100 * M.peak_torque_use, 0)];
    return [f(M.max_tool_err_mm), f(M.paint_coverage_pct, 1), f(M.paint_unevenness_pct, 2), f(M.paint_thinnest_pct, 1)];
  }
  function showTask() {
    const list = ui.runs[ui.task];
    const head = HEADS[ui.task];
    const rows = [];
    for (const r of list) {
      const m = r.m, sel = ui.play && ui.play.run === r ? ' class="sel"' : '';
      const sw = `<span class="sw" style="background:${r.color}"></span>`;
      const cells = cellsOf(ui.task, m);
      rows.push(`<tr data-run="${list.indexOf(r)}"${sel} title="Click to play this run"><td class="tag">${sw}${r.label}</td>${cells.map((c) => `<td>${c}</td>`).join('')}</tr>`);
      const M = matlabRow(ui.task, r.settings);
      if (M) {
        const mc = matlabCells(ui.task, M);
        rows.push(`<tr class="ref" title="Same case in MATLAB/Simscape (05_Media/tasks/${ui.task === 'hanoi' ? 'hanoi' : 'task'}_results.csv)"><td class="tag">↳ MATLAB</td>${mc.map((c) => `<td>${c}</td>`).join('')}</tr>`);
      }
    }
    if (ui.task === 'paint' && ui.planned.paint) {
      const S = ui.planned.paint;
      rows.push(`<tr class="ref" title="Paint layer if the arm followed the plan exactly"><td class="tag">planned path</td><td>0</td><td>${f(S.coveragePct, 1)}</td><td>${f(S.covPct, 2)}</td><td>${f(S.minPct, 1)}</td></tr>`);
    }
    $('tkResults').innerHTML = list.length
      ? `<table class="results">${head}${rows.join('')}</table>`
      : '<p class="note">No runs yet. Pick a controller and press Simulate (pick-and-place takes a second or two, painting and the Tower of Hanoi about 10 s).</p>';
    $('tkResults').querySelectorAll('tr[data-run]').forEach((tr) => {
      tr.onclick = () => loadRun(list[Number(tr.dataset.run)]);
    });
    $('tkPlayer').hidden = !list.length;
    $('tkPaintLegend').hidden = ui.task !== 'paint';
    if (!list.length) {
      plannedLine.visible = actualLine.visible = false;
      cubeHome(); blocksHome(); setFingers(0);
    }
    showObjects(ui.task);
    drawChart();
  }

  // ================================================================= playback

  function loadRun(run) {
    ctx.stopKinematics();
    const tEnd = (run.log.n - 1) * run.log.Ts;
    ui.play = { run, t: 0, playing: false, speed: Number($('tkSpeed').value), lastNow: 0, hitIdx: 0, tEnd };
    $('tkTime').max = tEnd.toFixed(3);
    setLine(plannedLine, run.ref.tcp, 10, run.ref.n);
    setLine(actualLine, run.log.tcp, 10, run.log.n);
    actualLine.material.color.set(run.color);
    plannedLine.visible = actualLine.visible = $('tkPaths').checked;
    resetPaint();
    showFrame(0);
    showTask();
    setPlaying(true);
  }

  function setPlaying(on) {
    if (!ui.play) return;
    if (on && ui.play.t >= ui.play.tEnd - 1e-9) seek(0);
    ui.play.playing = on;
    ui.play.lastNow = performance.now();
    $('tkPlay').textContent = on ? 'Pause' : 'Play';
  }
  $('tkPlay').onclick = () => setPlaying(!(ui.play && ui.play.playing));
  $('tkSpeed').onchange = () => { if (ui.play) ui.play.speed = Number($('tkSpeed').value); };
  $('tkTime').oninput = () => { if (!ui.play) return; setPlaying(false); seek(Number($('tkTime').value)); };
  $('tkPaths').onchange = () => { plannedLine.visible = actualLine.visible = $('tkPaths').checked && !!ui.play; };

  function seek(tNew) {
    const P = ui.play;
    if (tNew < P.t) { resetPaint(); P.hitIdx = 0; }
    P.t = tNew;
    showFrame(tNew);
    if (P.dirty) { drawPaint(); P.dirty = false; }
  }

  function showFrame(tNow) {
    const P = ui.play, L = P.run.log, ref = P.run.ref;
    const k = Math.min(L.n - 1, Math.max(0, Math.round(tNow / L.Ts)));
    ctx.setQ(Array.from(L.q.subarray(k * 6, k * 6 + 6)));
    const nO = L.nObj, meshes = nO === 1 ? [cube] : blocks;
    for (let i = 0; i < nO; i++) {
      const j = k * nO + i;
      if (nO === 1) setCube(L.objP.subarray(j * 3, j * 3 + 3), L.objR.subarray(j * 9, j * 9 + 9));
      else setBox(meshes[i], L.objP.subarray(j * 3, j * 3 + 3), L.objR.subarray(j * 9, j * 9 + 9));
    }
    const hi = Math.round(L.held[k]) - 1;
    setFingers(L.grip[k], ref.objects && hi >= 0 && hi < ref.objects.length ? ref.objects[hi].dims[0] / 2 : t.closedHalf);
    const spraying = ref.spray[Math.min(k, ref.n - 1)] > 0.5;
    cone.visible = spraying;
    // paint laid down up to now
    const hits = P.run.m.sprayHits;
    if (hits) {
      const nH = hits.length / 5;
      let i1 = P.hitIdx;
      while (i1 < nH && hits[i1 * 5] <= tNow) i1++;
      if (i1 > P.hitIdx) { deposit(grid, hits, P.hitIdx, i1); P.hitIdx = i1; P.dirty = true; }
    }
    $('tkTime').value = tNow.toFixed(3);
    $('tkTimeVal').textContent = `${tNow.toFixed(1)} s`;
    drawChart();
  }

  let lastPaint = 0;
  function update(now) {
    const P = ui.play;
    if (!P || !P.playing) return;
    const dt = ((now - P.lastNow) / 1000) * P.speed;
    P.lastNow = now;
    const tNew = Math.min(P.tEnd, P.t + dt);
    P.t = tNew;
    showFrame(tNew);
    if (P.dirty && now - lastPaint > 80) { drawPaint(); P.dirty = false; lastPaint = now; }
    if (tNew >= P.tEnd) { if (P.dirty) { drawPaint(); P.dirty = false; } setPlaying(false); }
  }
  function pause() { if (ui.play && ui.play.playing) setPlaying(false); }

  // ================================================================= chart

  const cnv = $('tkCanvas'), tip = $('tkTip');
  let hoverX = null;
  function drawChart() {
    const list = ui.runs[ui.task];
    const W = cnv.clientWidth || 340, H = 170, dpr = window.devicePixelRatio || 1;
    if (cnv.width !== Math.round(W * dpr)) { cnv.width = Math.round(W * dpr); cnv.height = Math.round(H * dpr); }
    const g = cnv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    $('tkLegend').innerHTML = list.map((r) => `<span><i style="background:${r.color}"></i>${r.label}</span>`).join('')
      + `<span><i class="band"></i>${ui.task === 'paint' ? 'spraying' : 'gripper closed'}</span>`;
    if (!list.length) return;
    const ml = 38, mr = 8, mt = 6, mb = 20, pw = W - ml - mr, ph = H - mt - mb;
    const tMax = Math.max(...list.map((r) => (r.log.n - 1) * r.log.Ts));
    const eMax = Math.max(1e-3, ...list.map((r) => r.m.maxToolErrMm));
    const yLo = -3, yHi = Math.max(-1, Math.ceil(Math.log10(eMax)));
    const X = (t) => ml + (t / tMax) * pw;
    const Y = (mm) => mt + ph - ((Math.log10(Math.max(mm, 10 ** yLo)) - yLo) / (yHi - yLo)) * ph;
    const css = getComputedStyle(document.body);
    const muted = css.getPropertyValue('--muted').trim(), line = css.getPropertyValue('--line').trim();
    // gripper / spray bands from the plan
    const ref = list[list.length - 1].ref, sig = ui.task === 'paint' ? ref.spray : ref.grip;
    g.fillStyle = 'rgba(255,255,255,0.06)';
    let s0 = null;
    for (let k = 0; k <= ref.n; k++) {
      const on = k < ref.n && sig[k] > 0.5;
      if (on && s0 === null) s0 = k;
      if (!on && s0 !== null) { g.fillRect(X(s0 * 1e-3), mt, X(k * 1e-3) - X(s0 * 1e-3), ph); s0 = null; }
    }
    // grid + axes
    g.strokeStyle = line; g.fillStyle = muted; g.lineWidth = 1;
    g.font = '10.5px ui-monospace, Consolas, monospace';
    g.textAlign = 'right'; g.textBaseline = 'middle';
    for (let e = yLo; e <= yHi; e++) {
      const y = Math.round(Y(10 ** e)) + 0.5;
      g.beginPath(); g.moveTo(ml, y); g.lineTo(ml + pw, y); g.stroke();
      g.fillText(e >= 0 ? String(10 ** e) : (10 ** e).toFixed(-e), ml - 4, y);
    }
    const step = tMax > 40 ? 10 : 2;
    g.textAlign = 'center'; g.textBaseline = 'top';
    for (let tt = 0; tt <= tMax + 1e-9; tt += step) g.fillText(`${tt}`, X(tt), mt + ph + 4);
    g.textAlign = 'right'; g.fillText('s', ml + pw, mt + ph + 4);
    // series: max per pixel column, so peaks are never hidden
    for (const r of list) {
      g.strokeStyle = r.color; g.lineWidth = 2; g.lineJoin = 'round';
      g.beginPath();
      const L = r.log, perPx = Math.max(1, Math.floor(L.n / pw));
      for (let k0 = 0, first = true; k0 < L.n; k0 += perPx) {
        let mx = 0;
        for (let k = k0; k < Math.min(L.n, k0 + perPx); k++) mx = Math.max(mx, L.eTool[k]);
        const x = X(k0 * L.Ts), y = Y(1000 * mx);
        if (first) { g.moveTo(x, y); first = false; } else g.lineTo(x, y);
      }
      g.stroke();
    }
    // playhead
    if (ui.play && list.includes(ui.play.run)) {
      g.strokeStyle = '#e4e8ee'; g.lineWidth = 1;
      const x = Math.round(X(ui.play.t)) + 0.5;
      g.beginPath(); g.moveTo(x, mt); g.lineTo(x, mt + ph); g.stroke();
    }
    // hover crosshair
    if (hoverX !== null && hoverX >= ml && hoverX <= ml + pw) {
      const tt = ((hoverX - ml) / pw) * tMax;
      g.strokeStyle = muted; g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(hoverX + 0.5, mt); g.lineTo(hoverX + 0.5, mt + ph); g.stroke();
      g.setLineDash([]);
      const rows = list.map((r) => {
        const k = Math.min(r.log.n - 1, Math.round(tt / r.log.Ts));
        return `<div><i style="background:${r.color}"></i>${r.label}: <b>${(1000 * r.log.eTool[k]).toFixed(3)} mm</b></div>`;
      });
      tip.innerHTML = `<div class="tt">t = ${tt.toFixed(2)} s</div>${rows.join('')}`;
      tip.hidden = false;
      const left = hoverX + 12 + 190 > W ? hoverX - 200 : hoverX + 12;
      tip.style.left = `${left}px`;
      tip.style.top = '30px';
    } else tip.hidden = true;
  }
  cnv.addEventListener('mousemove', (e) => { hoverX = e.offsetX; drawChart(); });
  cnv.addEventListener('mouseleave', () => { hoverX = null; drawChart(); });
  cnv.addEventListener('click', (e) => {
    if (!ui.play) return;
    const list = ui.runs[ui.task];
    const tMax = Math.max(...list.map((r) => (r.log.n - 1) * r.log.Ts));
    const tt = ((e.offsetX - 38) / ((cnv.clientWidth || 340) - 46)) * tMax;
    setPlaying(false);
    seek(Math.min(ui.play.tEnd, Math.max(0, tt)));
  });
  new ResizeObserver(() => drawChart()).observe(cnv);

  showTask();
  return { ui, update, pause, onPose, seek: (tt) => { setPlaying(false); seek(tt); }, setVisible: (v) => { cell.visible = v; } };
}
