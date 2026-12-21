/**
 * recorder.js - renders a task run of the Tasks panel frame by frame into
 * 1280x720 JPEGs (3D view + caption + tool-error chart) and POSTs them to
 * tools/capture_server.py, which saves them; tools/frames_to_mp4.m makes the
 * MP4. Not loaded by the page: import it from the browser console.
 *
 *   const R = await import('./js/recorder.js');
 *   // simulate the runs first (Tasks panel), then, e.g. run 1 of pick-and-place:
 *   await R.recordRun('web_pick_place_ctc', 'pick_place', 1, 1,
 *                     'Pick-and-place · computed-torque control (CTC), 4 Hz');
 *
 * Frames are rendered from simulation time, not wall time, so the video plays
 * at an exact speed however slow the browser is.
 */

export const CAMERA = { pos: [2.1, 1.45, 0.25], target: [0.38, 0.55, 0.0] };
export const progress = { name: '', done: 0, total: 0 };

/**
 * @param name   output folder / video name
 * @param task   'pick_place' | 'paint' | 'hanoi'
 * @param runIdx row of the run in the results table (0 = oldest)
 * @param speed  playback speed (simulated s per video s)
 * @param title  caption title
 * @param cam    { pos, target } in three.js world coordinates (Y up)
 */
export async function recordRun(name, task, runIdx, speed, title, cam = CAMERA, fps = 30) {
  const $ = (id) => document.getElementById(id);
  const T = window.eduarm.state.tasks, { renderer, scene, camera, orbit, resize } = window.eduarm.three;
  const V = camera.position.constructor;            // THREE.Vector3
  const wc = (await (await fetch('data/eduarm_params.json')).json()).wc;

  $('tkTask').querySelector(`[data-v=${task}]`).click();
  const row = $('tkResults').querySelector(`tr[data-run="${runIdx}"]`);
  if (!row) throw new Error(`no run ${runIdx} for ${task}: simulate it first`);
  row.click();
  T.pause();
  const run = T.ui.play.run, L = run.log;
  camera.position.set(...cam.pos); orbit.target.set(...cam.target); orbit.update();

  const W = 1280, H = 720;
  renderer.setPixelRatio(1); renderer.setSize(W, H, false);
  camera.aspect = W / H; camera.updateProjectionMatrix();
  const out = document.createElement('canvas'); out.width = W; out.height = H;
  const g = out.getContext('2d');
  const chart = $('tkCanvas');

  const tEnd = (L.n - 1) * L.Ts, times = [];
  for (let i = 0; i < fps; i++) times.push(0);                       // 1 s still at the start
  for (let t = 0; t < tEnd; t += speed / fps) times.push(t);
  for (let i = 0; i < 2 * fps; i++) times.push(tEnd);                // 2 s still at the end
  Object.assign(progress, { name, done: 0, total: times.length });

  const box = (x, y, w, h) => { g.fillStyle = 'rgba(16,19,24,0.82)'; g.beginPath(); g.roundRect(x, y, w, h, 8); g.fill(); };
  const label = (p, text) => {                                       // the A / B tags (CSS labels are not in the canvas)
    const v = new V(...p).project(camera);
    const x = ((v.x + 1) / 2) * W, y = ((1 - v.y) / 2) * H;
    g.fillStyle = 'rgba(16,19,24,0.85)'; g.beginPath(); g.roundRect(x - 10, y + 14, 20, 20, 4); g.fill();
    g.fillStyle = '#e8ebf0'; g.font = '600 15px system-ui, sans-serif';
    g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, x, y + 24.5);
  };

  try {
    for (let i = 0; i < times.length; i++) {
      T.seek(times[i]);
      renderer.render(scene, camera);
      g.drawImage(renderer.domElement, 0, 0);
      if (task === 'pick_place') {                                   // DH (x, y, z) -> world (x, z, -y)
        label([wc.obj.pickXY[0], wc.tableZ, -wc.obj.pickXY[1]], 'A');
        label([wc.obj.placeXY[0], wc.tableZ, -wc.obj.placeXY[1]], 'B');
      }
      if (task === 'hanoi') {
        wc.hanoi.pegXY.forEach((xy, i) => label([xy[0], wc.tableZ, -xy[1]], 'ABC'[i]));
      }
      // caption, top left
      const k = Math.min(L.n - 1, Math.round(times[i] / L.Ts));
      const kr = Math.min(k, run.ref.n - 1);
      const phase = task === 'paint' ? (run.ref.spray[kr] > 0.5 ? 'spraying' : 'moving')
        : (L.grip[k] > 0.5 ? 'gripper closed' : 'gripper open');
      box(18, 18, 560, 86);
      g.textAlign = 'left'; g.textBaseline = 'alphabetic';
      g.fillStyle = '#e8ebf0'; g.font = '600 20px system-ui, sans-serif'; g.fillText(title, 34, 50);
      g.fillStyle = '#aab3bf'; g.font = '15px system-ui, sans-serif';
      g.fillText(`t = ${times[i].toFixed(1)} s   ·   tool error ${(1000 * L.eTool[k]).toFixed(3)} mm   ·   ${phase}   ·   ${speed}× speed`, 34, 80);
      g.fillStyle = '#7f8996'; g.font = '13px system-ui, sans-serif';
      g.fillText('Closed loop in the browser: 1 kHz controller, stepper drives, arm dynamics', 34, 98);
      // tool-error chart of the panel (all runs of this task, playhead), top right
      const cw = 470, ch = Math.round((cw * chart.height) / chart.width), x0 = W - cw - 34;
      box(x0, 18, cw + 16, ch + 46);
      g.fillStyle = '#e8ebf0'; g.font = '600 14px system-ui, sans-serif';
      g.fillText('Tool position error, mm (log scale)', x0 + 10, 40);
      let lx = x0 + 10;
      g.font = '13px system-ui, sans-serif';
      for (const r of T.ui.runs[task]) {
        g.fillStyle = r.color; g.fillRect(lx, 50, 14, 3);
        g.fillStyle = '#aab3bf'; g.fillText(r.label, lx + 19, 56);
        lx += 30 + g.measureText(r.label).width;
      }
      g.drawImage(chart, x0 + 8, 62, cw, ch);

      const blob = await new Promise((r) => out.toBlob(r, 'image/jpeg', 0.92));
      const res = await fetch(`/save/${name}--f${String(i).padStart(5, '0')}.jpg`, { method: 'POST', body: blob });
      if (!res.ok) throw new Error(`saving frame ${i} failed (${res.status}): is tools/capture_server.py serving this page?`);
      progress.done = i + 1;
    }
  } finally {
    renderer.setPixelRatio(window.devicePixelRatio);
    resize();
  }
  return times.length;
}
