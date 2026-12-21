/**
 * sim_worker.js - runs plan + closed-loop simulation off the page's main
 * thread (the painting task takes ~20 s), reporting progress.
 *
 * Message in:  { id, task: 'pick_place'|'paint'|'hanoi', ctrl: 'pid'|'ctc', bandwidthHz,
 *                model: { massScale, payloadMass }, payloadMass }
 * Messages out: { id, progress 0..1, stage } ... then { id, done, ref, result, planned }
 *               or { id, error }
 */

import { planTask, taskPickPlace, taskPaint, taskHanoi } from './planner.js';
import { simulate, plannedPaint } from './sim.js';

let D = null;
const refs = {}, planned = {};

self.onmessage = async (e) => {
  const msg = e.data;
  const post = (o) => self.postMessage({ id: msg.id, ...o });
  try {
    if (!D) D = await (await fetch(new URL('../data/eduarm_params.json', import.meta.url))).json();
    if (!refs[msg.task]) {
      const make = { pick_place: taskPickPlace, paint: taskPaint, hanoi: taskHanoi }[msg.task];
      if (!make) throw new Error(`unknown task ${msg.task}`);
      const task = make(D.wc);
      refs[msg.task] = planTask(task, D.wc, (p) => post({ progress: 0.08 * p, stage: 'Planning the path (IK at 100 Hz, spline to 1 kHz)' }));
      if (msg.task === 'paint') planned.paint = plannedPaint(D, refs.paint).stats;
    }
    const ref = refs[msg.task];
    const result = simulate(D, ref, {
      ctrl: msg.ctrl, bandwidthHz: msg.bandwidthHz, model: msg.model, payloadMass: msg.payloadMass,
    }, (p) => post({ progress: 0.08 + 0.92 * p, stage: 'Simulating the closed loop (1 kHz controller, 10 kHz arm)' }));
    post({ done: true, ref, result, planned: planned[msg.task] || null });
  } catch (err) {
    post({ error: err.message || String(err) });
  }
};
