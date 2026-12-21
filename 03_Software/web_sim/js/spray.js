/**
 * spray.js - paint layer on the canvas from the airbrush's motion
 * (port of spray_deposit.m).
 *
 * The nozzle sends paint along the tool axis at a constant flow Q. Where that
 * axis meets the canvas the paint lands in a round Gaussian spot of width
 * sigma, growing in proportion to the nozzle distance d:
 *   thickness rate = Q / (2 pi sigma^2) * exp(-r^2 / (2 sigma^2))
 * Q = thickness * speed * spacing, so the PLANNED strokes give the target
 * thickness; a slower nozzle, a missed stroke or a wobble shows up directly.
 */

import * as K from './kinematics.js';

const H_GRID = 0.002;   // m, grid resolution
const DTS = 0.005;      // s, nozzle sampled every 5 ms while spraying

/** Empty thickness grid around the canvas (12 cm margin, as spray_deposit). */
export function makeGrid(wc) {
  const c = wc.canvas.center, sz = wc.canvas.size;
  const x0 = c[0] - sz[0] / 2 - 0.12, y0 = c[1] - sz[1] / 2 - 0.12;
  const nx = Math.floor((sz[0] + 0.24) / H_GRID + 1e-9) + 1;
  const ny = Math.floor((sz[1] + 0.24) / H_GRID + 1e-9) + 1;
  return { x0, y0, h: H_GRID, nx, ny, H: new Float64Array(nx * ny) };   // H[iy * nx + ix], um
}

/**
 * Spray hits along a motion: every 5 ms while the airbrush is on, where the
 * spray axis meets the canvas. qAt(k) gives the joint angles of 1 kHz sample k.
 * @returns {Float64Array} rows [t, cx, cy, sigma, amount]  (amount = Q*dts, um*m^2)
 */
export function sprayHits(wc, n, dt, qAt, sprayAt) {
  const sp = wc.spray, Q = sp.thickness * sp.speed * sp.spacing;
  const step = Math.round(DTS / dt);
  const out = [];
  for (let k = 0; k < n; k += step) {
    if (!(sprayAt(k) > 0.5)) continue;
    const T = K.fkine(qAt(k));
    const a = [T[0][2], T[1][2], T[2][2]];
    const p = [0, 1, 2].map((r) => T[r][3] + a[r] * wc.tool.nozzle);
    if (a[2] > -0.1) continue;                     // not pointing at the canvas
    const d = (wc.canvas.z - p[2]) / a[2];
    out.push(k * dt, p[0] + d * a[0], p[1] + d * a[1], (sp.sigma * d) / sp.standoff, Q * DTS);
  }
  return Float64Array.from(out);
}

/** Add hits[i0..i1) to the grid. */
export function deposit(G, hits, i0 = 0, i1 = hits.length / 5) {
  const { x0, y0, h, nx, ny, H } = G;
  for (let i = i0; i < i1; i++) {
    const cx = hits[i * 5 + 1], cy = hits[i * 5 + 2], sig = hits[i * 5 + 3], amt = hits[i * 5 + 4];
    const a = amt / (2 * Math.PI * sig * sig), inv = 1 / (2 * sig * sig), R = 4 * sig;
    const ix0 = Math.max(0, Math.ceil((cx - R - x0) / h)), ix1 = Math.min(nx - 1, Math.floor((cx + R - x0) / h));
    const iy0 = Math.max(0, Math.ceil((cy - R - y0) / h)), iy1 = Math.min(ny - 1, Math.floor((cy + R - y0) / h));
    for (let iy = iy0; iy <= iy1; iy++) {
      const dy = y0 + iy * h - cy;
      for (let ix = ix0; ix <= ix1; ix++) {
        const dx = x0 + ix * h - cx;
        H[iy * nx + ix] += a * Math.exp(-(dx * dx + dy * dy) * inv);
      }
    }
  }
}

/** Canvas statistics, as spray_deposit: mean, unevenness, thinnest, coverage, overspray. */
export function paintStats(wc, G, hits) {
  const c = wc.canvas.center, sz = wc.canvas.size, target = wc.spray.thickness;
  const { x0, y0, h, nx, ny, H } = G;
  let sum = 0, sum2 = 0, min = Infinity, max = 0, cnt = 0, good = 0;
  for (let iy = 0; iy < ny; iy++) {
    const y = y0 + iy * h;
    if (Math.abs(y - c[1]) > sz[1] / 2) continue;      // no tolerance: same edge cells as MATLAB
    for (let ix = 0; ix < nx; ix++) {
      const x = x0 + ix * h;
      if (Math.abs(x - c[0]) > sz[0] / 2) continue;
      const v = H[iy * nx + ix];
      sum += v; sum2 += v * v; cnt++;
      min = Math.min(min, v); max = Math.max(max, v);
      if (v >= 0.9 * target) good++;
    }
  }
  const mean = sum / cnt;
  const std = Math.sqrt(Math.max(0, (sum2 - cnt * mean * mean) / (cnt - 1)));
  let sprayed = 0;
  for (let i = 0; i < hits.length / 5; i++) sprayed += hits[i * 5 + 4];
  return {
    meanUm: mean,
    covPct: (100 * std) / mean,
    minPct: (100 * min) / target,
    maxPct: (100 * max) / target,
    coveragePct: (100 * good) / cnt,
    oversprayPct: sprayed > 0 ? 100 * (1 - (sum * h * h) / sprayed) : 0,
  };
}
