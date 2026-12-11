// XZ path view: side view of the vertical plane through the bridge-start forward axis.
//
// Horizontal: forward distance from the path origin [m]; vertical: height above the
// take-off floor [m]. Dashed: the planned path (from the controller's own shape
// definitions, sent by the station); gold: the moving reference; blue: the vehicle.

import { colors, fitCanvas, niceStep } from './util.js';

const KEEP_S = 120;

export class XzView {
  constructor(canvas) {
    this.canvas = canvas;
    this.clear();
  }

  clear() {
    this.trail = [];      // [t, x, z, xRef, zRef, yDev]
    this.key = null;
  }

  // One controller frame. Records only while an XZ path is running or holding its end.
  push(t, ctl) {
    const pattern = ctl?.position_test_pattern || '';
    if (!pattern.startsWith('xz_')) return;
    const ox = ctl.position_test_origin_x_m, oy = ctl.position_test_origin_y_m;
    const tx = ctl.position_target_x_m, ty = ctl.position_target_y_m;
    if ([ox, oy, tx, ty].some(v => v === null || v === undefined)) return;
    const key = pattern + ':' + ox + ':' + oy;
    if (key !== this.key) { this.clear(); this.key = key; }
    const ex = ctl.position_error_x_m, ey = ctl.position_error_y_m;
    const x = ex === null ? null : tx + ex - ox;
    const yDev = ey === null ? null : ty + ey - oy;
    this.trail.push([t, x, ctl.height, tx - ox, ctl.height_target, yDev]);
    while (this.trail.length && this.trail[0][0] < t - KEEP_S) this.trail.shift();
  }

  // The last lateral deviation from the plane and along-path errors, for the readout.
  latest() {
    const last = this.trail[this.trail.length - 1];
    if (!last) return null;
    const [, x, z, xr, zr, y] = last;
    return { ex: x === null ? null : x - xr, ez: z === null || zr === null ? null : z - zr, y };
  }

  // preview: [[forward, up], ...] of the selected path; base: ALT HOLD target height.
  draw(preview, base) {
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 20 || h < 20) return;
    const pts = [];
    if (preview) for (const [x, z] of preview) pts.push([x, base + z]);
    for (const [, x, z, xr, zr] of this.trail) {
      if (x !== null && z !== null) pts.push([x, z]);
      if (zr !== null) pts.push([xr, zr]);
    }
    let x0 = -0.5, x1 = 2.5, z0 = 0, z1 = base + 1;
    for (const [x, z] of pts) {
      x0 = Math.min(x0, x - 0.3); x1 = Math.max(x1, x + 0.3);
      z1 = Math.max(z1, z + 0.3);
    }
    const pad = { l: 40, r: 12, t: 12, b: 26 };
    const scale = Math.min((w - pad.l - pad.r) / (x1 - x0), (h - pad.t - pad.b) / (z1 - z0));
    const X = x => pad.l + (x - x0) * scale;
    const Z = z => h - pad.b - (z - z0) * scale;

    // Grid, metres, equal scale on both axes.
    const step = niceStep(60 / scale);
    g.lineWidth = 1;
    g.font = '11px ' + getComputedStyle(document.body).getPropertyValue('--mono');
    g.fillStyle = colors.muted;
    g.strokeStyle = colors.grid;
    g.textAlign = 'center';
    for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) {
      g.beginPath(); g.moveTo(X(x), Z(z0)); g.lineTo(X(x), pad.t); g.stroke();
      g.fillText(x.toFixed(step < 1 ? 1 : 0), X(x), h - 8);
    }
    g.textAlign = 'right';
    const zTop = z0 + (h - pad.t - pad.b) / scale;
    for (let z = 0; z <= zTop; z += step) {
      g.beginPath(); g.moveTo(pad.l, Z(z)); g.lineTo(w - pad.r, Z(z)); g.stroke();
      g.fillText(z.toFixed(step < 1 ? 1 : 0), pad.l - 5, Z(z) + 4);
    }
    g.strokeStyle = colors.axis;
    g.beginPath(); g.moveTo(pad.l, Z(0)); g.lineTo(w - pad.r, Z(0)); g.stroke();   // floor
    g.textAlign = 'left';
    g.fillText('FORWARD m →', pad.l + 4, pad.t + 10);

    const line = (list, color, width, dash) => {
      g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash || []);
      g.beginPath();
      let pen = false;
      for (const p of list) {
        if (p[0] === null || p[1] === null) { pen = false; continue; }
        if (pen) g.lineTo(X(p[0]), Z(p[1])); else g.moveTo(X(p[0]), Z(p[1]));
        pen = true;
      }
      g.stroke();
      g.setLineDash([]);
    };
    if (preview) line(preview.map(([x, z]) => [x, base + z]), colors.muted, 1.5, [6, 5]);
    line(this.trail.map(p => [p[3], p[4]]), colors.accent, 2);
    line(this.trail.map(p => [p[1], p[2]]), colors.s1, 2.5);
    const last = this.trail[this.trail.length - 1];
    if (last && last[1] !== null && last[2] !== null) {
      g.fillStyle = colors.s1;
      g.beginPath(); g.arc(X(last[1]), Z(last[2]), 5, 0, 2 * Math.PI); g.fill();
    }
    if (last && last[4] !== null) {
      g.strokeStyle = colors.accent; g.lineWidth = 2;
      g.beginPath(); g.arc(X(last[3]), Z(last[4]), 6, 0, 2 * Math.PI); g.stroke();
    }
  }
}
