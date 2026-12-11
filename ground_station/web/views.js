// The four vehicle-shaped displays: attitude (3D), tilt (top view), gimbal and motors, height.
//
// Axes, as everywhere in this project: body +z is the thrust axis (up through the vehicle),
// world +z is up, world +x is "forward": the way body +x pointed when the bridge started.
// R is the 3x3 rotation matrix world <- body, row by row.

import { clamp, colors, fitCanvas, niceStep } from './util.js';

const RAD = Math.PI / 180;
const IDENTITY = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = a => { const n = Math.hypot(...a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
const mean = pts => pts.reduce((s, p) => [s[0] + p[0], s[1] + p[1], s[2] + p[2]], [0, 0, 0]).map(v => v / pts.length);
const apply = (R, p) => [dot(R[0], p), dot(R[1], p), dot(R[2], p)];

function shade(hexColor, k) {
  const n = parseInt(hexColor.slice(1), 16);
  const c = [n >> 16, (n >> 8) & 255, n & 255].map(v => Math.round(clamp(v * k, 0, 255)));
  return `rgb(${c[0]},${c[1]},${c[2]})`;
}

function rgba(hexColor, alpha) {
  const n = parseInt(hexColor.slice(1), 16);
  return `rgba(${n >> 16},${(n >> 8) & 255},${n & 255},${alpha})`;
}

// A closed solid from two matching rings of points. Returns its faces, each with a normal
// checked to point outward.
function solid(ringA, ringB, kind) {
  const centre = mean([...ringA, ...ringB]);
  const faces = [ringA, ringB];
  for (let i = 0; i < ringA.length; i++) {
    const j = (i + 1) % ringA.length;
    faces.push([ringA[i], ringA[j], ringB[j], ringB[i]]);
  }
  return faces.map(pts => {
    let normal = unit(cross(sub(pts[1], pts[0]), sub(pts[2], pts[0])));
    if (dot(normal, sub(mean(pts), centre)) < 0) normal = normal.map(v => -v);
    return { pts, normal, kind };
  });
}

const ring = (radius, z, n = 24, phase = 0) =>
  Array.from({ length: n }, (_, k) => {
    const a = phase + k / n * 2 * Math.PI;
    return [radius * Math.cos(a), radius * Math.sin(a), z];
  });

// ── ATTITUDE ─────────────────────────────────────────────────────────
// The vehicle as a tube on four legs with its propeller disc, tilted as it really is, seen
// from behind and a little above: forward is into the screen, right is right.

const EYE = unit([-Math.cos(20 * RAD) * Math.cos(18 * RAD), -Math.cos(20 * RAD) * Math.sin(18 * RAD), Math.sin(20 * RAD)]);
const RIGHT = unit(cross([-EYE[0], -EYE[1], -EYE[2]], [0, 0, 1]));
const UP = cross(EYE, RIGHT);
const LIGHT = unit([EYE[0] + 0.3, EYE[1] - 0.6, EYE[2] + 0.9]);

export class AttitudeView {
  constructor(canvas) {
    this.canvas = canvas;
    this.setShape({ top: 0.548, bottom: -0.146, radius: 0.045, rotor_radius: 0.10, rotor_z: -0.05,
                    feet: [[0.17, 0.17, -0.30], [-0.17, 0.17, -0.30], [-0.17, -0.17, -0.30], [0.17, -0.17, -0.30]],
                    cg_z: 0.097 });
  }

  // All heights are from the gimbal pivot, as in settings/vehicle.yaml.
  setShape(shape) {
    this.shape = shape;
    if (!shape) return;
    const { top, bottom, radius } = shape;
    this.body = [
      ...solid(ring(radius, bottom), ring(radius, top - 0.09), 'body'),
      ...solid(ring(radius, top - 0.09), ring(radius * 0.35, top), 'nose'),
    ];
    this.floor = Math.min(...shape.feet.map(f => f[2]));
    this.reach = Math.max(top - this.floor, 0.5) * 0.62;
    this.centre = (top + this.floor) / 2;
  }

  draw(R, gimbal, thrustFraction) {
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 40 || h < 40) return;
    if (!this.shape) {
      g.fillStyle = colors.muted;
      g.font = '12px ' + getComputedStyle(document.body).fontFamily;
      g.textAlign = 'center';
      g.fillText('Recorded geometry unavailable', w / 2, h / 2 - 9);
      g.fillText('Attitude values remain in the recorded frame', w / 2, h / 2 + 11);
      return;
    }
    R = R || IDENTITY;
    const s = this.shape;
    const scale = Math.min(w / 1.5, h) * 0.5 / this.reach;
    const origin = [0, 0, this.centre];
    const project = p => { const q = sub(p, origin); return [w / 2 + dot(q, RIGHT) * scale, h / 2 - dot(q, UP) * scale]; };
    // The vehicle turns about its CG; the drawing keeps the CG where it stands level.
    const cg = [0, 0, s.cg_z];
    const place = p => { const q = apply(R, sub(p, cg)); return [q[0], q[1], q[2] + s.cg_z]; };

    // The floor: a level ring and the forward direction.
    const floorR = Math.hypot(s.feet[0][0], s.feet[0][1]) * 1.3;
    g.lineWidth = 1;
    for (const k of [1, 0.5]) {
      g.strokeStyle = colors.border;
      g.beginPath();
      ring(floorR * k, this.floor, 48).forEach((p, i) => { const [x, y] = project(p); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
      g.closePath();
      g.stroke();
    }
    const tip = project([floorR, 0, this.floor]), base = project([floorR * 0.5, 0, this.floor]);
    g.strokeStyle = colors.muted;
    g.beginPath(); g.moveTo(...base); g.lineTo(...tip); g.stroke();
    g.fillStyle = colors.muted;
    g.font = '700 11px ' + getComputedStyle(document.body).fontFamily;
    g.textAlign = 'center';
    g.fillText('FWD', tip[0], tip[1] - 6);

    // True vertical through the CG, to read the lean against.
    g.strokeStyle = colors.border;
    g.setLineDash([4, 4]);
    g.beginPath(); g.moveTo(...project([0, 0, this.floor])); g.lineTo(...project([0, 0, s.top + 0.12])); g.stroke();
    g.setLineDash([]);

    // Everything solid, farthest first.
    const items = [];
    const tint = { body: [colors.muted, 1.0], nose: [colors.muted, 1.15] };
    for (const face of this.body) {
      const normal = apply(R, face.normal);
      if (dot(normal, EYE) <= 0) continue;
      const pts = face.pts.map(place);
      const [color, gain] = tint[face.kind];
      items.push({ depth: dot(mean(pts), EYE), pts,
                   fill: shade(color, gain * (0.45 + 0.55 * Math.max(0, dot(normal, LIGHT)))) });
    }
    const hip = [0, 0, s.bottom + 0.04];
    // Leg 1 is gold. Its position comes from this session's saved geometry;
    // the Pixhawk arrow may lie elsewhere after a hardware rearrangement.
    s.feet.forEach((foot, i) => {
      const a = place([foot[0] * 0.22, foot[1] * 0.22, hip[2]]), b = place(foot);
      items.push({ depth: dot(mean([a, b]), EYE), line: [a, b], width: 4,
                   color: i === 0 ? colors.accent : shade(colors.muted, 0.8) });
    });

    // The propellers and the thrust, turned by the gimbal: inner ring about body y, outer about body x.
    const [inner, outer] = (gimbal || [0, 0]).map(v => v * RAD);
    const n = [Math.sin(inner), -Math.sin(outer) * Math.cos(inner), Math.cos(inner) * Math.cos(outer)];   // thrust axis, body
    const u = unit(cross([0, 1, 0], n)), v = cross(n, u);
    const disc = Array.from({ length: 28 }, (_, k) => {
      const a = k / 28 * 2 * Math.PI;
      return place([s.rotor_radius * (Math.cos(a) * u[0] + Math.sin(a) * v[0]),
                    s.rotor_radius * (Math.cos(a) * u[1] + Math.sin(a) * v[1]),
                    s.rotor_z + s.rotor_radius * (Math.cos(a) * u[2] + Math.sin(a) * v[2])]);
    });
    items.push({ depth: dot(mean(disc), EYE), pts: disc, fill: rgba(colors.s1, 0.28), edge: colors.s1 });
    const f = clamp(thrustFraction || 0, 0, 1.4);
    if (f > 0.02) {
      const from = place([0, 0, s.rotor_z]);
      const to = place([-n[0] * 0.26 * f, -n[1] * 0.26 * f, s.rotor_z - n[2] * 0.26 * f]);
      items.push({ depth: dot(mean([from, to]), EYE) - 0.01, line: [from, to], color: colors.accent, width: 4, arrow: true });
    }

    items.sort((a, b) => a.depth - b.depth);
    g.lineJoin = g.lineCap = 'round';
    for (const item of items) {
      if (item.line) {
        const [a, b] = item.line.map(project);
        g.strokeStyle = item.color;
        g.lineWidth = item.width;
        g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke();
        if (item.arrow) {
          const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
          g.fillStyle = item.color;
          g.beginPath();
          g.moveTo(b[0] + 9 * Math.cos(ang), b[1] + 9 * Math.sin(ang));
          g.lineTo(b[0] + 6 * Math.cos(ang + 2.4), b[1] + 6 * Math.sin(ang + 2.4));
          g.lineTo(b[0] + 6 * Math.cos(ang - 2.4), b[1] + 6 * Math.sin(ang - 2.4));
          g.closePath(); g.fill();
        }
        continue;
      }
      g.fillStyle = item.fill;
      g.strokeStyle = item.edge || item.fill;      // no seams between the faces of a round body
      g.lineWidth = 1;
      g.beginPath();
      item.pts.forEach((p, i) => { const [x, y] = project(p); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
      g.closePath();
      g.fill();
      g.stroke();
    }
  }
}

// ── TILT ─────────────────────────────────────────────────────────────
// From above. The dot is where the top of the vehicle leans: up the screen is forward,
// right is right. Rings every few degrees; the red ring is where the flight is ended.

export class TiltView {
  constructor(canvas) {
    this.canvas = canvas;
    this.trail = [];
    this.limit = 45;
  }

  push(t, x, y) {
    this.trail.push([t, x, y]);
    while (this.trail.length && this.trail[0][0] < t - 8) this.trail.shift();
  }

  clear() { this.trail = []; }

  // x: degrees toward the right, y: degrees forward. stick: the pilot's lean target, same axes.
  draw(x, y, stick) {
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 40 || h < 40) return;
    const cx = w / 2, cy = h / 2, radius = Math.min(w, h) / 2 - 16;
    const tilt = x === null ? 0 : Math.hypot(x, y);
    const span = tilt > 18 ? 50 : tilt > 8 ? 20 : 10;       // degrees at the outer ring
    const step = span / 5;
    const k = radius / span;
    g.font = '11px ' + getComputedStyle(document.body).fontFamily;
    g.textAlign = 'left';
    g.textBaseline = 'middle';
    for (let d = step; d <= span + 1e-9; d += step) {
      g.strokeStyle = Math.abs(d - span) < 1e-9 ? colors.axis : colors.grid;
      g.lineWidth = 1;
      g.beginPath(); g.arc(cx, cy, d * k, 0, 2 * Math.PI); g.stroke();
      g.fillStyle = colors.muted;
      g.fillText(d + '°', cx + d * k * Math.SQRT1_2 + 3, cy - d * k * Math.SQRT1_2 - 3);
    }
    g.strokeStyle = colors.grid;
    g.beginPath(); g.moveTo(cx - radius, cy); g.lineTo(cx + radius, cy); g.moveTo(cx, cy - radius); g.lineTo(cx, cy + radius); g.stroke();
    g.fillStyle = colors.muted;
    g.textAlign = 'center';
    g.fillText('FWD', cx, cy - radius - 8);
    g.fillText('RIGHT', cx + radius - 16, cy + 10);
    if (this.limit !== null && this.limit <= span) {
      g.strokeStyle = colors.bad;
      g.lineWidth = 2;
      g.beginPath(); g.arc(cx, cy, this.limit * k, 0, 2 * Math.PI); g.stroke();
    }

    const at = (px, py) => [cx + clamp(px, -span, span) * k, cy - clamp(py, -span, span) * k];
    if (this.trail.length > 1) {
      g.strokeStyle = rgba(colors.s1, 0.55);
      g.lineWidth = 1.5;
      g.beginPath();
      this.trail.forEach(([, px, py], i) => { const [sx, sy] = at(px, py); if (i) g.lineTo(sx, sy); else g.moveTo(sx, sy); });
      g.stroke();
    }
    if (stick && (Math.abs(stick[0]) > 0.05 || Math.abs(stick[1]) > 0.05)) {
      const [sx, sy] = at(stick[0], stick[1]);
      g.strokeStyle = colors.accent;
      g.lineWidth = 2;
      g.beginPath(); g.arc(sx, sy, 7, 0, 2 * Math.PI); g.stroke();
    }
    if (x === null) return;
    const [px, py] = at(x, y);
    g.strokeStyle = colors.s1;
    g.lineWidth = 2;
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(px, py); g.stroke();
    g.fillStyle = colors.panel;
    g.beginPath(); g.arc(px, py, 8, 0, 2 * Math.PI); g.fill();
    g.fillStyle = this.limit !== null && tilt > 0.6 * this.limit ? colors.bad : colors.s1;
    g.beginPath(); g.arc(px, py, 6, 0, 2 * Math.PI); g.fill();
  }
}

// ── GIMBAL · MOTORS ──────────────────────────────────────────────────
// Left: the gimbal command as a point inside the rectangle of its measured travel (inner
// ring across, outer ring up). Right: the two motor commands and the thrust against the weight.

export class GimbalView {
  constructor(canvas) {
    this.canvas = canvas;
    this.travel = { inner: [-7, 7], outer: [-7, 7] };
    this.trail = [];
  }

  push(t, inner, outer) {
    this.trail.push([t, inner, outer]);
    while (this.trail.length && this.trail[0][0] < t - 3) this.trail.shift();
  }

  clear() { this.trail = []; }

  draw(cmd, thrustFraction, cap) {
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 60 || h < 40) return;
    const font = getComputedStyle(document.body).fontFamily;
    const barsW = Math.min(150, w * 0.36);
    const padW = w - barsW - 34, padH = h - 40;
    // Without recorded limits, use a drawing scale only and draw no limit box.
    const autoSpan = Math.max(10, Math.abs(cmd?.inner || 0), Math.abs(cmd?.outer || 0));
    const { inner, outer } = this.travel || { inner: [-autoSpan, autoSpan], outer: [-autoSpan, autoSpan] };
    const span = Math.max(-inner[0], inner[1], -outer[0], outer[1]) * 1.12;
    const k = Math.min(padW, padH) / (2 * span);
    const cx = 18 + padW / 2, cy = 14 + padH / 2;
    const X = v => cx + v * k, Y = v => cy - v * k;
    const saturated = cmd && cmd.sat && cmd.sat[0];

    g.lineWidth = 1;
    g.strokeStyle = colors.grid;
    for (let d = -Math.floor(span / 2) * 2; d <= span; d += 2) {
      g.beginPath(); g.moveTo(X(d), Y(-span)); g.lineTo(X(d), Y(span)); g.moveTo(X(-span), Y(d)); g.lineTo(X(span), Y(d)); g.stroke();
    }
    g.strokeStyle = colors.axis;
    g.beginPath(); g.moveTo(X(0), Y(-span)); g.lineTo(X(0), Y(span)); g.moveTo(X(-span), Y(0)); g.lineTo(X(span), Y(0)); g.stroke();
    g.strokeStyle = saturated ? colors.bad : colors.muted;
    g.lineWidth = saturated ? 2.5 : 1.5;
    if (this.travel) g.strokeRect(X(inner[0]), Y(outer[1]), (inner[1] - inner[0]) * k, (outer[1] - outer[0]) * k);
    g.fillStyle = colors.muted;
    g.font = '11px ' + font;
    g.textAlign = 'center';
    g.textBaseline = 'alphabetic';
    g.fillText(this.travel ? 'INNER  ' + inner[0].toFixed(1) + ' to +' + inner[1].toFixed(1) + '°' :
      'INNER · travel unrecorded', cx, h - 6);
    g.save();
    g.translate(11, cy); g.rotate(-Math.PI / 2);
    g.fillText('OUTER', 0, 0);
    g.restore();

    if (this.trail.length > 1) {
      g.strokeStyle = rgba(colors.s2, 0.5);
      g.lineWidth = 1.5;
      g.beginPath();
      this.trail.forEach(([, a, b], i) => { if (i) g.lineTo(X(a), Y(b)); else g.moveTo(X(a), Y(b)); });
      g.stroke();
    }
    if (cmd && cmd.inner !== null) {
      g.fillStyle = colors.panel;
      g.beginPath(); g.arc(X(cmd.inner), Y(cmd.outer), 8, 0, 2 * Math.PI); g.fill();
      g.fillStyle = saturated ? colors.bad : colors.s2;
      g.beginPath(); g.arc(X(cmd.inner), Y(cmd.outer), 6, 0, 2 * Math.PI); g.fill();
    }

    // Bars: motor A, motor B (0 to 1), thrust as a fraction of the weight (0 to the cap).
    const x0 = w - barsW, top = 26, bottom = h - 24, bw = (barsW - 26) / 3;
    const bars = [['A', cmd ? cmd.motor_a : null, 1, colors.s1], ['B', cmd ? cmd.motor_b : null, 1, colors.s3],
                  ['T/W', thrustFraction, cap || Math.max(1, thrustFraction || 0), colors.accent]];
    bars.forEach(([name, value, full, color], i) => {
      const x = x0 + i * (bw + 8);
      g.fillStyle = colors['border-soft'];
      g.fillRect(x, top, bw, bottom - top);
      if (value !== null && value !== undefined) {
        const filled = clamp(value / full, 0, 1) * (bottom - top);
        g.fillStyle = color;
        g.fillRect(x, bottom - filled, bw, filled);
      }
      if (name === 'T/W') {            // the weight
        const y = bottom - (1 / full) * (bottom - top);
        g.strokeStyle = colors.fg;
        g.lineWidth = 1.5;
        g.beginPath(); g.moveTo(x - 3, y); g.lineTo(x + bw + 3, y); g.stroke();
      }
      g.fillStyle = colors.muted;
      g.font = '700 11px ' + font;
      g.textAlign = 'center';
      g.fillText(name, x + bw / 2, h - 8);
      g.fillStyle = colors.fg;
      g.font = '700 12px Consolas, monospace';
      g.fillText(value === null || value === undefined ? '--' : value.toFixed(2), x + bw / 2, top - 8);
    });
  }
}

// ── HEIGHT ───────────────────────────────────────────────────────────
// A tape from the floor up: the bar is the height estimate, the gold line the target.

export class HeightView {
  constructor(canvas) { this.canvas = canvas; }

  draw(height, target, valid) {
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 40 || h < 60) return;
    const font = getComputedStyle(document.body).fontFamily;
    const x0 = 40, x1 = w - 14, y0 = 50, y1 = h - 14;
    const top = Math.max(1.0, (target || 0) * 1.6, (height || 0) * 1.15);
    const step = niceStep(top / 5);
    const Y = v => y1 - clamp(v, 0, top) / top * (y1 - y0);
    g.font = '11px ' + font;
    g.textBaseline = 'middle';
    g.lineWidth = 1;
    for (let v = 0; v <= top + 1e-9; v += step) {
      const y = Math.round(Y(v)) + 0.5;
      g.strokeStyle = v === 0 ? colors.axis : colors.grid;
      g.beginPath(); g.moveTo(x0, y); g.lineTo(x1, y); g.stroke();
      g.fillStyle = colors.muted;
      g.textAlign = 'right';
      g.fillText(v.toFixed(1), x0 - 6, y);
    }
    g.textAlign = 'center';
    g.textBaseline = 'alphabetic';
    if (!valid || height === null) {
      g.fillStyle = colors.muted;
      g.font = '700 13px ' + font;
      g.fillText(valid === false ? 'NO ESTIMATE' : '--', w / 2, 30);
      return;
    }
    g.fillStyle = rgba(colors.s1, 0.85);
    const bx = x0 + (x1 - x0) * 0.25, bw = (x1 - x0) * 0.5;
    g.fillRect(bx, Y(Math.max(height, 0)), bw, y1 - Y(Math.max(height, 0)));
    if (target !== null && target !== undefined) {
      g.strokeStyle = colors.accent;
      g.lineWidth = 2;
      g.setLineDash([6, 4]);
      g.beginPath(); g.moveTo(x0, Y(target)); g.lineTo(x1, Y(target)); g.stroke();
      g.setLineDash([]);
    }
    g.fillStyle = colors.fg;
    g.font = '700 26px ' + font;
    g.fillText(height.toFixed(2), w / 2, 30);
    g.fillStyle = colors.muted;
    g.font = '11px ' + font;
    g.fillText(target === null || target === undefined ? 'm' : 'm   target ' + target.toFixed(2), w / 2, 44);
  }
}
