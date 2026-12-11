// Local XYZ satellite mosaic. Longitude is linear in the image, latitude is Web Mercator.
import { $, clamp, fitCanvas, niceStep } from './util.js';
import { WINDOW_S } from './plots.js';

const RAD = Math.PI / 180;
const mercator = lat => Math.asinh(Math.tan(lat * RAD));
const within = ({ x, y }) => x >= 0 && x <= 1 && y >= 0 && y <= 1;
const validFix = gps => gps && gps.fix >= 3 && gps.fix <= 6 &&
  Number.isFinite(gps.lat_deg) && Math.abs(gps.lat_deg) < 85.051129 &&
  Number.isFinite(gps.lon_deg) && Math.abs(gps.lon_deg) <= 180;
const fraction = (m, lat, lon) => ({
  x: (lon - m.west) / (m.east - m.west),
  y: (mercator(m.north) - mercator(lat)) / (mercator(m.north) - mercator(m.south)),
});

export class GpsMap {
  constructor(maxGap) {
    this.maxGap = maxGap;
    this.points = [];
    this.gap = true;
    this.detail = false;
    this.loaded = false;
    this.image = null;
    this.meta = null;
    for (const [id, detail] of [['map-site', false], ['map-close', true]]) {
      $(id).addEventListener('click', () => {
        this.detail = detail;
        $('map-site').setAttribute('aria-pressed', String(!detail));
        $('map-close').setAttribute('aria-pressed', String(detail));
        this.draw();
      });
    }
  }

  async load() {
    if (this.loaded) return;
    this.loaded = true;
    try {
      const response = await fetch('local_map/site.json', {cache:'no-store'});
      if (!response.ok) throw new Error();
      const m = await response.json();
      if (!(m.east > m.west && m.north > m.south && m.width_px > 0 && m.height_px > 0 &&
            Number.isFinite(m.landmark?.lat) && Number.isFinite(m.landmark?.lon) &&
            m.image === 'site.jpg')) throw new Error();
      const img = new Image();
      img.src = 'local_map/' + m.image;
      await img.decode();
      this.meta = m;
      this.image = img;
      $('map-landmark').textContent = m.landmark.label;
      $('map-source').textContent = [m.source, m.fetched && 'cached ' + m.fetched].filter(Boolean).join(' · ');
      $('map-empty').hidden = true;
      this.draw();
    } catch {
      $('map-empty').textContent = 'Offline site image unavailable on this station.';
      this.loaded = false;    // switching back to Map retries a newly installed image
    }
  }

  sample(gps, ageInFrame) {
    if (!validFix(gps) || !Number.isFinite(gps.sample_t) || ageInFrame >= this.maxGap) {
      this.gap = true;
      return;
    }
    const last = this.points.at(-1), t = gps.sample_t;
    if (last && last.t === t) return;    // the radio repeats its most recent receiver sample
    if (last && t < last.t) this.clear();   // a reconnect can resend the station's recent history
    this.points.push({ t, lat: gps.lat_deg, lon: gps.lon_deg,
      start: this.gap || !last || t - last.t >= this.maxGap });
    this.gap = false;
    this.trim(t);
  }

  clear() { this.points = []; this.gap = true; }

  trim(t) {
    while (this.points.length && this.points[0].t < t - WINDOW_S) this.points.shift();
  }

  draw(gps = this.gps, age = this.age) {
    this.gps = gps;
    this.age = age;
    this.trim(Date.now() / 1000);
    const fresh = age != null && age < this.maxGap;
    const measured = fresh && validFix(gps);
    const m = this.meta;
    const current = measured && m ? fraction(m, gps.lat_deg, gps.lon_deg) : null;
    const status = !fresh && age != null ? 'GPS stale · track paused' :
      !measured ? 'Waiting for a measured 3D fix' :
      current && !within(current) ? 'Vehicle outside the cached image' : 'Vehicle · measured 3D fix';
    if ($('map-status').textContent !== status) $('map-status').textContent = status;
    if (!m) return;
    const { g, w, h } = fitCanvas($('map-canvas'));
    if (!w || !h) return;
    const landmark = fraction(m, m.landmark.lat, m.landmark.lon);
    const groundWidth = 6378137 * (m.east - m.west) * RAD * Math.cos(m.landmark.lat * RAD);
    // Fill the panel (crop the photo's edges rather than leave bars; the focus below stays in view).
    const fit = Math.max(w / m.width_px, h / m.height_px);
    const scale = this.detail ? Math.max(fit, Math.min(w, h) / 60 * groundWidth / m.width_px) : fit;
    const iw = m.width_px * scale, ih = m.height_px * scale;
    const last = this.points.at(-1);
    const recent = last && fraction(m, last.lat, last.lon);
    const focus = recent && within(recent) ? recent : landmark;
    const offset = (size, view, center) => size <= view ? (view - size) / 2 :
      clamp(view / 2 - center * size, view - size, 0);
    const left = offset(iw, w, focus.x), top = offset(ih, h, focus.y);
    g.drawImage(this.image, left, top, iw, ih);
    const px = p => left + p.x * iw, py = p => top + p.y * ih;

    // A missing/extrapolated fix, receiver timeout, or point outside the photo breaks the line.
    g.beginPath();
    let pen = false;
    for (const point of this.points) {
      const p = fraction(m, point.lat, point.lon);
      if (!within(p)) { pen = false; continue; }
      if (!pen || point.start) g.moveTo(px(p), py(p));
      else g.lineTo(px(p), py(p));
      pen = true;
    }
    g.lineJoin = g.lineCap = 'round';
    g.lineWidth = 5; g.strokeStyle = '#0c1922'; g.stroke();
    g.lineWidth = 2.5; g.strokeStyle = '#50e9ff'; g.stroke();
    for (const point of this.points) {
      if (!point.start) continue;
      const p = fraction(m, point.lat, point.lon);
      if (!within(p)) continue;
      g.beginPath(); g.arc(px(p), py(p), 2, 0, 2 * Math.PI);
      g.fillStyle = '#50e9ff'; g.fill();
    }

    const lx = px(landmark), ly = py(landmark);
    g.fillStyle = '#ffbc47'; g.strokeStyle = '#161718'; g.lineWidth = 2;
    g.beginPath(); g.moveTo(lx, ly - 8); g.lineTo(lx + 8, ly); g.lineTo(lx, ly + 8);
    g.lineTo(lx - 8, ly); g.closePath(); g.fill(); g.stroke();
    g.font = 'bold 14px system-ui, sans-serif'; g.textBaseline = 'middle';
    const label = m.landmark.label;
    g.lineWidth = 4; g.strokeText(label, lx + 12, ly); g.fillText(label, lx + 12, ly);
    if (current && within(current)) {
      g.beginPath(); g.arc(px(current), py(current), 6, 0, 2 * Math.PI);
      g.fillStyle = '#50e9ff'; g.fill(); g.lineWidth = 2; g.stroke();
    }

    const metres = niceStep(64 * groundWidth / iw), bar = metres * iw / groundWidth;
    g.font = 'bold 12px system-ui, sans-serif';
    g.fillStyle = '#101519e6'; g.fillRect(6, h - 29, Math.max(42, bar + 16), 23);
    g.fillStyle = '#fff'; g.fillText(metres + ' m', 14, h - 21); g.fillRect(14, h - 13, bar, 2);
    g.fillStyle = '#101519e6'; g.fillRect(w - 47, 8, 39, 22);
    g.fillStyle = '#fff'; g.fillText('↑ N', w - 40, 19);
  }
}
