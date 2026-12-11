// The station page: wires the telemetry to the panels.
//
//   views.js   attitude, tilt, gimbal and motors, height
//   plots.js   strip charts                         util.js   drawing helpers
//
// Data flow: the station program (ground_station/__main__.py) pushes every frame it receives
// from the Pi and from the radio down one stream -> stored as `pi` and `radio` and added to
// the plots, the traces and the statistics -> the next screen refresh redraws everything.
// Operator ARM, STOP, GPS HOLD and ALT HOLD requests travel back through the Pi stream.

import { $, refreshColors, signed } from './util.js';
import { StripChart } from './plots.js';
import { GpsMap } from './gps-map.js';
import { XzView } from './xz-view.js';
import { AttitudeView, GimbalView, HeightView, TiltView } from './views.js';

const FRESH_S = 1.0;        // data newer than this: the link is fine
const DEAD_S = 3.0;         // older than this: treat the link as lost
const AIR = ['climb', 'fly', 'land'];
const GPS_FIX = ['NO FIX (0)', 'NO FIX', '2D', '3D', 'DGPS', 'RTK FLOAT', 'RTK FIXED', 'STATIC', 'EXTRAPOLATED'];
const PI_LINK_LABEL = {
  searching: 'FINDING RUN', offline: 'DISCOVERY FAILED', missing: 'RUN UNAVAILABLE',
  ambiguous: 'MULTIPLE RUNS', connecting: 'ATTACHING', disconnected: 'LINK LOST',
  unverified: 'RUN UNVERIFIED',
  closing: 'CLOSING RUN',
};

// ── state ────────────────────────────────────────────────────────────
let hello = null;           // what the station program said about the vehicle and itself
let pi = null, piAt = 0, piTimes = [];
let controlAt = -Infinity;
let autopilotAt = -Infinity;
let piLink = null, stationOnline = false;
let network = null, networkRequestPending = false, networkSelectedMode = null;
let radio = null, radioAt = 0;
let gpsAgeAtReceipt = null;
let lastPlottedGps = null, gpsGap = false, markingOutdoors = false;
let dirty = true;
let armedAt = null;         // the station program's time when the vehicle was last seen to arm
let latestT = 0;            // the station program's time of the newest frame
let lastReason = '';
let rec = null;             // the station program's recording: {possible, on, folder, since, kind, auto}
let armRequestPending = false;
let altitudeSelectedTarget = null;
let positionTestDirection = 'forward', positionTestDistance = 2;
let runBusy = false;
let piPoweroffUntil = 0;
let stats = newStats();

function newStats() {
  return { air: 0, maxHeight: null, maxTilt: null, maxSpin: null, lowV: null, maxA: null, prevT: null };
}

const now = () => performance.now() / 1000;
const streamsTelemetry = link => link?.state === 'live' || link?.state === 'unverified';
const hasCommandLink = () => stationOnline && streamsTelemetry(piLink) && Number.isFinite(piLink.t);
const piFresh = () => stationOnline && (!piLink || streamsTelemetry(piLink)) &&
  pi !== null && now() - piAt < FRESH_S;
const radioHeartbeatAge = () => Number.isFinite(radio?.heartbeat_t)
  ? Date.now() / 1000 - radio.heartbeat_t : null;
const radioFresh = () => {
  const age = radioHeartbeatAge();
  // Radio snapshots continue after PX4 stops talking; only its heartbeat proves liveness.
  return stationOnline && radio !== null && now() - radioAt >= 0 && now() - radioAt < DEAD_S &&
    age !== null && age >= 0 && age < DEAD_S;
};

// ── panels ───────────────────────────────────────────────────────────
refreshColors();
const attitude = new AttitudeView($('attitude'));
const tiltView = new TiltView($('tilt'));
const gimbalView = new GimbalView($('gimbal'));
const heightView = new HeightView($('height'));
const xzView = new XzView($('xz-canvas'));
const row = $('plot-row');
const charts = {
  tilt: new StripChart(row, { title: 'ATTITUDE', unit: 'deg', series: ['pitch', 'yaw', 'tilt'], digits: 2, minSpan: 2 }),
  rate: new StripChart(row, { title: 'BODY RATES', unit: 'deg/s', series: ['x', 'y', 'z'], digits: 1, minSpan: 10 }),
  gimbal: new StripChart(row, { title: 'GIMBAL', unit: 'deg', series: ['inner', 'outer'], digits: 2, minSpan: 2 }),
  height: new StripChart(row, { title: 'HEIGHT', unit: 'm', series: ['estimate', 'target'], digits: 2, minSpan: 0.4 }),
};
const gpsRow = $('gps-plots');
const map = new GpsMap(DEAD_S);
const gpsOptions = { series: ['GPS'], clock: () => Date.now() / 1000, maxGap: DEAD_S };
const satellites = new StripChart(gpsRow, { ...gpsOptions, title: 'SATELLITES USED', unit: 'count', digits: 0, minSpan: 6 });
const accuracy = new StripChart(gpsRow, { ...gpsOptions, title: 'HORIZONTAL ACCURACY', unit: 'm', digits: 1, minSpan: 2 });

function showView(view) {
  row.hidden = view !== 'flight';
  gpsRow.hidden = view !== 'gps';
  const isMap = view === 'map';
  $('gps-map').hidden = !isMap;
  $('xz-view').hidden = view !== 'xz';
  $('gps-readout').hidden = view === 'flight' || view === 'xz';
  $('mark-outdoors').hidden = view === 'flight' || view === 'xz';
  $('plot-heading').textContent = isMap ? 'FIELD MAP' : view === 'xz' ? 'XZ PATH' : 'PLOTS';
  $('plot-note').textContent = isMap ? 'offline satellite map' : view === 'xz' ? 'side view · last 2 min' : 'last 30 s';
  document.body.classList.toggle('map-mode', isMap || view === 'xz');
  for (const name of ['flight', 'gps', 'map', 'xz']) $('show-' + name).setAttribute('aria-pressed', String(view === name));
  if (isMap) map.load();
  dirty = true;
}
function linkedView() {
  const name = location.hash.slice(1);
  if (['map', 'gps', 'flight', 'xz'].includes(name)) return name;
  // The field map with the controls beside it is what the operator watches in flight (2026-12-03).
  return hello?.sources.includes('radio') && !hello.sources.includes('pi') ? 'gps' : 'map';
}
for (const view of ['flight', 'gps', 'map', 'xz']) $('show-' + view).addEventListener('click', () => {
  history.replaceState(null, '', '#' + view);
  showView(view);
});
window.addEventListener('hashchange', () => showView(linkedView()));
showView(linkedView());

// ── the stream ───────────────────────────────────────────────────────
function connect() {
  const stream = new EventSource('events');
  stream.onmessage = message => {
    const frame = JSON.parse(message.data);
    if (frame.hello) onHello(frame.hello);
    else onFrame(frame);
  };
  stream.onerror = () => {
    stationOnline = false;
    slowUpdate();
  };
}

function onHello(h) {
  const firstHello = hello === null;
  hello = h;
  stationOnline = true;
  piLink = null;
  resetControlRequests();
  pi = null;
  controlAt = -Infinity;
  autopilotAt = -Infinity;
  piTimes = [];
  if (h.pi_link) setPiLink(h.pi_link);
  if (h.network) setNetwork(h.network);
  else network = null;
  if (firstHello) showView(linkedView());
  tiltView.limit = h.max_tilt_deg;
  gimbalView.travel = h.gimbal_deg;
  attitude.setShape(h.shape || null);
  setRec(h.rec);
  if (!h.sources.includes('pi')) setStatus('pi-label', 'NOT USED', '');
  if (!h.sources.includes('radio')) setStatus('radio-label', 'NOT USED', '');
  logEvent('station: ' + h.title, 'gold');
  if (h.metadata_note) logEvent(h.metadata_note, h.shape ? '' : 'gold');
  $('run-controls').hidden = !h.runs;
  $('pi-poweroff').hidden = !h.runs?.can_poweroff;
  if (h.runs?.poweroff_wait_s) piPoweroffUntil = now() + h.runs.poweroff_wait_s;
  if (h.runs && !$('run-preset').options.length) {
    for (const [key, preset] of Object.entries(h.runs.presets)) {
      $('run-preset').add(new Option(preset.label, key));
    }
    for (const gain of h.runs.gains) {
      $('run-gains').add(new Option(gain, gain));
      $('switch-gains').add(new Option(gain, gain));
    }
    for (const [key, label] of Object.entries(h.runs.attitude_controllers || {pi: 'PI'})) {
      $('run-attitude-controller').add(new Option(label, key));
      $('switch-controller').add(new Option(label, key));
    }
    runPreset();
  }
  populateAltitudeTargets(h.altitude_hold);
  if (!h.position_test_patterns?.includes(selectedPositionPattern())) {
    positionTestDirection = 'forward';
    positionTestDistance = 2;
  }
  slowUpdate();
}

function setPiLink(link) {
  if (piLink && link.t <= piLink.t) return;
  resetControlRequests();
  controlAt = -Infinity;  // GPS readiness belongs to the current stream qualification.
  autopilotAt = -Infinity;
  if (streamsTelemetry(piLink) && streamsTelemetry(link) && piLink.target === link.target) {
    if (pi) pi.arming = null;  // Readiness must be received after requalification.
  } else {
    pi = null;
    piTimes = [];
    armedAt = null;
  }
  piLink = link;
  slowUpdate();
}

function onFrame(frame) {
  if (frame.event) {
    logEvent(frame.event, eventKind(frame.event), frame.t);
    recordVehicleReply(frame.event);
  }
  if (frame.rec) setRec(frame.rec);
  if (frame.pi_link && hello?.can_arm) setPiLink(frame.pi_link);
  if (frame.network) setNetwork(frame.network);
  const first = (frame.radio && !radio) || (frame.ap && !pi);
  if (frame.src === 'radio' && frame.radio) {
    radio = frame.radio;
    radioAt = now();
    const sample = radio.gps?.sample_t;
    const ageInFrame = Math.max(0, radio.gps?.recorded_age_s ?? (frame.t - sample));
    // Frames from the station's history can already be stale when the page opens.
    gpsAgeAtReceipt = Number.isFinite(sample)
      ? ageInFrame + Math.max(0, Date.now() / 1000 - frame.t) : null;
    map.sample(radio.gps, ageInFrame);
    // The radio sends snapshots even when the receiver has produced nothing new.
    if (Number.isFinite(sample) && sample !== lastPlottedGps) {
      satellites.push(sample, [radio.gps.satellites]);
      accuracy.push(sample, [radio.gps.fix >= 2 ? radio.gps.hacc_m : null]);
      lastPlottedGps = sample;
      gpsGap = false;
    }
    if (!gpsGap && lastPlottedGps !== null && (!Number.isFinite(sample) || ageInFrame >= DEAD_S)) {
      satellites.push(frame.t, [null]);
      accuracy.push(frame.t, [null]);
      gpsGap = true;
    }
    dirty = true;
  }
  if (frame.ap || frame.ctl || frame.cmd || frame.arming) {
    const currentStream = !piLink || (streamsTelemetry(piLink) && frame.t >= piLink.t);
    if (currentStream) {
      pi = { ...(pi || {}), ...frame };
      // History is delivered again when the page reconnects.
      piAt = now() - Math.max(0, Date.now() / 1000 - frame.t);
      if (frame.ctl) controlAt = piAt;
      if (frame.ap) autopilotAt = piAt;
      piTimes.push(frame.t);
      while (piTimes[0] < frame.t - 2) piTimes.shift();
    }
    latestT = frame.t;
    addSample(frame);
    dirty = true;
  }
  if (first) slowUpdate();
}

function eventKind(text) {
  const t = text.toLowerCase();
  if (t.includes('stop') || t.includes('lost') || t.includes('tipped') || t.includes('kill')) return 'bad';
  if (t.includes('landed') || t.includes('recording')) return 'good';
  if (t.includes('armed')) return 'gold';
  return '';
}

// Everything that is kept over time: plots, traces, statistics.
function addSample(frame) {
  // Time is the station program's, so the half minute it sends to a page that opens late
  // lands where it happened.
  const t = frame.t, ctl = frame.ctl, cmd = frame.cmd, ap = frame.ap;
  if (ctl) {
    charts.tilt.push(t, [ctl.att[0], ctl.att[1], ctl.tilt]);
    charts.rate.push(t, ctl.rate);
    charts.height.push(t, [ctl.height, ctl.height_target]);
    xzView.push(t, ctl);
    if (ctl.lean) tiltView.push(t, ctl.lean[0], ctl.lean[1]);
  }
  if (cmd) {
    charts.gimbal.push(t, [cmd.inner, cmd.outer]);
    gimbalView.push(t, cmd.inner, cmd.outer);
  }
  if (ap && ap.armed && armedAt === null) { armedAt = t; stats = newStats(); }
  if (ap && !ap.armed) armedAt = null;
  if (!ctl) return;
  const dt = stats.prevT === null ? 0 : Math.min(t - stats.prevT, 0.5);
  stats.prevT = t;
  if (AIR.includes(ctl.phase) && ctl.thrust > 0) {
    stats.air += dt;
    stats.maxTilt = Math.max(stats.maxTilt ?? 0, ctl.tilt);
    stats.maxSpin = Math.max(stats.maxSpin ?? 0, Math.abs(ctl.rate[2]));
    if (ctl.height !== null) stats.maxHeight = Math.max(stats.maxHeight ?? -1e9, ctl.height);
  }
  if (ap && ap.battery_v !== null && ap.armed) stats.lowV = Math.min(stats.lowV ?? 1e9, ap.battery_v);
  if (ap && ap.battery_a !== null) stats.maxA = Math.max(stats.maxA ?? 0, ap.battery_a);
}

function resetView() {
  Object.values(charts).forEach(c => c.clear());
  satellites.clear();
  accuracy.clear();
  map.clear();
  xzView.clear();
  tiltView.clear();
  gimbalView.clear();
  stats = newStats();
  $('log').replaceChildren();
  dirty = true;
}

// ── small helpers for the page ───────────────────────────────────────
function setText(id, text) {
  const el = $(id);
  if (el.textContent !== text) el.textContent = text;
  if (['run-next', 'run-result', 'network-current', 'network-state', 'network-result', 'pi-target', 'pi-detail'].includes(id)) el.title = text;
}
function chip(id, text, kind) { const el = $(id); setText(id, text); el.className = 'chip ' + (kind || 'idle'); }
function setStatus(id, text, kind) { const el = $(id); setText(id, text); el.className = 'status-text ' + (kind || ''); }
function cell(id, text, kind) { const el = $(id); setText(id, text); el.className = 'mission-cell ' + (kind || 'muted'); }
const num = (v, digits, unit = '') => (v === null || v === undefined ? '--' : v.toFixed(digits) + unit);
const sgn = (v, digits, unit = '') => (v === null || v === undefined ? '--' : signed(v, digits) + unit);

function logEvent(text, kind, at) {
  const log = $('log');
  const stick = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
  const line = document.createElement('div');
  const when = document.createElement('span');
  when.className = 'when';
  when.textContent = (at ? new Date(at * 1000) : new Date()).toLocaleTimeString('en-GB') + '  ';
  const what = document.createElement('span');
  what.className = 'event ' + (kind || '');
  what.textContent = text;
  line.append(when, what);
  log.append(line);
  while (log.childElementCount > 400) log.firstElementChild.remove();
  if (stick) log.scrollTop = log.scrollHeight;
}

// ── drawing, once per screen refresh ─────────────────────────────────
function redraw() {
  requestAnimationFrame(redraw);
  if (!dirty) return;
  dirty = false;
  const live = piFresh();
  const ap = live ? pi.ap : null, ctl = live ? pi.ctl : null, cmd = live ? pi.cmd : null;
  const viaRadio = !live && radioFresh() && radio.tilt !== undefined;

  // Attitude: the Pi's when it is live, PX4's over the radio otherwise.
  const att = ctl ? ctl.att : viaRadio ? [radio.pitch, radio.yaw, radio.roll] : null;
  const tilt = ctl ? ctl.tilt : viaRadio ? radio.tilt : null;
  const R = ctl ? ctl.R : viaRadio ? radio.R : null;
  const lean = ctl ? ctl.lean : viaRadio ? radio.lean : null;
  const weight = hello ? hello.weight_n : null;
  const thrustFraction = ctl && weight > 0 ? ctl.thrust / weight : null;

  attitude.draw(R, cmd ? [cmd.inner, cmd.outer] : null, thrustFraction);
  setText('att-pitch', att ? sgn(att[0], 1, '°') : '--');
  setText('att-yaw', att ? sgn(att[1], 1, '°') : '--');
  setText('att-roll', att ? sgn(att[2], 1, '°') : '--');

  const sticks = ap && ap.rc && hello && hello.pilot_lean_deg !== null ?
    [ap.sticks[0] * hello.pilot_lean_deg, ap.sticks[1] * hello.pilot_lean_deg] : null;
  tiltView.draw(lean ? lean[0] : null, lean ? lean[1] : null, sticks);
  setText('tilt-toward', lean && tilt > 0.3 ? toward(lean) : '--');
  setText('stick-value', sticks && Math.hypot(sticks[0], sticks[1]) > 0.3 ? toward(sticks) : sticks ? 'CENTRE' : '--');
  setText('tilt-note', viaRadio ? 'top view, from PX4 over the radio' : 'top view');

  gimbalView.draw(cmd, thrustFraction, hello?.cap_fraction);
  setText('thrust-value', ctl ? ctl.thrust.toFixed(1) + ' N' : '--');
  setText('torque-value', cmd && cmd.tau_p !== null && cmd.tau_p !== undefined ? sgn(cmd.tau_p, 3, ' N·m') : '--');
  setText('gimbal-note', cmd && cmd.sat[0] ? 'GIMBAL AT ITS LIMIT' : 'gimbal command and motors');

  heightView.draw(ctl ? ctl.height : null, ctl ? ctl.height_target : null, ap ? ap.height_valid : null);
  setText('climb-value', ctl ? sgn(ctl.climb, 2, ' m/s') : '--');

  if (!row.hidden) Object.values(charts).forEach(c => c.draw());
  else if (!gpsRow.hidden) { satellites.draw(); accuracy.draw(); }
  else if (!$('xz-view').hidden) drawXz(ctl);
  else map.draw(radio?.gps, gpsAgeAtReceipt === null ? null : gpsAgeAtReceipt + now() - radioAt);
  xzReadout(ctl);
  drawStatus(ap, ctl, cmd, tilt, viaRadio);
  linkLabels();
}

function toward([right, forward]) {
  const names = ['FWD', 'FWD-RIGHT', 'RIGHT', 'BACK-RIGHT', 'BACK', 'BACK-LEFT', 'LEFT', 'FWD-LEFT'];
  const a = Math.atan2(right, forward) * 180 / Math.PI;
  return names[Math.round(((a + 360) % 360) / 45) % 8];
}

function drawStatus(ap, ctl, cmd, tilt, viaRadio) {
  // Mission bar.
  const armed = ap ? ap.armed : viaRadio ? radio.armed : null;
  const mode = ap ? ap.mode : viaRadio ? radio.mode : null;
  cell('px4-state', armed === null ? 'PX4 --' : (armed ? 'ARMED' : 'DISARMED') + ' · ' + (mode || '--').toUpperCase(),
       armed === null ? 'muted' : armed ? 'live' : '');
  cell('height-now', 'HEIGHT ' + num(ctl ? ctl.height : null, 2) + ' m', ctl && ctl.height !== null ? '' : 'muted');
  const tiltLimit = hello ? hello.max_tilt_deg : null;
  cell('tilt-now', 'TILT ' + num(tilt, 1) + '°' + (tiltLimit !== null ? ' / ' + tiltLimit.toFixed(0) + '°' : ''),
       tilt === null ? 'muted' : tiltLimit !== null && tilt > 0.6 * tiltLimit ? 'bad' : '');
  const volts = ap && ap.battery_v !== null ? ap.battery_v : viaRadio ? radio.battery_v : null;
  const amps = ap && ap.battery_a !== null ? ap.battery_a : null;
  cell('battery', 'BAT ' + num(volts, 2) + ' V' + (amps === null ? '' : ' · ' + amps.toFixed(1) + ' A'),
       volts === null || volts === undefined ? 'muted' : hello && hello.battery_low_v !== null && volts < hello.battery_low_v ? 'bad' : '');
  cell('flight-time', armedAt === null ? 'T+ --:--.-' : 'T+ ' + clock(Math.max(latestT - armedAt, 0)), armedAt === null ? 'muted' : 'live');

  // Phase chip and the banner that says how the last flight ended.
  const reason = ap ? ap.end_reason : '';
  const phase = ctl ? ctl.phase : '';
  const kinds = { idle: 'idle', spool: 'info', climb: 'gold', fly: 'good', land: 'info', done: 'idle' };
  if (!ap && !viaRadio) chip('phase-chip', 'NO DATA', 'idle');
  else if (ap && ap.stopping) chip('phase-chip', 'STOPPING', 'bad');
  else if (ap && !ap.armed && reason && reason !== 'landed') chip('phase-chip', 'STOPPED', 'bad');
  else if (phase) chip('phase-chip', phase.toUpperCase(), kinds[phase] || 'idle');
  else chip('phase-chip', armed ? 'ARMED' : 'STANDBY', armed ? 'gold' : 'idle');
  const alert = $('alert');
  alert.hidden = !reason;
  if (reason) {
    alert.textContent = reason === 'landed' ? 'LANDED AND DISARMED' : 'FLIGHT ENDED: ' + reason.toUpperCase();
    alert.className = 'alert' + (reason === 'landed' ? ' good' : '');
  }
  if (reason !== lastReason) { lastReason = reason; dirty = true; }

  // Flight statistics.
  setText('st-time', stats.air.toFixed(1) + ' s');
  setText('st-height', num(stats.maxHeight, 2, ' m'));
  setText('st-tilt', num(stats.maxTilt, 1, '°'));
  setText('st-spin', num(stats.maxSpin, 0, ' °/s'));
  setText('st-battery', num(stats.lowV, 2, ' V'));
  setText('st-current', num(stats.maxA, 1, ' A'));

  // Status: the few things to look at before and during a flight.
  if (!ap) {
    for (const id of ['h-px4', 'h-rc', 's-kill', 'h-gimbal', 'h-spin']) chip(id, '--', 'idle');
    chip('h-link', pi ? 'NO DATA' : '--', pi ? 'bad' : 'idle');
  } else {
    if (ap.armed) chip('h-px4', ap.offboard ? 'ARMED' : 'ARMED, NOT OFFBOARD', ap.offboard ? 'gold' : 'bad');
    else if (!ap.offboard) chip('h-px4', (ap.mode || '--').toUpperCase(), 'warn');
    else chip('h-px4', ap.preflight_ok ? 'READY' : 'CHECKS FAIL', ap.preflight_ok ? 'good' : 'bad');
    const age = ap.state_age_ms;
    chip('h-link', age === null ? 'OK' : age.toFixed(0) + ' ms', age === null || age < 20 ? 'good' : age < 40 ? 'warn' : 'bad');
    chip('h-rc', ap.rc ? 'OK' : 'LOST', ap.rc ? 'good' : 'bad');
    if (!ap.kill_visible) chip('s-kill', 'NOT SEEN', 'warn');
    else chip('s-kill', ap.kill ? 'ON' : 'OFF', ap.kill ? 'bad' : 'good');
    chip('h-gimbal', cmd && cmd.sat[0] ? 'AT LIMIT' : cmd ? 'IN RANGE' : '--', cmd && cmd.sat[0] ? 'bad' : cmd ? 'good' : 'idle');
    const spin = ctl ? Math.abs(ctl.rate[2]) : null;
    chip('h-spin', spin === null ? '--' : spin.toFixed(0) + ' °/s',
         spin === null ? 'idle' : cmd && cmd.sat[1] ? 'bad' : spin < 30 ? 'good' : spin < 90 ? 'warn' : 'bad');
  }
}

const clock = s => String(Math.floor(s / 60)).padStart(2, '0') + ':' + (s % 60).toFixed(1).padStart(4, '0');

function linkLabels() {
  $('pi-connection').hidden = !hello?.can_arm;
  if (hello?.can_arm) {
    $('pi-target').hidden = !stationOnline || !piLink?.target;
    setText('pi-target', piLink?.target || '');
    setText('pi-detail', stationOnline ? piLink?.message || 'Waiting for a vehicle run.' :
      'Lost connection to the station on this laptop. Reconnecting…');
  }
  if (!stationOnline) setStatus('pi-label', hello ? 'STATION OFFLINE' : 'CONNECTING', 'warn');
  else if (hello?.sources.includes('pi')) {
    if (piFresh()) setStatus('pi-label', 'LIVE ' + (piTimes.length / 2).toFixed(0) + ' Hz',
                             piLink?.state === 'unverified' ? 'warn' : 'good');
    else if (PI_LINK_LABEL[piLink?.state]) setStatus('pi-label', PI_LINK_LABEL[piLink.state], 'warn');
    else setStatus('pi-label', pi ? 'LOST ' + (now() - piAt).toFixed(0) + ' s' : 'CONNECTING', pi ? 'bad' : 'warn');
  }
  if (hello && hello.sources.includes('radio')) {
    if (radioFresh()) setStatus('radio-label', 'LIVE ' + (radio.frames_per_s || 0).toFixed(0) + ' msg/s', 'good');
    else {
      const age = radioHeartbeatAge();
      const label = age !== null && age >= 0 ? 'LOST ' + Math.max(age, now() - radioAt).toFixed(0) + ' s'
        : 'HEARTBEAT UNKNOWN';
      setStatus('radio-label', radio ? label : 'LISTENING', radio ? 'bad' : 'warn');
    }
  }
}

// ── recording ────────────────────────────────────────────────────────
function setRec(r) {
  if (!r) return;
  rec = r;
  recLabel();
}

function recLabel() {
  const button = $('rec');
  const mark = $('mark-outdoors');
  const outdoorAt = rec?.outdoor_at;
  mark.disabled = markingOutdoors || !hello?.rec?.possible || !rec?.on ||
                  rec.kind !== 'manual' || Number.isFinite(outdoorAt);
  const markedTime = Number.isFinite(outdoorAt) && new Date(outdoorAt * 1000)
    .toLocaleTimeString('en-GB', { timeZone: 'Asia/Seoul' });
  setText('mark-outdoors', markedTime ? 'OUTDOORS ' + markedTime : 'MARK OUTDOORS');
  mark.title = markedTime ? 'Outdoor start, Korea Standard Time' :
    'Mark arrival outdoors in the current manual recording';
  if (!rec || !rec.possible) {
    button.disabled = true;
    button.className = 'rec';
    setStatus('rec-label', 'NO RECORDING HERE', '');
    return;
  }
  button.disabled = false;
  button.className = 'rec' + (rec.on ? ' on' : '');
  setText('rec', rec.on ? '■ STOP REC' : '● REC');
  if (rec.on) {
    const name = rec.folder.split(/[\\/]/).pop();
    setStatus('rec-label', clock(Math.max(Date.now() / 1000 - rec.since, 0)) + '  ' + name, 'bad');
  } else {
    setStatus('rec-label', rec.auto ? 'STARTS AT ARMING' : 'OFF', '');
  }
}

async function toggleRec() {
  try {
    setRec(await (await fetch('record', { method: 'POST' })).json());
  } catch (e) {
    logEvent('station: recording could not be switched (' + e.message + ')', 'bad');
  }
}
$('rec').addEventListener('click', toggleRec);
$('mark-outdoors').addEventListener('click', async () => {
  markingOutdoors = true;
  recLabel();
  try {
    const response = await fetch('gps/outdoors', { method: 'POST' });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    setRec(await response.json());
  } catch (e) {
    logEvent('station: outdoor start could not be marked (' + e.message + ')', 'bad');
  } finally {
    markingOutdoors = false;
    recLabel();
  }
});

// Things that change with time alone: the clock, the link labels, the buttons.
function gpsStatus() {
  const age = gpsAgeAtReceipt === null ? null : gpsAgeAtReceipt + now() - radioAt;
  const gps = age !== null && age < DEAD_S ? radio.gps : null;
  const position = gps && gps.fix >= 2 && Number.isFinite(gps.lat_deg) && Number.isFinite(gps.lon_deg)
    ? gps.lat_deg.toFixed(6) + '°, ' + gps.lon_deg.toFixed(6) + '°' : '--';
  setText('gps-age', num(age, 1, ' s'));
  setText('gps-position', position);
  setText('gps-fix', gps ? GPS_FIX[gps.fix] ?? 'UNKNOWN FIX' : age === null ? '--' : 'STALE');
  const heightFix = gps && gps.fix >= 3;
  setText('gps-altitude', heightFix && Number.isFinite(gps.altitude_msl_m)
    ? num(gps.altitude_msl_m, 2, ' m') : '--');
  setText('gps-vertical-accuracy', heightFix && Number.isFinite(gps.vacc_m) && gps.vacc_m >= 0
    ? num(gps.vacc_m, 2, ' m') : '--');
  if (gpsAgeAtReceipt === null) return setStatus('gps-status', 'NO DATA', '');
  if (!gps) return setStatus('gps-status', 'STALE', 'warn');
  const label = GPS_FIX[gps.fix] ?? 'UNKNOWN FIX';
  const accuracy = gps.fix >= 2 && Number.isFinite(gps.hacc_m) ? num(gps.hacc_m, 1, ' m') : '--';
  const detail = label + ' · ' + (gps.satellites ?? '--') + ' SAT · H.ACC ' + accuracy;
  setStatus('gps-status', detail, gps.fix >= 3 && gps.fix <= 6 ? 'good' : 'warn');
}

function slowUpdate() {
  setText('clock', 'KST ' + new Date().toLocaleTimeString('en-GB', { timeZone: 'Asia/Seoul' }));
  linkLabels();
  gpsStatus();
  positionHoldStatus();
  altitudeHoldStatus();
  landingStatus();
  positionTestStatus();
  networkStatus();
  recLabel();
  const reportedArmed = piFresh() && pi.ap?.armed === true || radioFresh() && radio.armed === true;
  const canCheckDisarmed = hasCommandLink() && !reportedArmed;
  const preparing = runBusy || networkTransitionPending() || now() < piPoweroffUntil;
  $('start-run').disabled = !(stationOnline && hello?.runs?.can_start && piLink?.state === 'missing' && !preparing);
  $('switch-apply').disabled = !(canCheckDisarmed && piLink?.state === 'live' && !preparing);
  $('end-run').disabled = !(canCheckDisarmed && !preparing);
  $('pi-poweroff').disabled = !(stationOnline && hello?.runs && !preparing &&
    (canCheckDisarmed || (piLink?.state === 'missing' && !reportedArmed)));
  $('run-submit').disabled = preparing || $('start-run').disabled;
  $('run-cancel').disabled = false;
  setText('run-cancel', runBusy ? 'CLOSE' : 'CANCEL');
  setText('run-next', now() < piPoweroffUntil ? 'POWERING OFF…' :
    networkTransitionPending() ? 'WiFi 전환 중…' :
    runBusy ? 'WAITING…' : !piFresh() ? 'NO RUN' : pi.ap?.armed ? 'ARMED' : 'READY TO ARM');
  // A silent incoming stream does not prove that the command channel is broken.
  $('stop').disabled = !hello?.can_stop;
  const arming = piLink?.state === 'live' && piFresh() ? pi.arming : null;
  $('arm').disabled = !(hello?.can_arm && hasCommandLink() && !reportedArmed &&
    !armRequestPending && !arming?.pending && !preparing);
  $('arm').textContent = piFresh() && pi.ap?.armed ? 'ARMED' :
    armRequestPending || arming?.pending ? 'ARMING…' : 'ARM';
  let armHint = arming?.ready ? 'READY' : arming?.reason;
  if (!stationOnline) armHint = hello ? 'STATION OFFLINE' : 'CONNECTING';
  else if (!hello.can_arm) armHint = hello.sources.includes('pi') ? 'VIEW ONLY' : 'NO PI LINK';
  else if (!armHint || armHint === 'WAITING FOR PI') {
    armHint = PI_LINK_LABEL[piLink?.state] || 'WAITING FOR RUN DATA';
  }
  if (arming?.reason === 'LOWER THROTTLE' && Number.isFinite(pi.ap?.throttle)) {
    const maximum = arming.max_throttle;
    armHint = 'THROTTLE ' + (pi.ap.throttle * 100).toFixed(0) + '% · LOWER STICK' +
      (Number.isFinite(maximum) ? ' TO ≤' + (maximum * 100).toFixed(0) + '%' : '');
  }
  setStatus('arm-hint', armHint, arming?.ready ? 'good' : 'warn');
  dirty = true;
}

// ── Pi network: explicit disarmed-only requests, confirmed status ─────
function networkTransitionPending() {
  return networkRequestPending || network?.pending === true;
}

function setNetwork(status) {
  if (!status || typeof status !== 'object') return;
  if (Number.isFinite(network?.updated_t) && Number.isFinite(status.updated_t) &&
      status.updated_t < network.updated_t) return;
  const completed = network?.pending === true && status.pending === false && status.state === 'complete';
  network = status;
  networkStatus();
  if (completed) {
    $('network-result').hidden = false;
    setStatus('network-result', '전환 완료', 'good');
  }
}

function networkStatus() {
  $('network-control').hidden = !hello?.can_network;
  const names = {campus: '학교 WiFi', hotspot: 'Pi 핫스팟', other: '다른 WiFi',
    disconnected: '연결 없음', unknown: '확인 중'};
  const age = Date.now() / 1000 - network?.updated_t;
  const fresh = stationOnline && Number.isFinite(age) && age >= 0 && age <= 15;
  const radioAge = Date.now() / 1000 - radio?.heartbeat_t;
  const radioKnown = stationOnline && radioFresh() && Number.isFinite(radioAge) &&
    radioAge >= 0 && radioAge <= 2 && typeof radio?.armed === 'boolean';
  const piReported = piFresh() && now() - autopilotAt < 0.5 && typeof pi?.ap?.armed === 'boolean';
  // Older telemetry repeats cached AP values without a receive age. It can
  // conservatively veto a change, but only explicit fresh ages can prove disarm.
  const piKnown = piReported && [pi.ap.received_age_ms, pi.ap.state_age_ms].every(
    age => Number.isFinite(age) && age >= 0 && age <= 500);
  // Any fresh armed report wins over a contradictory disarmed report. A stream
  // heartbeat alone cannot refresh an old autopilot state or radio heartbeat.
  const armed = piReported && pi.ap.armed || radioKnown && radio.armed;
  const disarmed = !armed && (piKnown && pi.ap.armed === false || radioKnown && radio.armed === false);
  const pending = networkTransitionPending();
  const qualified = ['live', 'missing'].includes(piLink?.state);
  const available = hello?.can_network && network?.available === true && fresh && qualified;
  // Let the operator request a change even when cached Pi status is stale.
  // The server verifies the actual connection and disarmed state on click.
  const canSwitch = hello?.can_network && stationOnline && !pending && !runBusy && now() >= piPoweroffUntil;
  for (const mode of ['campus', 'hotspot']) {
    const button = $('network-' + mode);
    button.disabled = !canSwitch || (available && network?.mode === mode);
    button.setAttribute('aria-pressed', String(network?.mode === mode));
  }
  const actual = names[network?.mode] || names.unknown;
  setText('network-current', (fresh && !pending ? '현재: ' : '마지막 확인: ') + actual);
  const addresses = Array.isArray(network?.addresses) ? network.addresses.filter(v => typeof v === 'string' && v) : [];
  setText('network-ip', 'Pi IP ' + (addresses.join(' · ') || network?.endpoint || '--'));
  $('network-ip').title = network?.endpoint ? '현재 연결 주소: ' + network.endpoint : '';
  const selected = pending ? network?.requested_mode || networkSelectedMode : network?.mode;
  let label = '연결됨', kind = 'good';
  if (!stationOnline) { label = 'GS 연결 끊김'; kind = 'warn'; }
  else if (pending) { label = (names[selected] || 'WiFi') + ' 전환 중'; kind = 'warn'; }
  else if (!fresh || !network?.available || !qualified) { label = 'Pi 연결 찾는 중'; kind = 'warn'; }
  else if (network?.state === 'failed') { label = '전환 실패'; kind = 'warn'; }
  else if (armed) { label = '비행 중 · 전환 불가'; kind = 'warn'; }
  else if (!disarmed) { label = '전환 시 기체 상태 확인'; kind = ''; }
  else if (runBusy || now() < piPoweroffUntil) { label = '다른 작업 처리 중'; kind = 'warn'; }
  setStatus('network-state', label, kind);
}

async function networkModeRequest(mode) {
  if (!['campus', 'hotspot'].includes(mode)) return;
  networkStatus();
  if ($('network-' + mode).disabled) return;
  const link = piLink?.t;
  networkSelectedMode = mode;
  networkRequestPending = true;
  $('network-result').hidden = true;
  slowUpdate();
  try {
    const response = await fetch('network/mode', {method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-TVC-Intent': 'network_mode', 'X-TVC-Link': String(link)},
      body: JSON.stringify({mode})});
    const answer = await response.json();
    if (!response.ok) throw new Error(answer.reason || '연결 전환 요청을 보낼 수 없습니다.');
    if (answer.network) setNetwork(answer.network);
    $('network-result').hidden = false;
    const failure = piLink?.state === 'offline'
      ? 'Pi SSH 연결 없음 · 연결 복구 후 다시 눌러주세요.'
      : answer.reason || '전환할 수 없습니다. 기체와 연결 상태를 확인하세요.';
    setStatus('network-result', answer.sent ? '연결 확인 중…' : failure, answer.sent ? '' : 'warn');
    logEvent('station: ' + answer.reason, answer.sent ? '' : 'gold');
  } catch (error) {
    $('network-result').hidden = false;
    setStatus('network-result', '전환 실패: ' + error.message, 'warn');
    logEvent('station: network request failed (' + error.message + ')', 'gold');
  } finally {
    networkRequestPending = false;
    slowUpdate();
  }
}
$('network-campus').addEventListener('click', () => networkModeRequest('campus'));
$('network-hotspot').addEventListener('click', () => networkModeRequest('hotspot'));

// ── operator requests: send once, preserve click order at the bound Pi stream ──
const commandClient = globalThis.crypto.randomUUID();
const controlRequests = Object.fromEntries(['position-hold', 'altitude-hold', 'position-test', 'landing']
  .map(feature => [feature, {sequence: 0, pending: false, text: '', kind: '', vehicleReply: ''}]));

function resetControlRequests() {
  for (const request of Object.values(controlRequests)) {
    request.sequence += 1;
    request.text = request.pending ? '연결 변경 · 이전 요청을 자동 재전송하지 않음' : '';
    request.kind = request.pending ? 'warn' : '';
    request.pending = false;
    request.vehicleReply = '';
  }
}

function controlRequestStatus(feature) {
  const request = controlRequests[feature];
  const result = $(feature + '-request-result');
  result.hidden = !request.text;
  setStatus(feature + '-request-result', request.text, request.kind);
  const reply = $(feature + '-vehicle-result');
  reply.hidden = !request.vehicleReply;
  reply.className = 'operator-reply' + (/refused|unsupported|unavailable/.test(request.vehicleReply) ? ' warn' : '');
  setText(feature + '-vehicle-result', request.vehicleReply ? '기체 최근 상태·응답: ' + request.vehicleReply : '');
}

function recordVehicleReply(text) {
  const name = /^(GPS HOLD|ALT HOLD|GPS TEST|LAND)(?: |:)/.exec(text)?.[1];
  const feature = {'GPS HOLD': 'position-hold', 'ALT HOLD': 'altitude-hold', 'GPS TEST': 'position-test', 'LAND': 'landing'}[name];
  if (!feature) return;
  // Vehicle events currently have no request ID. Show the latest reply without
  // claiming it acknowledges a particular click or changing the selected mode.
  controlRequests[feature].vehicleReply = text;
  controlRequestStatus(feature);
}

async function sendControlRequest(feature, action, options) {
  const request = controlRequests[feature];
  const sequence = ++request.sequence;
  const link = piLink.t;
  request.pending = true;
  request.text = action.toUpperCase() + ' 전달 중…';
  request.kind = '';
  request.vehicleReply = '';
  slowUpdate();
  try {
    const response = await fetch(feature + '/' + action, {method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-TVC-Intent': feature.replaceAll('-', '_') + '_' + action,
        'X-TVC-Link': String(link), 'X-TVC-Client': commandClient, 'X-TVC-Sequence': String(sequence)},
      body: options === undefined ? undefined : JSON.stringify(options)});
    const answer = await response.json();
    if (!response.ok) throw new Error(answer.reason || 'HTTP ' + response.status);
    logEvent('station: ' + answer.reason, answer.sent ? '' : 'gold');
    if (request.sequence === sequence) {
      request.text = answer.sent ? action.toUpperCase() + ' 전달됨 · 실제 동작은 기체 상태 확인' :
        '전달 안 됨: ' + answer.reason;
      request.kind = answer.sent ? '' : 'warn';
    }
  } catch (error) {
    logEvent('station: ' + feature + ' request failed (' + error.message + ')', 'gold');
    if (request.sequence === sequence) {
      request.text = '전달 결과 확인 불가: ' + error.message + ' · 자동 재전송하지 않음';
      request.kind = 'warn';
    }
  } finally {
    // OFF/STOP sends immediately, even while ON/START is in flight. The Pi
    // stream rejects older sequence numbers; an old response cannot reset this UI.
    if (request.sequence === sequence) request.pending = false;
    slowUpdate();
  }
}

function positionHoldStatus() {
  $('position-control').hidden = !hello?.sources.includes('pi');
  const connected = hello?.can_position_hold && hasCommandLink();
  const fresh = piFresh() && now() - controlAt < 0.5;
  const ctl = fresh ? pi.ctl : null;
  const state = ctl?.position_hold_state;
  const suspended = state === 'suspended' && ctl.position_hold_enabled;
  const on = ['on', 'suspended'].includes(state) && ctl.position_hold_enabled;
  const ready = state === 'ready' && ctl.position_hold_ready;
  $('position-hold-on').disabled = !(connected && !controlRequests['position-hold'].pending);
  $('position-hold-off').disabled = !connected;
  $('position-hold-on').setAttribute('aria-pressed', String(Boolean(on)));
  $('position-hold-off').setAttribute('aria-pressed', String(Boolean(state && ctl.position_hold_enabled === false)));
  let label = !fresh ? 'STATUS STALE' : !state ? 'UNAVAILABLE' : state.toUpperCase();
  if (!pi) label = 'WAITING FOR CONTROLLER';
  if (suspended) label = 'ON · WAIT';
  setStatus('position-hold-state', label, suspended ? 'warn' : on || ready ? 'good' : state === 'off' ? '' : 'warn');
  setText('position-hold-reason', ctl?.position_hold_reason || (!state && fresh ? 'Controller does not report GPS hold' : ''));
  setText('position-hold-error', 'ERROR X ' + sgn(ctl?.position_error_x_m, 2) +
    ' · Y ' + sgn(ctl?.position_error_y_m, 2) + ' m');
  controlRequestStatus('position-hold');
}

async function positionHoldRequest(action) {
  positionHoldStatus();
  if ($('position-hold-' + action).disabled) return;
  await sendControlRequest('position-hold', action);
}
$('position-hold-on').addEventListener('click', () => positionHoldRequest('on'));
$('position-hold-off').addEventListener('click', () => positionHoldRequest('off'));

function altitudeHoldTelemetry() {
  return piFresh() && now() - controlAt < 0.5 ? pi?.ctl : null;
}

function populateAltitudeTargets(settings) {
  const targets = settings?.height_presets_m || [];
  if (!targets.includes(altitudeSelectedTarget)) altitudeSelectedTarget = settings?.default_height_m ?? null;
  const group = $('altitude-hold-targets');
  group.replaceChildren();
  if (!targets.length) group.textContent = 'Waiting for height presets';
  for (const target of targets) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'choice-pill';
    button.dataset.target = String(target);
    button.textContent = target.toFixed(1) + ' m';
    button.setAttribute('aria-label', 'Select target height ' + target.toFixed(1) + ' metres');
    button.addEventListener('click', async () => {
      const on = altitudeHoldTelemetry()?.altitude_hold_enabled;
      if (on && (!hasCommandLink() || controlRequests['altitude-hold'].pending)) return;
      altitudeSelectedTarget = target;
      if (on) await sendControlRequest('altitude-hold', 'target', {target_m: target});
      else altitudeHoldStatus();
    });
    group.append(button);
  }
}

function altitudeHoldStatus() {
  $('altitude-control').hidden = !hello?.sources.includes('pi');
  const connected = hello?.can_altitude_hold && hasCommandLink();
  const fresh = piFresh() && now() - controlAt < 0.5;
  const ctl = altitudeHoldTelemetry();
  const state = ctl?.altitude_hold_state;
  const on = state === 'on' && ctl.altitude_hold_enabled;
  const target = altitudeSelectedTarget;
  const validTarget = hello?.altitude_hold?.height_presets_m?.includes(target);
  const pending = controlRequests['altitude-hold'].pending;
  for (const button of $('altitude-hold-targets').querySelectorAll('button')) {
    button.disabled = Boolean(on && (!connected || pending));
    button.title = on ? 'Set this height target' : 'Choose a height, then press ON';
    button.setAttribute('aria-pressed', String(Number(button.dataset.target) === target));
  }
  // ON is also how to stop a LAND in the air: the controller switches LAND -> ALT HOLD directly.
  $('altitude-hold-on').disabled = !(connected && validTarget && !pending && !on);
  $('altitude-hold-off').disabled = !connected;
  $('altitude-hold-on').setAttribute('aria-pressed', String(Boolean(on)));
  $('altitude-hold-off').setAttribute('aria-pressed', String(Boolean(state && ctl.altitude_hold_enabled === false)));
  let label = !fresh ? 'STATUS STALE' : !state ? 'UNAVAILABLE' : state.toUpperCase();
  if (!pi) label = 'WAITING FOR CONTROLLER';
  if (on && !ctl.altitude_hold_active) label = 'ON · WAITING';
  setStatus('altitude-hold-state', label, on && ctl.altitude_hold_active || state === 'ready' ? 'good' : state === 'off' ? '' : 'warn');
  setText('altitude-hold-reason', ctl?.altitude_hold_reason || (!state && fresh ? 'Controller does not report altitude hold' : ''));
  setText('altitude-hold-applied', 'APPLIED TARGET ' + (on ? num(ctl.altitude_hold_target_m, 1, ' m') : '--'));
  controlRequestStatus('altitude-hold');
}

async function altitudeHoldRequest(action) {
  altitudeHoldStatus();
  if ($('altitude-hold-' + action).disabled) return;
  await sendControlRequest('altitude-hold', action, action === 'on' ? {target_m: altitudeSelectedTarget} : undefined);
}
$('altitude-hold-on').addEventListener('click', () => altitudeHoldRequest('on'));
$('altitude-hold-off').addEventListener('click', () => altitudeHoldRequest('off'));

function landingStatus() {
  $('landing-control').hidden = !hello?.sources.includes('pi');
  const connected = hello?.can_landing && hasCommandLink();
  const fresh = piFresh() && now() - controlAt < 0.5;
  const ctl = fresh ? pi.ctl : null;
  const on = ctl?.landing_enabled;
  $('landing-on').disabled = !(connected && !on && !controlRequests.landing.pending);
  $('landing-off').disabled = !connected;
  $('landing-on').setAttribute('aria-pressed', String(Boolean(on)));
  const label = !fresh ? 'STATUS STALE' : !ctl?.landing_state ? 'UNAVAILABLE' :
    on ? 'DESCENDING' : ctl.landing_state.toUpperCase();
  setStatus('landing-state', label, on && ctl.landing_active ? 'good' : '');
  setText('landing-speed', 'DESCENT ' + num(ctl?.landing_descend_mps, 2, ' m/s'));
  setText('landing-reason', ctl?.landing_reason || '');
  controlRequestStatus('landing');
}

async function landingRequest(action) {
  landingStatus();
  if (!$('landing-' + action).disabled) await sendControlRequest('landing', action);
}
$('landing-on').addEventListener('click', () => landingRequest('on'));
$('landing-off').addEventListener('click', () => landingRequest('off'));

function selectedPositionPattern() {
  const test = $('flight-test-kind')?.value;
  if (test === 'xz') return XZ_UNSIZED.includes(xzShape) ? xzShape : xzShape + '_' + positionTestDistance + 'm';
  if (test === 'xz_tall') return xzShape.replace('xz_', 'xz_tall_') + (XZ_UNSIZED.includes(xzShape) ? '' : '_4m');
  if (test && test !== 'path') return test;
  return positionTestDirection + '_' + positionTestDistance + 'm';
}

// XZ path selection (2026-12-11). Kept here so the station tests load it with the panel.
let xzShape = 'xz_hop';
const XZ_UNSIZED = ['xz_updown', 'xz_circle', 'xz_text_ugrp', 'xz_text_psi'];
const XZ_SHAPE_LABELS = {xz_updown: 1, xz_hop: 1, xz_hop_return: 1, xz_ramp: 1, xz_box: 1, xz_circle: 1, xz_mission: 1, xz_text_ugrp: 1, xz_text_psi: 1};

function positionPatternLabel(pattern) {
  const programmed = {forward_2m_ff: 'FORWARD 2 m · FF', right_2m_ff: 'RIGHT 2 m · FF',
    lean_forward: 'LEAN 5° · FORWARD', lean_back: 'LEAN 5° · BACK',
    lean_right: 'LEAN 5° · RIGHT', lean_left: 'LEAN 5° · LEFT', alt_step: 'ALT STEP · DOWN / RETURN'};
  if (programmed[pattern]) return programmed[pattern];
  const tall = (pattern || '').startsWith('xz_tall_');
  const xz = /^(xz_[a-z_]+?)(?:_([24])m)?$/.exec((pattern || '').replace('xz_tall_', 'xz_'));
  const xzNames = {xz_updown: '⇅ XZ 상하', xz_circle: '○ XZ 원', xz_hop: '⌒ XZ 호핑',
    xz_hop_return: '⌒↺ XZ 호핑 왕복', xz_ramp: '⟋ XZ 경사 왕복', xz_box: '□ XZ 사각형', xz_mission: '↗↘ XZ 미션',
    xz_text_ugrp: 'XZ 글자 UGRP', xz_text_psi: 'XZ 글자 PSI'};
  const textHeight = tall ? hello?.xz?.tall_text_height_m : hello?.xz?.text_height_m;
  if (xz && xzNames[xz[1]]) return xzNames[xz[1]] + (xz[2] ? ' ' + xz[2] + ' m' : '') +
    ' · +' + num(xz[1].startsWith('xz_text_') ? textHeight : tall ? hello?.xz?.tall_rise_m : hello?.xz?.rise_m, 2, ' m') + (tall ? ' TALL' : '');
  const parts = /^(forward|right|square|circle|figure_eight)_([24])m$/.exec(pattern || '');
  if (!parts) return pattern ? 'UNKNOWN TEST' : 'NO TEST';
  const names = {forward: '↕ 앞뒤', right: '↔ 좌우', square: '□ 사각형 · 한 변',
    circle: '○ 원 · 지름', figure_eight: '∞ 8자 · 전체 폭'};
  return names[parts[1]] + ' ' + parts[2] + ' m';
}

function positionTestStatus() {
  $('position-test-control').hidden = !hello?.sources.includes('pi');
  const connected = hello?.can_position_test && hasCommandLink();
  const fresh = piFresh() && now() - controlAt < 0.5;
  const ctl = fresh ? pi.ctl : null;
  const state = ctl?.position_test_state;
  const pattern = selectedPositionPattern();
  const kind = $('flight-test-kind')?.value || 'path';
  const hover = pattern === 'alt_step' || pattern.startsWith('lean_');
  const xz = kind === 'xz' || kind === 'xz_tall';
  const validPattern = hello?.position_test_patterns?.includes(pattern);
  const patterns = hello?.position_test_patterns || [];
  $('xz-shapes').hidden = !xz;
  $('xy-shapes').hidden = xz;
  $('position-test-distances').hidden = kind === 'xz_tall' || (xz && XZ_UNSIZED.includes(xzShape));
  for (const direction of ['forward', 'right', 'square', 'circle', 'figure_eight']) {
    const button = $('position-test-' + direction);
    button.hidden = xz;
    button.setAttribute('aria-pressed', String(positionTestDirection === direction));
    button.disabled = kind !== 'path' || !patterns.includes(direction + '_' + positionTestDistance + 'm');
  }
  for (const shape of Object.keys(XZ_SHAPE_LABELS)) {
    const button = $('xz-shape-' + shape);
    button.setAttribute('aria-pressed', String(xzShape === shape));
    const choice = kind === 'xz_tall' ? [shape.replace('xz_', 'xz_tall_') + (XZ_UNSIZED.includes(shape) ? '' : '_4m')]
      : [shape, shape + '_' + positionTestDistance + 'm'];
    button.disabled = !xz || !patterns.some(p => choice.includes(p));
  }
  for (const distance of [2, 4]) {
    const button = $('position-test-distance-' + distance);
    button.setAttribute('aria-pressed', String(positionTestDistance === distance));
    button.disabled = xz ? kind === 'xz_tall' || XZ_UNSIZED.includes(xzShape) || !patterns.includes(xzShape + '_' + distance + 'm')
      : kind !== 'path' || !patterns.includes(positionTestDirection + '_' + distance + 'm');
  }
  const distanceLabels = {square: '한 변', circle: '지름', figure_eight: '전체 폭'};
  setText('position-test-distance-label', kind === 'xz_tall' ? (xzShape.startsWith('xz_text_') ? '글자 2 m' : xzShape === 'xz_updown' ? '제자리 · 최대 4 m' : '전진 4 m · 최대 4 m')
    : xzShape.startsWith('xz_text_') && xz ? '글자 1 m' : xz ? (XZ_UNSIZED.includes(xzShape) ? '제자리' : '전진 거리') : distanceLabels[positionTestDirection] || '편도');
  // XZ: GPS HOLD gives X (and holds Y), ALT HOLD gives Z; the controller reports its own gate.
  const xzReady = !xz || (ctl?.position_hold_enabled && ctl?.altitude_hold_active && ctl?.xz_start_reason === '');
  $('position-test-start').disabled = !(connected && validPattern && !ctl?.position_test_active && !ctl?.landing_enabled
    && (!hover || (ctl?.altitude_hold_active && (pattern === 'alt_step' || !ctl.position_hold_enabled)))
    && xzReady && !controlRequests['position-test'].pending);
  const why = !ctl ? '' : xz && !xzReady ? (!ctl.position_hold_enabled ? 'XZ: GPS HOLD ON 필요'
      : !ctl.altitude_hold_active ? 'XZ: ALT HOLD ON 필요' : 'XZ: ' + (ctl.xz_start_reason || 'waiting for controller'))
    : hover && !ctl.altitude_hold_active ? 'LEAN/ALT STEP: ALT HOLD ON 필요'
    : hover && pattern !== 'alt_step' && ctl.position_hold_enabled ? 'LEAN: GPS HOLD OFF 필요 (GPS 보정 없이 기울이는 시험)' : '';
  $('position-test-start').title = why;
  $('position-test-stop').disabled = !connected;
  let label = !fresh ? 'STATUS STALE' : !state ? 'UNAVAILABLE' : state.toUpperCase();
  if (!pi) label = 'WAITING FOR CONTROLLER';
  setStatus('position-test-state', label, ctl?.position_test_active ? 'good' : state === 'unavailable' || !fresh ? 'warn' : '');
  setText('position-test-reason', (!ctl?.position_test_active && why) || ctl?.position_test_reason || (!state && fresh ? 'Controller does not report position tests' : ''));
  const leg = ctl?.position_test_active ? ' · LEG ' + num(ctl.position_test_leg, 0) + '/' + num(ctl.position_test_legs, 0) : '';
  setText('position-test-progress', positionPatternLabel(ctl?.position_test_pattern) + leg);
  setText('position-test-target', 'TARGET X ' + sgn(ctl?.position_target_x_m, 2) +
    ' · Y ' + sgn(ctl?.position_target_y_m, 2) + ' m');

  controlRequestStatus('position-test');
}

async function positionTestRequest(action) {
  positionTestStatus();
  if ($('position-test-' + action).disabled) return;
  await sendControlRequest('position-test', action, action === 'start' ? {pattern: selectedPositionPattern()} : undefined);
}
$('position-test-start').addEventListener('click', () => positionTestRequest('start'));
$('position-test-stop').addEventListener('click', () => positionTestRequest('stop'));
$('flight-test-kind')?.addEventListener('change', positionTestStatus);
for (const direction of ['forward', 'right', 'square', 'circle', 'figure_eight']) {
  $('position-test-' + direction).addEventListener('click', () => {
    positionTestDirection = direction;
    positionTestStatus();
  });
}
for (const shape of Object.keys(XZ_SHAPE_LABELS)) {
  $('xz-shape-' + shape).addEventListener('click', () => {
    xzShape = shape;
    positionTestStatus();
    dirty = true;
  });
}
$('flight-test-kind')?.addEventListener('change', () => {
  if ($('flight-test-kind').value.startsWith('xz') && $('xz-view').hidden) {
    history.replaceState(null, '', '#xz');
    showView('xz');
  }
});

// The XZ readout beside the test controls: held offset, along-path errors, lateral drift.
function xzReadout(ctl) {
  const xz = ($('flight-test-kind')?.value || '').startsWith('xz');
  const running = (ctl?.position_test_pattern || '').startsWith('xz_');
  $('xz-readout').hidden = !(xz || running);
  const e = xzView.latest();
  setText('xz-readout', 'Z +' + num(ctl?.xz_offset_m, 2, ' m') + ' · E_X ' + sgn(e?.ex ?? null, 2) +
    ' · E_Z ' + sgn(e?.ez ?? null, 2) + ' · Y DEV ' + sgn(e?.y ?? null, 2) + ' m' +
    (xz && ctl && ctl.xz_start_reason ? ' · ' + ctl.xz_start_reason : ''));
}

function drawXz(ctl) {
  // Planned path of the running XZ test, otherwise of the selected one.
  const running = (ctl?.position_test_pattern || '').startsWith('xz_') ? ctl.position_test_pattern : null;
  const pattern = running || (($('flight-test-kind')?.value || '').startsWith('xz') ? selectedPositionPattern() : null);
  const base = ctl?.altitude_hold_target_m ?? hello?.altitude_hold?.default_height_m ?? 0.8;
  xzView.draw(pattern ? hello?.xz?.paths?.[pattern] : null, base);
}

for (const distance of [2, 4]) {
  $('position-test-distance-' + distance).addEventListener('click', () => {
    positionTestDistance = distance;
    positionTestStatus();
    dirty = true;
  });
}

function runPreset() {
  const preset = hello?.runs?.presets[$('run-preset').value];
  if (!preset) return;
  setText('run-settings', (preset.motors_enabled ? 'Motors enabled' : 'Motors inhibited') +
    ' · motor cap ' + Math.round(100 * preset.motor_limit) + '%');
}

async function runRequest(action, options) {
  runBusy = true;
  $('run-result').hidden = true;
  slowUpdate();
  try {
    const response = await fetch('run/' + action, { method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-TVC-Intent': action },
      body: JSON.stringify(options) });
    if (!response.ok) throw new Error('Station returned HTTP ' + response.status);
    const answer = await response.json();
    if (answer.sent && answer.poweroff_wait_s) {
      piPoweroffUntil = now() + answer.poweroff_wait_s;
      $('run-setup').hidden = true;
    }
    $('run-result').hidden = false;
    setStatus('run-result', answer.reason, answer.sent ? 'good' : 'warn');
    if (action === 'start' && answer.sent) $('run-setup').hidden = true;
  } catch (error) {
    $('run-result').hidden = false;
    setStatus('run-result', error.message + '. Check the connection before retrying.', 'warn');
  } finally {
    runBusy = false;
    slowUpdate();
  }
}

$('start-run').addEventListener('click', () => {
  $('run-setup').reset();
  runPreset();
  $('run-setup').hidden = false;
  $('run-preset').focus();
});
$('run-cancel').addEventListener('click', () => { $('run-setup').hidden = true; });
$('run-preset').addEventListener('change', () => {
  runPreset();
});
$('run-setup').addEventListener('submit', event => {
  event.preventDefault();
  if ($('run-submit').disabled || !$('run-setup').reportValidity()) return;
  runRequest('start', { preset: $('run-preset').value, gains: $('run-gains').value,
    attitude_controller: $('run-attitude-controller').value });
});
$('switch-apply').addEventListener('click', async () => {
  if ($('switch-apply').disabled) return;
  $('run-result').hidden = false;
  try {
    const response = await fetch('controller', { method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-TVC-Intent': 'controller',
                 'X-TVC-Link': String(piLink.t) },
      body: JSON.stringify({ attitude_controller: $('switch-controller').value,
                             gains: $('switch-gains').value }) });
    const answer = await response.json();
    setStatus('run-result', answer.reason, answer.sent ? 'good' : 'warn');
  } catch (error) {
    setStatus('run-result', error.message, 'warn');
  }
});
$('end-run').addEventListener('click', () => {
  if ($('end-run').disabled) return;
  const link = piLink.t;
  if (confirm('Close the disarmed run ' + piLink.target + ' and finish its recording?')) {
    runRequest('end', { link, confirmed: true });
  }
});
$('pi-poweroff').addEventListener('click', () => {
  if ($('pi-poweroff').disabled) return;
  const link = piLink?.t;
  if (confirm('Close any disarmed run and its recording, then power off the Raspberry Pi? Wait for the solid red LED before disconnecting power.')) {
    runRequest('poweroff', { link, confirmed: true });
  }
});

// ARM is a deliberate button click. The Pi rechecks readiness before publishing.
$('arm').addEventListener('click', async () => {
  if ($('arm').disabled) return;
  armRequestPending = true;
  slowUpdate();
  try {
    const response = await fetch('arm', { method: 'POST',
      headers: { 'X-TVC-Intent': 'arm', 'X-TVC-Link': String(piLink.t) } });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const answer = await response.json();
    if (!answer.sent) logEvent('station: ARM not sent (' + answer.reason + ')', 'gold');
  } catch (e) {
    logEvent('station: ARM failed (' + e.message + ')', 'bad');
  } finally {
    armRequestPending = false;
    slowUpdate();
  }
});

// ── STOP ─────────────────────────────────────────────────────────────
async function stopVehicle() {
  if ($('stop').disabled) { logEvent('station: STOP not sent, no link to the Pi. Use the kill switch.', 'bad'); return; }
  logEvent('station: STOP pressed', 'bad');
  try {
    const answer = await (await fetch('stop', { method: 'POST' })).json();
    if (!answer.sent) logEvent('station: STOP could not be sent. Use the kill switch.', 'bad');
  } catch (e) {
    logEvent('station: STOP failed (' + e.message + '). Use the kill switch.', 'bad');
  }
}
$('stop').addEventListener('click', stopVehicle);
window.addEventListener('keydown', e => {
  if (e.code === 'Space' && !e.repeat && !e.defaultPrevented &&
      !e.target?.closest?.('input, select, textarea, button, [contenteditable]:not([contenteditable="false"])')) {
    e.preventDefault();
    stopVehicle();
  }
});

// ── theme, reset ─────────────────────────────────────────────────────
function remember(key, value) { try { localStorage.setItem(key, value); } catch (e) { /* private window */ } }
function recall(key) { try { return localStorage.getItem(key); } catch (e) { return null; } }

function setTheme(theme) {
  document.documentElement.dataset.theme = theme;
  $('theme').textContent = theme === 'dark' ? '☀' : '☾';
  remember('theme', theme);
  refreshColors();
  dirty = true;
}
$('theme').addEventListener('click', () => setTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark'));
$('reset-view').addEventListener('click', resetView);
window.addEventListener('resize', () => { dirty = true; });

setTheme(recall('theme') === 'light' ? 'light' : 'dark');
setInterval(slowUpdate, 500);
slowUpdate();
connect();
requestAnimationFrame(redraw);
