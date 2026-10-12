// The station page: wires the telemetry to the panels.
//
//   views.js   attitude, tilt, gimbal and motors, height
//   plots.js   strip charts                         util.js   drawing helpers
//
// Data flow: the station program (ground_station/__main__.py) pushes every frame it receives
// from the Pi and from the radio down one stream -> stored as `pi` and `radio` and added to
// the plots, the traces and the statistics -> the next screen refresh redraws everything.
// The only thing that goes the other way is STOP.

import { $, refreshColors, signed } from './util.js';
import { StripChart } from './plots.js';
import { AttitudeView, GimbalView, HeightView, TiltView } from './views.js';

const FRESH_S = 1.0;        // data newer than this: the link is fine
const DEAD_S = 3.0;         // older than this: treat the link as lost
const AIR = ['climb', 'fly', 'land'];

// ── state ────────────────────────────────────────────────────────────
let hello = null;           // what the station program said about the vehicle and itself
let pi = null, piAt = 0, piTimes = [];
let radio = null, radioAt = 0;
let dirty = true;
let armedAt = null;         // the station program's time when the vehicle was last seen to arm
let latestT = 0;            // the station program's time of the newest frame
let lastReason = '';
let rec = null;             // the station program's recording: {possible, on, folder, since, kind, auto}
let stats = newStats();

function newStats() {
  return { air: 0, maxHeight: null, maxTilt: null, maxSpin: null, lowV: null, maxA: null, prevT: null };
}

const now = () => performance.now() / 1000;
const piFresh = () => pi !== null && now() - piAt < FRESH_S;
const radioFresh = () => radio !== null && now() - radioAt < DEAD_S;

// ── panels ───────────────────────────────────────────────────────────
refreshColors();
const attitude = new AttitudeView($('attitude'));
const tiltView = new TiltView($('tilt'));
const gimbalView = new GimbalView($('gimbal'));
const heightView = new HeightView($('height'));
const row = $('plot-row');
const charts = {
  tilt: new StripChart(row, { title: 'ATTITUDE', unit: 'deg', series: ['pitch', 'yaw', 'tilt'], digits: 2, minSpan: 2 }),
  rate: new StripChart(row, { title: 'BODY RATES', unit: 'deg/s', series: ['x', 'y', 'z'], digits: 1, minSpan: 10 }),
  gimbal: new StripChart(row, { title: 'GIMBAL', unit: 'deg', series: ['inner', 'outer'], digits: 2, minSpan: 2 }),
  height: new StripChart(row, { title: 'HEIGHT', unit: 'm', series: ['estimate', 'target'], digits: 2, minSpan: 0.4 }),
};

// ── the stream ───────────────────────────────────────────────────────
function connect() {
  const stream = new EventSource('events');
  stream.onmessage = message => {
    const frame = JSON.parse(message.data);
    if (frame.hello) onHello(frame.hello);
    else onFrame(frame);
  };
  stream.onerror = () => {
    setStatus('pi-label', 'STATION PROGRAM STOPPED', 'bad');
  };
}

function onHello(h) {
  hello = h;
  tiltView.limit = h.max_tilt_deg;
  gimbalView.travel = h.gimbal_deg;
  attitude.setShape(h.shape || null);
  setRec(h.rec);
  if (!h.sources.includes('pi')) setStatus('pi-label', 'NOT USED', '');
  if (!h.sources.includes('radio')) setStatus('radio-label', 'NOT USED', '');
  logEvent('station: ' + h.title, 'gold');
  if (h.metadata_note) logEvent(h.metadata_note, h.shape ? '' : 'gold');
  slowUpdate();
}

function onFrame(frame) {
  if (frame.event) logEvent(frame.event, eventKind(frame.event), frame.t);
  if (frame.rec) setRec(frame.rec);
  const first = (frame.radio && !radio) || (frame.ap && !pi);
  if (frame.src === 'radio' && frame.radio) { radio = frame.radio; radioAt = now(); dirty = true; }
  if (frame.ap || frame.ctl || frame.cmd) {
    pi = { ...(pi || {}), ...frame };
    piAt = now();
    latestT = frame.t;
    piTimes.push(frame.t);
    while (piTimes[0] < frame.t - 2) piTimes.shift();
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
  tiltView.clear();
  gimbalView.clear();
  stats = newStats();
  $('log').replaceChildren();
  dirty = true;
}

// ── small helpers for the page ───────────────────────────────────────
function setText(id, text) { const el = $(id); if (el.textContent !== text) el.textContent = text; }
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

  gimbalView.draw(cmd, thrustFraction, hello ? hello.cap_fraction : 1.25);
  setText('thrust-value', ctl ? ctl.thrust.toFixed(1) + ' N' : '--');
  setText('torque-value', cmd && cmd.tau_p !== null && cmd.tau_p !== undefined ? sgn(cmd.tau_p, 3, ' N·m') : '--');
  setText('gimbal-note', cmd && cmd.sat[0] ? 'GIMBAL AT ITS LIMIT' : 'gimbal command and motors');

  heightView.draw(ctl ? ctl.height : null, ctl ? ctl.height_target : null, ap ? ap.height_valid : null);
  setText('climb-value', ctl ? sgn(ctl.climb, 2, ' m/s') : '--');

  Object.values(charts).forEach(c => c.draw());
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
  if (hello && hello.sources.includes('pi')) {
    if (piFresh()) setStatus('pi-label', 'LIVE ' + (piTimes.length / 2).toFixed(0) + ' Hz', 'good');
    else setStatus('pi-label', pi ? 'LOST ' + (now() - piAt).toFixed(0) + ' s' : 'CONNECTING', pi ? 'bad' : 'warn');
  }
  if (hello && hello.sources.includes('radio')) {
    if (radioFresh()) setStatus('radio-label', 'LIVE ' + (radio.frames_per_s || 0).toFixed(0) + ' msg/s', 'good');
    else setStatus('radio-label', radio ? 'LOST ' + (now() - radioAt).toFixed(0) + ' s' : 'LISTENING', radio ? 'bad' : 'warn');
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

// Things that change with time alone: the clock, the link labels, the buttons.
function slowUpdate() {
  setText('clock', 'KST ' + new Date().toLocaleTimeString('en-GB', { timeZone: 'Asia/Seoul' }));
  linkLabels();
  recLabel();
  $('stop').disabled = !(hello && hello.can_stop && piFresh());
  dirty = true;
}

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
  if (e.code === 'Space' && !e.repeat) { e.preventDefault(); stopVehicle(); }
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
