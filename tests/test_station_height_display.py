"""Keep receiver MSL altitude separate from the Pi's relative height display."""
from pathlib import Path
import shutil
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('node'), 'Node is needed for browser rendering tests')
class HeightDisplay(unittest.TestCase):
    def run_node(self, script):
        result = subprocess.run(['node', '--input-type=module', '-'], input=script,
                                cwd=ROOT, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_gps_height_requires_fresh_3d_fix_and_finite_measurements(self):
        script = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = script.index('function gpsStatus()')
        end = script.index('function slowUpdate()', start)
        self.run_node(r'''
import assert from 'node:assert/strict';
const values = new Map();
const setText = (id, value) => values.set(id, value);
const setStatus = setText;
const num = (value, digits, unit = '') => value == null ? '--' : value.toFixed(digits) + unit;
const now = () => 100;
const DEAD_S = 3;
const GPS_FIX = ['NO FIX (0)', 'NO FIX', '2D', '3D'];
let radioAt = 100, gpsAgeAtReceipt = 0.2;
let radio = {gps: {fix: 3, altitude_msl_m: 31.683, vacc_m: 0.417,
                  lat_deg: 36, lon_deg: 129, satellites: 22, hacc_m: 0.25}};
''' + script[start:end] + r'''
const expect = (altitude, accuracy) => {
  gpsStatus();
  assert.equal(values.get('gps-altitude'), altitude);
  assert.equal(values.get('gps-vertical-accuracy'), accuracy);
};
expect('31.68 m', '0.42 m');
radio.gps.altitude_msl_m = -6.543;
expect('-6.54 m', '0.42 m');
radio.gps.fix = 2;
expect('--', '--');
radio.gps.fix = 0;
expect('--', '--');
radio.gps.fix = 3;
gpsAgeAtReceipt = 3;
expect('--', '--');
assert.equal(values.get('gps-fix'), 'STALE');
gpsAgeAtReceipt = null;
expect('--', '--');
assert.equal(values.get('gps-status'), 'NO DATA');
gpsAgeAtReceipt = 0.2;
for (const value of [null, undefined, NaN, Infinity, -Infinity]) {
  radio.gps.altitude_msl_m = value;
  radio.gps.vacc_m = value;
  expect('--', '--');
}
radio.gps.altitude_msl_m = 0;
radio.gps.vacc_m = -0.1;
expect('0.00 m', '--');
radio.gps.vacc_m = 0.417;
expect('0.00 m', '0.42 m');
''')

    def test_manual_throttle_height_renders_without_an_altitude_target(self):
        self.run_node(r'''
import assert from 'node:assert/strict';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
const util = await import(pathToFileURL(path.resolve('ground_station/web/util.js')));
const {HeightView} = await import(pathToFileURL(path.resolve('ground_station/web/views.js')));
globalThis.window = {devicePixelRatio: 1};
globalThis.document = {body: {}};
globalThis.getComputedStyle = () => ({fontFamily: 'sans-serif'});
Object.assign(util.colors, {s1: '#00ff00', muted: '#777777', axis: '#aaaaaa',
                           grid: '#333333', fg: '#ffffff', accent: '#ff0000'});
let texts = [], targetLines = [];
const context = new Proxy({
  fillText(text) {texts.push(text);},
  setLineDash(pattern) {targetLines.push(pattern);},
}, {get: (object, key) => key in object ? object[key] : (() => {})});
const view = new HeightView({clientWidth: 180, clientHeight: 200, getContext: () => context});
for (const height of [0, 0.75, -0.38]) {
  texts = []; targetLines = [];
  view.draw(height, null, true);
  assert.ok(texts.includes(height.toFixed(2)));
  assert.ok(texts.includes('m'));
  assert.deepEqual(targetLines, []);
}
texts = [];
view.draw(0.75, 1, true);
assert.ok(texts.includes('m   target 1.00'));
assert.deepEqual(targetLines, [[6, 4], []]);
texts = [];
view.draw(0.75, null, false);
assert.ok(texts.includes('NO ESTIMATE'));
assert.ok(!texts.includes('0.75'));
''')


if __name__ == '__main__':
    unittest.main()
