// Decodes telemetry produced by the firmware simulation with the APP's decoder.
const fs = require('fs');
const path = require('path');
const assert = require('assert');
const { loadProto } = require('./proto_load');
const P = loadProto();

const rows = Object.fromEntries(fs.readFileSync(path.join(__dirname, 'gen', 'telemetry.txt'), 'utf8')
  .trim().split('\n').map(l => l.split(' ')));
const dec = name => {
  const hex = rows[name];
  const b = Uint8Array.from(hex.match(/../g).map(h => parseInt(h, 16)));
  return P.decodeTelemetry(new DataView(b.buffer));
};
let n = 0;
const ok = (c, msg) => { assert.ok(c, msg); n++; };

let t = dec('connected_disarmed');
ok(t && !t.armed && t.reason === 6, 'disarmed after connect, reason boot');
ok(P.REASONS[t.reason] === 'car just started', 'reason text');

t = dec('armed_full_fwd');
ok(t.armed && !t.failsafe && t.left === 60 && t.right === 60, 'armed, wheels 60/60');
ok(t.rssi === null && t.rxRate >= 48 && t.maxSpeed === 60 && t.trim === 0, 'rssi / rate / speed / trim');
ok(t.pct === 77 && Math.abs(t.mv - 8061) <= 10 && !t.noBattery, `battery ${t.mv} mV ${t.pct}%`);
ok(t.sensors.every(s => s === null), 'unused sensors decode as null');

t = dec('fwd_right');
ok(t.left === 60 && t.right === -9 && t.trim === 10 && t.cfgRev >= 1, `fwd-right wheels ${t.left}/${t.right}`);

t = dec('failsafe');
ok(t.armed && t.failsafe && t.braking && t.left === P.WHEEL_BRAKE, 'failsafe + braking');

t = dec('no_data_disarmed');
ok(!t.armed && t.reason === 3, 'disarmed: no data');

t = dec('arm_refused');
ok(!t.armed && t.armRefused, 'arm refused bit');

t = dec('tank');
ok(t.tank && t.left === 60 && t.right === -30, `tank ${t.left}/${t.right}`);

t = dec('battery_missing');
ok(t.noBattery && t.pct === null, 'battery not wired');

// protocol round trips (app side)
const cfg = { maxSpeed: 75, trim: -7, turn: 55, minDuty: 120, rampMs: 400, invertL: true, invertR: false, failsafeMs: 450 };
ok(JSON.stringify(P.decodeConfig(new DataView(P.encodeConfig(cfg)))) === JSON.stringify(cfg), 'config round trip');
ok(JSON.stringify(P.clampConfig({ maxSpeed: 500, trim: -99, turn: 1, minDuty: 999, rampMs: 5000, failsafeMs: 1 })) ===
   JSON.stringify({ maxSpeed: 100, trim: -30, turn: 20, minDuty: 200, rampMs: 1000, invertL: false, invertR: false, failsafeMs: 100 }), 'app clamps like the car');
const tt = { armed: true, failsafe: false, centre: true, braking: false, armRefused: false, tank: false, seq: 200, reason: 0,
  mv: 7400, pct: 31, left: -100, right: 100, rssi: -71, rxRate: 50, maxSpeed: 40, trim: 3, sensors: [123, null, -5], cfgRev: 9 };
const back = P.decodeTelemetry(P.encodeTelemetry(tt));
ok(back.mv === 7400 && back.left === -100 && back.sensors[0] === 123 && back.sensors[1] === null && back.sensors[2] === -5 && back.centre, 'telemetry round trip');
ok(P.liionPercent(4.2) === 100 && P.liionPercent(3.3) === 0 && P.liionPercent(4.0303) === 77, 'li-ion table matches firmware');
const [l, r] = P.mix(500, 1000, false, { turn: 70, trim: 10, maxSpeed: 60 });
ok(Math.abs(l - 0.6) < 1e-9 && Math.abs(r + 0.09) < 1e-9, 'demo-car mixing matches firmware');

console.log(`app decoder vs firmware telemetry: ${n} checks passed`);
