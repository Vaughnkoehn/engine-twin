// Builds demo/rpm_hold.ladder.json with the espLadder editor code. Usage:
//   node scripts/make_demo.mjs /path/to/espLadder
import fs from 'node:fs'; import path from 'node:path'; import { pathToFileURL } from 'node:url';
const root = process.argv[2] || '../espLadder';
const imp = (p) => import(pathToFileURL(path.join(root, p)).href);
const { newProject } = await imp('editor/js/model.js');
const { compileProject } = await imp('editor/js/compiler.js');
const boards = JSON.parse(fs.readFileSync(path.join(root, 'editor/boards.json'), 'utf8')).boards;
const board = boards.find((b) => b.id === 'esp32_devkit_v1');
const man = JSON.parse(fs.readFileSync(new URL('../lib/modbus.manifest.json', import.meta.url)));
const p = newProject(board);
p.name = 'Engine Twin RPM hold'; p.scanMs = 20;
p.manifests = { modbus: man };
p.libs = [{ name: 'MB', id: 'modbus', settings: {} }];
const T = (name, type, kind, extra = {}) => ({ name, type, kind, desc: '', pin: null, pull: 'none', invert: false, ...extra });
p.tags = [
  T('EngRunning', 'BOOL', 'input', { pin: 32, desc: 'Engine running (twin pin 32)' }),
  T('HiTemp', 'BOOL', 'input', { pin: 33 }), T('LowOil', 'BOOL', 'input', { pin: 34 }),
  T('ThrOpen', 'BOOL', 'output', { pin: 25, desc: 'Throttle actuator open' }),
  T('ThrClose', 'BOOL', 'output', { pin: 26, desc: 'Throttle actuator close' }),
  T('Rpm', 'INT', 'memory'), T('SetLo', 'INT', 'memory', { init: 1150 }), T('SetHi', 'INT', 'memory', { init: 1250 }),
  T('Zero', 'BOOL', 'memory'), T('Shutdown', 'BOOL', 'memory'), T('CloseCmd', 'INT', 'memory'),
];
const R = (comment, ...elements) => ({ comment, elements });
p.programs = [{ name: 'Main', mode: 'scan', intervalMs: 100, rungs: [
  R('Read CD200 RPM (register 40009)', { t: 'XIO', tag: 'Zero' }, { t: 'LIB', lib: 'MB', fn: 'read', args: ['40009'], ret: 'Rpm' }),
  R('Alarms latch a shutdown (nothing opens the throttle while set)', { t: 'XIC', tag: 'HiTemp' }, { t: 'OTL', tag: 'Shutdown' }),
  R('', { t: 'XIC', tag: 'LowOil' }, { t: 'OTL', tag: 'Shutdown' }),
  R('Below the band: open the throttle', { t: 'XIC', tag: 'EngRunning' }, { t: 'XIO', tag: 'Shutdown' }, { t: 'LES', a: 'Rpm', b: 'SetLo' }, { t: 'OTE', tag: 'ThrOpen' }),
  R('Collect close requests (one coil per output, so no double coil)', { t: 'XIO', tag: 'Zero' }, { t: 'CLR', dest: 'CloseCmd' }),
  R('Above the band', { t: 'GRT', a: 'Rpm', b: 'SetHi' }, { t: 'MOV', a: '1', dest: 'CloseCmd' }),
  R('Shutdown', { t: 'XIC', tag: 'Shutdown' }, { t: 'MOV', a: '1', dest: 'CloseCmd' }),
  R('Close the throttle', { t: 'GRT', a: 'CloseCmd', b: '0' }, { t: 'OTE', tag: 'ThrClose' }),
] }];
const r = compileProject(p, board);
if (!r.ok) { console.error(JSON.stringify(r.errors)); process.exit(1); }
fs.writeFileSync(new URL('../demo/rpm_hold.ladder.json', import.meta.url), JSON.stringify(p, null, 2));
if (process.argv[3]) fs.writeFileSync(process.argv[3], Buffer.from(r.bytes).toString('hex'));
console.log('ok', Object.keys(r).join(','));
