// Builds demo/analog_alarms.ladder.json: reads the 4-20 mA oil pressure and water temperature (espLadder "ain" library,
// 150 ohm shunt, 0.6 to 3.0 V, ADC1 pins 36 and 39) and closes the throttle when the engine runs with low oil or high water temp.
//   node scripts/make_demo_analog.mjs /path/to/espLadder [hexfile]
import fs from 'node:fs'; import path from 'node:path'; import { pathToFileURL } from 'node:url';
const root = process.argv[2] || '../espLadder';
const imp = (p) => import(pathToFileURL(path.join(root, p)).href);
const { newProject } = await imp('editor/js/model.js');
const { compileProject } = await imp('editor/js/compiler.js');
const { AIN_MANIFEST } = await imp('editor/js/libs.js');
const boards = JSON.parse(fs.readFileSync(path.join(root, 'editor/boards.json'), 'utf8')).boards;
const board = boards.find((b) => b.id === 'esp32_devkit_v1');
const p = newProject(board);
p.name = 'Engine Twin analog alarms'; p.scanMs = 20;
p.manifests = { ain: AIN_MANIFEST };
p.libs = [{ name: 'OILA', id: 'ain', settings: { pin: 36, samples: 8, atten: 3 } }, { name: 'WATA', id: 'ain', settings: { pin: 39, samples: 8, atten: 3 } }];
const T = (name, type, kind, extra = {}) => ({ name, type, kind, desc: '', pin: null, pull: 'none', invert: false, ...extra });
p.tags = [
  T('EngRunning', 'BOOL', 'input', { pin: 32, desc: 'Engine running (virtual pin 32, comes over Modbus on the real engine)' }),
  T('ThrClose', 'BOOL', 'output', { pin: 26, desc: 'Closes the throttle' }),
  T('OilPsi', 'REAL', 'memory'), T('WaterF', 'REAL', 'memory'), T('Zero', 'BOOL', 'memory'), T('Trip', 'INT', 'memory'),
  T('OilMin', 'REAL', 'memory', { init: 10 }), T('WaterMax', 'REAL', 'memory', { init: 210 }),
];
const R = (comment, ...elements) => ({ comment, elements });
p.programs = [{ name: 'Main', mode: 'scan', intervalMs: 100, rungs: [
  R('Oil 4-20 mA to psi (150 ohm shunt: 4 mA = 793 counts, 20 mA = 3963 counts, 0 to 100 psi)', { t: 'XIO', tag: 'Zero' }, { t: 'LIB', lib: 'OILA', fn: 'scale', args: ['793', '3963', '0', '100'], ret: 'OilPsi' }),
  R('Water 4-20 mA to deg F (0 to 250 F)', { t: 'XIO', tag: 'Zero' }, { t: 'LIB', lib: 'WATA', fn: 'scale', args: ['793', '3963', '0', '250'], ret: 'WaterF' }),
  R('Clear the trip request', { t: 'XIO', tag: 'Zero' }, { t: 'CLR', dest: 'Trip' }),
  R('Low oil while running', { t: 'XIC', tag: 'EngRunning' }, { t: 'LES', a: 'OilPsi', b: 'OilMin' }, { t: 'MOV', a: '1', dest: 'Trip' }),
  R('High water temperature', { t: 'GRT', a: 'WaterF', b: 'WaterMax' }, { t: 'MOV', a: '1', dest: 'Trip' }),
  R('Close the throttle', { t: 'GRT', a: 'Trip', b: '0' }, { t: 'OTE', tag: 'ThrClose' }),
] }];
const r = compileProject(p, board);
if (!r.ok) { console.error(JSON.stringify(r.errors)); process.exit(1); }
fs.writeFileSync(new URL('../demo/analog_alarms.ladder.json', import.meta.url), JSON.stringify(p, null, 2));
if (process.argv[3]) fs.writeFileSync(process.argv[3], Buffer.from(r.bytes).toString('hex'));
console.log('ok');
