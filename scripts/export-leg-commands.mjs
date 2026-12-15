// Export the commanded actuator lengths for a whole dig, from the simulator's true geometry
// (no sensor error). Usage: node scripts/export-leg-commands.mjs [happy|pdb27] [outDir]
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import * as P from '../src/params.js';
import { simulate } from '../src/machine.js';

const pathKey = process.argv[2] || 'happy';
const outDir = process.argv[3] || 'docs/leg-commands';
if (!P.PATH_PRESETS[pathKey]) throw new Error(`unknown path "${pathKey}"`);

const r = simulate({
  path: P.PATH_PRESETS[pathKey], hexapod: P.HEXAPOD_PRESETS.current, actuator: P.ACTUATOR,
  machine: P.MACHINE, loads: P.LOADS, gait: P.GAIT, ballJoint: P.BALL_JOINT, sensors: P.SENSORS,
});
const { min } = r.summary.legLimits;
const cpi = P.ACTUATOR.hallCountsPerInch;
const legs = [1, 2, 3, 4, 5, 6];
const f3 = (x) => x.toFixed(3);

// Every waypoint: ball-centre length, extension past fully retracted, and Hall counts.
const head = ['step', 'cycle', 'phase', 't_s', 'cutterhead_ft', 'rear_grip', 'front_grip',
  ...legs.map((i) => `L${i}_in`), ...legs.map((i) => `ext${i}_in`), ...legs.map((i) => `counts${i}`)];
const rows = r.samples.map((s, n) => [
  n, s.cycle, s.phase, s.t.toFixed(1), (s.head / 12).toFixed(2), s.grips.rear ? 1 : 0, s.grips.front ? 1 : 0,
  ...s.legs.map(f3), ...s.legs.map((l) => f3(l - min)), ...s.legs.map((l) => Math.round((l - min) * cpi)),
]);

// One row per cycle: lengths at the end of the extend and at the end of the retract.
const ends = [];
for (let i = 1; i < r.samples.length; i++) {
  const a = r.samples[i], b = r.samples[i + 1];
  if (a.phase === 'swap' && r.samples[i - 1].phase === 'extend') ends.push({ c: a.cycle, kind: 'extend_end', s: r.samples[i - 1] });
  if (a.phase === 'swap' && r.samples[i - 1].phase === 'retract') ends.push({ c: a.cycle, kind: 'retract_end', s: r.samples[i - 1] });
  void b;
}
const cHead = ['cycle', 'setpoint', 'cutterhead_ft', ...legs.map((i) => `ext${i}_in`), 'spread_in'];
const cRows = ends.map(({ c, kind, s }) => {
  const e = s.legs.map((l) => l - min);
  return [c, kind, (s.head / 12).toFixed(2), ...e.map(f3), f3(Math.max(...e) - Math.min(...e))];
});

mkdirSync(outDir, { recursive: true });
const csv = (h, rs) => [h.join(','), ...rs.map((x) => x.join(','))].join('\n') + '\n';
writeFileSync(join(outDir, `${pathKey}-waypoints.csv`), csv(head, rows));
writeFileSync(join(outDir, `${pathKey}-cycle-endpoints.csv`), csv(cHead, cRows));
console.log(`${pathKey}: ${r.summary.cycles} cycles, ${rows.length} waypoints, ${cRows.length} endpoints -> ${outDir}`);
