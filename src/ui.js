import * as P from './params.js';
import { simulate } from './machine.js';
import { estimate } from './sensors.js';
import { createPlot, fmt } from './plots.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const LEG_COLORS = [1, 2, 3, 4, 5, 6].map((k) => `--series-${k}`);

const cfg = {
  path: { ...P.PATH },
  hexapod: structuredClone(P.HEXAPOD_PRESETS.current),
  actuator: { ...P.ACTUATOR },
  machine: { ...P.MACHINE },
  loads: { ...P.LOADS },
  gait: { ...P.GAIT },
  ballJoint: { ...P.BALL_JOINT },
  sensors: structuredClone(P.SENSORS),
};
let presetKey = 'current', pathKey = 'pdb27';
let sim = null, est = null, t = 0, playing = false;

// ---------- parameters form ----------
// [label, get, set, step, isEstimate, description]
const FIELDS = [
  ['Dig path', [
    ['Curve radius (ft)', () => cfg.path.radius / 12, (x) => { cfg.path.radius = x * 12; }, 5, false,
      'Radius of both vertical curves. Larger is gentler: less articulation, more bore clearance and longer strokes, but it needs more depth to complete a given turn.'],
    ['Entry angle (°)', () => cfg.path.entryDeg, (x) => { cfg.path.entryDeg = x; }, 0.5, false,
      'Downward launch angle. Curving from this angle to level is a vertical turn, so 5° or more satisfies the competition turn rule on its own.'],
    ['Exit angle (°)', () => cfg.path.exitDeg, (x) => { cfg.path.exitDeg = x; }, 0.5, false,
      'Upward angle at breakthrough. Steeper exits are less sensitive to depth error: each inch of depth error moves the surfacing point by 1/tan(angle) inches.'],
    ['Centerline depth (in)', () => cfg.path.depth, (x) => { cfg.path.depth = x; }, 1, false,
      'Depth of the tunnel centerline along the flat bottom. Crown depth = this minus the 12.4 in bore radius; the rules require the crown deeper than 0.5 m (19.7 in).'],
    ['Span (m)', () => Math.round(cfg.path.span / 39.3701 * 100) / 100, (x) => { cfg.path.span = x * 39.3701; }, 0.5, false,
      'Horizontal distance between where the centerline enters and leaves the ground. Sets the chainage (tunnel length).'],
  ]],
  ['Machine', [
    ['Front section (ft)', () => cfg.machine.frontLength / 12, (x) => { cfg.machine.frontLength = x * 12; }, 0.1, true,
      'Rigid length from the cutterhead face back to the front hexapod plate. Longer sections bow more in a curve and need more articulation.'],
    ['Rear section (ft)', () => cfg.machine.rearLength / 12, (x) => { cfg.machine.rearLength = x * 12; }, 0.1, true,
      'Rigid length from the rear hexapod plate to the tail. The longest section sets the tightest curve the machine fits through the 0.78 in overcut.'],
    ['Articulation limit (°)', () => cfg.machine.articulationLimitDeg, (x) => { cfg.machine.articulationLimitDeg = x; }, 0.1, false,
      'Maximum allowed angle between the front and rear sections. Used for the Articulation check and the limit line on the articulation plot. It does not constrain the motion.'],
    ['Rear joint radius (in)', () => cfg.hexapod.rear.radius, (x) => { cfg.hexapod.rear.radius = x; }, 0.01, true,
      'Radius of the circle through the ball-joint centers on the rear (base) plate. Larger radius = more torque capacity and smaller leg differences per degree of steering.'],
    ['Front joint radius (in)', () => cfg.hexapod.front.radius, (x) => { cfg.hexapod.front.radius = x; }, 0.01, true,
      'Radius of the circle through the ball-joint centers on the front (platform) plate.'],
  ]],
  ['Loads', [
    ['Thrust (lb)', () => cfg.loads.thrust, (x) => { cfg.loads.thrust = x; }, 10, false,
      'Axial force the legs must push the front section forward with while cutting (cutterhead soil pressure + shell friction). Applied for the whole extend stroke.'],
    ['Cutterhead torque (ft·lb)', () => cfg.loads.cutterTorque, (x) => { cfg.loads.cutterTorque = x; }, 10, false,
      'Cutterhead reaction torque the hexapod must hold while cutting. Usually the largest contributor to leg force because the legs lean only ~7–10° off axis.'],
    ['Rear drag on retract (lb)', () => cfg.loads.rearDrag, (x) => { cfg.loads.rearDrag = x; }, 10, false,
      'Friction the legs pull against when dragging the rear section forward with the front gripper locked. Puts the legs in tension.'],
  ]],
  ['Gait', [
    ['Cutting advance (in/s)', () => cfg.gait.cutAdvanceRate, (x) => { cfg.gait.cutAdvanceRate = x; }, 0.01, true,
      'How fast the front section advances while cutting. Capped by the actuator speed under load (0.20–0.28 in/s). Sets the cutting time per stroke.'],
    ['Gripper hand-off (s)', () => cfg.gait.gripperSwapTime, (x) => { cfg.gait.gripperSwapTime = x; }, 1, false,
      'Time for each grip change (one gripper engages, the other releases). Two hand-offs per stroke. Actuators are idle during hand-offs, which counts toward the duty-cycle rest.'],
    ['Machine roll (°)', () => cfg.gait.rollDeg, (x) => { cfg.gait.rollDeg = x; }, 1, false,
      'Rotation of the whole machine about its axis (e.g. from cutterhead torque). The same steering then needs a different leg-length pattern.'],
  ]],
  ['Sensors & navigation', [
    ['Surface locator fix (1 = on)', () => (cfg.sensors.sonde.enabled ? 1 : 0), (x) => { cfg.sensors.sonde.enabled = x >= 1; }, 1, false,
      'Periodic position fix from a walk-over locator tracking a sonde in the machine. Resets the dead-reckoned position and heading; without it lateral error grows with gyro drift.'],
    ['Fix spacing (ft)', () => cfg.sensors.sonde.everyFt, (x) => { cfg.sensors.sonde.everyFt = x; }, 1, false,
      'Distance along the route between surface locator fixes.'],
    ['Gyro bias (°/hr, each IMU)', () => cfg.sensors.imu.gyroBiasDegPerHr, (x) => { cfg.sensors.imu.gyroBiasDegPerHr = x; }, 0.5, false,
      'Fixed turn-on yaw bias of each VN-100 (random sign per unit). The four IMUs are averaged; magnetometer heading is assumed unusable underground.'],
    ['Gyro bias wander (°/hr)', () => cfg.sensors.imu.biasWanderDegPerHr, (x) => { cfg.sensors.imu.biasWanderDegPerHr = x; }, 0.5, false,
      'How much each IMU\'s gyro bias drifts during the dig (random, correlated over about 10 min). A zero-rate update can only remove the bias as it was at the last hand-off, so this sets the error left with ZUPT on.'],
    ['Gyro angle random walk (°/√hr)', () => cfg.sensors.imu.arwDegPerRtHr, (x) => { cfg.sensors.imu.arwDegPerRtHr = x; }, 0.01, false,
      'Gyro white noise (VN-100 datasheet: about 0.21 °/√hr). Limits how well a short still period can measure the bias.'],
    ['ZUPT at hand-offs (1 = on)', () => (cfg.sensors.zupt.enabled ? 1 : 0), (x) => { cfg.sensors.zupt.enabled = x >= 1; }, 1, false,
      'Zero-rate update: while the machine is still during each gripper hand-off, average the gyros and take the result as the new bias. Removes the turn-on bias; what remains comes from bias wander, noise and disturbance.'],
    ['ZUPT settle time (s)', () => cfg.sensors.zupt.settleS, (x) => { cfg.sensors.zupt.settleS = x; }, 1, false,
      'Start of each hand-off ignored by the zero-rate update while the machine stops moving. The rest of the hand-off is the averaging window.'],
    ['ZUPT disturbance (°/hr)', () => cfg.sensors.zupt.disturbanceDegPerHr, (x) => { cfg.sensors.zupt.disturbanceDegPerHr = x; }, 0.5, false,
      'Rotation-rate error during the still period that the update mistakes for bias: pump or cutterhead vibration, the machine creeping or settling. 0 means truly still.'],
    ['Inclinometer bias max (°)', () => cfg.sensors.inclinometer.biasMax, (x) => { cfg.sensors.inclinometer.biasMax = x; }, 0.01, false,
      'Worst-case fixed error of the pitch and roll inclinometers on the front section (TMS88B: ±0.15° typ, ±0.25° max). Pitch error turns directly into depth error.'],
    ['String-pot linearity (mm)', () => cfg.sensors.stringPot.linearity * 25.4, (x) => { cfg.sensors.stringPot.linearity = x / 25.4; }, 0.1, false,
      'Absolute length error of each wire-draw sensor (BCG08: ±2 mm). The string pots correct slow drift in the Hall counts, so this limits how well articulation can be measured.'],
    ['Joint free play (in)', () => cfg.ballJoint.freePlay, (x) => { cfg.ballJoint.freePlay = x; }, 0.005, true,
      'Lost motion per leg in the ball joints and clevis pins, taken up whenever a leg switches between pushing and pulling. The Hall encoders cannot see it.'],
    ['Hall counts / in', () => cfg.actuator.hallCountsPerInch, (x) => { cfg.actuator.hallCountsPerInch = x; }, 1, true,
      'Encoder resolution of each actuator. Datasheet: 248.92 pulses/in for the PA-HD3A 2,698 lb model. The firmware assumes 1,800–1,850 per 8 in stroke (~225–231/in); measure counts over a full stroke.'],
    ['Random seed', () => cfg.sensors.seed, (x) => { cfg.sensors.seed = x; }, 1, false,
      'Seed for the simulated sensor errors. Change it to see a different but equally likely set of biases and noise.'],
  ]],
];

// Info icon with a tooltip: hover or focus with a mouse, tap to toggle on touch (a tap elsewhere or a
// scroll closes it). Also announced to screen readers via aria-label.
let openInfo = null;
function hideInfo() {
  if (!openInfo) return;
  const tip = $('tooltip');
  if (tip.dataset.owner === 'info') tip.hidden = true;
  openInfo = null;
}
document.addEventListener('pointerdown', (e) => { if (openInfo && !e.target.closest?.('.info')) hideInfo(); });
window.addEventListener('scroll', hideInfo, { passive: true, capture: true });

function infoIcon(text) {
  const i = document.createElement('span');
  i.className = 'info'; i.tabIndex = 0; i.textContent = 'i';
  i.setAttribute('role', 'img'); i.setAttribute('aria-label', text);
  const tip = $('tooltip');
  const show = () => {
    tip.textContent = text; tip.dataset.owner = 'info'; tip.hidden = false; openInfo = i;
    const r = i.getBoundingClientRect();
    const left = Math.max(8, Math.min(r.left, window.innerWidth - tip.offsetWidth - 8));
    const below = r.bottom + 6 + tip.offsetHeight < window.innerHeight;
    tip.style.left = `${left}px`;
    tip.style.top = `${below ? r.bottom + 6 : r.top - tip.offsetHeight - 6}px`;
  };
  const hide = () => { if (openInfo === i) hideInfo(); };
  let touched = false;
  i.addEventListener('pointerdown', (e) => { touched = e.pointerType !== 'mouse'; });
  i.addEventListener('pointerenter', (e) => { if (e.pointerType === 'mouse') show(); });
  i.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse') hide(); });
  i.addEventListener('focus', () => { if (!touched) show(); });
  i.addEventListener('blur', hide);
  i.addEventListener('click', (e) => {
    // Inside a <label>, a tap would otherwise focus or toggle the control next to it.
    e.preventDefault(); e.stopPropagation();
    if (touched) { if (openInfo === i) hide(); else show(); }
    touched = false;
  });
  i.addEventListener('keydown', (e) => { if (e.key === 'Escape') hide(); });
  return i;
}

function buildForm() {
  const form = $('params');
  form.innerHTML = '';
  for (const [group, fields] of FIELDS) {
    const fs = document.createElement('fieldset');
    fs.innerHTML = `<legend>${group}</legend>`;
    for (const [label, get, set, step, isEst, info] of fields) {
      const row = document.createElement('div');
      row.className = 'param';
      const l = document.createElement('label');
      l.innerHTML = `<span class="${isEst ? 'est' : ''}">${label}</span>`;
      const input = document.createElement('input');
      input.type = 'number'; input.step = step; input.value = +get().toFixed(4);
      input.addEventListener('change', () => { if (Number.isFinite(+input.value)) { set(+input.value); rerun(); } });
      l.appendChild(input);
      row.append(l, infoIcon(info));
      fs.appendChild(row);
    }
    form.appendChild(fs);
  }
}

function buildPathPresets() {
  const sel = $('pathPreset');
  for (const [k, p] of Object.entries(P.PATH_PRESETS)) sel.add(new Option(p.label, k));
  sel.value = pathKey;
  sel.addEventListener('change', () => {
    pathKey = sel.value;
    cfg.path = { ...P.PATH_PRESETS[pathKey] };
    buildForm();
    rerun();
  });
}

function buildPresets() {
  const sel = $('preset');
  for (const [k, p] of Object.entries(P.HEXAPOD_PRESETS)) sel.add(new Option(p.label, k));
  sel.value = presetKey;
  sel.addEventListener('change', () => {
    presetKey = sel.value;
    cfg.hexapod = structuredClone(P.HEXAPOD_PRESETS[presetKey]);
    buildForm();
    rerun();
  });
}

// ---------- plots ----------
const plotsHost = $('plots');
const seekTime = (hours) => setTime(hours * 3600);
const plots = {
  profile: createPlot(plotsHost, { title: 'Dig profile', sub: 'Planned centerline vs. on-board dead-reckoned estimate', onSeek: seekByX }),
  nav: createPlot(plotsHost, { title: 'Navigation error', sub: 'Estimate minus truth at the front plate', onSeek: seekTime }),
  art: createPlot(plotsHost, { title: 'Articulation (front vs. rear)', sub: 'True angle and what the leg sensors + forward kinematics report', onSeek: seekTime }),
  legs: createPlot(plotsHost, { title: 'Leg lengths', sub: 'Ball center to ball center · 10 min window around the cursor', onSeek: seekTime }),
  forces: createPlot(plotsHost, { title: 'Leg forces', sub: 'Thrust + cutterhead torque while cutting, rear drag while retracting (+ = push) · 10 min window', onSeek: seekTime }),
  clear: createPlot(plotsHost, { title: 'Bore clearance margin', sub: 'Overcut clearance minus each section\'s bow in the curve', onSeek: seekTime }),
  stroke: createPlot(plotsHost, { title: 'Advance per stroke', sub: 'Steering differentials shorten the usable 8 in stroke in the curves', onSeek: seekTime }),
  duty: createPlot(plotsHost, { title: 'Actuator duty cycle', sub: 'On-time over a rolling 20 min window', onSeek: seekTime }),
};

function seekByX(xFt) {
  const i = sim.samples.findIndex((s) => s.front.origin[0] / 12 >= xFt);
  setTime(sim.samples[Math.max(0, i)].t);
}

function fillPlots() {
  const S = sim.samples, E = est.per;
  const hrs = S.map((s) => s.t / 3600);
  const planned = [];
  for (let s = 0; s <= sim.path.length; s += 6) planned.push(sim.path.poseAt(s));
  plots.profile.setData({
    xLabel: 'horizontal (ft)', yLabel: 'elevation (in)', unit: ' in',
    series: [
      { name: 'Planned', color: '--text-muted', x: planned.map((p) => p.x / 12), y: planned.map((p) => p.z) },
      { name: 'Estimated', color: '--series-2', x: E.map((e) => e.nav[0] / 12), y: E.map((e) => e.nav[2]) },
    ],
    cursorPoints: () => {
      const i = indexAt(t);
      return [
        { x: S[i].front.origin[0] / 12, y: S[i].front.origin[2], color: '--series-1' },
        { x: E[i].nav[0] / 12, y: E[i].nav[2], color: '--series-2' },
      ];
    },
  });
  plots.nav.setData({
    x: hrs, xLabel: 'time (h)', yLabel: 'in', unit: ' in',
    series: [
      { name: 'Depth error', color: '--series-1', y: E.map((e) => e.navErr.depth) },
      { name: 'Lateral error', color: '--series-2', y: E.map((e) => e.navErr.lateral) },
    ],
    refs: [{ y: 0, label: 'zero' }],
  });
  plots.art.setData({
    x: hrs, xLabel: 'time (h)', yLabel: 'deg', unit: '°',
    series: [
      { name: 'True', color: '--series-1', y: S.map((s) => s.articulation) },
      { name: 'Measured (FK)', color: '--series-2', y: E.map((e) => e.articulation) },
    ],
    refs: [{ y: cfg.machine.articulationLimitDeg, label: `${cfg.machine.articulationLimitDeg}° limit` }],
    yMin: 0,
  });
  const lim = sim.summary.legLimits;
  plots.legs.setData({
    x: hrs, xLabel: 'time (h)', yLabel: 'in', unit: ' in',
    window: 1 / 6,
    series: S[0].legs.map((_, k) => ({ name: `Leg ${k + 1}`, color: LEG_COLORS[k], y: S.map((s) => s.legs[k]) })),
    refs: [{ y: lim.min, label: `stroke ends ${fmt(lim.min)}–${fmt(lim.max)} in` }, { y: lim.max, label: '' }],
  });
  const rated = cfg.actuator.ratedDynamic / 1000;
  plots.forces.setData({
    x: hrs, xLabel: 'time (h)', yLabel: 'kip', unit: ' kip',
    window: 1 / 6,
    series: S[0].forces.map((_, k) => ({ name: `Leg ${k + 1}`, color: LEG_COLORS[k], y: S.map((s) => s.forces[k] / 1000) })),
    refs: [{ y: rated, label: `±${rated.toFixed(2)} kip rating` }, { y: -rated, label: '' }],
  });
  plots.clear.setData({
    x: hrs, xLabel: 'time (h)', yLabel: 'in', unit: ' in',
    series: [
      { name: 'Rear section', color: '--series-1', y: S.map((s) => s.clearRear.margin) },
      { name: 'Front section', color: '--series-2', y: S.map((s) => s.clearFront.margin) },
    ],
    refs: [{ y: 0, label: 'touching the bore wall' }],
  });
  const full = sim.summary.strokes.slice(0, -1);   // the last stroke is cut short by the exit
  plots.stroke.setData({
    x: full.map((st) => S.find((s) => s.cycle === st.cycle).t / 3600), xLabel: 'time (h)', yLabel: 'in', unit: ' in',
    series: [{ name: 'Advance', color: '--series-1', y: full.map((st) => st.advance) }],
    yMin: 0,
    refs: [{ y: cfg.actuator.stroke, label: `${cfg.actuator.stroke} in actuator stroke` }],
  });
  plots.duty.setData({
    x: hrs, xLabel: 'time (h)', yLabel: '%', unit: ' %',
    series: [{ name: 'Duty', color: '--series-1', y: S.map((s) => s.duty * 100) }],
    refs: [{ y: cfg.actuator.dutyOnFraction * 100, label: `${cfg.actuator.dutyOnFraction * 100}% datasheet limit` }],
    yMin: 0,
  });
}

// ---------- checks ----------
const LIMIT_WORDS = { good: 'OK', warning: 'Marginal', critical: 'Exceeds' };
const RULE_WORDS = { good: 'Pass', warning: 'Close', critical: 'Fail' };
function badge(status, name, detail, words = LIMIT_WORDS) {
  const icon = { good: '✓', warning: '!', critical: '✕' }[status];
  const label = words[status];
  return `<li class="${status}"><span class="icon" aria-label="${label}">${icon}</span><span class="name">${name} — ${label}</span><span class="detail">${detail}</span></li>`;
}
const grade = (ratio, warnAt = 0.85) => (ratio > 1 ? 'critical' : ratio > warnAt ? 'warning' : 'good');

function fillRules() {
  const s = sim.summary, R = P.RULES, last = est.per[est.per.length - 1].navErr;
  const m = (inches) => `${(inches / 39.3701).toFixed(2)} m`;
  const miss = Math.hypot(last.lateral, last.depth, last.along);
  const turnNeeded = s.chainage > R.turnAfterChainage;
  $('rules').innerHTML = [
    badge(s.crownDepth > R.minCrownDepth ? (s.crownDepth > R.minCrownDepth + 4 ? 'good' : 'warning') : 'critical',
      'Crown depth > 0.5 m', `Deepest crown ${m(s.crownDepth)} (${fmt(s.crownDepth)} in); ${fmt(s.crownDepth - R.minCrownDepth)} in of margin`, RULE_WORDS),
    badge(!turnNeeded || s.maxTurn >= R.minTurnDeg ? (s.maxTurn >= R.minTurnDeg + 2 || !turnNeeded ? 'good' : 'warning') : 'critical',
      'Turn ≥ 5°', `Largest turn ${fmt(s.maxTurn)}° over ${m(s.chainage)} of chainage`, RULE_WORDS),
    badge(grade(miss / R.breakthroughTol, 0.6), 'Breakthrough within 0.5 m',
      `Estimated position off by ${m(miss)} at exit (${fmt(Math.abs(last.lateral))} in lateral, ${fmt(Math.abs(last.depth))} in depth, ${fmt(Math.abs(last.along))} in along)${cfg.sensors.sonde.enabled ? '' : '. Turn on surface locator fixes in Parameters.'}`, RULE_WORDS),
  ].join('');
}

function fillBadges() {
  const s = sim.summary, E = est.per;
  const lim = cfg.machine.articulationLimitDeg;
  const rated = cfg.actuator.ratedDynamic;
  const strokes = s.strokes.slice(0, -1).map((x) => x.advance);
  const minStroke = Math.min(...strokes);
  const fkMax = Math.max(...E.map((e) => e.fkAngleErr));
  const navLat = Math.max(...E.map((e) => Math.abs(e.navErr.lateral)));
  const navDep = Math.max(...E.map((e) => Math.abs(e.navErr.depth)));
  const hm = (sec) => `${Math.floor(sec / 3600)}:${String(Math.round(sec / 60) % 60).padStart(2, '0')}`;
  const clr = (m) => (m < 0 ? 'critical' : m < 0.1 ? 'warning' : 'good');
  $('badges').innerHTML = [
    badge(clr(s.minClearRear), 'Rear section fits the curve', `Worst margin ${fmt(s.minClearRear)} in of ${fmt(cfg.machine.cutDiameter - cfg.machine.od)} in overcut (${fmt(cfg.machine.rearLength / 12)} ft rigid at R${fmt(cfg.path.radius / 12)} ft)`),
    badge(clr(s.minClearFront), 'Front section fits the curve', `Worst margin ${fmt(s.minClearFront)} in`),
    badge(grade(s.peakArticulation / lim, 0.9), 'Articulation', `Peak ${fmt(s.peakArticulation)}° vs ${lim}° limit`),
    badge(grade(s.peakLegForce / rated), 'Leg force', `Peak ${fmt(s.peakLegForce / 1000)} kip vs ${fmt(rated / 1000)} kip dynamic rating`),
    badge(minStroke < 0.9 * cfg.actuator.stroke ? 'warning' : 'good', 'Stroke per cycle', `${fmt(minStroke)}–${fmt(s.maxStroke)} in advance (steering uses the rest)`),
    badge(grade(s.maxJoint / s.coneLimit), 'Ball-joint angle', `Max ${fmt(s.maxJoint)}° vs ~${fmt(s.coneLimit)}° socket cone`),
    badge(grade(s.peakDuty / cfg.actuator.dutyOnFraction), 'Actuator duty', `Peak ${fmt(s.peakDuty * 100)}% vs ${cfg.actuator.dutyOnFraction * 100}% rating`),
    badge(grade(fkMax / (0.25 * lim)), 'Articulation measurement', `FK error up to ${fmt(fkMax)}° (string pot ±${fmt(cfg.sensors.stringPot.linearity * 25.4)} mm, ${fmt(cfg.ballJoint.freePlay)} in play)`),
    badge(grade(Math.max(navLat, navDep) / 24, 0.25), 'Navigation', `Max error ${fmt(navDep)} in depth, ${fmt(navLat)} in lateral (${cfg.sensors.sonde.enabled ? 'with' : 'no'} surface fixes, ZUPT ${cfg.sensors.zupt.enabled ? 'on' : 'off'})`),
    badge('good', 'Dig time', `${hm(s.totalTime)} total, ${hm(s.activeTime)} hexapod active, ${s.cycles} strokes (PROP: 5:50 / 3:00)`),
  ].join('');
}

function fillSources() {
  $('sources').innerHTML = `<ul>${Object.values(P.SOURCES).map((s) => `<li>${s}</li>`).join('')}</ul>
    <p>${cfg.hexapod.note}</p>
    <p>Dig path: ${cfg.path.note ?? 'custom'}</p>
    <p>${P.RULES.source}</p>
    <p>Values marked “est.” are inferred and should be replaced with CAD numbers. See README.md for the derivations and open questions.</p>`;
}

// ---------- time & animation ----------
const scene = createScene($('three'));
$('follow').addEventListener('change', (e) => scene.setFollow(e.target.checked));
$('xray').addEventListener('change', (e) => scene.setXray(e.target.checked));
$('play').addEventListener('click', () => {
  playing = !playing;
  if (playing && t >= sim.summary.totalTime) t = 0;
  $('play').textContent = playing ? '❚❚' : '▶';
  $('play').setAttribute('aria-label', playing ? 'Pause' : 'Play');
});
$('scrub').addEventListener('input', (e) => setTime(e.target.value / 1000 * sim.summary.totalTime));

function indexAt(time) {
  const S = sim.samples;
  let lo = 0, hi = S.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (S[m].t <= time) lo = m; else hi = m; }
  return S[hi].t <= time ? hi : lo;
}

function stateAt(time) {
  const S = sim.samples, i = indexAt(time), j = Math.min(i + 1, S.length - 1);
  const a = S[i], b = S[j];
  const f = b.t > a.t ? Math.min(1, Math.max(0, (time - a.t) / (b.t - a.t))) : 0;
  return {
    i: f > 0.5 ? j : i, sample: f > 0.5 ? b : a,
    sB: a.sB + (b.sB - a.sB) * f, sP: a.sP + (b.sP - a.sP) * f,
    grips: (b.phase === 'swap' && f > 0.5) ? b.grips : (b.phase === 'swap' ? a.grips : b.grips),
    phase: b.phase,
  };
}

function setTime(time) {
  t = Math.max(0, Math.min(time, sim.summary.totalTime));
  refresh();
}

const PHASE = { start: 'Ready', extend: 'Cutting — rear gripped, legs extending', retract: 'Retracting — front gripped, rear pulled up', swap: 'Gripper hand-off' };

function refresh() {
  const st = stateAt(t);
  scene.update(st, st.sample);
  $('scrub').value = Math.round(t / sim.summary.totalTime * 1000);
  const hh = Math.floor(t / 3600), mm = Math.floor(t / 60) % 60, ss = Math.floor(t) % 60;
  $('clock').textContent = `${hh}:${String(mm).padStart(2, '0')}:${String(ss).padStart(2, '0')}`;
  const s = st.sample, e = est.per[st.i];
  const head = sim.path.poseAt(st.sP + cfg.machine.frontLength);
  $('readout').innerHTML = `${PHASE[st.phase] ?? ''}<br>
    Head ${fmt((st.sP + cfg.machine.frontLength - sim.path.entryS) / 12)} ft along route · depth ${fmt(-head.z)} in · heading ${fmt(head.heading * 180 / Math.PI)}°<br>
    Articulation ${fmt(s.articulation)}° (measured ${fmt(e.articulation)}°) · grips: front ${st.grips.front ? 'ON' : 'off'}, rear ${st.grips.rear ? 'ON' : 'off'}`;
  const rated = cfg.actuator.ratedDynamic, lim = sim.summary.legLimits;
  $('legtable').innerHTML = `<tr><th>Leg</th><th>Length in</th><th>Stroke in</th><th>Force lb</th><th>Sensor in</th></tr>`
    + s.legs.map((L, k) => `<tr><td><i class="swatch" style="background:var(${LEG_COLORS[k]})"></i>${k + 1}</td>
      <td>${L.toFixed(2)}</td><td>${(L - lim.min).toFixed(2)}</td>
      <td class="${Math.abs(s.forces[k]) > rated ? 'over' : ''}">${Math.round(s.forces[k])}${Math.abs(s.forces[k]) > rated ? ' ✕' : ''}</td>
      <td>${e.meas[k].fused.toFixed(2)}</td></tr>`).join('');
  const hrs = t / 3600;
  for (const [k, p] of Object.entries(plots)) {
    if (k === 'profile') p.setCursor(s.front.origin[0] / 12);
    else p.setCursor(hrs);
  }
}

let last = performance.now();
function loop(now) {
  const dt = (now - last) / 1000; last = now;
  if (playing && sim) {
    t += dt * +$('speed').value;
    if (t >= sim.summary.totalTime) { t = sim.summary.totalTime; playing = false; $('play').textContent = '▶'; }
    refresh();
  } else if (sim) {
    scene.update(stateAt(t), stateAt(t).sample);
  }
  scene.render();
  requestAnimationFrame(loop);
}

let timer = null;
function rerun() {
  clearTimeout(timer);
  timer = setTimeout(() => {
    try {
      sim = simulate(cfg);
      est = estimate(sim, cfg);
    } catch (err) {
      $('badges').innerHTML = badge('critical', 'Simulation failed', err.message);
      return;
    }
    scene.setSim(sim);
    fillPlots(); fillRules(); fillBadges(); fillSources();
    setTime(Math.min(t, sim.summary.totalTime));
  }, 150);
}

for (const el of document.querySelectorAll('[data-info]')) el.after(infoIcon(el.dataset.info));
buildPathPresets();
buildPresets();
buildForm();
rerun();
requestAnimationFrame(loop);
