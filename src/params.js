// All simulator inputs. Units: inches, pounds-force, seconds, degrees unless noted.
// Each group cites the document it came from. `est: true` marks values that are
// estimates or inferred and should be replaced when better data exists.

export const SOURCES = {
  PDB: 'CUH_TBC_PDB 2026.pdf (Preliminary Design Briefing)',
  PROP: '4) Propulsion Design Review 2026.pdf',
  KENNY: 'NicholasKenny_ASEN6849_HexapodFinalReport (1).pdf',
  PLATES_2023: 'FrontPlate.pdf / BackPlate.pdf (Jan 2023 weldments)',
  PLATES_CUR: 'image (12).png ring plate / image (13).png solid plate (SolidWorks sketches)',
  BALL: 'Ball Socket Joint Feedback.pdf / HexapodAssemblyDocumentation.pdf',
  ACT: 'hexapod_actuators_datasheet.pdf (Progressive Automations PA-HD3A)',
  POT: 'dataSheet_BCG08-L1KM03PP (SICK wire-draw encoder)',
  INC: 'single_axis_inclinometer_datasheet.pdf (SICK TMS88B-AKC360)',
  IMU: 'VN100CR-Datasheet (VectorNav VN-100 Rugged)',
};

// Hexapod joint layouts. Angles are measured looking forward along the machine
// axis, 0° = machine left, 90° = up; the soil hose passes at 270° on both plates.
// legs[i] = [rearJointIndex, frontJointIndex].
export const HEXAPOD_PRESETS = {
  current: {
    label: 'Current (2026 waterjet plates)',
    source: 'PLATES_CUR',
    // Solid plate, Ø24.0 OD, Ø3.75 hose hole -> rear (larger plate).
    rear: { radius: 10.37, angles: [10, 50, 130, 170, 250, 290], est: true },
    // Ring plate, Ø16.25 bore with keyhole -> front (smaller plate, ~Ø23.5 OD).
    front: { radius: 10.15, angles: [350, 70, 110, 190, 230, 310], est: true },
    legs: [[0, 0], [1, 1], [2, 2], [3, 3], [4, 4], [5, 5]],
    note: 'Joint radii measured from sketch pixels (±0.1 in) until DXF dimensions are available.',
  },
  original2023: {
    label: 'Original (2023 weldments / Kenny report)',
    source: 'PLATES_2023',
    // r = 0.25 m in both the report and the extracted drawing geometry.
    rear: { radius: 9.843, angles: [-7.5, 67.5, 112.5, 187.5, 232.5, 307.5], est: false },
    front: { radius: 9.843, angles: [0, 60, 120, 180, 240, 300], est: false },
    legs: [[0, 0], [1, 1], [2, 2], [3, 3], [4, 4], [5, 5]],
    note: 'Kenny report B matrix 6th column typo corrected to (0.231, -0.096) m.',
  },
};

export const ACTUATOR = {
  model: 'PA-HD3A 2698 lb (ACME), 8 in stroke',
  stroke: 8.0,
  holeToHoleRetracted: 15.87,        // ACT p.6, 8 in stroke
  ballOffset: 2.0,                    // pin hole to ball centre, each end (BALL drawing), est
  ratedDynamic: 2698,                 // lbf
  ratedStatic: 3372,
  speedNoLoad: 0.28,                  // in/s @24 V
  speedFullLoad: 0.20,
  dutyOnFraction: 0.20,               // 4 min on / 16 min off
  dutyWindow: 20 * 60,                // s
  // Datasheet p.13 Hall table: the column headings are the HD3B ratings, but the HD3A row's five values line up
  // with the five HD3A ratings (787/1124/1686/2248/2698), so the 2698 lb unit is the last: 248.92.
  // Firmware assumes 1800-1850 pulses per 8 in stroke (~225-231/in); a measured full stroke settles it.
  hallCountsPerInch: 248.92,
};

export const BALL_JOINT = {
  ballRadius: 1.0,
  neckDiameter: 1.1,                  // hand calc d_min
  capLipRadius: 0.787,
  capLipHeight: 0.625,
  // cone half-angle where the neck meets the cap lip: solve r_lip cosα − h_lip sinα = r_neck
  coneLimitDeg: null,                 // computed in hexapod.js
  freePlay: 0.03,                     // in, total lost motion per leg on load reversal (est)
};

export const MACHINE = {
  od: 24.0,                           // PDB slide 9 (machine radius 12.00)
  cutDiameter: 24.78,                 // PDB slide 9
  totalLength: 13.7 * 12,
  frontLength: 4.6 * 12,              // cutterhead face -> front hexapod plate (est from render)
  rearLength: 7.3 * 12,               // rear hexapod plate -> tail (est: 13.7 ft − front − hexapod)
  articulationLimitDeg: 2.0,          // configurable; see README for where "2°" likely comes from
};

export const LOADS = {
  thrust: 6380,                       // lbf required at max depth (PROP slide 3)
  cutterTorque: 2030,                 // ft·lb (PDB slide 14 worst case)
  rearDrag: 1780,                     // lbf shell friction pulled during retract (PROP slide 3 f_F)
};

export const GAIT = {
  // in/s while cutting. 0.20 in/s (actuator full-load speed) reproduces PROP's dig-time table:
  // cut 1:40 + retract 1:20 = "Active Hexapod" 3:00; + gripper swaps ≈ 5:50 total. The PDB's
  // 0.30 ft/min "nominal advance speed" is the whole-route average, not the cutting rate.
  cutAdvanceRate: 0.20,
  gripperSwapTime: 30,                // s per gripper hand-off, 2 per cycle (PROP dig-time slide)
  strokeMargin: 0.05,                 // in kept clear of each actuator end stop
  rollDeg: 0,                         // machine roll (both sections), deg
};

// Dig paths (inches). Tangent-line points (*) sit on the reference line (ground surface)
// z = 0, `span` apart; `depth` is the centerline depth of the flat bottom below it.
const LEAD_IN = 13.7 * 12 + 24;       // launch-stand straight behind the entry point
export const PATH_PRESETS = {
  pdb27: {
    label: 'PDB slide 27 (100 ft radius curves)',
    note: 'Team plan: 10° entry, R1200 in arcs, 50 in deep, 15° exit, 1181.10 in between tangent points.',
    entryDeg: 10, exitDeg: 15, radius: 1200, depth: 50.0, span: 1181.10, leadIn: LEAD_IN,
  },
  happy: {
    label: 'Happy path (240 ft radius curves)',
    note: '240 ft is the curve radius: the smallest that keeps front-to-rear articulation near 2° (≈ 8.2 ft between section centers ÷ radius). The rear section clears the bore, the crown is 0.9 m deep, and there are two 10° turns.',
    entryDeg: 10, exitDeg: 10, radius: 240 * 12, depth: 48.0, span: 1181.10, leadIn: LEAD_IN,
  },
};
export const PATH = PATH_PRESETS.pdb27;

// Competition alignment rules (inches / degrees).
const M = 39.3701;
export const RULES = {
  source: 'Competition rules: nominal tunnel alignment requirements (Rev A)',
  breakthroughTol: 0.5 * M,           // breakthrough within 0.5 m of the nominal alignment
  minCrownDepth: 0.5 * M,             // crown deeper than 0.5 m at the deepest point
  minTurnDeg: 5,                      // a vertical or horizontal turn of at least 5°
  turnAfterChainage: 10 * M,          // ...required for tunnels beyond 10 m of chainage
};

export const SENSORS = {
  stringPot: { linearity: 2.0 / 25.4, resolution: 0.06 / 25.4, noise: 0.03 / 25.4, plateToPlate: true },
  hall: { countLossPerCycle: 0.02 },  // probability a leg drops one count per cycle
  inclinometer: { biasMax: 0.25, noise: 0.03 },             // deg; both on front section
  // gyroBiasDegPerHr: fixed turn-on bias of each IMU. biasWander: in-run bias change (Gauss-Markov,
  // correlation time biasWanderTauS). arw: angle random walk. VN-100-like values, unmeasured (NAV test 2.3).
  imu: { count: 4, pitchRollRms: 0.5, gyroBiasDegPerHr: 5, biasWanderDegPerHr: 10, biasWanderTauS: 600, arwDegPerRtHr: 0.21 },
  // Zero-rate update at each gripper hand-off: gyros averaged while the machine is still re-estimate
  // the bias. settleS is ignored at the start of the hand-off; disturbance is vibration or creep (deg/hr rms).
  zupt: { enabled: false, settleS: 5, disturbanceDegPerHr: 0 },
  sonde: { enabled: false, everyFt: 20, sigma: 1.0 },       // surface locator fix
  seed: 7,
};

export function legLimits(act = ACTUATOR) {
  const min = act.holeToHoleRetracted + 2 * act.ballOffset;
  return { min, max: min + act.stroke };
}
