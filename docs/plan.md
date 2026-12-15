# CU Hyperloop TBM Hexapod Simulator — Plan

## Context
The goal is a browser 3D app that simulates the CU Hyperloop TBM's hexapod, visually and mathematically. The hexapod sits between the front and rear sections and does two jobs:
- **Steering**: it articulates the front relative to the rear.
- **Propulsion**: an inchworm gait with front and rear grippers.

The sim runs the machine along the competition dig path and checks the design against the team's real hardware limits. It is built on the team's documents in the project root:
- Briefing: `CUH_TBC_PDB 2026.pdf`
- Propulsion review: `4) Propulsion Design Review 2026.pdf`
- Original hexapod study: `NicholasKenny_…HexapodFinalReport (1).pdf`
- Plate drawings: `FrontPlate.pdf`, `BackPlate.pdf`
- Ball-joint drawings: `Ball Socket Joint Feedback.pdf`, `HexapodAssemblyDocumentation.pdf`
- Datasheets: actuator, SICK string pot, SICK inclinometer, VN-100

User decisions:
- **Platform**: browser 3D (three.js).
- **Path**: the briefing's dig path only.
- **Motion**: steering + inchworm.
- **Sensors**: string pots and Hall encoders on every leg, 4 IMUs, and 2 inclinometers (pitch and roll), **both inclinometers on the front section**.
- **Actuators**: PA-HD3A 2,698 lb ACME.
- **Geometry**: the uploaded plates are the 2023 original. The user will look for the current waterjet files.

## Data encoded (`src/params.js`; every value carries a source tag and an estimate flag)
**Hexapod, "original-2023" preset (from the plate drawings, confirmed against the Kenny report)**
- Joint circle radius 0.25 m on both plates. Extracted socket bore centres: r = 145.76 pt on the drawing, scaled using the Ø2.010 in bore.
- Front-plate sockets at 0°, 60°, …, 300°.
- Back-plate sockets at −7.5°, 67.5°, 112.5°, 187.5°, 232.5°, 307.5°.
- Each leg runs from a back socket to the nearest front socket (alternating ±7.5° offsets).
- Fixes the report's B6 typo: the y-coordinate should be −0.096.

**Hexapod, "current" preset (from the waterjet sketch screenshots `image (12).png` and `image (13).png`; default)**
- Both plates: joints in 3 pairs, 40° apart within a pair and 80° between pairs. Each pair is ±20° about its bisector.
  - Solid plate (24.0 in OD, Ø3.75 hose hole): joints at 10°, 50°, 130°, 170°, 250°, 290°. Radius ≈ 10.37 in, measured from pixels.
  - Ring plate (Ø16.25 bore, keyhole): joints at 70°, 110°, 190°, 230°, 310°, 350°. Radius ≈ 10.15 in, measured from pixels.
- The hose hole sits at the bottom of both plates, which fixes how they line up. Each leg connects joints 20° apart, alternating ±.
- Leg tilt is 10.3° off axis when retracted and 7.4° when extended. That matches the review's 80° hand calc.
- Radii are editable and flagged as pixel estimates until DXF dimensions arrive.
- **Ring plate = front** (platform), per the user: "the smaller overall plate is the front", and it measures ~23.5 in OD vs 24.0 in. **Solid plate = rear** (base).
- The front/rear assignment is also a toggle.
- Known result to reproduce:
  - Combined torque and thrust put three legs at 3.33 kip (retracted) to 4.22 kip (extended), against the 2.70 kip rating.
  - Torque-only capacity falls from ~2,450 to ~1,740 ft·lb over the stroke.

**Actuators (PA-HD3A, 2,698 lb dynamic / 3,372 lb static, 8 in stroke)**
- 15.87–23.87 in hole-to-hole, plus about 2.0 in from pin to ball centre at each end (ball-joint drawing). That gives about 19.9–27.9 in between ball centres, which agrees with the report's 0.5 m resting length.
- Speed 0.28 in/s with no load, 0.20 in/s at full load.
- Duty cycle 20% (4 min on / 16 min off).
- 6 × 2,698 lb = 16.2 kip.

**Ball joints**
- Ball R1.000, neck Ø1.1, cap lip R0.787 at 0.625 in. That gives a cone limit of about 18° from the socket axis.
- Socket orientation is a parameter (default: square to the plate).
- Free play of about 0.03 in per leg when the load reverses (from the bore and pin clearances).

**Sensors**
| Sensor | Quantity | Key specs |
|---|---|---|
| String pot, SICK BCG08 | 1 per leg | Absolute; ±2 mm linearity, 0.06 mm resolution, 0–10 V |
| Hall encoder | 1 per leg | Incremental; 248.92 counts/in per the datasheet (firmware assumes ~225–231; measure) |
| Inclinometer, TMS88B | 2, front section (pitch, roll) | ±0.15° typ / ±0.25° max, 0.01° resolution |
| IMU, VN-100 | 4 | 0.5° pitch/roll RMS, gyro bias 5–10°/hr; magnetometer treated as unusable |

**Machine and route**
- Machine: 13.7 ft long, OD 24.00 in, cut 24.78 in.
- Front and rear rigid lengths are editable estimates: 4.6 ft and 8 ft.
- Advance rate 0.30 ft/min.
- Required thrust 6.38 kip; cutterhead torque 2,030 ft·lb.
- Front grippers are pneumatic tubes; rear grippers are an electric linkage.

**Dig path (slide 27, inches)**
- 10° descending straight → R1200 arc → flat bottom 50.00 in below the reference line → R1200 arc → 15° ascending straight.
- 1181.10 in between the tangent points.

## Model
1. **Path**: closed-form segments, an arc-length table, and `poseAt(s)` giving position, heading and curvature.
2. **Sections**:
   - Each rigid section is a chord on the path.
   - Roll is a state variable driven by cutterhead torque; it can be scripted or zeroed.
   - The leg commands are expressed in the rolled machine frame.
3. **Hexapod**:
   - IK: `l = R·P + D − B` (Kenny Eq. 1, ZYX rotation).
   - Steering follows the coordinated-turn rule `surge = heave·tanφ`.
   - Hermite smoothing within each gait phase.
4. **Inchworm gait**:
   - Rear grip → extend (cut, push the front forward along the path).
   - Front grip → retract (pull the rear forward).
   - Time comes from the advance rate and the actuator speed-vs-load curve.
5. **Checks on every step** (UI badges plus plots):
   - **Bore clearance per section**: sagitta `L²/8R` against the 0.78 in diametral overcut. This explains the team's "~2° over the machine length": 13.7 ft rigid → R ≥ 361 ft, 2.2°. It also shows that the longest section sets the minimum turn radius: 7.2 ft ↔ 100 ft.
   - **Articulation needed**: the angle between the two section chords, compared with a configurable limit.
   - **Leg stroke**: within the 8 in actuator stroke, including the extra length steering takes.
   - **Ball-joint cone angle**: within about 18°, after subtracting the leg's neutral tilt.
   - **Leg force**: static wrench solve `Jᵀf = [thrust, torque, …]` against 2,698 lb. Shows the torque-dominated load.
   - **Actuator duty**: rolling 20-minute on-time against the 20% limit.
6. **Sensing and estimation**:
   - Simulate every sensor with noise, bias, quantization, free play and Hall count loss.
   - **Forward kinematics**: Newton–Raphson from the fused leg lengths, seeded from the inclinometers and IMUs.
   - **Dead reckoning**: Σ stroke × heading.
     - Pitch comes from the front inclinometer.
     - Rear pitch = front pitch − hexapod-measured pitch.
     - Yaw comes from integrating the gyro, with no magnetometer.
   - Plot the estimated path against the true path, showing depth and lateral error.
   - Option: a surface locator fix (sonde) every N ft.

## Files
- `index.html`: layout and an importmap for `three@0.160.0` (jsdelivr).
- `src/params.js`: all constants and presets.
- `src/path.js`: the dig path.
- `src/hexapod.js`: joint layouts, IK, FK with the Jacobian, wrench/statics, and joint-angle checks. Pure JS.
- `src/machine.js`: section placement, roll, the gait state machine, Hermite smoothing, clearance and duty tracking, and whole-route pre-computation.
- `src/sensors.js`: sensor models and fusion, and the dead-reckoning estimator.
- `src/scene.js`: the three.js scene.
  - Soil, a growing tunnel tube, front and rear shells, the cutterhead, and gripper state.
  - Legs coloured by force or stroke.
  - Cameras: orbit, follow, and a hexapod close-up.
- `src/plots.js`: canvas plots.
  - Path: true vs. estimated.
  - Articulation; leg lengths; leg forces vs. rating.
  - Clearance margin; duty; FK error.
- `src/ui.js`: play/scrub controls, preset switch (original / current), editable parameters, and badges.
- `test/*.test.mjs` (`node:test`):
  - IK at rest gives 6 equal legs of about 0.505 m.
  - IK→FK round trip within 0.1 mm.
  - Plate angles and radius match the extracted values.
  - Path endpoints are 10° and 15°, depth 50 in, arcs R1200, span 1181.10.
  - Clearance: 13.7 ft → about 361 ft, 2.2°.
  - Statics: a pure-thrust load splits equally across the legs.
  - The gait advances one stroke per cycle.
  - Duty-cycle accounting.
- `README.md`: equations, sources, assumptions, open questions, and how to run.

## Open items (shown in the README and the UI)
1. The current waterjet plate geometry (the user is looking for it).
2. Front and rear rigid lengths and gripper positions.
3. Socket orientation.
4. Where the string pots are anchored.
5. Hall counts per inch, to be measured.
6. Where the 4 IMUs are mounted.
7. Document inconsistencies:
   - The hand calc's F₂ = 8,900 lb per leg and its "1,840 N", which should probably be lb.
   - The dig-time sum (3:00 + 1:40 ≠ 5:50).
   - The "2°" limit vs. the 100 ft minimum radius.
   - Joint FEA was done at 10 kN, below the actuator's 12 kN.

## Verification
1. `node --test test/` passes.
2. Run `npx serve .`, open the page, and check:
   - The machine inchworms along the slide-27 path.
   - The legs show about 8 in cycles with a steering difference in the arcs.
   - The clearance badge goes red if the rear section is set over 7.2 ft at R100.
   - The leg-force plot peaks under combined torque and thrust.
   - The duty badge trips at the briefing's dig schedule.
   - The estimated path diverges in yaw unless sonde fixes are enabled.
3. Screenshot via the `run` skill.
