# TBM Hexapod Simulator

A browser simulator of the CU Hyperloop tunnel boring machine's hexapod: the six-actuator Stewart platform between the front (cutterhead) and rear sections that both **steers** the machine and **propels** it in an inchworm gait. It runs the machine along the competition dig path and checks each step against the team's own hardware limits.

![Simulator mid-way through the first 100 ft curve: machine cutting with the rear gripper locked, three legs over the actuator rating](docs/screenshot.png)

## Run

```bash
npm test            # 11 node:test checks of the math (no dependencies)
npm start           # serves on http://localhost:8080 (or: python3 -m http.server)
```

Open `index.html` through a local server. ES modules don't load from `file://`. three.js is loaded from jsdelivr (`three@0.160.0`).

## What you see

- **3D view**: the machine inchworms through the bore. For scale: surface stakes every 10 ft along the route, dashed depth lines every foot, a live surface-to-cutterhead depth gauge, and a 6 ft person at the launch point. Legs are coloured by leg number, matching the plots, and pulse red when they exceed the actuator rating. Gripper tubes and shells light up when engaged. The inset is a side-on close-up of the hexapod.
- **Checks panel**: pass/marginal/exceeds badges for each design limit over the whole route.
- **Plots** (hover for values, click to jump to that time):
  - dig profile
  - navigation error
  - articulation, true vs. measured
  - leg lengths and forces (10-minute window that follows the cursor)
  - bore clearance per section
  - advance per stroke
  - actuator duty cycle
- **Parameters**: section lengths, joint radii, loads, gait timing, roll and sensor errors. Changes re-run the simulation.

## Model

| Piece | How it's modelled | File |
|---|---|---|
| Dig path | PDB slide 27: 10° entry straight → R1200 in arc → flat bottom 50 in down → R1200 in arc → 15° exit. The tangent-line points are 1181.10 in apart. | `src/path.js` |
| Sections | Each rigid section is a chord of the path. Front: cutterhead → front plate. Rear: rear plate → tail. | `src/machine.js` |
| Hexapod pose | The transform between the two section frames: `R = R_rearᵀ R_front`, `D = R_rearᵀ (p_front − p_rear)`. The coordinated-turn surge (Kenny's `surge = heave·tanφ`) falls out of this geometry. | `src/machine.js` |
| Inverse kinematics | Kenny Eq. 1: `l_i = R·p_i + D − b_i`, ZYX rotation (Eq. 3) | `src/hexapod.js` |
| Forward kinematics | Newton–Raphson on `[x y z φ θ ψ]` (Kenny §IV), seeded from the previous solution | `src/hexapod.js` |
| Leg forces | Static wrench balance `J f = [F; M]`. While cutting: thrust plus cutterhead torque about the front axis. While retracting: rear shell drag. | `src/hexapod.js` |
| Gait | Rear grip → extend (cut) until the longest leg reaches its stroke end → hand-off → retract until the shortest leg reaches its end → hand-off. The retract is eased with a cubic Hermite curve. | `src/machine.js` |
| Timing | Cutting at `cutAdvanceRate`. Retract at the actuator speed for the current load. 30 s per gripper hand-off. | `src/machine.js` |
| Sensors | The table below lists the error modelled for each sensor. | `src/sensors.js` |
| Navigation | Dead reckoning: stroke length from FK × heading. Pitch is the front inclinometer value blended with the FK articulation; yaw is integrated gyro, optionally with a zero-rate update (ZUPT) at each gripper hand-off. Optional surface-locator fixes. | `src/sensors.js` |

Sensor error models:

| Sensor | Error modelled |
|---|---|
| Hall encoders | Quantization, plus count loss |
| String pots | ±2 mm linearity, resolution, noise |
| Ball joints | Free play when the leg load reverses |
| Inclinometers | Bias and noise |
| Gyro | Turn-on bias, in-run bias wander (Gauss-Markov) and angle random walk, averaged over the 4 IMUs; optional ZUPT at hand-offs with a settle time and a disturbance term |

Frames: world x forward, y left, z up (inches). The hexapod frame is X = machine left, Y = up, Z = forward. Plate angles are measured looking forward, with the soil hose at 270° on both plates.

## Sources

Everything in `src/params.js` carries a source:
- `CUH_TBC_PDB 2026.pdf`
- `4) Propulsion Design Review 2026.pdf`
- The Kenny hexapod report
- The 2023 plate drawings
- The 2026 plate sketches: `image (12).png` (ring plate, front) and `image (13).png` (solid plate, rear)
- Ball-joint drawings
- Datasheets: actuator, string pot, inclinometer and IMU

## Competition rules and the "happy path"

The Competition rules panel checks the route against the alignment rules:
- **Crown depth:** the tunnel crown (centreline depth minus the 12.4 in bore radius) must be deeper than 0.5 m at its deepest point.
- **Turn:** tunnels longer than 10 m of chainage must include a vertical or horizontal turn of at least 5°. Curving from the launch angle to level counts as a vertical turn.
- **Breakthrough:** the machine must break through within 0.5 m of the nominal alignment. The sim measures this as the on-board position estimate's error at the exit, the distance a steering system working from that estimate would miss by.

The **Dig path** selector compares the team's plan with a "happy path": the gentlest curves the depth allows while meeting every rule with margin.

| | PDB slide 27 | Happy path |
|---|---|---|
| Shape | 10° down, 100 ft radius arcs, 15° up | 10° down, 240 ft radius arcs, 10° up |
| Chainage | 30.2 m | 30.1 m |
| Crown depth (> 0.5 m) | 0.96 m | 0.90 m |
| Largest turn (≥ 5°) | 15° | 10° |
| Peak articulation | 4.7° | 2.0° |
| Rear section bore clearance | −0.02 in (touches) | 0.45 in |
| Shortest stroke | 6.6 in | 7.4 in |
| Dig time | 6.2 h | 6.1 h |
| Breakthrough error, gyros only | 5.4 m | 5.4 m |
| Breakthrough error, ZUPT at every hand-off | 0.20 m | 0.21 m |
| Breakthrough error, fixes every 20 ft | 0.11 m | 0.11 m |

The geometry is easy to fix by choosing gentler curves. Breakthrough accuracy is not a geometry problem: on either path, gyro drift alone puts the estimate about 5 m off sideways at the exit. A zero-rate update at each hand-off (re-measuring gyro bias while the machine is still) or surface-locator fixes bring it under 0.5 m. Over 200 seeds, ZUPT gives about 3 in median and 9 in 95th-percentile sideways error, if the machine is truly still; 5°/hr of vibration during the update raises the 95th percentile to about 24 in. Gyro error values are assumed (VN-100-like) until NAV test 2.3 measures them.

Exit angle matters too. Each inch of depth error moves the surfacing point by `1/tan(exit angle)` inches: about 5.7 in at 10° and 3.7 in at 15°. A locator fix in the last few metres matters most on a shallow exit.

## Findings with the default (current) geometry

1. **Where "2°" comes from: bore clearance.** The machine is 24.00 in across and cuts a 24.78 in bore, leaving 0.78 in of clearance. A rigid section of length L fits a curve of radius R only if `L²/8R ≤ 0.78 in`.
   - A rigid 13.7 ft machine needs R ≥ ~361 ft, which is **2.2° of heading change over its length**. This matches the team's "~2° over the machine".
   - Splitting the machine at the hexapod lets the **longest section** set the turn radius. At R = 100 ft (the PDB minimum, and the dig-path arcs) that section can be at most **7.2 ft**. The estimated 7.3 ft rear section is right at the limit.
2. **Articulation on the 100 ft arcs is ~4.7°**, not 2°. That is the angle between the section chords. A 2° articulation limit and a 100 ft turn radius are therefore inconsistent for this machine.
3. **Leg loads exceed the 2,698 lb rating.**
   - Full thrust (6.38 kip) plus full cutterhead torque (2,030 ft·lb) put three legs at **3.33 kip when retracted**, rising to **4.2 kip at full extension**. The peak in the curves is 4.56 kip.
   - Torque, not thrust, sets the leg load. The legs lean 10.3° off axis when retracted (matching the review's θ = 80° hand calc) but only **7.4° when extended**, so they resist torque less as they extend. Torque alone exceeds the rating above **~1,740 ft·lb** at full extension. The PDB's expected maximum is 1,856 ft·lb.
   - Note that the sim applies the worst-case loads throughout.
4. **Steering eats stroke.** In the 100 ft curves each stroke advances only **6.6 in** instead of 8. The other ~1.4 in goes to the leg-length differences that hold the articulation.
5. **Duty cycle.** The PDB dig schedule keeps the actuators running ~60% of any 20-minute window. The PA-HD3A is rated **20%** (4 min on, 16 off).
6. **Dig time reconciles.** With cutting at 0.20 in/s (the actuator's full-load speed):
   - Cutting takes ≈ 1:40 and retracting ≈ 1:20, which matches the review's "Active Hexapod 3:00". The review's "Active Dig 1:40" is part of that 3:00, not extra time.
   - Gripper hand-offs add ≈ 2:40, giving ≈ 5:50–6:10 in total.
   - The PDB's 0.30 ft/min is the route average, not the cutting rate.
7. **Measuring articulation is hard.**
   - The ±2 mm string-pot linearity plus ~0.03 in of joint free play give up to **~0.9°** of FK angle error, about half the 2° budget. The Hall encoders are finer but only count relative movement and can lose counts.
   - The inclinometers (±0.15–0.25°) are the best pitch reference, but both sit on the front section.
8. **Sideways drift can't be detected on board.** Gyro drift is ~5°/hr per IMU, and the magnetometers are unusable next to the motor and steel. That gives **~13–18 ft** of lateral error by the exit. A zero-rate update at every hand-off brings it to ~8 in, provided the machine is truly still; surface-locator (sonde) fixes every 20 ft keep it under ~5 in. Depth error stays at ~3–4 in because the inclinometers are good.
9. **Ball joints are fine.** The maximum joint angle is ~12° against a ~18° socket cone (neck Ø1.1 in, cap lip R0.787 at 0.625 in), assuming the sockets sit square to the plates.

## Assumptions and open items

Values marked *est.* in the UI are inferred. In priority order:

1. **Exact joint radii** from the waterjet DXF. The current values (10.37 in rear, 10.15 in front) were measured from screenshot pixels to ±0.1 in.
2. **Front and rear rigid lengths and gripper positions** from CAD. The estimates are 4.6 ft and 7.3 ft. This decides whether the rear section fits the 100 ft curves.
3. **Socket orientation:** square to the plates, or angled?
4. **String-pot anchor points:** plate to plate (which captures free play), or along the actuator body?
5. **Hall counts per inch for the 2,698 lb unit.** The datasheet gives **248.92 pulses/in** (its table is labelled with the HD3B ratings; the HD3A row lines up with the HD3A ratings, 2,698 lb last). The firmware assumes 1,800–1,850 pulses per 8 in stroke (~225–231/in), and its 1,800-count cap is only 7.23 in at 248.92. Count a full stroke on the bench to settle it.
6. **IMU mounting locations.**

Document inconsistencies:
- The propulsion hand calc gives F₂ = 8,900 lb on one leg, 3.3× the actuator rating, and its "1,840 N" only balances in lb.
- The ball-joint FEA used 10 kN, but the actuator can deliver 12 kN.
- The Kenny report's base matrix repeats column 1 as column 6. The geometry here uses the corrected value.
- The 2023 plates (Kenny geometry, legs ~3.7° off axis) can resist only about a third of the cutterhead torque the current plates can. They are kept as a preset for comparison.

Not modelled:
- Soil reaction on the shells beyond a constant rear drag.
- Load variation with depth (the PDB soil plots show thrust rising with depth).
- Gripper slip.
- Actuator compliance.
- Steering in the horizontal plane (the route is planar).
