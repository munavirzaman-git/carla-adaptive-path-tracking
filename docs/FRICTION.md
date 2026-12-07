# Friction awareness: detecting low grip and limiting speed

The study's controllers adapt to the **steering response**, not to road grip. This extension adds
the missing piece: detect a sudden low-grip patch online, estimate how much grip is left, and keep
the car inside that grip. Everything runs in CARLA 0.9.16 on the Town03 route with Stanley
steering; the friction patches are `static.trigger.friction` boxes placed on a corner.

## Scenarios

| Scenario | Patch | True lateral grip | Approach |
| --- | --- | --- | --- |
| `wet_corner_long` | 80 × 41 m box, `tire_friction` 0.30 | ≈ 0.45 g | 50 km/h, long patch |
| `wet_corner_push` | 51 × 28 m box, `tire_friction` 0.30 | ≈ 0.45 g | higher lateral demand, short patch |
| `ice_corner_long` | 80 × 41 m box, `tire_friction` 0.15 | ≈ 0.22 g | 40–45 km/h |

The grip values come from a skid-pad calibration of `tire_friction` (3.5 → 2.24 g, 1.05 → 1.34 g,
0.52 → 0.81 g, 0.28 → 0.42 g, 0.14 → 0.21 g). Dry `nominal` and `dry_push` measure the cost of
the extension when there is no patch.

## Phase 1: detecting grip loss

**What CARLA's tyres do.** Lowering `tire_friction` does not just cap peak force; it scales the
whole tyre curve, cornering stiffness included. So low grip does not appear as a force plateau
that a tyre-curve fit could find. It appears as a **collapsed steering response**: the same wheel
angle produces much less yaw.

**Grip monitor** (`friction_estimator.GripMonitor`). A dry-road map of the steering response,
θ_eff = 2.737 + 1.743 tan²δ + 0.00251 v², is fitted once from dry runs (`calibrate_tyre_map.py`).
Online, the monitor compares the lateral acceleration achieved with the acceleration the map
predicts for the actual wheel angle. Their ratio is about 1.0 on dry road (1–99 % range
0.66–1.21), 0.37–0.47 on the wet patch and 0.00–0.03 on ice.

- **Grip loss** is flagged when the filtered ratio stays below 0.6 for 0.25 s, and only while the
  car is actually turning (expected lateral acceleration > 1 m/s², speed > 4 m/s). On straights,
  grip cannot be observed at all.
- **Grip estimate** under a flagged loss: the lowest ratio seen since the loss began, converted
  with the calibrated low-grip points only (ice ↔ wet). Interpolating toward the dry point, where
  there is no data, gave estimates near 1.0 g on a 0.45 g patch; this conservative rule brings
  them to 0.36–0.45 g.
- **Results:** no false alarms on any dry run; ice detected 0.25–0.3 s after turn-in, wet
  0.5–0.8 s after.

![Friction estimation](../results/final/fig8_friction_estimation.png)

## Phase 2: grip-aware speed envelope

`envelope.Envelope` turns the grip estimate into a speed cap:

- **Skid limit:** v ≤ √(0.8 · μ̂ g / κ) over the curvature κ of the next 3 s of the route.
- **Steering-authority limit under loss:** if even full steering cannot follow the upcoming
  curvature at the measured response ratio, stop before that corner (braking at 0.5 μ̂ g).
- **Braking** is only at full strength on straights; in a corner it is limited so the tyres keep
  some lateral grip.

Two modes are compared with no envelope:

- **Reactive:** caps speed once grip loss is detected.
- **Probing:** adds a small sinusoidal steering input (2.5°, 0.7 Hz) on straights ahead of a
  demanding corner. Grip cannot be measured without lateral demand, and a cautious car never
  creates that demand (the dual-control trap). Probing creates it on purpose, where it is cheap.

![Grip-aware envelope](../results/final/fig9_grip_envelope.png)

Full numbers: [`results/final/tables_friction.md`](../results/final/tables_friction.md).

### Findings

- **Probing finds the patch sooner on every run.** On `wet_corner_long` it detected grip loss 21 m
  into the patch against 51 m for the reactive envelope; on `wet_corner_push`, 24 m against 33 m;
  on ice, 8 m against 49 m.
- **The grip estimate is right; the timing is the limit.** After detection the estimate is
  0.36–0.45 g on patches of 0.22–0.45 g. On `wet_corner_long` the probing envelope stopped the car
  safely (max cross-track error 1.88 m) while both other modes left the road. On
  `wet_corner_push` loss was found 24.5 m into the patch at 33 km/h, already in the corner, and
  the car still left the road.
- **Ice cannot be saved after entry.** From 40 km/h at 0.22 g the stopping distance is longer
  than the road left in the corner. No estimator or controller can fix that once the car is on
  the ice.
- **Cost on dry road:** probing raises RMS cross-track error from 0.07 to 0.12 m (`nominal`) and
  from 0.13 to 0.16 m (`dry_push`), with no false grip alarms.

### What this means

Measuring grip needs lateral demand, and in a corner the measurement comes too late to act on. A
safe planner therefore has to limit speed **before grip has been verified**: treat grip as
unknown until shown otherwise, plan speeds that stay safe for the worst plausible grip, and use
cheap excitation (probing on straights) or prior information (maps, weather, other vehicles) to
earn back speed. Detection alone, however accurate, only helps when there is room left to act.

### Known limits

- The ice estimate reads 0.36 g against 0.22 g true: the estimate never drops below the highest
  grip actually used since the loss began, which briefly exceeds the patch grip during the slide.
- The ratio-to-grip map has calibration points at 0.23, 0.45 and 2.24 g only.
- One route, one vehicle, Stanley steering; patches always sit on the same corner.
