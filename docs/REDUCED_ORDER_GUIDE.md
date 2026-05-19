# Tank1 Reduced-Order Guide

## Purpose

This guide describes the new reduced-order braking model:

- model: `models/main/tank1_reduced_order_brake.slx`
- goal: fixed-step, reduced-order, multi-DOF braking simulation
- scope: longitudinal, lateral-equivalent, yaw, pitch, roll, and left/right
  equivalent track states

The reduced-order model is intended for:

- fast scene iteration
- brake-strategy verification
- future HIL / controller I/O integration

It is not intended to replace the existing 3D Simscape visual model.

## Main Entry Points

Run the reduced-order model directly:

```matlab
run_tank1_reduced_order_example();
```

Open the interactive scene/parameter dialog:

```matlab
open_tank1_reduced_order_panel();
```

Run the reduced-order model and the visual model with the same scene:

```matlab
run_tank1_brake_scene_demo();
```

Run the reduced-order validation suite:

```matlab
results = validate_tank1_reduced_order_example();
```

## Current Reduced-Order Scene Presets

- `Brake_HighMu_Flat`
- `Brake_LowMu_Flat`
- `Brake_SplitMu`
- `Brake_Uphill`
- `Brake_Downhill`
- `Brake_Docking_Road`
- `Diff_Brake_Turn`

The scene dialog allows overriding:

- left/right friction coefficient
- longitudinal / lateral grade
- throttle / brake / steer level
- differential brake bias
- docking-road disturbance amplitudes
- stop time and sample time
- vehicle mass / inertia / contact geometry
- equivalent suspension stiffness / damping
- drive / brake torque limits

## Main Outputs

After `run_tank1_reduced_order_example()` the workspace contains:

- `tank1ReducedOrderLastSimOut`
- `tank1ReducedSummary`
- `tank1ReducedCommand`

Important signals logged from the model:

- `tank1ReducedState`
  `x, y, yaw, vx, vy, yaw_rate, pitch, pitch_rate, roll, roll_rate, left_track_speed, right_track_speed`
- `tank1ReducedHil`
  `speed, yaw_rate, pitch, roll, left_track_speed, right_track_speed, left_brake_torque, right_brake_torque`
- `tank1ReducedRoadInfo`
  `scene_id, mu_left, mu_right, longitudinal_grade_deg, lateral_grade_deg, road_height, road_pitch, road_roll`

## Visualization

The reduced-order model provides:

- top-level `ReducedScopes`
- numeric displays for speed, yaw rate, pitch, roll, left/right brake torque,
  scene ID, and left/right friction coefficient

For 3D vehicle animation, continue using the existing visual model. The helper
script `run_tank1_brake_scene_demo()` runs both models against the same scene
definition so the reduced-order metrics and the 3D vehicle demo remain aligned.
