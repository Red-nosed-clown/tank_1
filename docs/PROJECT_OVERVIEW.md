# Project Overview

## Active Model

The active model is `models/main/tank1_visual_belt_contact_work.slx`.

This model is the single working integration point for:

- braking scene selection and panel overrides;
- road surface generation;
- real `Grid Surface` contact through `RoadSurface`;
- visual road overlays through `RoadVisualization`;
- belt/running-gear parameter loading;
- Multibody motion and output logging.
- TD3 closed-loop brake control through `RLBrakeController`.

## Runtime Flow

```text
open_tank1_visual_brake_scene_panel
        │
        ▼
apply_tank1_visual_brake_scene
        │
        ├─ make_tank1_visual_brake_scene
        ├─ tank1_visual_belt_contact_work_init
        ├─ tank1_belt_param_load_custom
        └─ tank1_prepare_visual_belt_contact_work_model
        │
        ▼
run_tank1_visual_belt_contact_work
        │
        ▼
tank1_visual_belt_contact_work.slx
```

RL training and evaluation use the same plant:

```text
tank1_create_rl_env
        │
        ├─ tank1_install_rl_brake_controller
        ├─ apply_tank1_visual_brake_scene(ControlMode="RLBrake")
        ├─ tank1_rl_specs
        └─ tank1_create_td3_agent
        │
        ▼
train_tank1_td3_brake_controller / evaluate_tank1_brake_strategies
```

## Directory Map

- `models/main/` - current Simulink model.
- `scripts/run/` - run entry, panel, scene application, and external input helpers.
- `scripts/rl/` - RL controller installation, TD3 agent/env creation, training, evaluation, metrics, and reports.
- `scripts/init/` - geometry, belt, road, and workspace initialization.
- `scripts/scenarios/` - braking scene presets and runtime overrides.
- `data/imported/` - CAD import data used by initialization.
- `data/geometry/` - source STEP geometry.
- `docs/` - current progress notes and project guidance.

## Ground Contract

`RoadSurface` is the only physical contact ground. It is built from:

```matlab
tank1Visual.road.surface_x_m
tank1Visual.road.surface_y_m
tank1Visual.road.surface_z_m
```

`RoadVisualization` is only for visual layers such as split-mu coloring, docking-road markers, and reference stripes.

## Control Contract

RL mode sets `tank1Visual.scene.control_mode` to `"RLBrake"`, starts the vehicle through `initial_speed_mps`, and keeps manual throttle/brake/steer inputs at zero. The TD3 action is a two-element vector: left and right brake torque in N*m. The observation vector contains speed, body rates, lateral state, previous brake torque, road friction, and grade terms.

## Recommended Next Checks

1. Train on `Brake_HighMu_Flat` with a short horizon and verify reward convergence.
2. Evaluate the trained policy on `Brake_LowMu_Flat` and `Brake_SplitMu`.
3. Compare stopping distance, yaw rate, pitch, lateral offset, and brake smoothness.
4. Use Multibody visualization to inspect body attitude and road/contact behavior for failed episodes.
