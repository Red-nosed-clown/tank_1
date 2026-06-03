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
- PID baseline brake control through `PIDBrakeController`.
- TD3/PID evaluation and comparison plotting.

## Runtime Flow

```text
open_tank1_visual_brake_scene_panel
        │
        ▼
apply_tank1_visual_brake_scene
        │
        ├─ make_tank1_visual_brake_scene
        ├─ tank1_visual_belt_contact_work_init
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
        ├─ apply_tank1_visual_brake_scene(ControlMode="RLBrake")
        ├─ tank1_general_brake_scenario_set
        ├─ tank1_sample_brake_training_scene
        ├─ tank1_rl_specs
        └─ tank1_create_td3_agent
        │
        ▼
train_tank1_td3_brake_controller
```

Controller comparison uses fixed evaluation scenes:

```text
evaluate_tank1_brake_controllers
        │
        ├─ apply_tank1_visual_brake_scene(ControlMode="RLBrake")
        ├─ apply_tank1_visual_brake_scene(ControlMode="PIDBrake")
        └─ plot_tank1_td3_pid_comparison
        │
        ▼
report.summary
```

## Directory Map

- `models/main/` - current Simulink model.
- `scripts/run/` - run entry, panel, scene application, and external input helpers.
- `scripts/rl/` - TD3 agent/env creation, TD3 training, PID baseline, evaluation, and comparison plotting.
- `scripts/init/` - geometry, belt, road, and workspace initialization.
- `scripts/scenarios/` - braking scene presets and runtime overrides.
- `data/imported/` - CAD import data used by initialization.
- `data/geometry/` - source STEP geometry.
- `docs/` - current progress notes and project guidance.

The model stores File Solid geometry as project-relative paths such as:

```text
data/geometry/负重轮.STEP_默认_sldprt.STEP
```

The project startup script changes MATLAB's current folder to the project root, so the geometry remains portable across computers when the folder structure is preserved.

## Ground Contract

`RoadSurface` is the only physical contact ground. It is built from:

```matlab
tank1Visual.road.surface_x_m
tank1Visual.road.surface_y_m
tank1Visual.road.surface_z_m
```

`surface_z_m` is the local `Grid Surface` height field. In the current z-up contact setup, gravity points along world `-Z` and the road surface normal must resolve to world `+Z`.

`RoadVisualization` is only for visual layers such as split-mu coloring, docking-road markers, and reference stripes.

Contact bring-up metrics use normal force, penetration depth, body `Pz/Vz`, and visual lower-tire contact closure. Old `Py/Vy` vertical assumptions no longer apply to the current z-up contact setup.

The left and right wheel axes are mirrored. Manual forward throttle currently emits same-sign negative left/right commands; the physical torque distribution is inverted relative to the earlier bring-up setup and keeps the right-side mirror, so forward motion logs look like `[-300 -300 60 -60]`.

The wheel contact proxy point cloud is concentric with the wheel axis. Tire height alignment must be handled by contact frames or initial body pose, not by offsetting the point-cloud center.

## Control Contract

RL mode sets `tank1Visual.scene.control_mode` to `"RLBrake"`, starts the vehicle through `initial_speed_mps`, and keeps manual throttle/brake/steer inputs at zero. The TD3 action is a two-element vector: left and right brake torque in N*m. The observation vector contains speed, body rates, lateral state, previous brake torque, road friction, and grade terms.

PID comparison mode sets `tank1Visual.scene.control_mode` to `"PIDBrake"` and uses `PIDBrakeController` inside `DriveAndComman`. It is a baseline for evaluation, not the primary trained controller.

The current TD3 observation vector is 20-dimensional. It contains speed, body rates, lateral state, previous brake torque, road friction, longitudinal/lateral grade, road step height, joint bump height, roughness amplitude, target steering/differential-brake terms, and left/right brake capacity scale.

Randomized multi-scenario training changes Simscape contact friction between episodes. Because these contact parameters are not tunable during Fast Restart, `tank1_create_rl_env` automatically forces Fast Restart off for `ScenarioSet` or `RandomizeEpisodes=true`. Fixed single-scenario training may still use Fast Restart.

## Recommended Next Checks

1. Train a general policy with `ScenarioSet="GeneralBrake"` and `RandomizeEpisodes=true`.
2. Save only `agent` and `trainingStats`, not the full `result` struct.
3. Evaluate with `evaluate_tank1_brake_controllers`.
4. Plot comparison with `plot_tank1_td3_pid_comparison`.
5. Use Multibody visualization to inspect body attitude and road/contact behavior for failed scenes.
