# Repository Guidelines

## Project Structure & Module Organization

This repository is a MATLAB/Simulink project for tracked-vehicle braking dynamics and Multibody visualization. The active model is `models/main/tank1_visual_belt_contact_work.slx`. MATLAB entry points are organized under `scripts/`: `scripts/init/` builds workspace parameters, `scripts/scenarios/` defines braking and road scenes, `scripts/run/` contains run and panel helpers, and `scripts/rl/` contains TD3 brake-control training and evaluation. Imported CAD and model data live in `data/`; project metadata lives in `project/` and `resources/`; current documentation lives in `docs/`.

## Build, Test, and Development Commands

Open the MATLAB project first:

```matlab
openProject("Tank1_Brake_Platform.prj")
```

Run the main visual model:

```matlab
run_tank1_visual_belt_contact_work()
```

Open the scenario panel:

```matlab
open_tank1_visual_brake_scene_panel()
```

Apply a scene without opening the model:

```matlab
run_tank1_visual_belt_contact_work('Scene','Brake_SplitMu','OpenModel',false)
```

Create the TD3 brake-control environment:

```matlab
[env, agent] = tank1_create_rl_env('Scene','Brake_HighMu_Flat','InitialSpeedMps',8)
```

## Coding Style & Naming Conventions

Use MATLAB function files with descriptive `snake_case` names matching current patterns, such as `get_tank1_visual_scene.m` and `run_tank1_visual_belt_contact_work.m`. Keep model-facing variables grouped under structured names like `tank1Visual.scene`, `tank1Visual.road`, and `tank1Visual.drive`. Prefer explicit units in field names, for example `surface_x_m`, `grade_longitudinal_deg`, and `max_brake_torque_Nm`. Avoid hard-coded workspace state when a parameter can be passed through scene/config structures.

## Testing Guidelines

This project currently uses scenario runs, RL smoke tests, and MATLAB code checks rather than a dedicated unit-test folder. A useful validation should initialize the project, run the smallest relevant scene, and report metrics such as stopping distance, yaw rate, pitch angle, lateral offset, braking smoothness, or logged output availability.

## Commit & Pull Request Guidelines

Recent commits use short imperative subjects, for example `Replace legacy track visuals with dynamic track assemblies`. Keep commit subjects direct and scoped to one change. Pull requests should describe the affected model or script paths, list scenarios exercised, include validation output, and attach screenshots when Multibody or Mechanics Explorer visualization changes.

## Agent-Specific Instructions

Before editing models or scripts, read `docs/AGENTS.md` and `docs/current_model_and_road_setup.md`. Preserve the current boundary: `RoadSurface` is the real contact ground, while `RoadVisualization` is only a visual aid. Do not invent hardware protocol details; mark unknown controller, HiL, DBC, or deployment fields as `TODO`.
