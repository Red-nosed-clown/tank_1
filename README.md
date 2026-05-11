# Tank1 Brake Platform Project

## Start Here

- Open project: `Tank1_Brake_Platform.prj`
- Rebuild main model: `build_tank1_brake_platform(1)`
- Run one scenario: `run_tank1_brake_scenario(7)`

## Folder Layout

- `project/`
  MATLAB Project metadata and startup/path management.
- `scripts/build/`
  Model rebuild scripts.
- `scripts/run/`
  One-command simulation entry points.
- `scripts/init/`
  Parameter initialization scripts.
- `scripts/scenarios/`
  Brake scenario definitions.
- `scripts/dynamics/`
  Parameterized vehicle dynamics core.
- `models/main/`
  Main brake-platform model.
- `models/reference/proxy/`
  Proxy-drive and contact evolution baselines.
- `models/reference/imported/`
  Imported CAD/Multibody baseline model.
- `models/reference/legacy/`
  Earlier reference-based tracked-vehicle baseline.
- `data/imported/`
  Import XML and imported data file.
- `data/geometry/`
  STEP geometry assets.

## What This Project Is

This project keeps the imported `tank1` multibody geometry as the 3D visual body and uses a parameterized braking dynamics core to drive:

- longitudinal motion
- lateral motion
- yaw
- pitch
- roll
- left/right wheel visual rotation
- real-time monitoring signals

## Main Files

- `models/main/tank1_brake_platform.slx`: main brake-platform model
- `scripts/build/build_tank1_brake_platform.m`: rebuild script
- `scripts/init/tank1_brake_platform_init.m`: parameter and scenario initialization
- `scripts/scenarios/get_tank1_brake_scenario.m`: scenario library
- `scripts/run/run_tank1_brake_scenario.m`: quickest run entry point
- `docs/PROJECT_OVERVIEW.md`: one-page architecture and workflow map

## Scenario Library

1. `HighMu_Flat_MediumBrake`
2. `LowMu_Flat_MediumBrake`
3. `SplitMu_Flat_Brake`
4. `Downhill_HighMu_Brake`
5. `Uphill_HighMu_Brake`
6. `TransitionMu_Brake`
7. `DifferentialBrakeTurn`
8. `EmergencyBrake_HighMu`

## Recommended Daily Workflow

1. Open `Tank1_Brake_Platform.prj`
2. Read `README.md` or `docs/PROJECT_OVERVIEW.md`
3. Run `build_tank1_brake_platform(1)` if structure changed
4. Run `run_tank1_brake_scenario(<id>)`
5. Inspect `MonitorScope`, `AttitudeScope`, `tank1BrakeMonitor`, and `tank1BrakeMotion`
