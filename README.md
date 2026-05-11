# tank1 Brake Platform

This directory now contains a first hybrid brake-platform baseline built on the `tank1` imported multibody geometry.

## Main model

- `tank1_brake_platform.slx`: hybrid brake platform with parameterized longitudinal, lateral, yaw, pitch, and roll dynamics driving the `tank1` visual body.

## Repo-local scripts

- `build_tank1_brake_platform.m`: rebuild script for the platform model.
- `tank1_brake_platform_init.m`: parameter and scenario initialization.
- `get_tank1_brake_scenario.m`: eight brake scenarios, including split-mu, grade, transition-mu, and differential braking.
- `tank1_brake_rhs.m`
- `tank1_brake_outputs.m`
- `tank1_brake_eval.m`

## Basic usage

1. In MATLAB, run `addpath(''D:\MATLAB\anzhuang\bin\tank1'')`.
2. Build or refresh the model with `build_tank1_brake_platform(1)`.
3. Switch scenarios with `tank1_brake_platform_init(<scenario_id>)` before simulation.

## Current scope

This baseline keeps the existing imported `tank1` geometry as the 3D visual body and uses a parameterized dynamics core for brake-platform studies and rapid scenario switching.
