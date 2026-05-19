# Tank1 Validation Guide

## Purpose

This guide defines a small repeatable validation suite for the current
`履带车外形 + 轮式等效接地动力学简化模型`.

The goal is not high-fidelity certification. The goal is to verify that the
current simplified model still supports the intended demo behaviors:

- straight-line advance
- differential command and left-right torque split
- braking response
- rough-road body response

## How To Run

Open the project and run:

```matlab
openProject('D:\MATLAB\anzhuang\bin\tank1\Tank1_Brake_Platform.prj');
results = validate_tank1_visual_example();
```

The script writes `tank1ValidationResults` into the base workspace.

For the reduced-order braking model, run:

```matlab
reducedResults = validate_tank1_reduced_order_example();
```

The script writes `tank1ReducedValidationResults` into the base workspace.

## Validation Scenes

### `Straight_Flat`

- Flat road
- Zero steering
- Zero braking
- Used to confirm forward motion and heading stability

### `Differential_Command`

- Flat road
- Positive steering command
- Used to confirm that the steering input path creates left-right torque
  asymmetry under differential drive
- At the current model stage, this scenario is used to validate command-path
  response, not a strong yaw-angle target

### `Brake_Stop`

- Flat road
- Accelerate first, then apply braking command
- Used to confirm speed buildup and later speed reduction

### `Rough_Docking_Road`

- Rough docking-road profile
- Used to confirm that the model still produces body attitude response on
  uneven ground

## Current Acceptance Intent

The validation script currently checks simple behavioral indicators:

- forward travel distance
- peak ground speed
- final ground speed after braking
- yaw response under steering
- left-right torque split under differential steering command
- pitch response on rough road

These checks are intended for model-regression screening during development.
They are not physical certification limits.

## Reduced-Order Brake Validation

The reduced-order model currently validates:

- `Brake_HighMu_Flat`
- `Brake_SplitMu`
- `Brake_Downhill`
- `Brake_Docking_Road`
- `Diff_Brake_Turn`

Current reduced-order acceptance intent:

- speed builds up before braking
- speed drops after braking
- split-mu and diff-brake scenes create measurable yaw response
- docking-road braking still excites pitch response
- left-right brake torque split appears in the asymmetric braking scene

The reduced-order suite is intended for rapid regression checks on the
fixed-step real-time candidate model. It is not a replacement for the
existing 3D visual-model validation.
