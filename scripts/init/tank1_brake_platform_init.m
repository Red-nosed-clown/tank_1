function tank1_brake_platform_init(scenarioId)
%TANK1_BRAKE_PLATFORM_INIT Initialize tank1 brake-platform parameters.

if nargin < 1 || isempty(scenarioId)
    scenarioId = resolve_scenario_id();
end

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

clear tank1Data;
tank1_simscape_multibody_DataFile;

params = build_tank1_brake_params(tank1Data);
scenario = get_tank1_brake_scenario(scenarioId);

tank1Brake = struct();
tank1Brake.projectDir = projectDir;
tank1Brake.scriptDir = scriptDir;
tank1Brake.paths = paths;
tank1Brake.params = params;
tank1Brake.scenario = scenario;
tank1Brake.wheel_groups = struct( ...
    'left_joint_ids', 1:5, ...
    'right_joint_ids', 6:10, ...
    'left_track_z_m', params.wheel_z_levels_m(1), ...
    'right_track_z_m', params.wheel_z_levels_m(end));

assignin('base', 'tank1Brake', tank1Brake);
assignin('base', 'tank1BrakeScenarioId', scenarioId);
end

function scenarioId = resolve_scenario_id()
scenarioId = 1;

if evalin('base', 'exist(''tank1BrakeScenarioId'', ''var'')')
    scenarioId = evalin('base', 'tank1BrakeScenarioId');
    return;
end

if evalin('base', 'exist(''tank1Brake'', ''var'')')
    tank1Brake = evalin('base', 'tank1Brake');
    if isstruct(tank1Brake) && isfield(tank1Brake, 'scenario') ...
            && isfield(tank1Brake.scenario, 'id')
        scenarioId = tank1Brake.scenario.id;
    end
end
end

function params = build_tank1_brake_params(tank1Data)
wheelTransformIds = [22 14 9 24 17 7 2 3 6 1];
wheelCentersM = zeros(numel(wheelTransformIds), 3);
for idx = 1:numel(wheelTransformIds)
    wheelCentersM(idx, :) = tank1Data.RigidTransform(wheelTransformIds(idx)).translation / 1000;
end

wheelWidthM = 0.24276;
wheelRadiusM = 0.1403;
wheelZLevelsM = sort(unique(round(wheelCentersM(:, 3), 6)));
groundHeightM = min(wheelCentersM(:, 2)) - wheelRadiusM;
bodyRefHeightM = tank1Data.RigidTransform(5).translation(2) / 1000;
contactLengthM = max(wheelCentersM(:, 1)) - min(wheelCentersM(:, 1));
halfTrackM = 0.5 * abs(diff(wheelZLevelsM));
if isempty(halfTrackM)
    halfTrackM = 0.52862;
end
bodyLengthM = contactLengthM + 2.0 * wheelRadiusM;
bodyWidthM = 2.0 * halfTrackM + wheelWidthM;
bodyHeightM = max(0.45, bodyRefHeightM - groundHeightM + 2.0 * wheelRadiusM);

massKg = sum([tank1Data.Solid.mass]);
cgHeightM = max(0.22, bodyRefHeightM - groundHeightM);

params = struct();
params.mass = massKg;
params.gravity = 9.81;
params.half_track = halfTrackM;
params.contact_length = contactLengthM;
params.cg_height = cgHeightM;
params.body_ref_height = bodyRefHeightM;
params.ground_height = groundHeightM;
params.wheel_radius = wheelRadiusM;
params.wheel_width = wheelWidthM;
params.body_length = bodyLengthM;
params.body_width = bodyWidthM;
params.body_height = bodyHeightM;
params.wheel_x_positions_m = wheelCentersM(:, 1).';
params.wheel_y_positions_m = wheelCentersM(:, 2).';
params.wheel_z_positions_m = wheelCentersM(:, 3).';
params.wheel_z_levels_m = wheelZLevelsM;

params.Ixx = massKg * (bodyWidthM^2 + bodyHeightM^2) / 12.0;
params.Iyy = massKg * (bodyLengthM^2 + bodyWidthM^2) / 12.0;
params.Izz = massKg * (bodyLengthM^2 + bodyHeightM^2) / 12.0;

params.pitch_stiffness = 1800.0;
params.pitch_damping = 420.0;
params.roll_stiffness = 2600.0;
params.roll_damping = 520.0;
params.yaw_damping = 850.0;
params.lateral_damping = 14000.0;
params.wheel_spin_damping = 8.0;
params.track_inertia = 6.0;
params.roll_normal_load_gain = massKg * params.gravity * halfTrackM;
params.roll_rate_load_gain = 0.2 * massKg * params.gravity * halfTrackM;
params.static_transition_slip = 0.12;
params.slip_gain = 6.0;
params.speed_epsilon = 0.25;
params.min_normal_load = 50.0;
params.initial_speed = 3.0;
params.initial_yaw = 0.0;
params.initial_pitch = 0.0;
params.initial_roll = 0.0;
params.initial_x = 0.0;
params.initial_z = 0.0;
params.initial_wheel_speed = params.initial_speed / params.wheel_radius;
end
