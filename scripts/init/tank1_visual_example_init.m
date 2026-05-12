function tank1_visual_example_init(~)
%TANK1_VISUAL_EXAMPLE_INIT Initialize the single visual-dynamics baseline.

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

clear tank1Data;
tank1_simscape_multibody_DataFile;

params = build_tank1_visual_params(tank1Data);
scene = get_tank1_visual_scene();

tank1Visual = struct();
tank1Visual.projectDir = projectDir;
tank1Visual.scriptDir = scriptDir;
tank1Visual.paths = paths;
tank1Visual.params = params;
tank1Visual.scene = scene;
tank1Visual.wheel_groups = struct( ...
    'left_joint_ids', 1:5, ...
    'right_joint_ids', 6:10, ...
    'left_track_z_m', params.wheel_z_levels_m(1), ...
    'right_track_z_m', params.wheel_z_levels_m(end));

assignin('base', 'tank1Visual', tank1Visual);
end

function params = build_tank1_visual_params(tank1Data)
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
params.wheel_x_positions_m = wheelCentersM(:, 1).';
params.wheel_y_positions_m = wheelCentersM(:, 2).';
params.wheel_z_positions_m = wheelCentersM(:, 3).';
params.wheel_z_levels_m = wheelZLevelsM;
params.body_length = contactLengthM + 2.0 * wheelRadiusM;
params.body_width = 2.0 * halfTrackM + wheelWidthM;
params.body_height = max(0.45, bodyRefHeightM - groundHeightM + 2.0 * wheelRadiusM);
params.initial_x = 0.0;
params.initial_z = 0.0;
params.initial_yaw = 0.0;
params.initial_wheel_angle_left = 0.0;
params.initial_wheel_angle_right = 0.0;
end
