function tank1_visual_example_init(~)
%TANK1_VISUAL_EXAMPLE_INIT Initialize the single visual-dynamics baseline.

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

clear tank1Data;
tank1_simscape_multibody_DataFile;
assignin('base', 'tank1Data', tank1Data);

params = build_tank1_visual_params(tank1Data);
scene = local_resolve_scene();
drive = build_tank1_visual_drive(scene);
road = build_tank1_visual_road(scene, params);

tank1Visual = struct();
tank1Visual.projectDir = projectDir;
tank1Visual.scriptDir = scriptDir;
tank1Visual.paths = paths;
tank1Visual.params = params;
tank1Visual.scene = scene;
tank1Visual.drive = drive;
tank1Visual.road = road;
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

params.suspension = struct( ...
    'pair_k', 1.5e4, ...
    'pair_c', 1.5e3, ...
    'single_k', 7.5e3, ...
    'single_c', 1.0e3, ...
    'travel_limit_m', 0.08);

% Imported geometry uses world y as vertical and world z as lateral.
% Root support remains a fallback path during model bring-up. The default
% scale can be weakened over time, and can also be overridden from the
% base workspace for tuning and debug.
params.root_support_base = struct( ...
    'vertical_k_npm', 3.0e5, ...
    'vertical_c_npspm', 5.0e4, ...
    'lateral_k_npm', 3.0e4, ...
    'lateral_c_npspm', 2.0e4, ...
    'angular_k_nmp_per_rad', 1.5e3, ...
    'angular_c_nmp_per_radps', 8.0e2);

params.root_support_scale = local_resolve_root_support_scale(struct( ...
    'vertical', 0.95, ...
    'lateral', 0.95, ...
    'angular', 0.85));

params.root_support = struct( ...
    'vertical_k_npm', params.root_support_base.vertical_k_npm * params.root_support_scale.vertical, ...
    'vertical_c_npspm', params.root_support_base.vertical_c_npspm * params.root_support_scale.vertical, ...
    'lateral_k_npm', params.root_support_base.lateral_k_npm * params.root_support_scale.lateral, ...
    'lateral_c_npspm', params.root_support_base.lateral_c_npspm * params.root_support_scale.lateral, ...
    'angular_k_nmp_per_rad', params.root_support_base.angular_k_nmp_per_rad * params.root_support_scale.angular, ...
    'angular_c_nmp_per_radps', params.root_support_base.angular_c_nmp_per_radps * params.root_support_scale.angular);

params.initial_x = 0.0;
params.initial_z = 0.0;
params.initial_yaw = 0.0;
params.initial_wheel_angle_left = 0.0;
params.initial_wheel_angle_right = 0.0;
end

function scale = local_resolve_root_support_scale(defaultScale)
scale = defaultScale;
overrideVarName = 'tank1RootSupportScaleOverride';
overrideExists = evalin('base', sprintf('exist(''%s'',''var'')', overrideVarName));
if overrideExists ~= 1
    return;
end

candidate = evalin('base', overrideVarName);
requiredFields = {'vertical', 'lateral', 'angular'};
if ~isstruct(candidate) || ~all(isfield(candidate, requiredFields))
    warning('tank1:InvalidRootSupportOverride', ...
        'Ignoring %s because it does not define vertical/lateral/angular fields.', ...
        overrideVarName);
    return;
end

for idx = 1:numel(requiredFields)
    fieldName = requiredFields{idx};
    fieldValue = double(candidate.(fieldName));
    if ~isscalar(fieldValue) || ~isfinite(fieldValue) || fieldValue < 0.0
        warning('tank1:InvalidRootSupportOverride', ...
            'Ignoring %s.%s because it must be a finite nonnegative scalar.', ...
            overrideVarName, fieldName);
        return;
    end
    scale.(fieldName) = fieldValue;
end
end

function scene = local_resolve_scene()
overrideVarName = 'tank1SceneOverride';
overrideExists = evalin('base', sprintf('exist(''%s'',''var'')', overrideVarName));
if overrideExists ~= 1
    scene = get_tank1_visual_scene();
    return;
end

candidate = evalin('base', overrideVarName);
if isstruct(candidate)
    scene = candidate;
    return;
end

if ischar(candidate) || (isstring(candidate) && isscalar(candidate))
    scene = get_tank1_visual_scene(candidate);
    return;
end

warning('tank1:InvalidSceneOverride', ...
    'Ignoring %s because it must be a scene struct or a scalar scene name.', ...
    overrideVarName);
scene = get_tank1_visual_scene();
end

function drive = build_tank1_visual_drive(scene)
drive = struct();
drive.max_side_drive_torque_n_m = max(0.0, double(scene.max_side_drive_torque_n_m));
drive.max_side_brake_torque_n_m = max(0.0, double(scene.max_side_brake_torque_n_m));
end

function road = build_tank1_visual_road(scene, params)
directionSign = local_unit_sign(scene.travel_direction_sign);
rearMarginM = max(0.0, scene.rear_margin);
gridStepM = max(0.02, scene.road_grid_step_m);
roadLengthM = max(1.0, scene.road_length);

sMinM = -rearMarginM;
sMaxM = roadLengthM;
jointCenterM = scene.dock_joint_center_s_m;
transitionHalfLenM = max(1.0e-3, scene.dock_transition_half_len_m);
jointSpanHalfM = 0.5 * max(0.0, scene.joint_rough_span_m);

featureStationsM = [ ...
    sMinM, ...
    0.0, ...
    roadLengthM, ...
    jointCenterM + transitionHalfLenM * [-2 -1 -0.5 0 0.5 1 2], ...
    jointCenterM + jointSpanHalfM * [-1 0 1]];

sGridM = sMinM:gridStepM:sMaxM;
sGridM = unique(round([sGridM, featureStationsM], 6));
sGridM = sGridM(sGridM >= sMinM & sGridM <= sMaxM);
sGridM = sort(sGridM);

zProfileM = evaluate_tank1_road_profile(scene, sGridM);
xGridM = directionSign * sGridM;
[xGridM, order] = sort(xGridM);
zProfileM = zProfileM(order);

roadHalfWidthM = 0.5 * max(scene.road_width, params.body_width + 0.40);
baseThicknessM = 0.05;
baseMarginM = 0.80;
gridYVectorM = [-roadHalfWidthM, roadHalfWidthM];

road = struct();
road.grid_x_m = xGridM;
road.grid_y_m = gridYVectorM;
road.grid_z_m = repmat(zProfileM(:), 1, numel(gridYVectorM));
road.profile_s_m = sGridM(order);
road.profile_z_m = zProfileM;
road.profile_y_world_m = params.ground_height + zProfileM;
road.wheel_contact_point_cloud_m = build_wheel_contact_point_cloud(params.wheel_radius);
road.base_dimensions_m = [ ...
    (max(xGridM) - min(xGridM)) + baseMarginM, ...
    baseThicknessM, ...
    (2.0 * roadHalfWidthM) + 0.60];
road.base_frame_offset_m = [ ...
    0.5 * (min(xGridM) + max(xGridM)), ...
    params.ground_height + min(zProfileM) - 0.5 * baseThicknessM - 0.04, ...
    0.0];

markerCount = max(1, round(scene.marker_count));
markerStationsM = linspace(0.0, roadLengthM, markerCount);
candidateStationsM = (0:markerCount-1) * scene.marker_spacing;
if numel(candidateStationsM) == markerCount && candidateStationsM(end) <= roadLengthM + 1.0e-9
    markerStationsM = candidateStationsM;
end

markerHeightsM = evaluate_tank1_road_profile(scene, markerStationsM);
road.marker_frame_offsets_m = [ ...
    (directionSign * markerStationsM(:)), ...
    (params.ground_height + markerHeightsM(:)), ...
    zeros(markerCount, 1)];
end

function zProfileM = evaluate_tank1_road_profile(scene, stationM)
stationM = double(stationM);
transitionHalfLenM = max(1.0e-3, scene.dock_transition_half_len_m);
stepBlend = smooth_transition((stationM - scene.dock_joint_center_s_m) / transitionHalfLenM);
stepHeightM = scene.dock_step_height_m * stepBlend;

baseWaveLenM = max(1.0e-3, scene.base_rough_wave_len_m);
baseRoughM = scene.base_rough_amp_m * sin((2.0 * pi / baseWaveLenM) * stationM);

jointWaveLenM = max(1.0e-3, scene.joint_rough_wave_len_m);
jointWindow = raised_cosine_window( ...
    stationM, ...
    scene.dock_joint_center_s_m, ...
    0.5 * max(0.0, scene.joint_rough_span_m));
jointRoughM = scene.joint_rough_amp_m .* jointWindow .* ...
    sin((2.0 * pi / jointWaveLenM) .* (stationM - scene.dock_joint_center_s_m));

jointBumpWidthM = max(1.0e-3, scene.joint_bump_width_m);
jointBumpM = scene.joint_bump_height_m .* ...
    exp(-((stationM - scene.dock_joint_center_s_m) / jointBumpWidthM) .^ 2);

zProfileM = stepHeightM + baseRoughM + jointRoughM + jointBumpM;
end

function blend = smooth_transition(x)
u = min(max(0.5 * (x + 1.0), 0.0), 1.0);
blend = u .* u .* (3.0 - (2.0 * u));
end

function window = raised_cosine_window(stationM, centerM, halfSpanM)
if halfSpanM <= 0.0
    window = zeros(size(stationM));
    return;
end

distanceNorm = abs(stationM - centerM) / halfSpanM;
window = zeros(size(stationM));
insideMask = distanceNorm < 1.0;
window(insideMask) = 0.5 * (1.0 + cos(pi * distanceNorm(insideMask)));
end

function value = local_unit_sign(value)
if value >= 0
    value = 1.0;
else
    value = -1.0;
end
end

function pointCloudM = build_wheel_contact_point_cloud(wheelRadiusM)
theta = linspace(0.0, 2.0 * pi, 17);
theta(end) = [];
pointCloudM = [ ...
    wheelRadiusM * cos(theta(:)), ...
    wheelRadiusM * sin(theta(:)), ...
    zeros(numel(theta), 1)];
end
