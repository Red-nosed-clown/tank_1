function tank1Visual = tank1_visual_belt_contact_work_init(~)
%TANK1_VISUAL_BELT_CONTACT_WORK_INIT Initialize the current belt contact model.
% 中文说明：主初始化脚本，生成 tank1Visual、道路、驱动、接触点云和 RL 参数。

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
rl = build_tank1_visual_rl(scene, road);
pid = build_tank1_visual_pid(scene);

tank1Visual = struct();
tank1Visual.projectDir = projectDir;
tank1Visual.scriptDir = scriptDir;
tank1Visual.paths = paths;
tank1Visual.params = params;
tank1Visual.scene = scene;
tank1Visual.drive = drive;
tank1Visual.road = road;
tank1Visual.rl = rl;
tank1Visual.pid = pid;
tank1Visual.wheel_groups = struct( ...
    'left_joint_ids', 1:5, ...
    'right_joint_ids', 6:10, ...
    'left_track_z_m', params.wheel_z_levels_m(1), ...
    'right_track_z_m', params.wheel_z_levels_m(end));

assignin('base', 'tank1Visual', tank1Visual);
local_ensure_td3_agent(tank1Visual);
end

function local_ensure_td3_agent(tank1Visual)
if exist('tank1_create_td3_agent', 'file') ~= 2
    return;
end

if evalin('base', 'exist(''tank1TD3Agent'', ''var'')') == 1
    return;
end

try
    assignin('base', 'tank1TD3Agent', tank1_create_td3_agent(tank1Visual));
catch ME
    warning('tank1:RLAgentInitFailed', ...
        'Unable to initialize tank1TD3Agent automatically: %s', ME.message);
end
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
% Root support is disabled by default. Keep the scale override only as a
% temporary diagnostic path; production six-DOF behavior must be carried by
% contact forces.
params.root_support_base = struct( ...
    'vertical_k_npm', 3.0e5, ...
    'vertical_c_npspm', 5.0e4, ...
    'lateral_k_npm', 3.0e4, ...
    'lateral_c_npspm', 2.0e4, ...
    'angular_k_nmp_per_rad', 1.5e3, ...
    'angular_c_nmp_per_radps', 8.0e2);

params.root_support_scale = local_resolve_root_support_scale(struct( ...
    'vertical', 0.0, ...
    'lateral', 0.0, ...
    'angular', 0.0));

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
driveTorqueCapNm = double(local_scene_field(scene, 'manual_drive_torque_cap_n_m', 500.0));
driveTorqueCapNm = max(1.0, driveTorqueCapNm);
drive.max_side_drive_torque_n_m = min( ...
    max(0.0, double(scene.max_side_drive_torque_n_m)), ...
    driveTorqueCapNm);
drive.requested_max_side_drive_torque_n_m = max(0.0, double(scene.max_side_drive_torque_n_m));
drive.manual_drive_torque_cap_n_m = driveTorqueCapNm;
drive.max_side_brake_torque_n_m = max(0.0, double(scene.max_side_brake_torque_n_m));
end

function rl = build_tank1_visual_rl(scene, road)
rl = struct();
rl.enabled = double(strcmpi(string(scene.control_mode), "RLBrake"));
rl.sample_time_s = max(0.001, double(scene.rl_sample_time_s));
rl.stop_speed_threshold_mps = max(0.01, double(scene.rl_stop_speed_threshold_mps));
rl.min_stop_time_s = max(0.0, double(scene.rl_min_stop_time_s));
rl.max_lateral_offset_m = max(0.10, double(scene.rl_max_lateral_offset_m));
rl.max_brake_torque_slew_n_mps = max(1.0, double(scene.max_brake_torque_slew_n_mps));
rl.initial_speed_mps = max(0.0, double(scene.initial_speed_mps));
rl.road_half_width_m = max(0.10, 0.5 * double(scene.road_width));
rl.surface_mu_left = road.surface_mu_left;
rl.surface_mu_right = road.surface_mu_right;
rl.grade_longitudinal_deg = double(scene.grade_longitudinal_deg);
rl.grade_lateral_deg = double(scene.grade_lateral_deg);
rl.road_step_height_m = double(scene.dock_step_height_m);
rl.joint_bump_height_m = double(scene.joint_bump_height_m);
rl.base_rough_amp_m = double(scene.base_rough_amp_m);
rl.joint_rough_amp_m = double(scene.joint_rough_amp_m);
rl.target_steer_level = double(scene.target_steer_level);
rl.diff_brake_bias = double(scene.diff_brake_bias);
rl.left_brake_capacity_scale = double(local_scene_field(scene, 'left_brake_capacity_scale', 1.0));
rl.right_brake_capacity_scale = double(local_scene_field(scene, 'right_brake_capacity_scale', 1.0));
rl.max_stable_yaw_rate_radps = 1.0;
rl.max_stable_pitch_rate_radps = 1.5;
rl.max_stable_roll_rate_radps = 1.5;
end

function pid = build_tank1_visual_pid(scene)
pid = struct();
pid.enabled = double(strcmpi(string(scene.control_mode), "PIDBrake"));
pid.sample_time_s = max(0.001, double(scene.rl_sample_time_s));
pid.stop_speed_threshold_mps = max(0.01, double(scene.rl_stop_speed_threshold_mps));
pid.min_stop_time_s = max(0.0, double(scene.rl_min_stop_time_s));
pid.target_stop_speed_mps = 0.0;
pid.kp_speed = 0.28;
pid.ki_speed = 0.08;
pid.kd_speed = 0.00;
pid.kp_yaw = 0.18;
pid.kp_lateral = 0.16;
pid.kd_lateral = 0.05;
pid.target_yaw_rate_radps = 0.55 * double(scene.target_steer_level);
pid.diff_brake_bias = double(scene.diff_brake_bias);
pid.max_brake_torque_slew_n_mps = max(1.0, double(scene.max_brake_torque_slew_n_mps));
pid.left_brake_capacity_scale = double(local_scene_field(scene, 'left_brake_capacity_scale', 1.0));
pid.right_brake_capacity_scale = double(local_scene_field(scene, 'right_brake_capacity_scale', 1.0));
end

function road = build_tank1_visual_road(scene, params)
directionSign = local_unit_sign(scene.travel_direction_sign);
rearMarginM = max(0.0, scene.rear_margin);
gridStepM = max(0.02, scene.road_grid_step_m);
roadLengthM = max(1.0, scene.road_length);
terrainStyle = lower(string(local_scene_field(scene, 'terrain_style', "profile_grid")));
geometryLongitudinalGradeDeg = double(scene.grade_longitudinal_deg);
longitudinalGrade = tan(deg2rad(geometryLongitudinalGradeDeg));
lateralGrade = tan(deg2rad(double(scene.grade_lateral_deg)));
anchorStationM = directionSign * mean(params.wheel_x_positions_m(:));
anchorLateralM = -mean(params.wheel_z_positions_m(:));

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

zProfileM = evaluate_tank1_road_profile(scene, sGridM) + longitudinalGrade * (sGridM - anchorStationM);
xGridM = directionSign * sGridM;
[xGridM, order] = sort(xGridM);
zProfileM = zProfileM(order);
profileStationsM = sGridM(order);

roadHalfWidthM = 0.5 * max(scene.road_width, params.body_width + 0.40);
baseThicknessM = 0.05;
baseMarginM = 0.80;
gridYVectorM = anchorLateralM + [-roadHalfWidthM, roadHalfWidthM];
surfaceZM = zProfileM(:) + (gridYVectorM(:).' - anchorLateralM) * lateralGrade;

if terrainStyle == "tracked_vehicle_hills"
    [xGridM, gridYVectorM, surfaceZM, roadHalfWidthM] = ...
        build_tracked_vehicle_hills_surface(scene, params, anchorStationM, anchorLateralM);
    zProfileM = interp2( ...
        gridYVectorM, ...
        xGridM(:), ...
        surfaceZM, ...
        anchorLateralM * ones(size(xGridM(:))), ...
        xGridM(:), ...
        'linear', ...
        0.0);
    zProfileM = zProfileM(:);
    profileStationsM = directionSign * xGridM(:).';
end

road = struct();
road.surface_x_m = xGridM;
road.surface_y_m = gridYVectorM;
road.surface_z_m = surfaceZM;
road.grid_x_m = road.surface_x_m;
road.grid_y_m = road.surface_y_m;
road.grid_z_m = road.surface_z_m;
[surfaceXGridM, surfaceYGridM] = ndgrid(road.surface_x_m, road.surface_y_m);
road.surface_xyz_m = cat(3, surfaceXGridM, surfaceYGridM, road.surface_z_m);
road.profile_s_m = profileStationsM;
road.profile_z_m = zProfileM;
road.profile_y_world_m = params.ground_height + zProfileM;
road.wheel_contact_point_cloud_m = build_wheel_contact_point_cloud(params.wheel_radius);
road.surface_mu_left = max(0.01, double(scene.surface_mu_left));
road.surface_mu_right = max(0.01, double(scene.surface_mu_right));
road.contact_static_mu = [ ...
    road.surface_mu_left * ones(1, 5), ...
    road.surface_mu_right * ones(1, 5)];
road.contact_dynamic_mu = 0.85 * road.contact_static_mu;
road.grade_longitudinal_deg = double(scene.grade_longitudinal_deg);
road.geometry_grade_longitudinal_deg = geometryLongitudinalGradeDeg;
road.gravity_grade_longitudinal_deg = 0.0;
road.grade_lateral_deg = double(scene.grade_lateral_deg);
road.anchor_station_m = anchorStationM;
road.anchor_lateral_m = anchorLateralM;
road.terrain_style = terrainStyle;
road.initial_body_rotation_xyz_deg = [ ...
    road.grade_lateral_deg, ...
    0.0, ...
    double(scene.travel_direction_sign) * road.geometry_grade_longitudinal_deg];
visualScene = scene;
visualScene.grade_longitudinal_deg = geometryLongitudinalGradeDeg;
road.visual = build_road_visual(visualScene, road.surface_x_m, road.surface_y_m, road.surface_z_m, roadHalfWidthM);
minRoadHeightM = min(road.grid_z_m(:));
road.base_dimensions_m = [ ...
    (max(xGridM) - min(xGridM)) + baseMarginM, ...
    baseThicknessM, ...
    (2.0 * roadHalfWidthM) + 0.60];
road.base_frame_offset_m = [ ...
    0.5 * (min(xGridM) + max(xGridM)), ...
    params.ground_height + minRoadHeightM - 0.5 * baseThicknessM - 0.04, ...
    0.0];

markerCount = max(1, round(scene.marker_count));
markerStationsM = linspace(0.0, roadLengthM, markerCount);
candidateStationsM = (0:markerCount-1) * scene.marker_spacing;
if numel(candidateStationsM) == markerCount && candidateStationsM(end) <= roadLengthM + 1.0e-9
    markerStationsM = candidateStationsM;
end

markerHeightsM = evaluate_tank1_road_profile(scene, markerStationsM) + longitudinalGrade * (markerStationsM - anchorStationM);
if terrainStyle == "tracked_vehicle_hills"
    markerXM = directionSign * markerStationsM(:);
    markerYM = anchorLateralM * ones(size(markerXM));
    markerHeightsM = interp2( ...
        road.surface_y_m, ...
        road.surface_x_m(:), ...
        road.surface_z_m, ...
        markerYM, ...
        markerXM, ...
        'linear', ...
        0.0);
end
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

function [xGridM, yGridM, zGridM, roadHalfWidthM] = build_tracked_vehicle_hills_surface(scene, params, anchorStationM, anchorLateralM)
terrainLengthM = max(6.0, double(local_scene_field(scene, 'terrain_length_m', scene.road_length)));
terrainWidthM = max(params.body_width + 0.80, double(local_scene_field(scene, 'terrain_width_m', scene.road_width)));
heightScaleM = max(0.0, double(local_scene_field(scene, 'terrain_height_scale_m', 0.25)));
xCount = max(12, round(double(local_scene_field(scene, 'terrain_grid_x_count', 80))));
yCount = max(8, round(double(local_scene_field(scene, 'terrain_grid_y_count', 36))));

terrain = local_load_tracked_vehicle_hills(xCount, yCount);
xNorm = local_normalize_vector(terrain.xg);
yNorm = local_normalize_vector(terrain.yg);

xMinM = -0.5 * terrainLengthM;
xGridM = xMinM + xNorm * terrainLengthM;
roadHalfWidthM = 0.5 * terrainWidthM;
yGridM = anchorLateralM + (yNorm - 0.5) * terrainWidthM;

terrainZM = double(terrain.z_heights_data);
terrainZM = terrainZM - min(terrainZM(:));
maxHeight = max(terrainZM(:));
if maxHeight > eps
    terrainZM = heightScaleM * terrainZM / maxHeight;
else
    terrainZM = zeros(size(terrainZM));
end

anchorXM = double(scene.travel_direction_sign) * anchorStationM;
anchorTerrainHeightM = interp2(yGridM, xGridM(:), terrainZM, anchorLateralM, anchorXM, 'linear', 0.0);
terrainZM = terrainZM - anchorTerrainHeightM;

longitudinalGrade = tan(deg2rad(double(scene.grade_longitudinal_deg)));
lateralGrade = tan(deg2rad(double(scene.grade_lateral_deg)));
zGridM = terrainZM + ...
    longitudinalGrade * (xGridM(:) - anchorXM) + ...
    (yGridM(:).' - anchorLateralM) * lateralGrade;
end

function terrain = local_load_tracked_vehicle_hills(xCount, yCount)
% 使用项目内程序化 hills 地形，避免依赖外部示例 STL 和工具函数。
xg = linspace(0.0, 80.0, xCount);
yg = linspace(0.0, 60.0, yCount);
[xMesh, yMesh] = ndgrid(xg, yg);
terrain = struct( ...
    'xg', xg, ...
    'yg', yg, ...
    'z_heights_data', 1.0 + 0.5 * sin(2.0 * pi * xMesh / 24.0) .* cos(2.0 * pi * yMesh / 18.0));
end

function values = local_normalize_vector(values)
values = double(values(:)).';
valueRange = max(values) - min(values);
if valueRange <= eps
    values = zeros(size(values));
else
    values = (values - min(values)) / valueRange;
end
end

function value = local_scene_field(scene, fieldName, defaultValue)
if isfield(scene, fieldName)
    value = scene.(fieldName);
else
    value = defaultValue;
end
end

function visual = build_road_visual(scene, xGridM, yGridM, zGridM, roadHalfWidthM)
visualZOffsetM = 0.006;
visualHeightScale = 1.0;
roadCenterYM = mean(yGridM);
leftYGridM = [min(yGridM), roadCenterYM];
rightYGridM = [roadCenterYM, max(yGridM)];
stationGridM = scene.travel_direction_sign * xGridM;
featureProfileM = evaluate_tank1_road_profile(scene, stationGridM);
visualZGridM = zGridM + (visualHeightScale - 1.0) * featureProfileM(:);
jointHalfWidthM = max(0.04, scene.dock_transition_half_len_m);
jointXGridM = scene.travel_direction_sign * ...
    (scene.dock_joint_center_s_m + jointHalfWidthM * [-1.0 1.0]);
jointXGridM = sort(jointXGridM);
jointZGridM = interp1(xGridM(:), visualZGridM, jointXGridM(:), 'linear', 'extrap');

visual = struct();
visual.height_scale = visualHeightScale;
visual.source = "RoadSurface 3-D grid";
visual.contact_grid_x_m = xGridM;
visual.contact_grid_y_m = yGridM;
visual.contact_grid_z_m = zGridM;
markerCount = 12;
markerXGridM = linspace(min(xGridM) + 1.0, max(xGridM) - 1.0, markerCount);
markerYGridM = roadCenterYM * ones(size(markerXGridM));
markerZGridM = interp2(yGridM, xGridM, zGridM, markerYGridM, markerXGridM, 'linear') - 0.002;
visual.motion_marker_offsets_m = [markerXGridM(:), markerYGridM(:), markerZGridM(:)];
visual.motion_marker_dimensions_m = [0.06, max(yGridM) - min(yGridM), 0.004];
visual.motion_marker_color = [0.92 0.86 0.18];
visual.motion_marker_opacity = 0.95;
visual.left_grid_x_m = xGridM;
visual.left_grid_y_m = leftYGridM;
visual.left_grid_z_m = local_grid_z_for_y(yGridM, visualZGridM, leftYGridM) + visualZOffsetM;
visual.right_grid_x_m = xGridM;
visual.right_grid_y_m = rightYGridM;
visual.right_grid_z_m = local_grid_z_for_y(yGridM, visualZGridM, rightYGridM) + visualZOffsetM;
visual.joint_grid_x_m = jointXGridM;
visual.joint_grid_y_m = [min(yGridM), max(yGridM)];
visual.joint_grid_z_m = local_grid_z_for_y(yGridM, jointZGridM, visual.joint_grid_y_m) + 2.0 * visualZOffsetM;
visual.base_dimensions_m = [ ...
    (max(xGridM) - min(xGridM)) + 0.80, ...
    2.0 * roadHalfWidthM + 0.60, ...
    0.05];
visual.base_frame_offset_m = [ ...
    0.5 * (min(xGridM) + max(xGridM)), ...
    roadCenterYM, ...
    mean(visualZGridM(:)) - 0.5 * visual.base_dimensions_m(3) - 0.035];
visual.base_rotation_xyz_deg = [ ...
    double(scene.grade_lateral_deg), ...
    -double(scene.travel_direction_sign) * double(scene.grade_longitudinal_deg), ...
    0.0];
visual.left_color = local_mu_color(scene.surface_mu_left);
visual.right_color = local_mu_color(scene.surface_mu_right);
visual.joint_color = [0.10 0.32 0.85];
if lower(string(local_scene_field(scene, 'terrain_style', "profile_grid"))) == "tracked_vehicle_hills"
    visual.contact_surface_color = [0.8196 0.7255 0.5098];
else
    visual.contact_surface_color = [0.36 0.39 0.34];
end
visual.contact_surface_opacity = 1.0;
visual.base_color = [0.18 0.18 0.16];
visual.base_opacity = 0.05;
visual.surface_opacity = 0.26;
visual.joint_opacity = local_joint_opacity(scene);
end

function zAtYGridM = local_grid_z_for_y(sourceYGridM, sourceZGridM, targetYGridM)
zAtYGridM = interp1(sourceYGridM(:), sourceZGridM.', targetYGridM(:), 'linear', 'extrap').';
end

function color = local_mu_color(mu)
mu = min(max(double(mu), 0.15), 0.85);
lowColor = [0.82 0.28 0.16];
highColor = [0.14 0.56 0.28];
blend = (mu - 0.15) / 0.70;
color = lowColor + blend * (highColor - lowColor);
end

function opacity = local_joint_opacity(scene)
hasDockingProfile = strcmpi(string(scene.road_profile_mode), "docking") || ...
    abs(scene.dock_step_height_m) > 1.0e-6 || ...
    abs(scene.joint_bump_height_m) > 1.0e-6 || ...
    abs(scene.joint_rough_amp_m) > 1.0e-6;
if hasDockingProfile
    opacity = 0.82;
else
    opacity = 0.0;
end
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
% Keep the contact proxy concentric with the wheel revolute axis. Any height
% correction belongs in the contact frame/initial datum, not in this cloud.
pointCloudM = [ ...
    zeros(numel(theta), 1), ...
    wheelRadiusM * cos(theta(:)), ...
    wheelRadiusM * sin(theta(:))];
end
