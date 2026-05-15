function tank1ReducedOrder = tank1_reduced_order_example_init(varargin)
%TANK1_REDUCED_ORDER_EXAMPLE_INIT Prepare shared scene and parameter data.

if ~isempty(varargin) && isnumeric(varargin{1}) && isscalar(varargin{1})
    varargin(1) = [];
end

p = inputParser;
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || (isstring(x) && isscalar(x)) || isstruct(x));
addParameter(p, 'SurfaceMuLeft', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SurfaceMuRight', NaN, @local_is_scalar_or_nan);
addParameter(p, 'LongitudinalGradeDeg', NaN, @local_is_scalar_or_nan);
addParameter(p, 'LateralGradeDeg', NaN, @local_is_scalar_or_nan);
addParameter(p, 'BrakeLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ThrottleLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SteerLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'DiffBrakeBias', NaN, @local_is_scalar_or_nan);
addParameter(p, 'RoadStepHeightM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'JointBumpHeightM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'BaseRoughAmpM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'StopTime', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SampleTime', NaN, @local_is_scalar_or_nan);
addParameter(p, 'VehicleMassKg', NaN, @local_is_scalar_or_nan);
addParameter(p, 'IxxKgM2', NaN, @local_is_scalar_or_nan);
addParameter(p, 'IyyKgM2', NaN, @local_is_scalar_or_nan);
addParameter(p, 'IzzKgM2', NaN, @local_is_scalar_or_nan);
addParameter(p, 'HalfTrackM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactLengthM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SuspRollKNpm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SuspRollCNpspm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SuspPitchKNpm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SuspPitchCNpspm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'MaxBrakeTorqueNm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'MaxDriveTorqueNm', NaN, @local_is_scalar_or_nan);
parse(p, varargin{:});
opts = p.Results;

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

clear tank1Data;
tank1_simscape_multibody_DataFile;
assignin('base', 'tank1Data', tank1Data);

scene = local_apply_scene_overrides(get_tank1_visual_scene(opts.Scene), opts);
params = local_build_reduced_order_params(tank1Data, scene, opts);

tank1ReducedOrder = struct();
tank1ReducedOrder.projectDir = projectDir;
tank1ReducedOrder.scriptDir = scriptDir;
tank1ReducedOrder.paths = paths;
tank1ReducedOrder.scene = scene;
tank1ReducedOrder.params = params;
tank1ReducedOrder.sample_time_s = params.sample_time_s;
tank1ReducedOrder.initial_state = local_build_initial_state(scene, params);
tank1ReducedOrder.scene_vector = local_build_scene_vector(scene);
tank1ReducedOrder.param_vector = local_build_param_vector(params);
tank1ReducedOrder.panel = local_build_panel_defaults(scene, params);
tank1ReducedOrder.command_profile = struct( ...
    'time_s', double(scene.command_t(:)), ...
    'throttle', double(scene.throttle_cmd(:)), ...
    'steer', double(scene.steer_cmd(:)), ...
    'brake', double(scene.brake_cmd(:)));

assignin('base', 'tank1ReducedOrder', tank1ReducedOrder);
assignin('base', 'tank1SceneOverride', scene);
assignin('base', 'tank1ReducedOrderPanel', tank1ReducedOrder.panel);
end

function tf = local_is_scalar_or_nan(value)
tf = isempty(value) || (isscalar(value) && isnumeric(value) && isfinite(value)) || (isscalar(value) && isnumeric(value) && isnan(value));
end

function scene = local_apply_scene_overrides(scene, opts)
scene = local_apply_if_finite(scene, 'surface_mu_left', opts.SurfaceMuLeft);
scene = local_apply_if_finite(scene, 'surface_mu_right', opts.SurfaceMuRight);
scene = local_apply_if_finite(scene, 'grade_longitudinal_deg', opts.LongitudinalGradeDeg);
scene = local_apply_if_finite(scene, 'grade_lateral_deg', opts.LateralGradeDeg);
scene = local_apply_if_finite(scene, 'target_brake_level', opts.BrakeLevel);
scene = local_apply_if_finite(scene, 'target_throttle_level', opts.ThrottleLevel);
scene = local_apply_if_finite(scene, 'target_steer_level', opts.SteerLevel);
scene = local_apply_if_finite(scene, 'diff_brake_bias', opts.DiffBrakeBias);
scene = local_apply_if_finite(scene, 'dock_step_height_m', opts.RoadStepHeightM);
scene = local_apply_if_finite(scene, 'joint_bump_height_m', opts.JointBumpHeightM);
scene = local_apply_if_finite(scene, 'base_rough_amp_m', opts.BaseRoughAmpM);
scene = local_apply_if_finite(scene, 't_stop', opts.StopTime);
scene = local_apply_if_finite(scene, 'reduced_order_sample_time_s', opts.SampleTime);
scene = local_rebuild_command_profile(scene);
end

function scene = local_apply_if_finite(scene, fieldName, value)
if isnumeric(value) && isscalar(value) && isfinite(value)
    scene.(fieldName) = double(value);
end
end

function scene = local_rebuild_command_profile(scene)
if scene.target_brake_level <= 0.0
    return;
end

stopTime = max(6.0, double(scene.t_stop));
scene.command_t = [0 0.8 2.0 3.8 5.8 min(stopTime - 0.6, 8.0) stopTime];
scene.throttle_cmd = [0 0.35 scene.target_throttle_level scene.target_throttle_level 0.0 0.0 0.0];
scene.steer_cmd = [0 0 0 scene.target_steer_level scene.target_steer_level 0 0];
scene.brake_cmd = [0 0 0 0 scene.target_brake_level scene.target_brake_level 0.20 * scene.target_brake_level];
end

function params = local_build_reduced_order_params(tank1Data, scene, opts)
wheelTransformIds = [22 14 9 24 17 7 2 3 6 1];
wheelCentersM = zeros(numel(wheelTransformIds), 3);
for idx = 1:numel(wheelTransformIds)
    wheelCentersM(idx, :) = tank1Data.RigidTransform(wheelTransformIds(idx)).translation / 1000;
end

wheelRadiusM = 0.1403;
wheelWidthM = 0.24276;
wheelZLevelsM = sort(unique(round(wheelCentersM(:, 3), 6)));
groundHeightM = min(wheelCentersM(:, 2)) - wheelRadiusM;
bodyRefHeightM = tank1Data.RigidTransform(5).translation(2) / 1000;
contactLengthM = max(wheelCentersM(:, 1)) - min(wheelCentersM(:, 1));
halfTrackM = 0.5 * abs(diff(wheelZLevelsM));
if isempty(halfTrackM)
    halfTrackM = 0.52862;
end

massKg = sum([tank1Data.Solid.mass]);
allMoiKgM2 = reshape([tank1Data.Solid.MoI], 3, []).' / 1.0e6;
eqMoiKgM2 = sum(allMoiKgM2, 1);

params = struct();
params.mass_kg = local_take_or_default(opts.VehicleMassKg, massKg);
params.Ixx_kg_m2 = max(5.0, local_take_or_default(opts.IxxKgM2, eqMoiKgM2(1)));
params.Iyy_kg_m2 = max(5.0, local_take_or_default(opts.IyyKgM2, eqMoiKgM2(2)));
params.Izz_kg_m2 = max(5.0, local_take_or_default(opts.IzzKgM2, eqMoiKgM2(3)));
params.cg_height_m = max(0.15, bodyRefHeightM - groundHeightM);
params.half_track_m = max(0.10, local_take_or_default(opts.HalfTrackM, halfTrackM));
params.contact_length_m = max(0.40, local_take_or_default(opts.ContactLengthM, contactLengthM));
params.wheel_radius_m = wheelRadiusM;
params.wheel_width_m = wheelWidthM;
params.gravity_mps2 = 9.81;
params.sample_time_s = max(0.001, local_take_or_default(opts.SampleTime, scene.reduced_order_sample_time_s));
params.max_drive_torque_n_m = max(10.0, local_take_or_default(opts.MaxDriveTorqueNm, scene.max_side_drive_torque_n_m));
params.max_brake_torque_n_m = max(10.0, local_take_or_default(opts.MaxBrakeTorqueNm, scene.max_side_brake_torque_n_m));
params.susp_roll_k_npm = max(100.0, local_take_or_default(opts.SuspRollKNpm, 2.0e4));
params.susp_roll_c_npspm = max(10.0, local_take_or_default(opts.SuspRollCNpspm, 2.0e3));
params.susp_pitch_k_npm = max(100.0, local_take_or_default(opts.SuspPitchKNpm, 2.5e4));
params.susp_pitch_c_npspm = max(10.0, local_take_or_default(opts.SuspPitchCNpspm, 2.2e3));
params.lat_damping_npspm = 1.4e4;
params.yaw_damping_nms = 2.5e3;
params.long_drag_npspm = 180.0;
params.long_roll_res_coeff = 0.018;
params.eq_wheel_inertia_kg_m2 = 1.20;
params.eq_wheel_damping_nms = 8.0;
params.body_ref_height_m = bodyRefHeightM;
params.ground_height_m = groundHeightM;
end

function value = local_take_or_default(candidate, defaultValue)
value = defaultValue;
if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate)
    value = double(candidate);
end
end

function initialState = local_build_initial_state(scene, ~)
initialState = zeros(12, 1);
initialState(4) = max(0.0, double(scene.initial_speed_mps));
end

function vec = local_build_scene_vector(scene)
vec = [ ...
    double(scene.surface_mu_left); ...
    double(scene.surface_mu_right); ...
    deg2rad(double(scene.grade_longitudinal_deg)); ...
    deg2rad(double(scene.grade_lateral_deg)); ...
    double(scene.dock_step_height_m); ...
    double(scene.joint_bump_height_m); ...
    double(scene.joint_bump_width_m); ...
    double(scene.base_rough_amp_m); ...
    double(scene.base_rough_wave_len_m); ...
    double(scene.dock_joint_center_s_m); ...
    double(scene.diff_brake_bias); ...
    double(scene.steer_drive_split_gain); ...
    double(scene.steer_brake_split_gain); ...
    double(scene.travel_direction_sign); ...
    double(scene.id)];
end

function vec = local_build_param_vector(params)
vec = [ ...
    params.mass_kg; ...
    params.Ixx_kg_m2; ...
    params.Iyy_kg_m2; ...
    params.Izz_kg_m2; ...
    params.cg_height_m; ...
    params.half_track_m; ...
    params.contact_length_m; ...
    params.wheel_radius_m; ...
    params.sample_time_s; ...
    params.max_drive_torque_n_m; ...
    params.max_brake_torque_n_m; ...
    params.susp_roll_k_npm; ...
    params.susp_roll_c_npspm; ...
    params.susp_pitch_k_npm; ...
    params.susp_pitch_c_npspm; ...
    params.lat_damping_npspm; ...
    params.yaw_damping_nms; ...
    params.long_drag_npspm; ...
    params.long_roll_res_coeff; ...
    params.eq_wheel_inertia_kg_m2; ...
    params.eq_wheel_damping_nms; ...
    params.gravity_mps2];
end

function panel = local_build_panel_defaults(scene, params)
panel = struct();
panel.scene_preset = char(scene.name);
panel.surface_mu_left = scene.surface_mu_left;
panel.surface_mu_right = scene.surface_mu_right;
panel.longitudinal_grade_deg = scene.grade_longitudinal_deg;
panel.lateral_grade_deg = scene.grade_lateral_deg;
panel.brake_level = scene.target_brake_level;
panel.throttle_level = scene.target_throttle_level;
panel.steer_level = scene.target_steer_level;
panel.diff_brake_bias = scene.diff_brake_bias;
panel.road_step_height_m = scene.dock_step_height_m;
panel.joint_bump_height_m = scene.joint_bump_height_m;
panel.base_rough_amp_m = scene.base_rough_amp_m;
panel.stop_time_s = scene.t_stop;
panel.sample_time_s = params.sample_time_s;
panel.vehicle_mass_kg = params.mass_kg;
panel.Ixx_kg_m2 = params.Ixx_kg_m2;
panel.Iyy_kg_m2 = params.Iyy_kg_m2;
panel.Izz_kg_m2 = params.Izz_kg_m2;
panel.half_track_m = params.half_track_m;
panel.contact_length_m = params.contact_length_m;
panel.susp_roll_k_npm = params.susp_roll_k_npm;
panel.susp_roll_c_npspm = params.susp_roll_c_npspm;
panel.susp_pitch_k_npm = params.susp_pitch_k_npm;
panel.susp_pitch_c_npspm = params.susp_pitch_c_npspm;
panel.max_drive_torque_n_m = params.max_drive_torque_n_m;
panel.max_brake_torque_n_m = params.max_brake_torque_n_m;
end
