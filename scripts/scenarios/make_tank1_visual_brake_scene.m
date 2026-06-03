function scene = make_tank1_visual_brake_scene(sceneSelector, varargin)
%MAKE_TANK1_VISUAL_BRAKE_SCENE Build a visual-model braking scene with overrides.
% 中文说明：在预设场景基础上应用 Panel/命令行传入的覆盖参数。

if nargin < 1 || isempty(sceneSelector)
    sceneSelector = "Brake_HighMu_Flat";
end

if isstruct(sceneSelector) && isfield(sceneSelector, 'scene_preset')
    panel = sceneSelector;
    sceneSelector = panel.scene_preset;
    varargin = [local_panel_to_name_value(panel), varargin];
end

p = inputParser;
addParameter(p, 'SurfaceMuLeft', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SurfaceMuRight', NaN, @local_is_scalar_or_nan);
addParameter(p, 'LeftBrakeCapacityScale', NaN, @local_is_scalar_or_nan);
addParameter(p, 'RightBrakeCapacityScale', NaN, @local_is_scalar_or_nan);
addParameter(p, 'LongitudinalGradeDeg', NaN, @local_is_scalar_or_nan);
addParameter(p, 'LateralGradeDeg', NaN, @local_is_scalar_or_nan);
addParameter(p, 'BrakeLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'BrakeStartTime', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ThrottleLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'SteerLevel', NaN, @local_is_scalar_or_nan);
addParameter(p, 'DiffBrakeBias', NaN, @local_is_scalar_or_nan);
addParameter(p, 'RoadStepHeightM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'JointBumpHeightM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'BaseRoughAmpM', NaN, @local_is_scalar_or_nan);
addParameter(p, 'StopTime', NaN, @local_is_scalar_or_nan);
addParameter(p, 'MaxBrakeTorqueNm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'MaxDriveTorqueNm', NaN, @local_is_scalar_or_nan);
addParameter(p, 'InitialSpeedMps', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactBodyVerticalY', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactBodyVerticalZ', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactNormalStiffness', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactNormalDamping', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ContactNormalTransitionWidth', NaN, @local_is_scalar_or_nan);
addParameter(p, 'ControlMode', "", @(x) ischar(x) || (isstring(x) && isscalar(x)));
addParameter(p, 'RLSampleTime', NaN, @local_is_scalar_or_nan);
parse(p, varargin{:});
opts = p.Results;

scene = get_tank1_visual_scene(sceneSelector);
scene = local_apply_if_finite(scene, 'surface_mu_left', opts.SurfaceMuLeft);
scene = local_apply_if_finite(scene, 'surface_mu_right', opts.SurfaceMuRight);
scene = local_apply_if_finite(scene, 'left_brake_capacity_scale', opts.LeftBrakeCapacityScale);
scene = local_apply_if_finite(scene, 'right_brake_capacity_scale', opts.RightBrakeCapacityScale);
scene = local_apply_if_finite(scene, 'grade_longitudinal_deg', opts.LongitudinalGradeDeg);
scene = local_apply_if_finite(scene, 'grade_lateral_deg', opts.LateralGradeDeg);
scene = local_apply_if_finite(scene, 'target_brake_level', opts.BrakeLevel);
scene = local_apply_if_finite(scene, 'brake_start_time_s', opts.BrakeStartTime);
scene = local_apply_if_finite(scene, 'target_throttle_level', opts.ThrottleLevel);
scene = local_apply_if_finite(scene, 'target_steer_level', opts.SteerLevel);
scene = local_apply_if_finite(scene, 'diff_brake_bias', opts.DiffBrakeBias);
scene = local_apply_if_finite(scene, 'dock_step_height_m', opts.RoadStepHeightM);
scene = local_apply_if_finite(scene, 'joint_bump_height_m', opts.JointBumpHeightM);
scene = local_apply_if_finite(scene, 'base_rough_amp_m', opts.BaseRoughAmpM);
scene = local_apply_if_finite(scene, 't_stop', opts.StopTime);
scene = local_apply_if_finite(scene, 'max_side_brake_torque_n_m', opts.MaxBrakeTorqueNm);
scene = local_apply_if_finite(scene, 'max_side_drive_torque_n_m', opts.MaxDriveTorqueNm);
scene = local_apply_if_finite(scene, 'initial_speed_mps', opts.InitialSpeedMps);
% The model's 6DOF Py coordinate is the vertical contact datum after the
% imported frame rotations. ContactBodyVerticalZ is accepted as a user-facing
% z-up alias; the explicit Y override wins if both are supplied.
scene = local_apply_if_finite(scene, 'contact_body_vertical_equilibrium_y_m', opts.ContactBodyVerticalZ);
scene = local_apply_if_finite(scene, 'contact_body_vertical_equilibrium_y_m', opts.ContactBodyVerticalY);
scene = local_apply_if_finite(scene, 'contact_normal_stiffness', opts.ContactNormalStiffness);
scene = local_apply_if_finite(scene, 'contact_normal_damping', opts.ContactNormalDamping);
scene = local_apply_if_finite(scene, 'contact_normal_transition_region_width', opts.ContactNormalTransitionWidth);
scene = local_apply_if_finite(scene, 'rl_sample_time_s', opts.RLSampleTime);
if strlength(string(opts.ControlMode)) > 0
    scene.control_mode = string(opts.ControlMode);
end
scene = local_rebuild_command_profile(scene);
end

function tf = local_is_scalar_or_nan(value)
tf = isempty(value) || ...
    (isnumeric(value) && isscalar(value) && (isfinite(value) || isnan(value)));
end

function scene = local_apply_if_finite(scene, fieldName, value)
if isnumeric(value) && isscalar(value) && isfinite(value)
    scene.(fieldName) = double(value);
end
end

function scene = local_rebuild_command_profile(scene)
stopTime = max(0.1, double(scene.t_stop));
scene.t_stop = stopTime;
throttleLevel = max(0.0, double(scene.target_throttle_level));
brakeLevel = max(0.0, double(scene.target_brake_level));
steerLevel = double(scene.target_steer_level);
brakeStartTime = min(stopTime, max(0.0, double(scene.brake_start_time_s)));

if throttleLevel <= 0.0 && brakeLevel <= 0.0 && abs(steerLevel) <= 0.0
    scene.command_t = [0 stopTime];
    scene.throttle_cmd = [0 0];
    scene.steer_cmd = [0 0];
    scene.brake_cmd = [0 0];
    return;
end

if brakeLevel <= 0.0
    rampTime = min(0.2, 0.05 * stopTime);
    if rampTime >= stopTime
        scene.command_t = [0 stopTime];
        scene.throttle_cmd = [0 throttleLevel];
        scene.steer_cmd = [0 steerLevel];
        scene.brake_cmd = [0 0];
    else
        scene.command_t = [0 rampTime stopTime];
        scene.throttle_cmd = [0 throttleLevel throttleLevel];
        scene.steer_cmd = [0 steerLevel steerLevel];
        scene.brake_cmd = [0 0 0];
    end
    return;
end

brakeRampEndTime = min(stopTime, brakeStartTime + min(0.2, 0.10 * stopTime));
if brakeStartTime <= 0.0
    scene.command_t = [0 brakeRampEndTime stopTime];
    scene.throttle_cmd = [0 0 0];
    scene.steer_cmd = [steerLevel steerLevel steerLevel];
    scene.brake_cmd = [0 brakeLevel brakeLevel];
elseif brakeRampEndTime >= stopTime
    scene.command_t = [0 brakeStartTime stopTime];
    scene.throttle_cmd = [throttleLevel 0 0];
    scene.steer_cmd = [steerLevel steerLevel steerLevel];
    scene.brake_cmd = [0 0 brakeLevel];
else
    scene.command_t = [0 brakeStartTime brakeRampEndTime stopTime];
    scene.throttle_cmd = [throttleLevel 0 0 0];
    scene.steer_cmd = [steerLevel steerLevel steerLevel steerLevel];
    scene.brake_cmd = [0 0 brakeLevel brakeLevel];
end
end

function nv = local_panel_to_name_value(panel)
fieldMap = { ...
    'surface_mu_left', 'SurfaceMuLeft'; ...
    'surface_mu_right', 'SurfaceMuRight'; ...
    'left_brake_capacity_scale', 'LeftBrakeCapacityScale'; ...
    'right_brake_capacity_scale', 'RightBrakeCapacityScale'; ...
    'longitudinal_grade_deg', 'LongitudinalGradeDeg'; ...
    'lateral_grade_deg', 'LateralGradeDeg'; ...
    'brake_level', 'BrakeLevel'; ...
    'brake_start_time_s', 'BrakeStartTime'; ...
    'throttle_level', 'ThrottleLevel'; ...
    'steer_level', 'SteerLevel'; ...
    'diff_brake_bias', 'DiffBrakeBias'; ...
    'road_step_height_m', 'RoadStepHeightM'; ...
    'joint_bump_height_m', 'JointBumpHeightM'; ...
    'base_rough_amp_m', 'BaseRoughAmpM'; ...
    'stop_time_s', 'StopTime'; ...
    'max_brake_torque_n_m', 'MaxBrakeTorqueNm'; ...
    'max_drive_torque_n_m', 'MaxDriveTorqueNm'; ...
    'initial_speed_mps', 'InitialSpeedMps'; ...
    'contact_body_vertical_equilibrium_y_m', 'ContactBodyVerticalY'; ...
    'contact_normal_stiffness', 'ContactNormalStiffness'; ...
    'contact_normal_damping', 'ContactNormalDamping'; ...
    'contact_normal_transition_region_width', 'ContactNormalTransitionWidth'; ...
    'control_mode', 'ControlMode'; ...
    'rl_sample_time_s', 'RLSampleTime'};

nv = {};
for idx = 1:size(fieldMap, 1)
    panelField = fieldMap{idx, 1};
    argName = fieldMap{idx, 2};
    if isfield(panel, panelField)
        nv(end+1:end+2) = {argName, panel.(panelField)};
    end
end
end
