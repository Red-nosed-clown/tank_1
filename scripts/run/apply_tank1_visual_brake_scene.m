function state = apply_tank1_visual_brake_scene(varargin)
%APPLY_TANK1_VISUAL_BRAKE_SCENE Apply a braking scene to the visual belt model.
% 中文说明：Panel/TD3 共用的场景应用入口，负责加载当前项目主模型和外部输入。

p = inputParser;
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || (isstring(x) && isscalar(x)) || isstruct(x));
addParameter(p, 'ModelName', "tank1_visual_belt_contact_work", @(x) ischar(x) || (isstring(x) && isscalar(x)));
addParameter(p, 'OpenModel', true, @(x) islogical(x) || isnumeric(x));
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

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));
addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

modelName = char(opts.ModelName);
modelPath = fullfile(paths.models.main, [modelName '.slx']);
if exist(modelPath, 'file') == 0
    error('tank1:MissingModel', 'Model not found: %s', modelPath);
end

scene = make_tank1_visual_brake_scene(opts.Scene, ...
    'SurfaceMuLeft', opts.SurfaceMuLeft, ...
    'SurfaceMuRight', opts.SurfaceMuRight, ...
    'LeftBrakeCapacityScale', opts.LeftBrakeCapacityScale, ...
    'RightBrakeCapacityScale', opts.RightBrakeCapacityScale, ...
    'LongitudinalGradeDeg', opts.LongitudinalGradeDeg, ...
    'LateralGradeDeg', opts.LateralGradeDeg, ...
    'BrakeLevel', opts.BrakeLevel, ...
    'BrakeStartTime', opts.BrakeStartTime, ...
    'ThrottleLevel', opts.ThrottleLevel, ...
    'SteerLevel', opts.SteerLevel, ...
    'DiffBrakeBias', opts.DiffBrakeBias, ...
    'RoadStepHeightM', opts.RoadStepHeightM, ...
    'JointBumpHeightM', opts.JointBumpHeightM, ...
    'BaseRoughAmpM', opts.BaseRoughAmpM, ...
    'StopTime', opts.StopTime, ...
    'MaxBrakeTorqueNm', opts.MaxBrakeTorqueNm, ...
    'MaxDriveTorqueNm', opts.MaxDriveTorqueNm, ...
    'InitialSpeedMps', opts.InitialSpeedMps, ...
    'ContactBodyVerticalY', opts.ContactBodyVerticalY, ...
    'ContactBodyVerticalZ', opts.ContactBodyVerticalZ, ...
    'ContactNormalStiffness', opts.ContactNormalStiffness, ...
    'ContactNormalDamping', opts.ContactNormalDamping, ...
    'ContactNormalTransitionWidth', opts.ContactNormalTransitionWidth, ...
    'ControlMode', opts.ControlMode, ...
    'RLSampleTime', opts.RLSampleTime);

assignin('base', 'tank1SceneOverride', scene);

local_load_current_project_model(modelName, modelPath);

tank1_visual_belt_contact_work_init;

callbackState = tank1_prepare_visual_belt_contact_work_model(modelName);
set_param(modelName, ...
    'LoadExternalInput', 'on', ...
    'ExternalInput', callbackState.inputVariable, ...
    'StopTime', num2str(scene.t_stop));

if opts.OpenModel
    open_system(modelName);
end

state = struct( ...
    'modelName', string(modelName), ...
    'modelPath', string(modelPath), ...
    'scene', scene, ...
    'inputVariable', callbackState.inputVariable, ...
    'inputData', evalin('base', callbackState.inputVariable));

assignin('base', 'tank1VisualBrakeSceneState', state);
fprintf('MODEL=%s\n', modelPath);
fprintf('SCENE=%s\n', scene.name);
fprintf('STOP_TIME=%.3f\n', scene.t_stop);
fprintf('EXTERNAL_INPUT=%s\n', callbackState.inputVariable);
end

function tf = local_is_scalar_or_nan(value)
tf = isempty(value) || ...
    (isnumeric(value) && isscalar(value) && (isfinite(value) || isnan(value)));
end

function local_load_current_project_model(modelName, modelPath)
if ~bdIsLoaded(modelName)
    load_system(modelPath);
    return;
end

loadedPath = get_param(modelName, 'FileName');
if local_same_file(loadedPath, modelPath)
    if strcmp(get_param(modelName, 'Dirty'), 'off')
        close_system(modelName, 0);
        load_system(modelPath);
    end
    return;
end

if strcmp(get_param(modelName, 'Dirty'), 'on')
    error('tank1:LoadedModelPathMismatch', ...
        ['A dirty model named %s is already loaded from a different path:\n%s\n', ...
        'The project model is:\n%s\n', ...
        'Save or close the loaded model before applying the panel scene.'], ...
        modelName, loadedPath, modelPath);
end

close_system(modelName, 0);
load_system(modelPath);
end

function tf = local_same_file(pathA, pathB)
try
    fileA = char(java.io.File(pathA).getCanonicalPath());
    fileB = char(java.io.File(pathB).getCanonicalPath());
    tf = strcmpi(fileA, fileB);
catch
    tf = strcmpi(char(pathA), char(pathB));
end
end
