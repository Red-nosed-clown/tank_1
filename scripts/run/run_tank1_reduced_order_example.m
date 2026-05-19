function simOut = run_tank1_reduced_order_example(varargin)
%RUN_TANK1_REDUCED_ORDER_EXAMPLE Initialize and simulate the reduced-order model.

if ~isempty(varargin) && isnumeric(varargin{1}) && isscalar(varargin{1})
    varargin(1) = [];
end

p = inputParser;
addParameter(p, 'StopTime', [], @(x) isempty(x) || (isscalar(x) && isnumeric(x) && x > 0));
addParameter(p, 'OpenModel', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || (isstring(x) && isscalar(x)) || isstruct(x));
addParameter(p, 'SceneOverride', struct(), @isstruct);
parse(p, varargin{:});
opts = p.Results;

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

modelPath = fullfile(paths.models.main, 'tank1_reduced_order_brake.slx');
modelName = 'tank1_reduced_order_brake';
if exist(modelPath, 'file') ~= 2
    error('tank1:MissingReducedModel', 'Reduced-order model not found: %s', modelPath);
end

sceneArgs = local_expand_scene_override(opts.SceneOverride);
tank1ReducedOrder = tank1_reduced_order_example_init('Scene', opts.Scene, sceneArgs{:});

if ~bdIsLoaded(modelName)
    load_system(modelPath);
end
if opts.OpenModel
    open_system(modelName);
end

stopTime = opts.StopTime;
if isempty(stopTime)
    stopTime = tank1ReducedOrder.scene.t_stop;
end

in = Simulink.SimulationInput(modelName);
in = in.setModelParameter('StopTime', num2str(stopTime));
in = in.setExternalInput(local_build_drive_input_dataset(tank1ReducedOrder.scene));
simOut = sim(in);
simOut.tank1ReducedOrder = tank1ReducedOrder;
simOut.tank1ReducedCommand = local_build_drive_command_struct(tank1ReducedOrder.scene);
simOut.tank1ReducedSummary = local_build_summary(simOut);

assignin('base', 'tank1ReducedOrderLastSimOut', simOut);
assignin('base', 'tank1ReducedCommand', simOut.tank1ReducedCommand);
assignin('base', 'tank1ReducedSummary', simOut.tank1ReducedSummary);

fprintf('MODEL=%s\n', modelPath);
fprintf('SCENE=%s\n', tank1ReducedOrder.scene.name);
fprintf('STOP_TIME=%.3f\n', stopTime);
end

function nv = local_expand_scene_override(sceneOverride)
nv = {};
if isempty(fieldnames(sceneOverride))
    return;
end

map = { ...
    'surface_mu_left', 'SurfaceMuLeft'; ...
    'surface_mu_right', 'SurfaceMuRight'; ...
    'grade_longitudinal_deg', 'LongitudinalGradeDeg'; ...
    'grade_lateral_deg', 'LateralGradeDeg'; ...
    'target_brake_level', 'BrakeLevel'; ...
    'target_throttle_level', 'ThrottleLevel'; ...
    'target_steer_level', 'SteerLevel'; ...
    'diff_brake_bias', 'DiffBrakeBias'; ...
    'dock_step_height_m', 'RoadStepHeightM'; ...
    'joint_bump_height_m', 'JointBumpHeightM'; ...
    'base_rough_amp_m', 'BaseRoughAmpM'; ...
    't_stop', 'StopTime'; ...
    'reduced_order_sample_time_s', 'SampleTime'};

for idx = 1:size(map, 1)
    fieldName = map{idx, 1};
    argName = map{idx, 2};
    if isfield(sceneOverride, fieldName)
        nv(end+1:end+2) = {argName, sceneOverride.(fieldName)}; %#ok<AGROW>
    end
end
end

function inputData = local_build_drive_input_dataset(scene)
timeVec = double(scene.command_t(:));
throttleCmd = double(scene.throttle_cmd(:));
steerCmd = double(scene.steer_cmd(:));
brakeCmd = double(scene.brake_cmd(:));

sampleCount = numel(timeVec);
if numel(throttleCmd) ~= sampleCount || numel(steerCmd) ~= sampleCount || numel(brakeCmd) ~= sampleCount
    error('tank1:InvalidDriveCommand', ...
        'Drive command vectors must share the same length as scene.command_t.');
end

inputData = Simulink.SimulationData.Dataset;
inputData = addElement(inputData, timeseries(throttleCmd, timeVec), 'ThrottleCmd');
inputData = addElement(inputData, timeseries(steerCmd, timeVec), 'SteerCmd');
inputData = addElement(inputData, timeseries(brakeCmd, timeVec), 'BrakeCmd');
end

function commandStruct = local_build_drive_command_struct(scene)
timeVec = double(scene.command_t(:));
commandValues = [ ...
    double(scene.throttle_cmd(:)), ...
    double(scene.steer_cmd(:)), ...
    double(scene.brake_cmd(:))];

commandStruct = struct( ...
    'time', timeVec, ...
    'signals', struct( ...
        'values', commandValues, ...
        'dimensions', 3), ...
    'blockName', 'postprocess/tank1ReducedCommand');
end

function summary = local_build_summary(simOut)
hil = local_signal_matrix(simOut.tank1ReducedHil);
state = local_signal_matrix(simOut.tank1ReducedState);
road = local_signal_matrix(simOut.tank1ReducedRoadInfo);

summary = struct();
summary.final_speed_mps = hil(end, 1);
summary.final_yaw_rate_radps = hil(end, 2);
summary.final_pitch_rad = hil(end, 3);
summary.final_roll_rad = hil(end, 4);
summary.final_left_track_speed_radps = hil(end, 5);
summary.final_right_track_speed_radps = hil(end, 6);
summary.final_left_brake_torque_n_m = hil(end, 7);
summary.final_right_brake_torque_n_m = hil(end, 8);
summary.peak_speed_mps = max(hil(:, 1));
summary.peak_abs_yaw_rate_radps = max(abs(hil(:, 2)));
summary.peak_abs_pitch_rad = max(abs(hil(:, 3)));
summary.peak_abs_roll_rad = max(abs(hil(:, 4)));
summary.peak_left_brake_torque_n_m = max(hil(:, 7));
summary.peak_right_brake_torque_n_m = max(hil(:, 8));
summary.peak_brake_torque_split_n_m = max(abs(hil(:, 7) - hil(:, 8)));
summary.final_world_x_m = state(end, 1);
summary.final_world_y_m = state(end, 2);
summary.final_yaw_rad = state(end, 3);
summary.scene_id = road(end, 1);
summary.mu_left = road(end, 2);
summary.mu_right = road(end, 3);
summary.grade_long_deg = road(end, 4);
summary.grade_lat_deg = road(end, 5);
summary.road_height_m = road(end, 6);
end

function values = local_signal_matrix(signalStruct)
values = double(signalStruct.signals.values);
values = squeeze(values);
signalWidth = double(signalStruct.signals.dimensions(1));
if isvector(values)
    values = reshape(values, [], signalWidth);
    return;
end

if size(values, 1) == signalWidth
    values = values.';
end
end
