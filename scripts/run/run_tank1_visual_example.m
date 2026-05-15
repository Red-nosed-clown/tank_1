function simOut = run_tank1_visual_example(varargin)
%RUN_TANK1_VISUAL_EXAMPLE Initialize and simulate the rough docking-road contact model.

if ~isempty(varargin) && isnumeric(varargin{1}) && isscalar(varargin{1})
    varargin(1) = [];
end

p = inputParser;
addParameter(p, 'StopTime', [], @(x) isempty(x) || (isscalar(x) && isnumeric(x) && x > 0));
addParameter(p, 'OpenModel', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'Scene', [], @(x) isempty(x) || ischar(x) || (isstring(x) && isscalar(x)) || isstruct(x));
parse(p, varargin{:});
opts = p.Results;

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

modelPath = paths.files.mainModel;
modelName = 'tank1_visual_example';

if exist(modelPath, 'file') ~= 2
    error('tank1:MissingModel', 'Main model not found: %s', modelPath);
end

sceneOverrideState = local_push_scene_override(opts.Scene);
cleanupObj = onCleanup(@() local_restore_scene_override(sceneOverrideState)); %#ok<NASGU>

tank1_visual_example_init();
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end

if opts.OpenModel
    open_system(modelName);
end

tank1Visual = evalin('base', 'tank1Visual');
stopTime = opts.StopTime;
if isempty(stopTime)
    stopTime = tank1Visual.scene.t_stop;
end

in = Simulink.SimulationInput(modelName);
in = in.setModelParameter('StopTime', num2str(stopTime));
in = in.setExternalInput(local_build_drive_input_dataset(tank1Visual.scene));
simOut = sim(in);
simOut.tank1DriveCommand = local_build_drive_command_struct(tank1Visual.scene);
simOut.tank1BodyGroundSpeed = local_pose_to_ground_speed(simOut.tank1ContactPose);
simOut.tank1BodyEulerRPY = local_quaternion_to_euler_rpy(simOut.tank1BodyQuaternion);
assignin('base', 'tank1VisualLastSimOut', simOut);
assignin('base', 'tank1DriveCommand', simOut.tank1DriveCommand);
assignin('base', 'tank1BodyGroundSpeed', simOut.tank1BodyGroundSpeed);
assignin('base', 'tank1BodyEulerRPY', simOut.tank1BodyEulerRPY);

fprintf('MODEL=%s\n', modelPath);
fprintf('SCENE=%s\n', tank1Visual.scene.name);
fprintf('STOP_TIME=%.3f\n', stopTime);
end

function state = local_push_scene_override(sceneOverride)
state = struct('applied', false, 'existed', false, 'previous', [], 'varName', 'tank1SceneOverride');
if isempty(sceneOverride)
    return;
end

state.applied = true;
state.existed = evalin('base', sprintf('exist(''%s'',''var'')', state.varName)) == 1;
if state.existed
    state.previous = evalin('base', state.varName);
end
assignin('base', state.varName, sceneOverride);
end

function local_restore_scene_override(state)
if ~state.applied
    return;
end

if state.existed
    assignin('base', state.varName, state.previous);
else
    evalin('base', sprintf('if exist(''%s'',''var''), clear %s; end', state.varName, state.varName));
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
    'blockName', 'postprocess/tank1DriveCommand');
end

function speedStruct = local_pose_to_ground_speed(poseStruct)
poseValues = double(poseStruct.signals.values);
vx = poseValues(:, 4);
vz = poseValues(:, 6);
groundSpeed = hypot(vx, vz);

speedStruct = struct( ...
    'time', poseStruct.time, ...
    'signals', struct( ...
        'values', groundSpeed, ...
        'dimensions', 1), ...
    'blockName', 'postprocess/tank1BodyGroundSpeed');
end

function eulerStruct = local_quaternion_to_euler_rpy(quatStruct)
quatValues = double(quatStruct.signals.values);
quatNorm = sqrt(sum(quatValues.^2, 2));
validMask = quatNorm > eps;

quatValues(validMask, :) = quatValues(validMask, :) ./ quatNorm(validMask);
quatValues(~validMask, :) = repmat([1.0 0.0 0.0 0.0], sum(~validMask), 1);

w = quatValues(:, 1);
x = quatValues(:, 2);
y = quatValues(:, 3);
z = quatValues(:, 4);

rollRad = atan2(2.0 .* (w .* x + y .* z), 1.0 - 2.0 .* (x.^2 + y.^2));
pitchArg = 2.0 .* (w .* y - z .* x);
pitchArg = min(max(pitchArg, -1.0), 1.0);
pitchRad = asin(pitchArg);
yawRad = atan2(2.0 .* (w .* z + x .* y), 1.0 - 2.0 .* (y.^2 + z.^2));

eulerStruct = struct( ...
    'time', quatStruct.time, ...
    'signals', struct( ...
        'values', [rollRad, pitchRad, yawRad], ...
        'dimensions', 3), ...
    'blockName', 'postprocess/tank1BodyEulerRPY');
end
