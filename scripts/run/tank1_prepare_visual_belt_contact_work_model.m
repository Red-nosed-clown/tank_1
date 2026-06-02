function state = tank1_prepare_visual_belt_contact_work_model(modelName)
%TANK1_PREPARE_VISUAL_BELT_CONTACT_WORK_MODEL Prepare model callback data.
% 中文说明：模型 InitFcn/Panel/TD3 共用的准备脚本，设置重力、道路坐标和接触参数。

if nargin < 1 || isempty(modelName)
    modelName = bdroot;
end
modelName = char(modelName);

if evalin('base', 'exist(''tank1Visual'', ''var'')') == 1
    tank1Visual = evalin('base', 'tank1Visual');
else
    tank1_visual_belt_contact_work_init;
    tank1Visual = evalin('base', 'tank1Visual');
end

inputData = local_build_visual_drive_input_dataset(tank1Visual.scene);
assignin('base', 'tank1VisualBrakeCmdDS', inputData);
assignin('base', 'tank1NativeStraightCmdDS', inputData);

state = struct( ...
    'modelName', string(modelName), ...
    'scene', tank1Visual.scene, ...
    'inputVariable', 'tank1VisualBrakeCmdDS');

if ~bdIsLoaded(modelName)
    return;
end

local_prepare_model_workspace(modelName, tank1Visual.scene);
local_set_mechanism_gravity(modelName);
local_set_road_surface_frame(modelName);
tank1_apply_contact_tuning(modelName, tank1Visual.scene);
local_enable_running_gear_paths(modelName);
end

function local_prepare_model_workspace(modelName, scene)
mw = get_param(modelName, 'ModelWorkspace');
local_assign_if_missing(mw, 'tank1UseNativeRubberTrack', false);
local_assign_if_missing(mw, 'tank1NativeStraightThrottle', scene.target_throttle_level);
local_assign_if_missing(mw, 'tank1NativeStraightStopTime', scene.t_stop);
end

function local_assign_if_missing(modelWorkspace, varName, defaultValue)
try
    getVariable(modelWorkspace, varName);
catch
    assignin(modelWorkspace, varName, defaultValue);
end
end

function local_set_mechanism_gravity(modelName)
try
    gravityBlock = Simulink.ID.getFullName([modelName ':4']);
catch
    gravityBlock = "";
end

if strlength(string(gravityBlock)) == 0 || getSimulinkBlockHandle(gravityBlock) < 0
    match = find_system(modelName, ...
        'LookUnderMasks', 'all', ...
        'FollowLinks', 'on', ...
        'Name', 'Mechanism Configuration');
    if isempty(match)
        warning('tank1:MissingMechanismConfiguration', ...
            'Unable to find Mechanism Configuration block for gravity setup.');
        return;
    end
    gravityBlock = match{1};
end

% Ground/world Z is up in the wheel-contact model, so gravity must point -Z.
set_param(gravityBlock, 'GravityVector', '[0 0 -tank1Visual.params.gravity]');
end

function local_set_road_surface_frame(modelName)
try
    roadFrameBlock = Simulink.ID.getFullName([modelName ':2001']);
catch
    roadFrameBlock = "";
end

if strlength(string(roadFrameBlock)) == 0 || getSimulinkBlockHandle(roadFrameBlock) < 0
    match = find_system(modelName, ...
        'LookUnderMasks', 'all', ...
        'FollowLinks', 'on', ...
        'Name', 'RoadSurfaceFrame');
    if isempty(match)
        warning('tank1:MissingRoadSurfaceFrame', ...
            'Unable to find RoadSurfaceFrame block for z-up contact setup.');
        return;
    end
    roadFrameBlock = match{1};
end

% Grid Surface uses local Z as its height/normal axis. The GroundInterface
% frame rotates the running gear by -90 deg about X, so surface +Z must map
% to GroundFrame -Y to become world +Z. The previous +Y mapping flipped the
% contact normal and made the wheel top point the effective contact point.
set_param(roadFrameBlock, ...
    'RotationMethod', 'AlignedAxes', ...
    'FollAlignAxisA', '+Z', ...
    'BaseAlignAxisA', '-Y', ...
    'FollAlignAxisB', '+X', ...
    'BaseAlignAxisB', '+X');
end

function local_enable_running_gear_paths(modelName)
try
    runningGearPath = Simulink.ID.getFullName([modelName ':81']);
catch
    runningGearPath = [modelName '/VehicleDynamicsModel/VehicleRunningGear'];
end

local_set_commented_if_exists(runningGearPath, 'GroundModel', 'off');
local_set_commented_if_exists(runningGearPath, 'Roller2GroundContact', 'off');
local_set_commented_if_exists(runningGearPath, '驱动', 'off');
end

function local_set_commented_if_exists(parentPath, blockName, value)
match = find_system(parentPath, 'SearchDepth', 1, 'Name', blockName);
if isempty(match)
    return;
end
set_param(match{1}, 'Commented', value);
end

function inputData = local_build_visual_drive_input_dataset(scene)
% 根据场景命令生成模型 ExternalInput 使用的 Dataset。
timeVec = double(scene.command_t(:));
throttleCmd = double(scene.throttle_cmd(:));
steerCmd = double(scene.steer_cmd(:));
brakeCmd = double(scene.brake_cmd(:));

sampleCount = numel(timeVec);
if numel(throttleCmd) ~= sampleCount || ...
        numel(steerCmd) ~= sampleCount || ...
        numel(brakeCmd) ~= sampleCount
    error('tank1:InvalidDriveCommand', ...
        'Drive command vectors must share the same length as scene.command_t.');
end

inputData = Simulink.SimulationData.Dataset;
inputData = addElement(inputData, timeseries(throttleCmd, timeVec), 'ThrottleCmd');
inputData = addElement(inputData, timeseries(steerCmd, timeVec), 'SteerCmd');
inputData = addElement(inputData, timeseries(brakeCmd, timeVec), 'BrakeCmd');
end
