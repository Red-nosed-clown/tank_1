function state = tank1_prepare_visual_belt_contact_work_model(modelName)
%TANK1_PREPARE_VISUAL_BELT_CONTACT_WORK_MODEL Prepare model callback data.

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

inputData = tank1_build_visual_drive_input_dataset(tank1Visual.scene);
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
