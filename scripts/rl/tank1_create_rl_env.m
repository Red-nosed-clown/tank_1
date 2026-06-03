function [env, agent, scene] = tank1_create_rl_env(varargin)
%TANK1_CREATE_RL_ENV Create the Simulink TD3 brake-control environment.
% 中文说明：按当前模型结构创建 RL 环境，默认不重连模型，只查找已有 TD3Agent。

p = inputParser;
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || isstring(x) || isstruct(x));
addParameter(p, 'ScenarioSet', "", @(x) ischar(x) || isstring(x));
addParameter(p, 'RandomizeEpisodes', false, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'InitialSpeedMps', 8.0, @(x) isnumeric(x) && isscalar(x) && x >= 0);
addParameter(p, 'StopTime', 10.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'UseFastRestart', "on", @(x) ischar(x) || isstring(x));
addParameter(p, 'InstallController', false, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'SavePreparedModel', false, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});
opts = p.Results;

projectDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);
local_clear_rl_package_shadowing_vars;

model = 'tank1_visual_belt_contact_work';
randomizedTraining = logical(opts.RandomizeEpisodes) || strlength(string(opts.ScenarioSet)) > 0;
useFastRestart = string(opts.UseFastRestart);
if randomizedTraining && strcmpi(useFastRestart, "on")
    warning('tank1:FastRestartDisabledForRandomScenes', ...
        ['UseFastRestart was forced off because randomized scenes change Simscape contact friction ', ...
        'parameters that are not tunable during Fast Restart.']);
    useFastRestart = "off";
end
if bdIsLoaded(model)
    try
        set_param(model, 'FastRestart', 'off');
    catch
    end
end

state = apply_tank1_visual_brake_scene( ...
    'Scene', opts.Scene, ...
    'ControlMode', "RLBrake", ...
    'InitialSpeedMps', opts.InitialSpeedMps, ...
    'ThrottleLevel', 0.0, ...
    'SteerLevel', 0.0, ...
    'BrakeLevel', 0.0, ...
    'StopTime', opts.StopTime, ...
    'OpenModel', false);
local_clear_rl_package_shadowing_vars;
if logical(opts.InstallController)
    tank1_install_rl_brake_controller;
end
tank1_prepare_visual_belt_contact_work_model(model);
if logical(opts.SavePreparedModel)
    save_system(model);
end
try
    set_param(model, 'FastRestart', char(useFastRestart));
catch
end

scene = state.scene;
tank1Visual = evalin('base', 'tank1Visual');
[obsInfo, actInfo] = tank1_rl_specs(tank1Visual);
agent = tank1_create_td3_agent(tank1Visual);
assignin('base', 'tank1TD3Agent', agent);
local_clear_rl_package_shadowing_vars;

agentBlock = local_find_rl_agent_block(model);
if strlength(agentBlock) == 0
    error('tank1:MissingRLAgentBlock', ...
        ['RL agent block named TD3Agent was not found under an RLBrakeController subsystem. ', ...
        'Keep the current RL wiring in the model, ', ...
        'or call tank1_create_rl_env(''InstallController'', true) once to install it.'], ...
        agentBlock);
end
env = rlSimulinkEnv(model, char(agentBlock), obsInfo, actInfo, 'UseFastRestart', char(useFastRestart));
if randomizedTraining
    scenarioSet = string(opts.ScenarioSet);
    if strlength(scenarioSet) == 0
        scenarioSet = "GeneralBrake";
    end
    env.ResetFcn = @(simIn) local_rl_reset_function(simIn, scene, scenarioSet, true, opts.InitialSpeedMps, opts.StopTime);
else
    env.ResetFcn = @(simIn) local_rl_reset_function(simIn, scene, "", false, opts.InitialSpeedMps, opts.StopTime);
end

set_param(model, ...
    'LoadExternalInput', 'on', ...
    'ExternalInput', 'tank1VisualBrakeCmdDS', ...
    'StopTime', num2str(scene.t_stop));
fprintf('RL_ENV_MODEL=%s\n', fullfile(paths.models.main, [model '.slx']));
fprintf('RL_AGENT_BLOCK=%s\n', agentBlock);
end

function agentBlock = local_find_rl_agent_block(model)
candidatePaths = string([ ...
    model + "/DriveAndComman/RLBrakeController/TD3Agent", ...
    model + "/DriveAndCommand/RLBrakeController/TD3Agent", ...
    model + "/RLBrakeController/TD3Agent"]);

for idx = 1:numel(candidatePaths)
    if getSimulinkBlockHandle(char(candidatePaths(idx))) >= 0
        agentBlock = candidatePaths(idx);
        return;
    end
end

matches = find_system(model, ...
    'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', ...
    'Name', 'TD3Agent');
matches = string(matches);
matches = matches(contains(matches, "/RLBrakeController/"));

if isempty(matches)
    agentBlock = "";
else
    agentBlock = matches(1);
end
end

function simIn = local_rl_reset_function(simIn, scene, scenarioSet, randomizeEpisodes, initialSpeedMps, stopTime)
% 每个 TD3 episode 开始前刷新场景和初始条件。
local_clear_rl_package_shadowing_vars;
if randomizeEpisodes
    scene = tank1_sample_brake_training_scene(scenarioSet, ...
        'InitialSpeedMps', initialSpeedMps, ...
        'StopTime', stopTime);
end
scene.control_mode = "RLBrake";
scene.target_throttle_level = 0.0;
scene.target_steer_level = 0.0;
scene.target_brake_level = 0.0;
scene.command_t = [0 scene.t_stop];
scene.throttle_cmd = [0 0];
scene.steer_cmd = [0 0];
scene.brake_cmd = [0 0];

assignin('base', 'tank1SceneOverride', scene);
tank1Visual = tank1_visual_belt_contact_work_init;
inputData = tank1_build_visual_drive_input_dataset(scene);
simIn = simIn.setVariable('tank1SceneOverride', scene);
simIn = simIn.setVariable('tank1Visual', tank1Visual);
simIn = simIn.setVariable('tank1VisualBrakeCmdDS', inputData);
simIn = simIn.setVariable('tank1NativeStraightCmdDS', inputData);
simIn = simIn.setModelParameter('StopTime', num2str(scene.t_stop));
end

function local_clear_rl_package_shadowing_vars()
% 避免 base workspace 变量遮蔽 Reinforcement Learning Toolbox 的 rl 包名。
reservedNames = ["rl", "blockparams", "maskData"];
for idx = 1:numel(reservedNames)
    varName = reservedNames(idx);
    if evalin('base', sprintf('exist(''%s'', ''var'')', varName)) == 1
        evalin('base', sprintf('clear(''%s'')', varName));
    end
end
end
