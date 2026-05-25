function [env, agent, scene] = tank1_create_rl_env(varargin)
%TANK1_CREATE_RL_ENV Create the Simulink TD3 brake-control environment.

p = inputParser;
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || isstring(x) || isstruct(x));
addParameter(p, 'InitialSpeedMps', 8.0, @(x) isnumeric(x) && isscalar(x) && x >= 0);
addParameter(p, 'StopTime', 10.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'UseFastRestart', "on", @(x) ischar(x) || isstring(x));
parse(p, varargin{:});
opts = p.Results;

projectDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

model = 'tank1_visual_belt_contact_work';
tank1_install_rl_brake_controller;
state = apply_tank1_visual_brake_scene( ...
    'Scene', opts.Scene, ...
    'ControlMode', "RLBrake", ...
    'InitialSpeedMps', opts.InitialSpeedMps, ...
    'ThrottleLevel', 0.0, ...
    'SteerLevel', 0.0, ...
    'BrakeLevel', 0.0, ...
    'StopTime', opts.StopTime, ...
    'OpenModel', false);

scene = state.scene;
tank1Visual = evalin('base', 'tank1Visual');
[obsInfo, actInfo] = tank1_rl_specs(tank1Visual);
agent = tank1_create_td3_agent(tank1Visual);
assignin('base', 'tank1TD3Agent', agent);

agentBlock = [model '/RLBrakeController/TD3Agent'];
env = rlSimulinkEnv(model, agentBlock, obsInfo, actInfo, 'UseFastRestart', char(opts.UseFastRestart));
env.ResetFcn = @(simIn) tank1_rl_reset_function(simIn, scene);

set_param(model, ...
    'LoadExternalInput', 'on', ...
    'ExternalInput', 'tank1VisualBrakeCmdDS', ...
    'StopTime', num2str(scene.t_stop));
fprintf('RL_ENV_MODEL=%s\n', fullfile(paths.models.main, [model '.slx']));
fprintf('RL_AGENT_BLOCK=%s\n', agentBlock);
end

