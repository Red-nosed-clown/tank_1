function report = evaluate_tank1_brake_controllers(varargin)
%EVALUATE_TANK1_BRAKE_CONTROLLERS Compare TD3 and PID braking controllers.
% 中文说明：按固定工况集对比 TD3 与 PID，输出指标表格和曲线。

p = inputParser;
addParameter(p, 'ScenarioSet', "GeneralBrakeEval", @(x) ischar(x) || isstring(x));
addParameter(p, 'Controllers', ["TD3","PID"], @(x) ischar(x) || isstring(x) || iscellstr(x));
addParameter(p, 'InitialSpeedMps', 8.0, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'StopTime', NaN, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'UseFastRestart', "on", @(x) ischar(x) || isstring(x));
addParameter(p, 'Plots', "summary", @(x) ischar(x) || isstring(x));
parse(p, varargin{:});
opts = p.Results;

projectDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(projectDir, 'project'));
tank1_add_project_paths(projectDir);

controllers = upper(string(opts.Controllers));
sceneNames = tank1_general_brake_scenario_set(opts.ScenarioSet);
rows = {};
runData = struct([]);

if any(controllers == "PID")
    tank1_install_pid_brake_controller('SaveModel', false);
end

for sceneIdx = 1:numel(sceneNames)
    baseScene = get_tank1_visual_scene(sceneNames(sceneIdx));
    stopTime = local_pick_stop_time(opts.StopTime, baseScene.t_stop);
    for ctrlIdx = 1:numel(controllers)
        controller = controllers(ctrlIdx);
        state = apply_tank1_visual_brake_scene( ...
            'Scene', baseScene, ...
            'ControlMode', local_control_mode(controller), ...
            'InitialSpeedMps', opts.InitialSpeedMps, ...
            'ThrottleLevel', 0.0, ...
            'SteerLevel', 0.0, ...
            'BrakeLevel', 0.0, ...
            'StopTime', stopTime, ...
            'OpenModel', false);

        if controller == "TD3"
            local_ensure_td3_agent;
        end

        model = char(state.modelName);
        set_param(model, 'FastRestart', char(opts.UseFastRestart));
        simOut = sim(model, ...
            'StopTime', num2str(state.scene.t_stop), ...
            'LoadExternalInput', 'on', ...
            'ExternalInput', char(state.inputVariable), ...
            'ReturnWorkspaceOutputs', 'on');

        metrics = local_compute_metrics(simOut, state.scene);
        rows(end+1, :) = { ...
            string(state.scene.name), controller, metrics.stopped, metrics.stopTime_s, ...
            metrics.stopDistance_m, metrics.finalSpeed_mps, metrics.maxLateralOffset_m, ...
            metrics.maxYawRate_radps, metrics.maxPitchRate_radps, metrics.maxRollRate_radps, ...
            metrics.unstable}; %#ok<AGROW>
        runData(end+1).scene = state.scene; %#ok<AGROW>
        runData(end).controller = controller;
        runData(end).metrics = metrics;
    end
end

summary = cell2table(rows, 'VariableNames', { ...
    'Scene', 'Controller', 'Stopped', 'StopTime_s', 'StopDistance_m', ...
    'FinalSpeed_mps', 'MaxLateralOffset_m', 'MaxYawRate_radps', ...
    'MaxPitchRate_radps', 'MaxRollRate_radps', 'Unstable'});

report = struct( ...
    'summary', summary, ...
    'runs', runData, ...
    'scenarioSet', string(opts.ScenarioSet), ...
    'controllers', controllers);
assignin('base', 'tank1BrakeControllerEvaluation', report);
disp(summary);

plotMode = lower(string(opts.Plots));
if plotMode ~= "none"
    report.figures = plot_tank1_td3_pid_comparison(report, 'Plots', plotMode);
    assignin('base', 'tank1BrakeControllerEvaluation', report);
end
end

function mode = local_control_mode(controller)
switch upper(string(controller))
    case "TD3"
        mode = "RLBrake";
    case "PID"
        mode = "PIDBrake";
    otherwise
        error('tank1:UnknownController', 'Unknown controller: %s', controller);
end
end

function local_ensure_td3_agent()
if evalin('base', 'exist(''tank1TD3Agent'', ''var'')') == 1
    return;
end
if evalin('base', 'exist(''tank1Visual'', ''var'')') ~= 1
    tank1_visual_belt_contact_work_init;
end
tank1Visual = evalin('base', 'tank1Visual');
assignin('base', 'tank1TD3Agent', tank1_create_td3_agent(tank1Visual));
warning('tank1:UntrainedTD3Agent', ...
    'tank1TD3Agent was missing; an untrained TD3 agent was created for smoke evaluation.');
end

function stopTime = local_pick_stop_time(candidate, fallback)
if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate) && candidate > 0
    stopTime = double(candidate);
else
    stopTime = double(fallback);
end
end

function metrics = local_compute_metrics(simOut, scene)
pose = local_get_series(simOut, 'tank1ContactPose');
bodyRate = local_get_series(simOut, 'tank1BodyAngularVelocity');
drive = local_get_series(simOut, 'tank1ContactDrive');

metrics = struct();
metrics.pose = pose;
metrics.bodyRate = bodyRate;
metrics.drive = drive;
metrics.stopped = false;
metrics.stopTime_s = NaN;
metrics.stopDistance_m = NaN;
metrics.finalSpeed_mps = NaN;
metrics.maxLateralOffset_m = NaN;
metrics.maxYawRate_radps = NaN;
metrics.maxPitchRate_radps = NaN;
metrics.maxRollRate_radps = NaN;
metrics.unstable = true;

if isempty(pose.time) || size(pose.values, 2) < 6
    return;
end

speed = hypot(pose.values(:,4), pose.values(:,6));
stopMask = pose.time >= scene.rl_min_stop_time_s & speed <= scene.rl_stop_speed_threshold_mps;
stopIdx = find(stopMask, 1, 'first');
if ~isempty(stopIdx)
    metrics.stopped = true;
    metrics.stopTime_s = pose.time(stopIdx);
    metrics.stopDistance_m = pose.values(stopIdx, 1);
else
    metrics.stopTime_s = pose.time(end);
    metrics.stopDistance_m = pose.values(end, 1);
end
metrics.finalSpeed_mps = speed(end);
metrics.maxLateralOffset_m = max(abs(pose.values(:,3)));

if ~isempty(bodyRate.time) && size(bodyRate.values, 2) >= 3
    metrics.maxRollRate_radps = max(abs(bodyRate.values(:,1)));
    metrics.maxYawRate_radps = max(abs(bodyRate.values(:,2)));
    metrics.maxPitchRate_radps = max(abs(bodyRate.values(:,3)));
else
    metrics.maxRollRate_radps = NaN;
    metrics.maxYawRate_radps = NaN;
    metrics.maxPitchRate_radps = NaN;
end
metrics.unstable = metrics.maxLateralOffset_m >= 0.95 * 0.5 * scene.road_width || ...
    metrics.maxYawRate_radps > 1.25 || metrics.maxPitchRate_radps > 1.6 || ...
    metrics.maxRollRate_radps > 1.6;
end

function series = local_get_series(simOut, varName)
series = struct('time', [], 'values', []);
try
    raw = simOut.get(varName);
catch
    if evalin('base', sprintf('exist(''%s'', ''var'')', varName)) == 1
        raw = evalin('base', varName);
    else
        return;
    end
end

if isa(raw, 'timeseries')
    series.time = raw.Time(:);
    series.values = local_2d_values(raw.Data);
elseif isstruct(raw) && isfield(raw, 'time') && isfield(raw, 'signals')
    series.time = raw.time(:);
    series.values = local_2d_values(raw.signals.values);
end
end

function values = local_2d_values(values)
values = squeeze(double(values));
if isvector(values)
    values = values(:);
elseif size(values, 1) < size(values, 2) && size(values, 2) ~= 1
    values = values.';
end
end
