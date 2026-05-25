function results = evaluate_tank1_brake_strategies(varargin)
%EVALUATE_TANK1_BRAKE_STRATEGIES Compare fixed braking and TD3 braking.

p = inputParser;
addParameter(p, 'Scenes', ["Brake_HighMu_Flat","Brake_LowMu_Flat","Brake_SplitMu"], @(x) isstring(x) || iscellstr(x));
addParameter(p, 'InitialSpeedMps', 8.0, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'StopTime', 10.0, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'Agent', [], @(x) isempty(x) || isobject(x));
addParameter(p, 'Plot', true, @(x) islogical(x) && isscalar(x));
parse(p, varargin{:});
opts = p.Results;

scenes = string(opts.Scenes);
rows = struct([]);
for idx = 1:numel(scenes)
    sceneName = scenes(idx);
    baselineOut = run_tank1_visual_belt_contact_work( ...
        'Scene', sceneName, ...
        'InitialSpeedMps', opts.InitialSpeedMps, ...
        'StopTime', opts.StopTime, ...
        'OpenModel', false);
    rows(end+1).Strategy = "FixedBrake"; %#ok<AGROW>
    rows(end).Scene = sceneName;
    rows(end).Metrics = tank1_rl_metrics(baselineOut);

    [env, agent, rlScene] = tank1_create_rl_env( ...
        'Scene', sceneName, ...
        'InitialSpeedMps', opts.InitialSpeedMps, ...
        'StopTime', opts.StopTime, ...
        'UseFastRestart', "off");
    if ~isempty(opts.Agent)
        agent = opts.Agent;
    elseif evalin('base', 'exist(''tank1TD3Agent'', ''var'')') == 1
        agent = evalin('base', 'tank1TD3Agent');
    end
    agent.UseExplorationPolicy = false;
    maxSteps = max(1, ceil(double(rlScene.t_stop) / double(rlScene.rl_sample_time_s)));
    simOut = sim(env, agent, rlSimulationOptions(MaxSteps=maxSteps));
    rows(end+1).Strategy = "TD3"; %#ok<AGROW>
    rows(end).Scene = sceneName;
    rows(end).Metrics = tank1_rl_metrics(simOut);
end

results = rows;
assignin('base', 'tank1BrakeStrategyResults', results);
if opts.Plot
    tank1_rl_plot_report(results);
end
end
