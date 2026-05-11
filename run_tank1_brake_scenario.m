function simOut = run_tank1_brake_scenario(scenarioId, varargin)
%RUN_TANK1_BRAKE_SCENARIO Build/init and simulate a selected brake case.

if nargin < 1 || isempty(scenarioId)
    scenarioId = 1;
end

p = inputParser;
addParameter(p, 'StopTime', [], @(x) isempty(x) || (isscalar(x) && isnumeric(x) && x > 0));
addParameter(p, 'Rebuild', false, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'OpenModel', true, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});
opts = p.Results;

projectDir = fileparts(mfilename('fullpath'));
modelPath = fullfile(projectDir, 'tank1_brake_platform.slx');
modelName = 'tank1_brake_platform';

addpath(projectDir);

if opts.Rebuild || exist(modelPath, 'file') ~= 2
    build_tank1_brake_platform(scenarioId);
else
    tank1_brake_platform_init(scenarioId);
    if ~bdIsLoaded(modelName)
        load_system(modelPath);
    end
end

if opts.OpenModel
    open_system(modelName);
end

tank1Brake = evalin('base', 'tank1Brake');
stopTime = opts.StopTime;
if isempty(stopTime)
    stopTime = tank1Brake.scenario.t_stop;
end

simOut = sim(modelName, 'StopTime', num2str(stopTime));
assignin('base', 'tank1BrakeLastSimOut', simOut);

fprintf('SCENARIO=%d %s\n', tank1Brake.scenario.id, tank1Brake.scenario.name);
fprintf('STOP_TIME=%.3f\n', stopTime);
end
