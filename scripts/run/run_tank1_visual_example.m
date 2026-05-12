function simOut = run_tank1_visual_example(varargin)
%RUN_TANK1_VISUAL_EXAMPLE Initialize and simulate the flat-ground contact model.

if ~isempty(varargin) && isnumeric(varargin{1}) && isscalar(varargin{1})
    varargin(1) = [];
end

p = inputParser;
addParameter(p, 'StopTime', [], @(x) isempty(x) || (isscalar(x) && isnumeric(x) && x > 0));
addParameter(p, 'OpenModel', true, @(x) islogical(x) || isnumeric(x));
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

simOut = sim(modelName, 'StopTime', num2str(stopTime));
assignin('base', 'tank1VisualLastSimOut', simOut);

fprintf('MODEL=%s\n', modelPath);
fprintf('SCENE=%s\n', tank1Visual.scene.name);
fprintf('STOP_TIME=%.3f\n', stopTime);
end
