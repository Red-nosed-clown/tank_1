function out = run_tank1_brake_scene_demo(varargin)
%RUN_TANK1_BRAKE_SCENE_DEMO Run reduced-order and visual demo models together.

p = inputParser;
addParameter(p, 'Scene', "Brake_HighMu_Flat", @(x) ischar(x) || (isstring(x) && isscalar(x)) || isstruct(x));
addParameter(p, 'SceneOverride', struct(), @isstruct);
addParameter(p, 'RunReducedModel', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'RunVisualModel', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'OpenReducedModel', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'OpenVisualModel', true, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});
opts = p.Results;

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
tank1_add_project_paths(projectDir);

sceneArgs = local_expand_scene_override(opts.SceneOverride);
tank1ReducedOrder = tank1_reduced_order_example_init('Scene', opts.Scene, sceneArgs{:});
sceneStruct = tank1ReducedOrder.scene;

out = struct();
out.scene = sceneStruct;
out.reducedSimOut = [];
out.visualSimOut = [];

if opts.RunReducedModel
    out.reducedSimOut = run_tank1_reduced_order_example( ...
        'Scene', opts.Scene, ...
        'SceneOverride', opts.SceneOverride, ...
        'OpenModel', opts.OpenReducedModel, ...
        'StopTime', sceneStruct.t_stop);
end

if opts.RunVisualModel
    out.visualSimOut = run_tank1_visual_example( ...
        'Scene', sceneStruct, ...
        'OpenModel', opts.OpenVisualModel, ...
        'StopTime', sceneStruct.t_stop);
end

assignin('base', 'tank1BrakeSceneDemoLastRun', out);
end

function nv = local_expand_scene_override(sceneOverride)
nv = {};
if isempty(fieldnames(sceneOverride))
    return;
end

fieldMap = { ...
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

for idx = 1:size(fieldMap, 1)
    fieldName = fieldMap{idx, 1};
    argName = fieldMap{idx, 2};
    if isfield(sceneOverride, fieldName)
        nv(end+1:end+2) = {argName, sceneOverride.(fieldName)}; %#ok<AGROW>
    end
end
end
