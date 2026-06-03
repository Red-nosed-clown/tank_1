function figures = plot_tank1_td3_pid_comparison(report, varargin)
%PLOT_TANK1_TD3_PID_COMPARISON Plot TD3 vs PID braking evaluation charts.
% 中文说明：把 evaluate_tank1_brake_controllers 输出的表格画成 TD3/PID 对比图。
%
% 用法：
%   plot_tank1_td3_pid_comparison(report)
%   plot_tank1_td3_pid_comparison()
%   plot_tank1_td3_pid_comparison('Plots',"summary")

if nargin > 0 && (ischar(report) || (isstring(report) && isscalar(report)))
    varargin = [{report}, varargin];
    report = [];
end

if nargin < 1 || isempty(report)
    if evalin('base', 'exist(''tank1BrakeControllerEvaluation'', ''var'')') ~= 1
        error('tank1:MissingEvaluationReport', ...
            ['No report was supplied and tank1BrakeControllerEvaluation was not found in base workspace. ', ...
            'Run evaluate_tank1_brake_controllers first, or pass its report output.']);
    end
    report = evalin('base', 'tank1BrakeControllerEvaluation');
end

p = inputParser;
addParameter(p, 'Controllers', ["TD3","PID"], @(x) ischar(x) || isstring(x) || iscellstr(x));
addParameter(p, 'Plots', "summary", @(x) ischar(x) || isstring(x));
addParameter(p, 'Visible', "on", @(x) ischar(x) || isstring(x));
parse(p, varargin{:});
opts = p.Results;

if istable(report)
    summary = report;
    runs = struct([]);
else
    summary = report.summary;
    if isfield(report, 'runs')
        runs = report.runs;
    else
        runs = struct([]);
    end
end

controllers = upper(string(opts.Controllers));
plotMode = lower(string(opts.Plots));
visibleMode = char(string(opts.Visible));
sceneLabels = unique(string(summary.Scene), 'stable');

figures = gobjects(0);
if plotMode == "none"
    return;
end

fig = figure('Name', 'TD3 vs PID Brake Metrics', 'Visible', visibleMode);
tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
local_grouped_bar(sceneLabels, controllers, summary, 'StopDistance_m', '停车距离', 'm');

nexttile;
local_grouped_bar(sceneLabels, controllers, summary, 'StopTime_s', '停车时间', 's');

nexttile;
local_grouped_bar(sceneLabels, controllers, summary, 'MaxLateralOffset_m', '最大横向偏移', 'm');

nexttile;
local_grouped_bar(sceneLabels, controllers, summary, 'FinalSpeed_mps', '最终速度', 'm/s');

figures(end+1) = fig;

if plotMode == "all" || plotMode == "speed"
    speedFig = local_plot_speed_curves(runs, controllers, visibleMode);
    if ~isempty(speedFig)
        figures(end+1) = speedFig;
    end
end
end

function local_grouped_bar(sceneLabels, controllers, summary, valueName, chartTitle, yLabelText)
values = local_metric_matrix(sceneLabels, controllers, summary, valueName);
x = categorical(sceneLabels);
x = reordercats(x, cellstr(sceneLabels));

bar(x, values);
title(chartTitle);
ylabel(yLabelText);
legend(controllers, 'Interpreter', 'none', 'Location', 'best');
xtickangle(35);
grid on;
end

function values = local_metric_matrix(sceneLabels, controllers, summary, valueName)
values = NaN(numel(sceneLabels), numel(controllers));
summaryScene = string(summary.Scene);
summaryController = upper(string(summary.Controller));

for sceneIdx = 1:numel(sceneLabels)
    for ctrlIdx = 1:numel(controllers)
        rowMask = summaryScene == sceneLabels(sceneIdx) & ...
            summaryController == controllers(ctrlIdx);
        if any(rowMask)
            rowIdx = find(rowMask, 1, 'first');
            values(sceneIdx, ctrlIdx) = summary.(valueName)(rowIdx);
        end
    end
end
end

function fig = local_plot_speed_curves(runs, controllers, visibleMode)
fig = gobjects(0);
if isempty(runs)
    return;
end

fig = figure('Name', 'TD3 vs PID Speed Curves', 'Visible', visibleMode);
hold on;
for idx = 1:numel(runs)
    controller = upper(string(runs(idx).controller));
    if ~any(controller == controllers)
        continue;
    end
    pose = runs(idx).metrics.pose;
    if isempty(pose.time) || size(pose.values, 2) < 6
        continue;
    end
    speed = hypot(pose.values(:,4), pose.values(:,6));
    plot(pose.time, speed, 'DisplayName', sprintf('%s-%s', ...
        runs(idx).scene.name, runs(idx).controller));
end
grid on;
xlabel('Time (s)');
ylabel('Speed (m/s)');
legend('Interpreter', 'none', 'Location', 'bestoutside');
end
