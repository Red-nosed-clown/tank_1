# Tank1 Brake Platform

## 打开工程

交付后保持当前目录结构不变，直接双击项目根目录下的工程文件：

```text
Tank1_Brake_Platform.prj
```

工程启动后会自动切到项目根目录、加载相对路径，并弹出可视化面板：

```matlab
open_tank1_visual_brake_scene_panel()
```

也可以在 MATLAB 命令行中进入项目根目录后打开：

```matlab
openProject("Tank1_Brake_Platform.prj")
```

模型几何文件使用工程相对路径：

```text
data/geometry
```

换电脑时只要保持 `models/`、`scripts/`、`data/`、`project/` 的相对目录结构不变即可。

## 使用 Panel 运行模型

工程启动后面板会自动打开。常用操作：

```text
Apply      应用当前场景参数并更新模型
Run        应用当前场景参数并运行仿真
Open Model 打开 Simulink 主模型
```

如果面板被关闭，可以重新运行：

```matlab
open_tank1_visual_brake_scene_panel()
```

## 使用 TD3 训练

通用多工况训练推荐使用：

```matlab
result = train_tank1_td3_brake_controller( ...
    'ScenarioSet','GeneralBrake', ...
    'RandomizeEpisodes',true, ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',500, ...
    'MaxStepsPerEpisode',120, ...
    'UseFastRestart',"on");
```

随机多工况会在 episode 间改变附着、坡度、不平路和左右制动能力。由于 Simscape 接触摩擦参数不可在 Fast Restart 中调节，代码会自动把 Fast Restart 强制关闭。

如果只训练单一固定工况，可以使用 Fast Restart：

```matlab
result = train_tank1_td3_brake_controller( ...
    'Scene','Brake_HighMu_Flat', ...
    'RandomizeEpisodes',false, ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',50, ...
    'MaxStepsPerEpisode',120, ...
    'UseFastRestart',"on");
```

## 保存和加载 Agent

训练完成后只保存 agent 和训练统计，不要保存整个 `result`，因为其中包含环境和 Simulink 对象。

```matlab
agent = result.agent;
trainingStats = result.trainingStats;

if exist('trained_tank1_td3_general_brake_agent.mat','file')
    delete('trained_tank1_td3_general_brake_agent.mat');
end

save('trained_tank1_td3_general_brake_agent.mat', ...
    'agent', 'trainingStats', '-v7.3');
```

下次使用：

```matlab
load('trained_tank1_td3_general_brake_agent.mat','agent');
assignin('base','tank1TD3Agent',agent);
```

## TD3 与 PID 对比

先确保 base workspace 中有训练好的 `tank1TD3Agent`，然后运行：

```matlab
report = evaluate_tank1_brake_controllers( ...
    'ScenarioSet','GeneralBrakeEval', ...
    'Controllers',["TD3","PID"], ...
    'InitialSpeedMps',8, ...
    'UseFastRestart',"off", ...
    'Plots',"summary");
```

只画已有评估结果：

```matlab
plot_tank1_td3_pid_comparison(report);
```

如果 `report` 已经保存到 base workspace 的 `tank1BrakeControllerEvaluation`，也可以直接运行：

```matlab
plot_tank1_td3_pid_comparison();
```
