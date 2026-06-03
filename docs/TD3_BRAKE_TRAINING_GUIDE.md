# TD3 制动训练说明

本文档记录当前精简工程中可直接运行的 TD3 训练、保存和评估入口。

## 打开工程

推荐双击项目文件，或在 MATLAB 中打开：

```matlab
openProject("Tank1_Brake_Platform.prj")
```

工程启动后会自动加入相对路径，并打开：

```matlab
open_tank1_visual_brake_scene_panel()
```

## 通用多工况训练

推荐训练一个通用 TD3 agent：

```matlab
result = train_tank1_td3_brake_controller( ...
    'ScenarioSet','GeneralBrake', ...
    'RandomizeEpisodes',true, ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',500, ...
    'MaxStepsPerEpisode',120, ...
    'Plots','training-progress', ...
    'Verbose',true, ...
    'UseFastRestart',"on");
```

当使用 `ScenarioSet` 或 `RandomizeEpisodes=true` 时，每个 episode 会随机切换或扰动工况。随机项包括：

- 高附着、低附着、对开路面；
- 上坡、下坡；
- 对接路面、台阶、接缝凸起、不平整路面；
- 差速制动转向；
- 左右制动能力差异；
- 初始速度和停止时间附近的扰动。

随机多工况会改变 Simscape 接触摩擦参数，因此代码会自动关闭 Fast Restart。固定单工况训练仍可使用 Fast Restart。

## 单工况训练

用于快速调参或只验证某一个场景：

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

## 训练输出

训练完成后，主要结果在：

```matlab
result.agent
result.trainingStats
tank1TD3TrainingResult
tank1TD3Agent
```

`Episode Q0` 可以是负数。当前 reward 以惩罚速度、距离、横摆、侧偏和失稳为主，负 Q 值不代表失败。更重要的是看 `EpisodeReward`、`AverageReward` 是否上升，以及评估仿真中是否稳定停车。

## 保存训练结果

只保存 agent 和训练统计，不要保存整个 `result`：

```matlab
agent = result.agent;
trainingStats = result.trainingStats;

if exist('trained_tank1_td3_general_brake_agent.mat','file')
    delete('trained_tank1_td3_general_brake_agent.mat');
end

save('trained_tank1_td3_general_brake_agent.mat', ...
    'agent', 'trainingStats', '-v7.3');
```

加载：

```matlab
load('trained_tank1_td3_general_brake_agent.mat','agent');
assignin('base','tank1TD3Agent',agent);
```

## TD3 与 PID 评估

评估不是继续训练，而是固定测试集上比较 TD3 和 PID：

```matlab
report = evaluate_tank1_brake_controllers( ...
    'ScenarioSet','GeneralBrakeEval', ...
    'Controllers',["TD3","PID"], ...
    'InitialSpeedMps',8, ...
    'UseFastRestart',"off", ...
    'Plots',"summary");
```

主要看：

```matlab
report.summary
```

关键指标包括：

- `Stopped`：是否成功停车；
- `StopTime_s`：停车时间；
- `StopDistance_m`：停车距离；
- `FinalSpeed_mps`：最终速度；
- `MaxLateralOffset_m`：最大横向偏移；
- `MaxYawRate_radps`、`MaxPitchRate_radps`、`MaxRollRate_radps`：稳定性指标；
- `Unstable`：是否失稳。

单独绘图：

```matlab
plot_tank1_td3_pid_comparison(report);
```

或直接使用 base workspace 中最近一次评估结果：

```matlab
plot_tank1_td3_pid_comparison();
```
