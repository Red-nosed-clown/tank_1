# TD3 制动训练说明

本文档只保留当前精简工程中仍可直接运行的 TD3 训练入口。

## 打开工程

推荐双击或在 MATLAB 中打开：

```matlab
openProject("Tank1_Brake_Platform.prj")
```

工程启动后会自动加入相对路径，并打开：

```matlab
open_tank1_visual_brake_scene_panel()
```

## 训练命令

小规模流程验证：

```matlab
result = train_tank1_td3_brake_controller( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',5, ...
    'MaxStepsPerEpisode',120, ...
    'Plots','training-progress', ...
    'Verbose',true);
```

正式训练可提高回合数：

```matlab
result = train_tank1_td3_brake_controller( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',200, ...
    'MaxStepsPerEpisode',120, ...
    'Plots','training-progress', ...
    'Verbose',true);
```

训练完成后，主要结果在：

```matlab
result.agent
tank1TD3TrainingResult
tank1TD3Agent
```

## 使用训练后的策略

```matlab
agent = result.agent;
agent.UseExplorationPolicy = false;

[env, ~, scene] = tank1_create_rl_env( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'UseFastRestart','on');

simOut = sim(env, agent);
```

## 保存训练结果

```matlab
agent = result.agent;
save("trained_tank1_td3_brake_agent.mat","agent","result")
```
