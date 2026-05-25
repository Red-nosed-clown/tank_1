# TD3 制动控制训练与结果使用说明

本文说明如何在当前主模型 `tank1_visual_belt_contact_work.slx` 上进行 TD3 智能制动控制训练、运行训练后的控制策略，并查看制动性能指标。

## 1. 训练架构

当前训练对象不是简化模型，而是主动力学与场景模型：

```text
tank1_visual_belt_contact_work.slx
├─ VehicleDynamicsModel     # 车辆动力学、履带/轮系、接触地面
├─ RLBrakeController        # TD3 Agent、观测、奖励、终止条件
├─ DriveAndCommand          # 手动固定制动基线
└─ MonitorAndOutputs        # 姿态、速度、制动力等输出
```

RL 模式下：

- 不给驱动力矩；
- 通过 `InitialSpeedMps` 设置初始车速；
- TD3 Agent 输出左右两侧制动力矩；
- 奖励函数综合考虑制动距离、横摆角速度、俯仰、侧偏、制动平顺性和失稳终止。

## 2. 打开项目

先在 MATLAB 中打开项目：

```matlab
openProject("D:\MATLAB\anzhuang\bin\tank1\Tank1_Brake_Platform.prj")
```

如果函数找不到，可以手动加入路径：

```matlab
tank1_add_project_paths("D:\MATLAB\anzhuang\bin\tank1")
```

## 3. 构建训练环境

可以先单独创建环境和初始 TD3 Agent：

```matlab
[env, agent, scene] = tank1_create_rl_env( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'UseFastRestart','off');
```

主要参数：

- `Scene`：训练场景，例如 `Brake_HighMu_Flat`、`Brake_LowMu_Flat`、`Brake_SplitMu`。
- `InitialSpeedMps`：初始车速，单位 m/s。
- `StopTime`：单次仿真时长。
- `UseFastRestart`：调试时建议用 `'off'`，批量训练稳定后可改为 `'on'`。

## 4. 开始训练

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

正式训练可以提高回合数：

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

训练完成后，结果保存在：

```matlab
result.agent
tank1TD3TrainingResult
tank1TD3Agent
```

其中 `result.agent` 是本次训练后的控制策略。

## 5. 按训练后的策略运行

训练后不要重新创建新的 agent，应使用训练结束得到的 agent：

```matlab
agent = result.agent;
agent.UseExplorationPolicy = false;

[env, ~, scene] = tank1_create_rl_env( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'UseFastRestart','off');

simOut = sim(env, agent);
metrics = tank1_rl_metrics(simOut)
```

关键设置：

```matlab
agent.UseExplorationPolicy = false;
```

这表示使用训练后的确定性控制策略，而不是继续加入探索噪声。

## 6. 查看指标和对比曲线

训练后建议用固定制动基线和 TD3 策略做对比：

```matlab
results = evaluate_tank1_brake_strategies( ...
    'Scenes',["Brake_HighMu_Flat","Brake_LowMu_Flat","Brake_SplitMu"], ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'Agent',result.agent, ...
    'Plot',true);
```

运行后会生成：

```matlab
tank1BrakeStrategyResults
tank1BrakeStrategyTable
```

直接查看表格：

```matlab
tank1BrakeStrategyTable
```

或打开变量编辑器：

```matlab
openvar('tank1BrakeStrategyTable')
```

## 7. 指标含义

`tank1BrakeStrategyTable` 中主要指标如下：

- `StopDistance_m`：制动距离，越小越好。
- `MaxYawRate_radps`：最大横摆角速度，越小表示横摆稳定性越好。
- `MaxLateralOffset_m`：最大侧偏量，越小越好。
- `MeanDecel_mps2`：平均减速度，越大说明制动更强，但要结合稳定性判断。

单次仿真的完整指标结构：

```matlab
metrics = tank1_rl_metrics(simOut)
```

## 8. 保存和重新加载训练结果

训练完成后建议保存 agent：

```matlab
save("trained_tank1_td3_brake_agent.mat","agent","result")
```

下次使用时加载：

```matlab
load("trained_tank1_td3_brake_agent.mat","agent")
agent.UseExplorationPolicy = false;
```

然后可直接评估：

```matlab
results = evaluate_tank1_brake_strategies( ...
    'Scenes',["Brake_HighMu_Flat","Brake_LowMu_Flat","Brake_SplitMu"], ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'Agent',agent, ...
    'Plot',true);
```

## 9. 常见问题

如果提示 `tank1BrakeStrategyTable` 不存在，说明还没有成功运行：

```matlab
evaluate_tank1_brake_strategies(...)
```

如果训练效果不好，先不要直接增加复杂场景。建议顺序是：

1. 先训练 `Brake_HighMu_Flat`；
2. 再评估 `Brake_LowMu_Flat`；
3. 最后加入 `Brake_SplitMu`；
4. 根据指标调整奖励权重、训练回合数和初始速度范围。

