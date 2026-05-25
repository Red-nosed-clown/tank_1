# Tank1 制动稳定性仿真与 TD3 控制项目

本项目当前只保留一个主工作模型：

```text
models/main/tank1_visual_belt_contact_work.slx
```

该模型集成了坦克车体、履带/轮系、接触地面、制动场景、三维可视化和 TD3 智能制动控制。当前工作重点是：在已完成动力学模型和场景建模的基础上，开展制动稳定性控制策略训练与评估。

## 1. 打开项目

在 MATLAB 命令行运行：

```matlab
openProject("D:\MATLAB\anzhuang\bin\tank1\Tank1_Brake_Platform.prj")
```

如果路径没有自动加载，执行：

```matlab
tank1_add_project_paths("D:\MATLAB\anzhuang\bin\tank1")
```

## 2. 运行普通制动场景

运行主模型并打开 Simulink：

```matlab
simOut = run_tank1_visual_belt_contact_work( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'OpenModel',true);
```

打开场景参数面板：

```matlab
open_tank1_visual_brake_scene_panel()
```

常用场景包括：

```text
Brake_HighMu_Flat
Brake_LowMu_Flat
Brake_SplitMu
Brake_Uphill
Brake_Downhill
Brake_DifferentialTurn
Brake_RoughDocking
```

## 3. 构建 TD3 训练环境

TD3 模式下不输入驱动力矩，而是通过初始速度启动，智能体输出左右两侧制动力矩：

```matlab
[env, agent, scene] = tank1_create_rl_env( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'UseFastRestart','off');
```

## 4. 开始训练

先做小规模训练确认流程：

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

流程稳定后再增加回合数，例如：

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

训练后的 agent 可以从这里取得：

```matlab
agent = result.agent;
```

也会同步保存到 base workspace：

```matlab
tank1TD3Agent
tank1TD3TrainingResult
```

## 5. 按训练后的策略运行

训练完成后使用训练好的 agent，不要重新创建新的随机 agent：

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

`UseExplorationPolicy = false` 表示使用训练后的确定性策略运行。

## 6. 查看指标和对比曲线

对比固定制动和 TD3 策略：

```matlab
results = evaluate_tank1_brake_strategies( ...
    'Scenes',["Brake_HighMu_Flat","Brake_LowMu_Flat","Brake_SplitMu"], ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'Agent',agent, ...
    'Plot',true);
```

运行后查看表格：

```matlab
tank1BrakeStrategyTable
```

或打开变量编辑器：

```matlab
openvar('tank1BrakeStrategyTable')
```

主要指标：

- `StopDistance_m`：制动距离，越小越好。
- `MaxYawRate_radps`：最大横摆角速度，越小越稳定。
- `MaxLateralOffset_m`：最大侧偏量，越小越好。
- `MeanDecel_mps2`：平均减速度，越大说明制动更强，但要结合稳定性判断。

## 7. 保存训练结果

训练完成后建议保存：

```matlab
save("trained_tank1_td3_brake_agent.mat","agent","result")
```

下次使用：

```matlab
load("trained_tank1_td3_brake_agent.mat","agent")
agent.UseExplorationPolicy = false;
```

## 8. 项目结构

```text
tank1_visual_belt_contact_work.slx
├─ VehicleDynamicsModel     # 动力学、履带/轮系、接触地面
├─ DriveAndCommand          # 固定制动/人工输入基线
├─ RLBrakeController        # TD3 观测、奖励、终止和制动力输出
└─ MonitorAndOutputs        # 姿态、速度、制动力等输出
```

重要目录：

- `models/main/`：主 Simulink 模型。
- `scripts/init/`：初始化车体、履带、道路和工作区变量。
- `scripts/scenarios/`：制动和道路场景定义。
- `scripts/run/`：普通场景运行、面板、输入数据准备。
- `scripts/rl/`：TD3 环境、agent、训练、评估和指标脚本。
- `docs/`：中文说明和当前工作记录。

## 9. 详细说明

TD3 训练和结果使用的详细中文说明见：

```text
docs/TD3_BRAKE_TRAINING_GUIDE.md
```

当前模型与道路/接触设置说明见：

```text
docs/current_model_and_road_setup.md
```
