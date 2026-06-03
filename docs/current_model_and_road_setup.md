# tank1_visual_belt_contact_work 当前模型与道路/控制架构说明

本文档记录当前主模型 `tank1_visual_belt_contact_work.slx` 的实际运行结构。当前项目已经集成可视化 Panel、轮式接触地面、TD3 智能制动控制、PID 基线控制器和 TD3/PID 对比评估。

## 1. 当前主模型

当前唯一主工作模型为：

```text
models/main/tank1_visual_belt_contact_work.slx
```

该模型集成：

- 车体与履带/轮系动力学；
- Simscape Multibody 轮式接触地面；
- 高附着、低附着、对开、坡道、对接、台阶、接缝、不平整等制动场景；
- Panel 场景应用和手动运行；
- TD3 智能制动控制器；
- PID 制动基线控制器；
- 姿态、速度、制动力矩和接触诊断输出；
- Multibody 三维可视化。

模型几何文件使用工程相对路径，例如：

```text
data/geometry/负重轮.STEP_默认_sldprt.STEP
```

换电脑时保持项目目录结构不变，并从 `.prj` 打开工程即可。

## 2. 顶层模型结构

当前顶层结构为：

```text
tank1_visual_belt_contact_work.slx
├─ ThrottleCmd / SteerCmd / BrakeCmd
├─ DriveAndComman
│  ├─ ManualTorqueLogic
│  ├─ RLBrakeController
│  ├─ PIDBrakeController
│  ├─ ManualRLSwitchL/R
│  └─ PIDSwitchL/R
├─ VehicleDynamicsModel
│  └─ VehicleRunningGear
│     ├─ GroundModel
│     │  ├─ RoadSurface        # 真实 Grid Surface 接触地面
│     │  └─ RoadVisualization  # 视觉辅助层
│     ├─ wheel / belt assemblies
│     └─ contact force blocks
└─ MonitorAndOutputs
```

控制模式由 `scene.control_mode` 决定：

| 模式 | 含义 |
| --- | --- |
| `"Manual"` | 使用外部输入命令和 `ManualTorqueLogic` |
| `"RLBrake"` | 使用 `RLBrakeController/TD3Agent` 输出左右制动力矩 |
| `"PIDBrake"` | 使用 `PIDBrakeController` 输出左右制动力矩，用于传统基线对比 |

## 3. 道路与接触地面

`RoadSurface` 是当前唯一真实接触地面，使用 Simscape Multibody 的 `Grid Surface`。几何数据来自：

```matlab
tank1Visual.road.surface_x_m
tank1Visual.road.surface_y_m
tank1Visual.road.surface_z_m
```

这里的 `surface_z_m` 是 `Grid Surface` 块局部坐标中的高度数据。经过 `RoadSurfaceFrame` 和 `GroundInterfaceFrame` 后，当前接触法向应与世界 `+Z` 对齐，重力应沿世界 `-Z`：

```matlab
[0 0 -tank1Visual.params.gravity]
```

车辆不依赖根部垂向支撑。`Body6DOFJoint` 的初始目标只用于装配位姿和初始速度，不作为坡道运动约束。

接触承载默认参数：

```matlab
contact_body_vertical_equilibrium_y_m = -0.160
contact_normal_stiffness = 5.0e4
contact_normal_damping = 8.0e3
contact_normal_transition_region_width = 5.0e-3
```

`GroundModel` 中 10 个 `Spatial Contact Force` 块输出接触诊断量：

```matlab
tank1ContactNormalForce
tank1ContactPenetrationDepth
tank1ContactSupportMetrics
```

判断接触是否正确时优先看接触法向力、穿透量、车体是否沿 `Z` 穿地，以及轮式接触点是否在轮胎下顶点闭合。`RoadVisualization` 只用于颜色层、标记和视觉辅助，不是第二套物理地面。

## 4. 场景系统

场景定义入口：

```matlab
scripts/scenarios/get_tank1_visual_scene.m
scripts/scenarios/make_tank1_visual_brake_scene.m
scripts/scenarios/tank1_general_brake_scenario_set.m
scripts/scenarios/tank1_sample_brake_training_scene.m
```

运行入口：

```matlab
scripts/run/apply_tank1_visual_brake_scene.m
scripts/run/run_tank1_visual_belt_contact_work.m
scripts/run/open_tank1_visual_brake_scene_panel.m
```

当前主要评估场景：

| 场景 | 中文含义 |
| --- | --- |
| `Brake_HighMu_Flat` | 高附着平路制动 |
| `Brake_LowMu_Flat` | 低附着平路制动 |
| `Brake_SplitMu` | 对开路面制动，左右附着不同 |
| `Brake_Uphill` | 上坡制动 |
| `Brake_Downhill` | 下坡制动 |
| `Brake_Docking_Road` | 对接路面制动 |
| `Brake_Step_Joint_Bump` | 台阶和接缝凸起制动 |
| `Diff_Brake_Turn` | 差速制动转向 |
| `Brake_Torque_Asymmetry` | 左右制动能力差异 |
| `Rough_Docking_Road` | 不平整对接路面 |

`make_tank1_visual_brake_scene.m` 支持运行时覆盖：

```matlab
'InitialSpeedMps'
'StopTime'
'ControlMode'
'RLSampleTime'
'SurfaceMuLeft'
'SurfaceMuRight'
'LeftBrakeCapacityScale'
'RightBrakeCapacityScale'
'LongitudinalGradeDeg'
'LateralGradeDeg'
'BrakeLevel'
'BrakeStartTime'
'ThrottleLevel'
'SteerLevel'
'DiffBrakeBias'
'RoadStepHeightM'
'JointBumpHeightM'
'BaseRoughAmpM'
'ContactBodyVerticalY'
'ContactBodyVerticalZ'
'ContactNormalStiffness'
'ContactNormalDamping'
'ContactNormalTransitionWidth'
```

## 5. 初始化脚本

核心初始化脚本：

```matlab
scripts/init/tank1_visual_belt_contact_work_init.m
```

该脚本生成：

```matlab
tank1Visual.scene
tank1Visual.params
tank1Visual.road
tank1Visual.drive
tank1Visual.rl
tank1Visual.pid
```

`tank1_prepare_visual_belt_contact_work_model.m` 负责设置模型工作区、重力、道路坐标、接触参数和外部输入 Dataset。

## 6. TD3 制动控制架构

主要脚本：

```matlab
scripts/rl/tank1_create_rl_env.m
scripts/rl/tank1_create_td3_agent.m
scripts/rl/tank1_rl_specs.m
scripts/rl/train_tank1_td3_brake_controller.m
```

RL 模式下：

- 不给驱动力矩；
- 使用 `InitialSpeedMps` 设置初始速度；
- 外部 `ThrottleCmd / SteerCmd / BrakeCmd` 置零；
- TD3 Agent 输出 `[leftBrakeTorque; rightBrakeTorque]`；
- 左右制动力矩经过限幅和变化率限制后进入 `VehicleDynamicsModel`。

通用多工况训练：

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

随机多工况会改变 Simscape 接触摩擦参数。由于这些参数不可在 Fast Restart 中调节，代码会自动强制关闭 Fast Restart。固定单工况训练仍可使用 Fast Restart。

## 7. TD3 观测、动作和奖励

动作空间：

```matlab
actInfo = rlNumericSpec([2 1])
```

动作含义：

```text
action(1): 左侧制动力矩 N*m
action(2): 右侧制动力矩 N*m
```

观测空间：

```matlab
obsInfo = rlNumericSpec([20 1])
```

观测包含：

- 速度、纵向速度、横向速度；
- 横摆、俯仰、滚转角速度相关项；
- 横向偏移；
- 左右制动力矩反馈；
- 左右附着系数；
- 纵向/横向坡度；
- 台阶高度、接缝凸起、粗糙度；
- 目标转向和差速制动偏置；
- 左右制动能力比例。

奖励函数以稳定制动为主，惩罚速度未下降、横摆误差、俯仰/滚转、侧向偏移、动作不平顺和制动距离。成功停车加奖励，失稳扣奖励。

终止条件包括：

- 车辆速度低于停止阈值；
- 侧偏过大；
- 横摆、俯仰或滚转角速度超过稳定性阈值。

## 8. PID 基线与评估

PID 基线控制器位于：

```text
DriveAndComman/PIDBrakeController
```

相关参数位于：

```matlab
tank1Visual.pid
```

PID 基线用于效果对比，不作为主要智能控制方案。评估入口：

```matlab
report = evaluate_tank1_brake_controllers( ...
    'ScenarioSet','GeneralBrakeEval', ...
    'Controllers',["TD3","PID"], ...
    'InitialSpeedMps',8, ...
    'UseFastRestart',"off", ...
    'Plots',"summary");
```

评估输出：

```matlab
report.summary
```

主要指标：

- `Stopped`：是否停车；
- `StopTime_s`：停车时间；
- `StopDistance_m`：停车距离；
- `FinalSpeed_mps`：最终速度；
- `MaxLateralOffset_m`：最大横向偏移；
- `MaxYawRate_radps`、`MaxPitchRate_radps`、`MaxRollRate_radps`：稳定性指标；
- `Unstable`：是否失稳。

绘图入口：

```matlab
plot_tank1_td3_pid_comparison(report)
plot_tank1_td3_pid_comparison('Plots',"all")
```

## 9. 保存训练后的 Agent

不要保存完整 `result`，因为其中包含环境和 Simulink 对象。推荐：

```matlab
agent = result.agent;
trainingStats = result.trainingStats;

save('trained_tank1_td3_general_brake_agent.mat', ...
    'agent', 'trainingStats', '-v7.3');
```

加载：

```matlab
load('trained_tank1_td3_general_brake_agent.mat','agent');
assignin('base','tank1TD3Agent',agent);
```

## 10. 如何运行当前项目

打开项目：

```matlab
openProject("Tank1_Brake_Platform.prj")
```

普通制动场景：

```matlab
simOut = run_tank1_visual_belt_contact_work( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'OpenModel',true);
```

构建 TD3 环境：

```matlab
[env, agent, scene] = tank1_create_rl_env( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'UseFastRestart','on');
```

## 11. 已验证状态

当前已完成并验证：

- 27 个 `File Solid` 几何路径已改为工程相对路径；
- 主模型 `SimulationCommand update` 通过；
- RL Agent block 可绑定 `tank1TD3Agent`；
- 闭环 TD3 环境可创建；
- 最小 RL 仿真可运行；
- 1 episode 训练烟测通过；
- 随机多工况训练会自动关闭 Fast Restart；
- TD3/PID 对比评估脚本可生成 `report.summary`；
- `plot_tank1_td3_pid_comparison` 绘图烟测通过；
- 新增和修改的 MATLAB 脚本通过 Code Analyzer 静态检查。

## 12. 当前注意事项

1. 当前 TD3 控制链路已经可训练，但 agent 性能取决于训练回合数和奖励收敛情况。
2. `Episode Q0` 可以为负，不能单独作为训练失败依据，应结合 `AverageReward` 和评估指标判断。
3. 随机多工况训练不能实际使用 Fast Restart，因为接触摩擦参数不可调。
4. 如果换电脑后几何丢失，优先检查是否通过 `.prj` 打开工程，以及 `data/geometry` 目录是否完整。
5. `RoadSurface` 仍是唯一真实接触地面，修改可视化层时不要改变物理接触边界。

## 13. 相关文档

项目启动和常用命令：

```text
README.md
```

TD3 训练详细说明：

```text
docs/TD3_BRAKE_TRAINING_GUIDE.md
```

贡献者说明：

```text
docs/AGENTS.md
```
