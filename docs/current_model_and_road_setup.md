# tank1_visual_belt_contact_work 当前模型与道路/控制架构说明

本文档记录当前主模型 `tank1_visual_belt_contact_work.slx` 的阶段状态。当前项目已经从单纯的动力学和场景建模，推进到基于 TD3 的智能制动稳定性控制训练与评估。

## 1. 当前主模型

当前唯一主工作模型为：

```text
models/main/tank1_visual_belt_contact_work.slx
```

该模型集成：

- 车体与履带/轮系动力学；
- Simscape Multibody 接触地面；
- 高附着、低附着、对开、坡道、对接、不平整等制动场景；
- 普通固定制动输入；
- TD3 智能制动控制器；
- 姿态、速度、制动力矩等输出记录；
- Multibody 三维可视化。

## 2. 顶层模型结构

当前顶层结构为：

```text
tank1_visual_belt_contact_work.slx
├─ VehicleDynamicsModel
│  └─ VehicleRunningGear
│     ├─ GroundModel
│     │  ├─ RoadSurface        # 真实 Grid Surface 接触地面
│     │  └─ RoadVisualization  # 视觉辅助层
│     ├─ wheel / belt assemblies
│     └─ WheelTorqueDistribution
├─ DriveAndCommand            # 固定制动/人工输入基线
├─ RLBrakeController          # TD3 观测、奖励、终止与制动力输出
├─ ManualRLSwitchL/R          # Manual 与 RL 制动力通道切换
└─ MonitorAndOutputs
```

`RLControlEnable` 使用：

```matlab
1 - tank1Visual.rl.enabled
```

当 `scene.control_mode = "Manual"` 时，模型使用 `DriveAndCommand`；当 `scene.control_mode = "RLBrake"` 时，模型使用 `RLBrakeController` 输出的左右制动力矩。

## 3. 道路与接触地面

`RoadSurface` 是当前唯一真实接触地面，使用 Simscape Multibody 的 `Grid Surface`。几何数据来自：

```matlab
tank1Visual.road.surface_x_m
tank1Visual.road.surface_y_m
tank1Visual.road.surface_z_m
```

这里的 `surface_z_m` 是 `Grid Surface` 块局部坐标中的高度数据。经过 `RoadSurfaceFrame` 和 `GroundInterfaceFrame` 后，当前接触法向应与世界 `+Z` 对齐，重力应沿世界 `-Z`。

兼容旧逻辑的别名仍然保留：

```matlab
tank1Visual.road.grid_x_m
tank1Visual.road.grid_y_m
tank1Visual.road.grid_z_m
```

`RoadVisualization` 只用于视觉显示，例如左右附着颜色层、对接区域、参考条纹等，不应作为第二套物理地面理解。

当前主判据不是 CAD 可视坐标名，而是“重力方向、地面法向、6DOF 日志轴”三者必须一致。`SimulationEnvironment/Mechanism Configuration` 的重力当前为：

```matlab
[0 0 -tank1Visual.params.gravity]
```

因此车辆不再依赖根部垂向支撑。`Body6DOFJoint` 的初始目标仅用于设置装配位姿，不作为运动约束。当前接触支撑诊断主要看接触法向力、穿透量、车体 `Pz/Vz` 趋势和轮式接触点是否在轮胎下顶点闭合。

接触承载当前处于标定阶段，默认短仿真参数为：

```matlab
contact_body_vertical_equilibrium_y_m = -0.160
contact_normal_stiffness = 5.0e4
contact_normal_damping = 8.0e3
contact_normal_transition_region_width = 5.0e-3
```

`GroundModel` 中 10 个 `Spatial Contact Force` 块已经输出接触诊断量：

```matlab
tank1ContactNormalForce
tank1ContactPenetrationDepth
tank1ContactSupportMetrics
```

长时间直线和坡道仿真前，应先运行 1-2 秒短仿真确认垂向接触稳定。判断标准应以接触法向力、穿透量、车体是否沿 `Z` 穿地，以及轮式接触点是否在轮胎下顶点闭合为准，而不是只看视觉上轮子是否贴地。

左右驱动轮轴是镜像装配。当前手动前进油门在控制层输出左右同号负扭矩；进入物理轮轴前，左右物理分配相对早期版本整体取反，并保留右侧镜像。因此直线前进时，日志中应看到类似 `[-300 -300 60 -60]`：前两个是左右控制命令，后两个是左右每轮物理扭矩。

可视接触对齐方面，轮胎接触代理点云必须与车轮转动轴同轴；当前点云为绕局部车轮轴的一圈，不再加入高度偏置。贴地高度应通过接触帧或初始车身高度调整，不能通过偏移点云圆心解决。

## 4. 场景系统

场景定义入口：

```matlab
scripts/scenarios/get_tank1_visual_scene.m
scripts/scenarios/make_tank1_visual_brake_scene.m
```

运行入口：

```matlab
scripts/run/apply_tank1_visual_brake_scene.m
scripts/run/run_tank1_visual_belt_contact_work.m
scripts/run/open_tank1_visual_brake_scene_panel.m
```

当前主要场景：

| 场景 | 中文含义 | 说明 |
| --- | --- | --- |
| `Brake_HighMu_Flat` | 高附着平路制动 | 基准训练场景 |
| `Brake_LowMu_Flat` | 低附着平路制动 | 泛化验证场景 |
| `Brake_SplitMu` | 对开路面制动 | 左右附着不同 |
| `Brake_Uphill` | 上坡制动 | 纵向正坡度 |
| `Brake_Downhill` | 下坡制动 | 纵向负坡度 |
| `Brake_Docking_Road` | 对接路面制动 | 台阶和接缝凸起 |
| `Diff_Brake_Turn` | 差速制动转向 | 左右扭矩差异 |
| `Rough_Docking_Road` | 不平整对接路面 | hills 地形缩放 |

`make_tank1_visual_brake_scene.m` 支持运行时覆盖：

```matlab
'InitialSpeedMps'
'StopTime'
'ControlMode'
'RLSampleTime'
'SurfaceMuLeft'
'SurfaceMuRight'
'LongitudinalGradeDeg'
'BrakeLevel'
'ThrottleLevel'
'SteerLevel'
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

该脚本负责生成：

```matlab
tank1Visual.scene
tank1Visual.road
tank1Visual.drive
tank1Visual.rl
```

其中 `tank1Visual.rl` 包含 RL 控制所需参数，例如采样时间、初始速度、停止速度阈值、最大侧偏限制、路面附着、坡度和制动力矩变化率限制。

## 6. TD3 制动控制架构

RL 控制安装脚本：

```matlab
scripts/rl/tank1_install_rl_brake_controller.m
```

环境创建脚本：

```matlab
scripts/rl/tank1_create_rl_env.m
```

TD3 Agent 创建脚本：

```matlab
scripts/rl/tank1_create_td3_agent.m
```

训练入口：

```matlab
scripts/rl/train_tank1_td3_brake_controller.m
```

RL 模式下的控制逻辑：

- 不给驱动力矩；
- 使用 `InitialSpeedMps` 设置初始速度；
- 手动 `ThrottleCmd / SteerCmd / BrakeCmd` 置零；
- TD3 Agent 输出 `[leftBrakeTorque; rightBrakeTorque]`；
- 左右制动力矩经过限幅和变化率限制后进入 `VehicleDynamicsModel`；
- 训练目标由制动距离、横摆角速度、俯仰、侧偏、制动平顺性和稳定终止条件共同构成。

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
obsInfo = rlNumericSpec([12 1])
```

观测包含速度、纵向/横向速度、横摆角速度、俯仰角速度、侧偏、左右制动力矩、左右附着系数和坡度等信息。

奖励函数当前采用稳定性优先思路，惩罚：

- 速度未下降；
- 横摆角速度过大；
- 俯仰/滚转变化过大；
- 侧向偏移过大；
- 左右制动力矩差异过大；
- 制动距离过长。

终止条件包括：

- 车辆速度低于停止阈值；
- 侧偏过大；
- 横摆或俯仰角速度超过稳定性阈值。

## 8. 如何运行当前项目

打开项目：

```matlab
openProject("D:\MATLAB\anzhuang\bin\tank1\Tank1_Brake_Platform.prj")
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
    'UseFastRestart','off');
```

开始训练：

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

使用训练后的策略运行：

```matlab
agent = result.agent;
agent.UseExplorationPolicy = false;
simOut = sim(env, agent);
```

## 9. 结果和指标

当前精简交付版不再保留独立评估/报表脚本。训练结果主要从 `train_tank1_td3_brake_controller` 返回的 `result`、训练进度窗口、模型 `logsout` 和工作区中的仿真输出读取。

建议关注的主要指标：

- `StopDistance_m`：制动距离；
- `MaxYawRate_radps`：最大横摆角速度；
- `MaxLateralOffset_m`：最大侧偏量；
- `MeanDecel_mps2`：平均减速度；
- 制动力矩变化率：用于判断制动动作是否过于抖动。

## 10. 已验证状态

当前已完成并验证：

- 主模型 `SimulationCommand update` 通过；
- RL Agent block 可绑定 `tank1TD3Agent`；
- 闭环 TD3 环境可创建；
- 最小 RL 仿真可运行；
- 1 episode 训练烟测通过；
- 新增和修改的 MATLAB 脚本通过 Code Analyzer 静态检查。

## 11. 当前注意事项

1. 当前 TD3 控制链路已经可训练，但默认 agent 未经过充分训练，不能直接代表最终控制效果。
2. 建议先在 `Brake_HighMu_Flat` 上训练，再用 `Brake_LowMu_Flat` 和 `Brake_SplitMu` 做泛化验证。
3. 若训练曲线不收敛，应优先调整奖励权重、训练回合数、初始速度范围和终止条件。
4. Multibody 可视化仍用于辅助检查车身三维姿态、道路接触和失稳工况。
5. `RoadSurface` 仍是唯一真实接触地面，修改可视化层时不要改变物理接触边界。

## 12. 相关文档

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
AGENTS.md
```
