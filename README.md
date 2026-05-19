# Tank1 Visual Dynamics Project

## 项目用途

这是一个面向车辆/履带车辆动力学建模的阶段性工程，用于演示和继续扩展以下能力：

- 单一 `Grid Surface` 不平整地面
- 车体 `6-DOF` 运动骨架
- `10` 个轮地接触点
- 左右侧驱动/制动扭矩输入
- 位姿、四元数、角速度和 `roll/pitch/yaw` 输出

当前版本适合作为“模型结构与接口”的展示版本，不是最终完成标定的高保真整车模型。
同时当前仓库已经补充了一个固定步长的 `reduced-order` 制动动力学模型，
用于快速场景迭代和后续实时/HIL接口预留。

## 建模假设

本工程当前采用的目标口径是：

- `履带车外形 + 轮式等效接地动力学简化模型`

为避免误解，当前模型边界明确如下：

- 履带几何主要用于三维外形显示，不作为真实履带链节动力学模型使用
- 整车接地动力学采用 `10` 个等效轮式接触点近似，不建立真实履带链节循环、张紧和啮合
- 转向采用左右侧差速驱动/制动的等效方式，不建立独立转向轮机构
- 当前模型重点是整车骨架、接地接口、输入输出和动画展示，不追求真实履带系统的高保真还原

## 快速开始

1. 打开工程：`Tank1_Brake_Platform.prj`
2. 运行脚本：`run_tank1_visual_example()`
3. 主模型：`models/main/tank1_visual_example.slx`

如果要进入 reduced-order 制动模型，可运行：

- `run_tank1_reduced_order_example()`
- `open_tank1_reduced_order_panel()`
- `run_tank1_brake_scene_demo()`

如果要直接进入三维动画三视图配置流程，可运行：

- `open_tank1_visual_three_view()`

## 主要文件

- `models/main/tank1_visual_example.slx`
  当前主模型。
- `models/main/tank1_reduced_order_brake.slx`
  固定步长 reduced-order 多自由度制动模型。
- `scripts/run/run_tank1_visual_example.m`
  初始化并运行仿真，同时输出姿态角、地面速度和驾驶命令后处理量。
- `scripts/run/run_tank1_reduced_order_example.m`
  运行 reduced-order 制动模型并输出 HIL 预留量摘要。
- `scripts/run/open_tank1_reduced_order_panel.m`
  打开场景与参数配置对话框，并将参数写回 reduced-order 工作区配置。
- `scripts/run/run_tank1_brake_scene_demo.m`
  用同一场景顺序运行 reduced-order 模型与 3D visual 模型。
- `scripts/run/validate_tank1_visual_example.m`
  运行标准验证场景并输出通过情况与关键指标。
- `scripts/run/validate_tank1_reduced_order_example.m`
  运行 reduced-order 制动场景验证集。
- `scripts/run/open_tank1_visual_three_view.m`
  运行模型并输出 `Mechanics Explorer` 三视图相机配置指引。
- `scripts/init/tank1_visual_example_init.m`
  组织车辆参数、地面参数和接触点分组信息。
- `scripts/init/tank1_reduced_order_example_init.m`
  组织 reduced-order 场景向量、参数向量和面板默认值。
- `scripts/scenarios/get_tank1_visual_scene.m`
  路面几何和 `throttle/steer/brake` 场景命令定义，支持 visual 与 brake 场景。
- `data/imported/tank1_simscape_multibody_DataFile.m`
  由导入几何生成的基础多体数据。
- `docs/VALIDATION_GUIDE.md`
  visual 模型与 reduced-order 模型的验证入口和通过标准说明。
- `docs/THREE_VIEW_GUIDE.md`
  三维动画的跟车/俯视/侧视相机配置说明。
- `docs/REDUCED_ORDER_GUIDE.md`
  reduced-order 制动模型、场景面板和联动演示入口说明。
- `docs/USER_MANUAL.md`
  详细中文使用文档，覆盖功能范围、目录结构、运行步骤、场景配置、输出结果和演示流程。

## 当前模型结构

顶层主要由以下部分组成：

- `SimulationEnvironment`
- `DriveAndCommand`
- `GroundModel`
- `VehicleDynamicsModel`
- `MonitorAndOutputs`

当前结构要点：

- 地面为一个共享 `Grid Surface`
- 车体根部已切换为 `6-DOF Joint`
- 驱动链已改为 `ThrottleCmd / SteerCmd / BrakeCmd` 驾驶指令接口，再映射为左右侧扭矩
- `VehicleDynamicsModel` 当前已分为 `BodyAssembly`、`DriveTorqueDistribution`、`BodyStateOutputs` 和 `VehicleRunningGear`
- `VehicleRunningGear` 当前已分为 `BodyGeometryAssembly`、`SuspensionAssembly`、`WheelsetAssembly`、`GroundAndContactAssembly`、`VisualizationAnchors`、`WheelTorqueDistribution`
- `MonitorAndOutputs` 当前可直接查看位置、速度、扭矩、驾驶命令和车体角速度
- 运行脚本会输出 `tank1ContactPose`、`tank1BodyQuaternion`、`tank1BodyAngularVelocity`、`tank1BodyEulerRPY`、`tank1BodyGroundSpeed`、`tank1DriveCommand`
- `VisualizationAnchors` 当前额外提供了 `CamFollow_*`、`CamTop_*`、`CamSide_*` 三组 3D 相机参考点，供 `Mechanics Explorer` 动态相机使用
- 验证场景当前覆盖直线行驶、差速命令扭矩分配、制动响应和不平路面响应
- reduced-order 模型当前覆盖 `Brake_HighMu_Flat`、`Brake_LowMu_Flat`、`Brake_SplitMu`、`Brake_Uphill`、`Brake_Downhill`、`Brake_Docking_Road`、`Diff_Brake_Turn`
- reduced-order 模型输出 `tank1ReducedState`、`tank1ReducedHil`、`tank1ReducedRoadInfo`，适合后续控制器/台架通讯对接

## 当前边界

- 悬架与接触参数仍处于迭代阶段
- `root_support` 已改成带缩放系数的过渡支撑，默认较原始值小幅弱化，并可继续下调
- 该版本重点是建模框架、参数接口和地面接触方案，不代表最终动力学精度
- 主动轮、拖带轮和履带当前主要承担外形与装配表达，不代表真实履带接地承载分配

## 建议查看顺序

1. `README.md`
2. `docs/PROJECT_OVERVIEW.md`
3. `docs/USER_MANUAL.md`
4. `docs/THREE_VIEW_GUIDE.md`
5. `docs/REDUCED_ORDER_GUIDE.md`
6. `docs/VALIDATION_GUIDE.md`
7. `models/main/tank1_visual_example.slx`
8. `models/main/tank1_reduced_order_brake.slx`
9. `scripts/run/run_tank1_visual_example.m`
10. `scripts/run/run_tank1_reduced_order_example.m`
11. `scripts/run/open_tank1_reduced_order_panel.m`
12. `scripts/run/open_tank1_visual_three_view.m`
13. `scripts/run/validate_tank1_visual_example.m`
14. `scripts/run/validate_tank1_reduced_order_example.m`
