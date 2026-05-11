# Tank1 Brake Platform Overview

## 一句话理解

这个项目不是继续把 `Spatial Contact Force` 路面接触链无限扩展下去，而是：

**用 `tank1` 自身的三维 Multibody 几何做可视化本体，用参数化动力学核心做制动平台。**

## 打开后先看什么

1. `README.md`
2. `tank1_brake_platform.slx`
3. `tank1_brake_platform_init.m`
4. `get_tank1_brake_scenario.m`
5. `run_tank1_brake_scenario.m`

## 项目结构

- `tank1_brake_platform.slx`
  主模型。根部是 `x / y / z + yaw / pitch / roll` 六通道驱动，10 个代理负重轮继续承担左右履带角度可视化。
- `build_tank1_brake_platform.m`
  从 `tank1_proxy_drive.slx` 复制并重建主模型结构。
- `tank1_brake_platform_init.m`
  从 `tank1` 导入数据中提取质量、惯量、轮心、接地长度等参数，并装载选定场景。
- `get_tank1_brake_scenario.m`
  8 个典型制动场景。
- `tank1_brake_rhs.m` / `tank1_brake_outputs.m` / `tank1_brake_eval.m`
  参数化动力学核心。负责纵向、侧向、横摆、俯仰、侧倾、左右轮速与监控量计算。
- `run_tank1_brake_scenario.m`
  最直接的运行入口。适合日常切场景和快速回归。
- `tank1_proxy_drive.slx` / `tank1_proxy_contact.slx` / `tank1_proxy_contact_2sphere.slx`
  历史基线模型，用来回看从代理驱动到接触版的演进。
- `tank1_simscape_multibody.slx`
  XML 导入的原始几何模型。

## 主模型里各部分分别干什么

- 根部 6 个关节链
  驱动车体全局位置与姿态。
- `BrakeRHS`
  输出 14 个状态导数。
- `BrakeOutputs`
  输出位姿、左右轮角、`mu_left`、`mu_right`、`yaw_rate`、车速、扭矩、加速度等监控量。
- `State_*`
  动力学状态积分器。
- `MonitorScope` / `AttitudeScope`
  快速看制动过程和姿态变化。
- `BrakeMonitorLog` / `BrakeMotionLog`
  写工作区，便于后处理。

## 最常用的 3 个命令

```matlab
openProject(pwd)
build_tank1_brake_platform(1)
run_tank1_brake_scenario(7)
```

## 场景编号

1. `HighMu_Flat_MediumBrake`
2. `LowMu_Flat_MediumBrake`
3. `SplitMu_Flat_Brake`
4. `Downhill_HighMu_Brake`
5. `Uphill_HighMu_Brake`
6. `TransitionMu_Brake`
7. `DifferentialBrakeTurn`
8. `EmergencyBrake_HighMu`

## 典型工作流

1. 打开 `Tank1_Brake_Platform.prj`
2. 看 `README.md` 或 `PROJECT_OVERVIEW.md`
3. 执行 `build_tank1_brake_platform(1)` 确保模型是最新结构
4. 执行 `run_tank1_brake_scenario(场景号)`
5. 在模型中的显示器、Scope 和工作区日志里查看结果

## 当前边界

- 这是第一版混合式制动平台，不是高保真履带地面接触求解器。
- 当前重点是多场景、参数统一、三维姿态驱动、实时显示和快速迭代。
- 如果后续需要更细的轮地/履带地载荷分配，可以继续替换动力学核心，而不必推翻当前三维可视化本体。
