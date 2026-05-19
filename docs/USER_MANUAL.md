# Tank1 使用文档

## 1. 文档目的

本文档用于说明 `tank1` 工程当前已经实现的功能、各目录和文件的作用、模型运行方法、场景配置方式、输出结果含义，以及建议的演示和验证流程。

本文档覆盖两个核心模型：

- `models/main/tank1_visual_example.slx`
  三维可视化模型，重点用于动画展示、姿态观察和场景直观演示。
- `models/main/tank1_reduced_order_brake.slx`
  降阶实时模型，重点用于典型制动场景分析、集总参数设置、实时/HIL 接口预留。

## 2. 当前模型定位

### 2.1 总体口径

当前工程按以下口径理解和验收：

- `履带车外形 + 轮式等效接地动力学简化模型`

也就是说：

- 履带几何主要用于三维外形显示
- 接地动力学采用 `10` 个等效轮式接触点近似
- 转向采用左右侧差速驱动/制动的等效方式
- 当前目标是场景、接口、参数化、动画展示和实时计算能力，不是高保真履带链节动力学

### 2.2 两个模型的分工

#### 三维可视化模型

- 模型文件：`models/main/tank1_visual_example.slx`
- 主要用途：三维动画展示、姿态观察、地面接触演示、场景直观说明
- 主要特点：有三维几何外形，适合在 `Mechanics Explorer` 中查看车体运动

#### 降阶实时模型

- 模型文件：`models/main/tank1_reduced_order_brake.slx`
- 主要用途：典型制动场景分析、参数化研究、固定步长实时仿真、后续 HIL/控制器联调接口预留
- 主要特点：采用集总参数和离散动力学实现，计算量更低，适合实时运行

## 3. 当前已经满足的功能

### 3.1 典型制动场景模型

当前已经支持以下典型场景：

- 高附平路制动 `Brake_HighMu_Flat`
- 低附平路制动 `Brake_LowMu_Flat`
- 分路附着制动 `Brake_SplitMu`
- 上坡制动 `Brake_Uphill`
- 下坡制动 `Brake_Downhill`
- 对接路面制动 `Brake_Docking_Road`
- 差速制动转向 `Diff_Brake_Turn`

当前场景可以配置或覆盖的主要参数包括：

- 左右路面附着系数
- 纵坡角
- 横坡角
- 油门强度
- 制动强度
- 转向/差速强度
- 差速制动偏置
- 台阶高度
- 接缝扰动高度
- 路面粗糙度幅值
- 仿真时长
- 采样时间

### 3.2 多自由度降阶实时模型

当前降阶模型已覆盖以下主要运动自由度或状态：

- 纵向运动
- 侧向等效运动
- 横摆运动
- 俯仰运动
- 侧倾运动
- 左右等效履带转速状态

当前已支持的集总参数设置包括：

- 车辆质量
- 转动惯量 `Ixx/Iyy/Izz`
- 半履带距
- 等效接地长度
- 最大驱动扭矩
- 最大制动扭矩
- 俯仰等效悬架刚度/阻尼
- 侧倾等效悬架刚度/阻尼

### 3.3 动态可视化展示

当前已具备以下展示能力：

- `Mechanics Explorer` 三维动画显示
- 跟车、俯视、侧视三组相机参考点
- 车身姿态、速度、驾驶命令、角速度监视
- 降阶模型中的速度、横摆率、俯仰角、侧倾角、左右制动力矩、场景参数显示

### 3.4 后续 HIL/控制验证接口预留

当前已经整理好的输出包括：

- 车速
- 横摆率
- 俯仰角
- 侧倾角
- 左右等效履带转速
- 左右制动力矩
- 路面附着和坡度信息

这些输出已经足够作为后续台架联调或控制器输入输出定义的基础。

## 4. 目录说明

### 4.1 顶层目录

- `data`
  导入的基础几何与质量数据。
- `docs`
  项目说明、三视图说明、验证说明、降阶模型说明和本文档。
- `models`
  主模型和降阶模型所在目录。
- `project`
  工程路径、启动脚本和快捷方式配置。
- `scripts`
  初始化、场景定义、运行入口、验证入口等脚本。

### 4.2 关键文件

- `README.md`
  项目总入口。
- `docs/PROJECT_OVERVIEW.md`
  项目总体概览。
- `docs/THREE_VIEW_GUIDE.md`
  三维动画视角配置说明。
- `docs/REDUCED_ORDER_GUIDE.md`
  降阶模型入口与输出说明。
- `docs/VALIDATION_GUIDE.md`
  验证场景和通过标准说明。
- `models/main/tank1_visual_example.slx`
  三维可视化模型。
- `models/main/tank1_reduced_order_brake.slx`
  降阶实时制动模型。
- `scripts/scenarios/get_tank1_visual_scene.m`
  场景定义脚本，visual 和 braking 场景共用。
- `scripts/run/run_tank1_visual_example.m`
  三维模型运行入口。
- `scripts/run/open_tank1_visual_three_view.m`
  三维动画三视角配置入口。
- `scripts/run/run_tank1_reduced_order_example.m`
  降阶模型运行入口。
- `scripts/run/open_tank1_reduced_order_panel.m`
  降阶模型场景和参数配置界面入口。
- `scripts/run/run_tank1_brake_scene_demo.m`
  同一场景下同时运行降阶模型和三维模型。
- `scripts/run/validate_tank1_visual_example.m`
  三维模型验证入口。
- `scripts/run/validate_tank1_reduced_order_example.m`
  降阶模型验证入口。

## 5. 快速开始

### 5.1 打开工程

在 MATLAB 中执行：

```matlab
openProject('D:\MATLAB\anzhuang\bin\tank1\Tank1_Brake_Platform.prj');
```

### 5.2 运行三维可视化模型

```matlab
run_tank1_visual_example();
```

作用：

- 初始化 visual 模型参数
- 加载当前场景输入
- 运行三维可视化模型
- 生成姿态、速度、驾驶命令等后处理输出

### 5.3 运行降阶实时模型

```matlab
run_tank1_reduced_order_example();
```

作用：

- 初始化降阶模型参数
- 加载典型制动场景
- 运行 fixed-step 降阶动力学模型
- 输出速度、姿态、制动力矩和场景摘要

### 5.4 打开降阶模型场景/参数界面

```matlab
open_tank1_reduced_order_panel();
```

作用：

- 选择预设场景
- 修改集总参数和场景参数
- 将设置写回工作区
- 可选地打开模型或直接运行仿真

### 5.5 同一场景下联动运行两个模型

```matlab
run_tank1_brake_scene_demo();
```

作用：

- 用统一场景定义驱动降阶模型
- 用同一场景定义驱动三维可视化模型
- 便于做“实时指标 + 三维动画”的对照演示

### 5.6 打开三维动画三视角入口

```matlab
open_tank1_visual_three_view();
```

作用：

- 运行 visual 模型
- 打开 `Mechanics Explorer`
- 提示你如何配置跟车、俯视、侧视相机

## 6. 三维可视化模型使用说明

### 6.1 模型作用

`tank1_visual_example.slx` 用于：

- 展示车辆三维运动
- 展示轮式等效接地和地面接触
- 查看车辆姿态变化
- 进行场景直观演示

### 6.2 运行命令

```matlab
simOut = run_tank1_visual_example();
```

可选参数示例：

```matlab
simOut = run_tank1_visual_example('Scene', 'Straight_Flat', 'OpenModel', false);
simOut = run_tank1_visual_example('StopTime', 10);
```

### 6.3 visual 模型常用场景

- `Straight_Flat`
  直线行驶场景
- `Differential_Command`
  差速命令场景
- `Brake_Stop`
  制动减速场景
- `Rough_Docking_Road`
  对接/不平整路面场景

### 6.4 visual 模型主要输出

运行后工作区会得到：

- `tank1VisualLastSimOut`
  最后一轮仿真的 `SimulationOutput`
- `tank1DriveCommand`
  驾驶命令时序
- `tank1BodyGroundSpeed`
  地面速度
- `tank1BodyEulerRPY`
  车体欧拉角 `roll/pitch/yaw`

模型内部主要还会产出：

- `tank1ContactPose`
- `tank1BodyQuaternion`
- `tank1BodyAngularVelocity`

### 6.5 三维动画视角

当前模型已预埋三组相机参考点：

- `CamFollow_*`
  跟车视角
- `CamTop_*`
  俯视视角
- `CamSide_*`
  侧视视角

这些参考点当前位于 `VehicleDynamicsModel/VehicleRunningGear/VisualizationAnchors`。
具体配置方法见 `docs/THREE_VIEW_GUIDE.md`。

## 7. 降阶实时模型使用说明

### 7.1 模型作用

`tank1_reduced_order_brake.slx` 用于：

- 快速运行典型制动场景
- 用集总参数描述车辆动力学
- 支持固定步长实时仿真
- 为控制策略验证和 HIL 预留输出接口

### 7.2 运行命令

```matlab
simOut = run_tank1_reduced_order_example();
```

可选参数示例：

```matlab
simOut = run_tank1_reduced_order_example('Scene', 'Brake_SplitMu');
simOut = run_tank1_reduced_order_example('Scene', 'Brake_Downhill', 'OpenModel', false);
simOut = run_tank1_reduced_order_example('StopTime', 12);
```

带场景覆盖的示例：

```matlab
simOut = run_tank1_reduced_order_example( ...
    'Scene', 'Brake_HighMu_Flat', ...
    'SceneOverride', struct( ...
        'surface_mu_left', 0.75, ...
        'surface_mu_right', 0.40, ...
        'grade_longitudinal_deg', 5.0, ...
        'target_brake_level', 0.90));
```

### 7.3 降阶模型支持的预设场景

- `Brake_HighMu_Flat`
- `Brake_LowMu_Flat`
- `Brake_SplitMu`
- `Brake_Uphill`
- `Brake_Downhill`
- `Brake_Docking_Road`
- `Diff_Brake_Turn`

### 7.4 降阶模型主要输出

运行后工作区会得到：

- `tank1ReducedOrderLastSimOut`
  最后一轮仿真的 `SimulationOutput`
- `tank1ReducedCommand`
  驾驶命令时序
- `tank1ReducedSummary`
  仿真摘要

模型日志信号包括：

- `tank1ReducedState`
  状态量
- `tank1ReducedHil`
  HIL 预留输出
- `tank1ReducedRoadInfo`
  场景和路面信息

### 7.5 `tank1ReducedSummary` 主要内容

当前摘要中主要包括：

- 最终车速
- 最终横摆率
- 最终俯仰角
- 最终侧倾角
- 最终左右等效履带转速
- 最终左右制动力矩
- 峰值车速
- 峰值横摆率
- 峰值俯仰角
- 峰值侧倾角
- 峰值左右制动力矩
- 峰值左右制动力矩差
- 最终全局位置和航向
- 路面附着和坡度信息

### 7.6 降阶模型参数化界面

`open_tank1_reduced_order_panel()` 当前通过对话框方式提供界面。可以设置：

- 左右附着系数
- 纵坡/横坡
- 油门、制动、转向强度
- 差速制动偏置
- 对接路面台阶、接缝和粗糙度
- 仿真时间和采样时间
- 车辆质量和惯量
- 半履带距和接地长度
- 俯仰/侧倾等效悬架刚度与阻尼
- 最大驱动扭矩和最大制动扭矩

## 8. 推荐使用流程

### 8.1 只做三维演示

1. 打开工程
2. 运行 `run_tank1_visual_example()`
3. 运行 `open_tank1_visual_three_view()`
4. 在 `Mechanics Explorer` 中配置三视角
5. 查看 `Scopes` 和姿态输出

### 8.2 只做制动场景快速分析

1. 打开工程
2. 运行 `open_tank1_reduced_order_panel()`
3. 选择场景并修改参数
4. 运行 `run_tank1_reduced_order_example()`
5. 查看 `tank1ReducedSummary`

### 8.3 做“计算结果 + 三维动画”联合演示

1. 打开工程
2. 运行 `run_tank1_brake_scene_demo()`
3. 先查看降阶模型的实时指标
4. 再查看三维模型动画
5. 比较同一场景下的响应趋势

## 9. 验证方式

### 9.1 三维模型验证

```matlab
results = validate_tank1_visual_example();
```

主要用于检查：

- 直线行驶是否正常
- 差速命令扭矩分配是否正常
- 制动响应是否正常
- 不平路面姿态响应是否正常

### 9.2 降阶模型验证

```matlab
results = validate_tank1_reduced_order_example();
```

主要用于检查：

- 高附制动
- 分路附着制动
- 下坡制动
- 对接路面制动
- 差速制动转向

详细说明见 `docs/VALIDATION_GUIDE.md`。

## 10. 典型变量和结果查看

### 10.1 visual 模型常看变量

- `tank1DriveCommand`
- `tank1BodyGroundSpeed`
- `tank1BodyEulerRPY`
- `tank1VisualLastSimOut`

### 10.2 reduced-order 模型常看变量

- `tank1ReducedSummary`
- `tank1ReducedState`
- `tank1ReducedHil`
- `tank1ReducedRoadInfo`
- `tank1ReducedOrderLastSimOut`

### 10.3 联合演示常看变量

- `tank1BrakeSceneDemoLastRun`

## 11. 当前边界和已知说明

- 当前不是高保真真实履带链节动力学模型
- 轮地接触采用等效轮式接地方案
- `root_support` 已弱化为过渡支撑，但仍属于过渡性稳定措施
- 降阶模型是工程实时模型，不追求和三维多体模型逐点完全一致
- 当前参数仍有继续标定空间，特别是接触、悬架和制动强度映射
- 当前“场景界面”是脚本对话框，不是完整 Dashboard 面板
- HIL 相关能力当前是接口和输出预留，还没有直接连接真实硬件

## 12. 建议阅读顺序

1. `README.md`
2. `docs/PROJECT_OVERVIEW.md`
3. `docs/USER_MANUAL.md`
4. `docs/THREE_VIEW_GUIDE.md`
5. `docs/REDUCED_ORDER_GUIDE.md`
6. `docs/VALIDATION_GUIDE.md`
7. `models/main/tank1_visual_example.slx`
8. `models/main/tank1_reduced_order_brake.slx`
9. `scripts/scenarios/get_tank1_visual_scene.m`
10. `scripts/run/run_tank1_visual_example.m`
11. `scripts/run/run_tank1_reduced_order_example.m`
12. `scripts/run/open_tank1_reduced_order_panel.m`
13. `scripts/run/run_tank1_brake_scene_demo.m`
