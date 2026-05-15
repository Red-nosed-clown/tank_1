# Tank1 Project Overview

## 一句话说明

当前工程是一个用于继续扩展的车辆接地动力学原型，重点展示：

- 统一 `Grid Surface` 路面
- `6-DOF` 车体运动
- 多接地点轮地接触
- 扭矩输入接口

## 当前口径

当前模型按以下口径理解和验收：

- `履带车外形 + 轮式等效接地动力学简化模型`
- 履带主要用于外观显示，不作为真实履带链节动力学求解对象
- 接地采用 `10` 个等效轮式接触点近似，不建立真实履带链节循环、张紧和啮合
- 转向采用左右侧差速驱动/制动等效实现
- 本工程当前关注的是结构、接口、参数化和可演示性，不是高保真履带系统还原

## 顶层模块

- `Config`
  机构配置、求解器配置和世界坐标相关设置。
- `Drive`
  `ThrottleCmd / SteerCmd / BrakeCmd` 驾驶指令到左右侧扭矩的映射。
- `Ground`
  单一共享地面与地面参考可视化。
- `TankContact`
  车体、轮组、轮地接触与状态输出主体。
- `Scopes`
  主要信号监视和输出。

## 关键脚本

- `scripts/run/run_tank1_visual_example.m`
  运行入口，仿真后附加 `tank1BodyEulerRPY`、`tank1BodyGroundSpeed` 和 `tank1DriveCommand` 输出。
- `scripts/run/validate_tank1_visual_example.m`
  顺序运行标准验证场景并输出通过情况与关键指标。
- `scripts/run/open_tank1_visual_three_view.m`
  运行模型并打印 `Mechanics Explorer` 三视图相机配置指引。
- `scripts/init/tank1_visual_example_init.m`
  初始化质量、几何、接地长度、轮组分组、临时支撑参数等。
- `scripts/scenarios/get_tank1_visual_scene.m`
  定义对接路面参数与 `throttle/steer/brake` 场景命令，并支持多个验证场景。
- `docs/VALIDATION_GUIDE.md`
  说明验证场景、运行入口与当前通过标准。
- `docs/THREE_VIEW_GUIDE.md`
  说明三维动画中的跟车、俯视和侧视相机配置。

## 当前建模状态

- 路面采用单一共享 `Grid Surface`
- 轮地接触采用点云轮廓与接触块组合
- 车体根部已经放开到 `6-DOF`
- 驱动输入已整理为 `ThrottleCmd / SteerCmd / BrakeCmd` 接口，并映射为左右侧扭矩
- `Scopes` 可直接监视位置、速度、扭矩、驾驶命令和车体角速度
- 运行后可直接得到位姿、四元数、角速度、欧拉角、地面速度和驾驶命令
- `TankAssembly` 已增加 `CamFollow_*`、`CamTop_*`、`CamSide_*` 三组相机参考点，用于 `Mechanics Explorer` 动态相机
- 当前验证场景覆盖直线行驶、差速命令扭矩分配、制动响应和不平路面响应

## 仍在迭代的部分

- 悬架刚度/阻尼和接触参数还在调试
- `root_support` 已改成带缩放系数的过渡支撑，默认较原始值小幅弱化，并可继续下调
- 左右轮地载荷分配、制动响应和接缝冲击响应还需要继续校核
- 主动轮、拖带轮和履带当前不按真实接地承载部件验收

## 交付建议

如果仅用于老师查看当前工作进展，建议重点查看：

1. `README.md`
2. `docs/THREE_VIEW_GUIDE.md`
3. `docs/VALIDATION_GUIDE.md`
4. `models/main/tank1_visual_example.slx`
5. `scripts/scenarios/get_tank1_visual_scene.m`
6. `scripts/run/run_tank1_visual_example.m`
7. `scripts/run/open_tank1_visual_three_view.m`
8. `scripts/run/validate_tank1_visual_example.m`
