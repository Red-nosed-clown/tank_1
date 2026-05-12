# Tank1 Contact Example Project

## Start Here

- Open project: `Tank1_Brake_Platform.prj`
- Run model: `run_tank1_visual_example()`
- Init only: `tank1_visual_example_init()`

## Current Goal

当前先只保留一个基础模型：

- 平地
- 接地求解
- 地面参照
- 车体平面运动可视化
- 代理轮滚动可视化
- 最小纵向驱动链

多场景、制动平台、外部运动演示先不作为主线。
旧 brake 平台、旧 reference 模型、proxy 骨架和旧试验脚本已经不再保留在当前项目里。

## Main Files

- `models/main/tank1_visual_example.slx`
  当前唯一主模型。
- `scripts/run/run_tank1_visual_example.m`
  一键运行入口。
- `scripts/init/tank1_visual_example_init.m`
  参数初始化。
- `scripts/scenarios/get_tank1_visual_scene.m`
  当前唯一地面定义。

## Model Structure

顶层只保留这几块：

- `Config`
- `Drive`
- `Ground`
- `TankContact`
- `Scopes`

`TankContact` 里面当前是：

- `BodyReference`
- `BodyPlanarJoint`
- `GroundReference`
- `TankAssembly`
- `PxForceCmdPS`
- `Pose / Drive` 输出

这版已经不是位姿直驱模型。车体平面运动由 Simscape 接触链和关节力输入共同决定，代理轮滚动只负责把运动可视化做顺。

## Recommended Workflow

1. 打开 `Tank1_Brake_Platform.prj`
2. 打开 `models/main/tank1_visual_example.slx`
3. 运行 `run_tank1_visual_example()`
4. 在 Mechanics Explorer 里看车体是否贴地并沿地面参考物前进
5. 直接在主模型本体上继续迭代

数据来源保留：

- `data/imported/tank1_simscape_multibody_DataFile.m`
