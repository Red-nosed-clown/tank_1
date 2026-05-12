# Tank1 Contact Example Overview

## 一句话理解

现在先不追求多场景和复杂制动平台，只保留：

**一个在平地上真实接地、结构清楚、可逐步继续扩展的 `tank1` 接触可视化模型。**

## 打开后先看什么

1. `README.md`
2. `models/main/tank1_visual_example.slx`
3. `scripts/run/run_tank1_visual_example.m`
4. `scripts/init/tank1_visual_example_init.m`
5. `scripts/scenarios/get_tank1_visual_scene.m`

## 顶层结构

- `Config`
  世界坐标、机构配置、求解器配置。
- `Drive`
  简单纵向驱动曲线。
- `Ground`
  单一平地和视觉参照物。
- `TankContact`
  接地求解主体，包含平面关节、地面参考和代理车体总成。
- `Scopes`
  平面位姿和驱动监视。

## 当前接触链

- `BodyReference`
- `BodyPlanarJoint`
- `GroundReference`
- `TankAssembly`
- `PxForceCmdPS`
- `WheelSpinLag`

这条链目前只解决最小问题：

- 平地接触
- 纵向前进
- 代理轮滚动
- 车体相对地面的可见运动

## 当前地面层

`Ground` 里只保留：

- `GroundBase`
- `GroundMarker_*`
- `GroundPost_*`

作用是给 Mechanics Explorer 一个稳定、容易看出贴地运动的参考环境。

## 当前边界

- 还不是高保真履带推进模型。
- 当前纵向推进来自平面关节力输入，不是完整轮地驱动闭环。
- 还没有保留多场景切换。
- 还没有继续扩展差速制动、坡道、split-mu。
- 旧 brake 平台和旧实验脚本已从当前主线移除。
- 当前不再保留 proxy 模板和脚本重建链，后续直接在主模型本体上迭代。

## 这一步的意义

先把“模型能在地面上清楚地动起来”这件事单独做稳。

后面每次只加一类能力：

1. 更真实的纵向速度输入
2. 更真实的转向/差速
3. 更真实的地面起伏
4. 更真实的履带/轮地关系
