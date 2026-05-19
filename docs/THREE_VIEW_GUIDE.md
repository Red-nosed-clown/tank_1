# Tank1 Three-View Guide

## 目的

该说明用于把 `Mechanics Explorer` 三维动画配置成：

- 跟车视角
- 俯视视角
- 侧视视角

## 一键入口

在 MATLAB 中运行：

```matlab
open_tank1_visual_three_view();
```

该脚本会：

- 运行 `tank1_visual_example`
- 打开 `Mechanics Explorer`
- 在命令行打印三视图相机配置指引
- 将 `tank1VisualThreeViewGuide` 写入工作区

## 相机参考点

模型已经在 `VehicleDynamicsModel/VehicleRunningGear/VisualizationAnchors` 中放置了三组相机参考点。

### 跟车视角

- 相机名建议：`TankFollow`
- 视角类型：后上方斜跟车
- Position：`CamFollow_Pos_Frame`
- Aim：`CamFollow_Aim_Frame`
- Up：`CamFollow_Up_Frame`
- 标记颜色：蓝色

### 俯视视角

- 相机名建议：`TankTop`
- 视角类型：正上方跟随俯视
- Position：`CamTop_Pos_Frame`
- Aim：`CamTop_Aim_Frame`
- Up：`CamTop_Up_Frame`
- 标记颜色：绿色

### 侧视视角

- 相机名建议：`TankSide`
- 视角类型：侧上方跟随侧视
- Position：`CamSide_Pos_Frame`
- Aim：`CamSide_Aim_Frame`
- Up：`CamSide_Up_Frame`
- 标记颜色：橙色

## 配置步骤

1. 运行 `open_tank1_visual_three_view();`
2. 在 `Mechanics Explorer` 的 3D 窗口中使用 tile/layout 控件，将窗口拆成 `3` 个 tile
3. 打开 `Tools > Camera Manager`
4. 新建 `3` 个 `Tracking` 相机，分别按上面的 `Position / Aim / Up` 配置
5. 依次激活三个 tile，并将当前相机切换为 `TankFollow`、`TankTop`、`TankSide`
6. 如果显示效果正确，保存模型，后续即可复用

## 说明

- 当前版本已经把三组相机参考点固定在车体上，适合做演示级三维视角
- 当前推荐配置已按本模型坐标约定调整：`x` 为前后，`y` 为竖直，`z` 为左右
- MATLAB R2023b 对 `Mechanics Explorer` 的 tile 和 dynamic camera 缺少稳定公开脚本接口，因此这里采用“模型预埋参考点 + 一键运行入口 + 一次性 UI 配置”的方案
