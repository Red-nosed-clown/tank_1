# Tank1 Brake Platform

## 打开工程

交付后保持当前目录结构不变，直接双击项目根目录下的工程文件：

```text
Tank1_Brake_Platform.prj
```

工程打开后会自动加载相对路径，并弹出可视化面板：

```matlab
open_tank1_visual_brake_scene_panel()
```

如果需要在 MATLAB 命令行打开工程，先切到项目根目录，再使用相对路径：

```matlab
openProject("Tank1_Brake_Platform.prj")
```

也可以在文件浏览器中进入项目根目录后直接双击 `Tank1_Brake_Platform.prj`。

## 使用 Panel 运行模型

工程启动后面板会自动打开。常用操作：

```text
Apply      应用当前场景参数并更新模型
Run        应用当前场景参数并运行仿真
Open Model 打开 Simulink 主模型
```

如果面板被关闭，可以重新运行：

```matlab
open_tank1_visual_brake_scene_panel()
```

## 使用 TD3 训练

默认训练方式不改模型连线，不保存模型，并开启 Fast Restart：

```matlab
result = train_tank1_td3_brake_controller( ...
    'Scene','Brake_HighMu_Flat', ...
    'InitialSpeedMps',8, ...
    'StopTime',6, ...
    'MaxEpisodes',50, ...
    'MaxStepsPerEpisode',120);
```

如果调试接触或模型结构时怀疑缓存影响结果，可以临时关闭 Fast Restart：

```matlab
result = train_tank1_td3_brake_controller( ...
    'Scene','Brake_HighMu_Flat', ...
    'UseFastRestart',"off");
```

只有模型中缺少 `RLBrakeController/TD3Agent` 时，才需要显式安装控制器连线：

```matlab
result = train_tank1_td3_brake_controller( ...
    'InstallController',true, ...
    'Scene','Brake_HighMu_Flat');
```
