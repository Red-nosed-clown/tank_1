function app = open_tank1_visual_brake_scene_panel(varargin)
%OPEN_TANK1_VISUAL_BRAKE_SCENE_PANEL Open the visual belt braking UI.
% 中文说明：打开交付用场景面板，工程启动脚本会自动调用它。

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));
addpath(fullfile(projectDir, 'project'));
tank1_add_project_paths(projectDir);

app = Tank1VisualBrakeSceneApp(varargin{:});
end
