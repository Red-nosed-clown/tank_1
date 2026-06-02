% 项目启动脚本：双击 Tank1_Brake_Platform.prj 后自动加载路径并打开 Panel。
scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
cd(projectDir);
addpath(scriptDir, '-begin');
tank1_add_project_paths(projectDir);

fprintf('\n');
fprintf('Tank1 Visual Dynamics Project loaded.\n');
fprintf('Start here:\n');
fprintf('  1) Open shortcut: 03 Main Model\n');
fprintf('  2) Run:     run_tank1_visual_belt_contact_work()\n');
fprintf('  3) Panel:   open_tank1_visual_brake_scene_panel()\n');
fprintf('  4) Init:    tank1_visual_belt_contact_work_init()\n');
fprintf('Docs:\n');
fprintf('  - README.md\n');
fprintf('  - docs/PROJECT_OVERVIEW.md\n');
fprintf('  - docs/current_model_and_road_setup.md\n');
fprintf('Folder layout:\n');
fprintf('  - project/\n');
fprintf('  - scripts/\n');
fprintf('  - models/\n');
fprintf('  - data/\n');
fprintf('\n');

if usejava('desktop')
    try
        tank1BrakeSceneApp = open_tank1_visual_brake_scene_panel();
        assignin('base', 'tank1BrakeSceneApp', tank1BrakeSceneApp);
        fprintf('Brake scene panel opened. Use Apply, Run, or Open Model from the panel.\n');
    catch ME
        warning('tank1:ProjectStartupPanelFailed', ...
            'Project loaded, but the brake scene panel did not open: %s', ME.message);
        fprintf('You can retry manually with: open_tank1_visual_brake_scene_panel()\n');
    end
else
    fprintf('MATLAB desktop is not available, so the panel was not opened automatically.\n');
    fprintf('Use open_tank1_visual_brake_scene_panel() in desktop MATLAB.\n');
end
