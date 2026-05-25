scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
addpath(scriptDir);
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

fprintf('Project startup does not auto-run simulation. Use run_tank1_visual_belt_contact_work() when ready.\n');
