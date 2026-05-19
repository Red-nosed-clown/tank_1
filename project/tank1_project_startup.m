scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
addpath(scriptDir);
tank1_add_project_paths(projectDir);

fprintf('\n');
fprintf('Tank1 Visual Dynamics Project loaded.\n');
fprintf('Start here:\n');
fprintf('  1) Open shortcut: 03 Main Model\n');
fprintf('  2) Run:     run_tank1_visual_example()\n');
fprintf('  3) Reduced: run_tank1_reduced_order_example()\n');
fprintf('  4) Panel:   open_tank1_reduced_order_panel()\n');
fprintf('  5) Demo:    run_tank1_brake_scene_demo()\n');
fprintf('  6) Init:    tank1_visual_example_init()\n');
fprintf('Docs:\n');
fprintf('  - README.md\n');
fprintf('  - docs/PROJECT_OVERVIEW.md\n');
fprintf('  - docs/REDUCED_ORDER_GUIDE.md\n');
fprintf('Folder layout:\n');
fprintf('  - project/\n');
fprintf('  - scripts/\n');
fprintf('  - models/\n');
fprintf('  - data/\n');
fprintf('\n');

fprintf('Project startup does not auto-run simulation. Use run_tank1_visual_example() when ready.\n');
