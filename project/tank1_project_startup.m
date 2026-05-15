scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
addpath(scriptDir);
tank1_add_project_paths(projectDir);

fprintf('\n');
fprintf('Tank1 Visual Dynamics Project loaded.\n');
fprintf('Start here:\n');
fprintf('  1) Open shortcut: 03 Main Model\n');
fprintf('  2) Run:     run_tank1_visual_example()\n');
fprintf('  3) Init:    tank1_visual_example_init()\n');
fprintf('Docs:\n');
fprintf('  - README.md\n');
fprintf('  - docs/PROJECT_OVERVIEW.md\n');
fprintf('Folder layout:\n');
fprintf('  - project/\n');
fprintf('  - scripts/\n');
fprintf('  - models/\n');
fprintf('  - data/\n');
fprintf('\n');

try
    run_tank1_visual_example();
catch ME
    warning('Tank1:autoStartFailed', 'Auto-start failed: %s', ME.message);
end
