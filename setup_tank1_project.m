function proj = setup_tank1_project()
%SETUP_TANK1_PROJECT Create or refresh the MATLAB Project metadata.

projectDir = fileparts(mfilename('fullpath'));
projectName = 'Tank1_Brake_Platform';
projectFile = fullfile(projectDir, [projectName '.prj']);
resourcesDir = fullfile(projectDir, 'resources');

current = currentProjectSafe();
if ~isempty(current) && strcmp(current.RootFolder, projectDir)
    close(current);
end

if exist(projectFile, 'file') == 2
    delete(projectFile);
end
if exist(resourcesDir, 'dir') == 7
    rmdir(resourcesDir, 's');
end

proj = matlab.project.createProject('Folder', projectDir, 'Name', projectName);

files = { ...
    'README.md', ...
    'tank1_brake_platform.slx', ...
    'tank1_proxy_drive.slx', ...
    'tank1_proxy_contact.slx', ...
    'tank1_proxy_contact_2sphere.slx', ...
    'tank1_simscape_multibody.slx', ...
    'tank1_simscape_multibody_DataFile.m', ...
    'tank1_tracked_vehicle.slx', ...
    'tank1_tracked_vehicle_init.m', ...
    'build_tank1_brake_platform.m', ...
    'run_tank1_brake_scenario.m', ...
    'tank1_brake_platform_init.m', ...
    'get_tank1_brake_scenario.m', ...
    'tank1_brake_rhs.m', ...
    'tank1_brake_outputs.m', ...
    'tank1_brake_eval.m', ...
    'setup_tank1_project.m', ...
    'tank1_project_startup.m', ...
    fullfile('docs', 'PROJECT_OVERVIEW.md'), ...
    '主动轮.STEP_默认_sldprt.STEP', ...
    '履带.STEP_默认_sldprt.STEP', ...
    '拖带轮.STEP_默认_sldprt.STEP', ...
    '负重轮.STEP_默认_sldprt.STEP', ...
    '车体.STEP_默认_sldprt.STEP'};

for idx = 1:numel(files)
    addFile(proj, fullfile(projectDir, files{idx}));
end

addPath(proj, projectDir);
addStartupFile(proj, fullfile(projectDir, 'tank1_project_startup.m'));

shortcut = addShortcut(proj, fullfile(projectDir, 'README.md'));
shortcut.Group = 'Start Here';
shortcut.Name = '01 README';

shortcut = addShortcut(proj, fullfile(projectDir, 'docs', 'PROJECT_OVERVIEW.md'));
shortcut.Group = 'Start Here';
shortcut.Name = '02 Project Overview';

shortcut = addShortcut(proj, fullfile(projectDir, 'tank1_brake_platform.slx'));
shortcut.Group = 'Start Here';
shortcut.Name = '03 Main Model';

shortcut = addShortcut(proj, fullfile(projectDir, 'build_tank1_brake_platform.m'));
shortcut.Group = 'Build And Run';
shortcut.Name = '01 Rebuild Main Model';

shortcut = addShortcut(proj, fullfile(projectDir, 'run_tank1_brake_scenario.m'));
shortcut.Group = 'Build And Run';
shortcut.Name = '02 Run Scenario';

shortcut = addShortcut(proj, fullfile(projectDir, 'tank1_brake_platform_init.m'));
shortcut.Group = 'Core Scripts';
shortcut.Name = '01 Init Parameters';

shortcut = addShortcut(proj, fullfile(projectDir, 'get_tank1_brake_scenario.m'));
shortcut.Group = 'Core Scripts';
shortcut.Name = '02 Scenario Library';

shortcut = addShortcut(proj, fullfile(projectDir, 'tank1_proxy_contact_2sphere.slx'));
shortcut.Group = 'Reference Models';
shortcut.Name = '01 Contact Baseline';

shortcut = addShortcut(proj, fullfile(projectDir, 'tank1_simscape_multibody.slx'));
shortcut.Group = 'Reference Models';
shortcut.Name = '02 Imported CAD Model';

fprintf('PROJECT=%s\n', projectFile);
end

function proj = currentProjectSafe()
proj = [];
try
    proj = currentProject;
catch
end
end
