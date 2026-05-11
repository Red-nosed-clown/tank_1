function proj = setup_tank1_project()
%SETUP_TANK1_PROJECT Create or refresh the MATLAB Project metadata.

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
projectName = 'Tank1_Brake_Platform';
projectFile = fullfile(projectDir, [projectName '.prj']);
resourcesDir = fullfile(projectDir, 'resources');

addpath(scriptDir);
paths = tank1_project_paths(projectDir);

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

addFile(proj, fullfile(projectDir, 'README.md'));
addFolderIncludingChildFiles(proj, paths.docs);
addFolderIncludingChildFiles(proj, paths.project);
addFolderIncludingChildFiles(proj, paths.scripts.root);
addFolderIncludingChildFiles(proj, paths.models.root);
addFolderIncludingChildFiles(proj, paths.data.root);

addPath(proj, paths.project);
addPath(proj, paths.scripts.build);
addPath(proj, paths.scripts.run);
addPath(proj, paths.scripts.init);
addPath(proj, paths.scripts.scenarios);
addPath(proj, paths.scripts.dynamics);
addPath(proj, paths.data.imported);
addStartupFile(proj, fullfile(paths.project, 'tank1_project_startup.m'));

shortcut = addShortcut(proj, fullfile(projectDir, 'README.md'));
shortcut.Group = 'Start Here';
shortcut.Name = '01 README';

shortcut = addShortcut(proj, fullfile(paths.docs, 'PROJECT_OVERVIEW.md'));
shortcut.Group = 'Start Here';
shortcut.Name = '02 Project Overview';

shortcut = addShortcut(proj, paths.files.mainModel);
shortcut.Group = 'Start Here';
shortcut.Name = '03 Main Model';

shortcut = addShortcut(proj, fullfile(paths.scripts.build, 'build_tank1_brake_platform.m'));
shortcut.Group = 'Build And Run';
shortcut.Name = '01 Rebuild Main Model';

shortcut = addShortcut(proj, fullfile(paths.scripts.run, 'run_tank1_brake_scenario.m'));
shortcut.Group = 'Build And Run';
shortcut.Name = '02 Run Scenario';

shortcut = addShortcut(proj, fullfile(paths.scripts.init, 'tank1_brake_platform_init.m'));
shortcut.Group = 'Core Scripts';
shortcut.Name = '01 Init Parameters';

shortcut = addShortcut(proj, fullfile(paths.scripts.scenarios, 'get_tank1_brake_scenario.m'));
shortcut.Group = 'Core Scripts';
shortcut.Name = '02 Scenario Library';

shortcut = addShortcut(proj, paths.files.proxyContact2SphereModel);
shortcut.Group = 'Reference Models';
shortcut.Name = '01 Contact Baseline';

shortcut = addShortcut(proj, paths.files.importedModel);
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
