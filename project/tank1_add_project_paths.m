function paths = tank1_add_project_paths(projectRoot)
%TANK1_ADD_PROJECT_PATHS Add the project script/data folders to MATLAB path.

paths = tank1_project_paths(projectRoot);

addpath(paths.project);
addpath(paths.scripts.run);
addpath(paths.scripts.init);
addpath(paths.scripts.scenarios);
addpath(paths.scripts.rl);
addpath(paths.data.imported);
addpath(paths.models.main);
end
