function paths = tank1_add_project_paths(projectRoot)
%TANK1_ADD_PROJECT_PATHS Add the project script/data folders to MATLAB path.
% 中文说明：打开 .prj、Panel、TD3 训练前统一加载项目相对路径。

paths = tank1_project_paths(projectRoot);

addpath(paths.project, '-begin');
addpath(paths.scripts.run, '-begin');
addpath(paths.scripts.init, '-begin');
addpath(paths.scripts.scenarios, '-begin');
addpath(paths.scripts.rl, '-begin');
addpath(paths.data.imported, '-begin');
addpath(paths.models.main, '-begin');
end
