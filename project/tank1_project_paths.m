function paths = tank1_project_paths(projectRoot)
%TANK1_PROJECT_PATHS Return the canonical folder layout for the project.
% 中文说明：集中定义项目目录、主模型、导入数据等相对路径。

if nargin < 1 || isempty(projectRoot)
    thisFile = mfilename('fullpath');
    projectRoot = fileparts(fileparts(thisFile));
end

paths = struct();
paths.root = projectRoot;

paths.docs = fullfile(projectRoot, 'docs');
paths.project = fullfile(projectRoot, 'project');

paths.models = struct();
paths.models.root = fullfile(projectRoot, 'models');
paths.models.main = fullfile(paths.models.root, 'main');

paths.scripts = struct();
paths.scripts.root = fullfile(projectRoot, 'scripts');
paths.scripts.build = fullfile(paths.scripts.root, 'build');
paths.scripts.run = fullfile(paths.scripts.root, 'run');
paths.scripts.init = fullfile(paths.scripts.root, 'init');
paths.scripts.scenarios = fullfile(paths.scripts.root, 'scenarios');
paths.scripts.rl = fullfile(paths.scripts.root, 'rl');

paths.data = struct();
paths.data.root = fullfile(projectRoot, 'data');
paths.data.imported = fullfile(paths.data.root, 'imported');
paths.data.geometry = fullfile(paths.data.root, 'geometry');

paths.files = struct();
paths.files.project = fullfile(projectRoot, 'Tank1_Brake_Platform.prj');
paths.files.mainModel = fullfile(paths.models.main, 'tank1_visual_belt_contact_work.slx');
paths.files.visualBeltContactWorkModel = paths.files.mainModel;
paths.files.importData = fullfile(paths.data.imported, 'tank1_simscape_multibody_DataFile.m');
paths.files.importXml = fullfile(paths.data.imported, 'tank1_import.xml');
end
