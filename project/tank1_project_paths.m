function paths = tank1_project_paths(projectRoot)
%TANK1_PROJECT_PATHS Return the canonical folder layout for the project.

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

paths.data = struct();
paths.data.root = fullfile(projectRoot, 'data');
paths.data.imported = fullfile(paths.data.root, 'imported');
paths.data.geometry = fullfile(paths.data.root, 'geometry');

paths.files = struct();
paths.files.project = fullfile(projectRoot, 'Tank1_Brake_Platform.prj');
paths.files.mainModel = fullfile(paths.models.main, 'tank1_visual_example.slx');
paths.files.visualExampleModel = paths.files.mainModel;
paths.files.reducedOrderModel = fullfile(paths.models.main, 'tank1_reduced_order_brake.slx');
paths.files.importData = fullfile(paths.data.imported, 'tank1_simscape_multibody_DataFile.m');
paths.files.importXml = fullfile(paths.data.imported, 'tank1_import.xml');
end
