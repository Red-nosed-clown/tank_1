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
paths.models.reference = fullfile(paths.models.root, 'reference');
paths.models.proxy = fullfile(paths.models.reference, 'proxy');
paths.models.imported = fullfile(paths.models.reference, 'imported');
paths.models.legacy = fullfile(paths.models.reference, 'legacy');

paths.scripts = struct();
paths.scripts.root = fullfile(projectRoot, 'scripts');
paths.scripts.build = fullfile(paths.scripts.root, 'build');
paths.scripts.run = fullfile(paths.scripts.root, 'run');
paths.scripts.init = fullfile(paths.scripts.root, 'init');
paths.scripts.scenarios = fullfile(paths.scripts.root, 'scenarios');
paths.scripts.dynamics = fullfile(paths.scripts.root, 'dynamics');

paths.data = struct();
paths.data.root = fullfile(projectRoot, 'data');
paths.data.imported = fullfile(paths.data.root, 'imported');
paths.data.geometry = fullfile(paths.data.root, 'geometry');

paths.files = struct();
paths.files.project = fullfile(projectRoot, 'Tank1_Brake_Platform.prj');
paths.files.mainModel = fullfile(paths.models.main, 'tank1_brake_platform.slx');
paths.files.proxyDriveModel = fullfile(paths.models.proxy, 'tank1_proxy_drive.slx');
paths.files.proxyContactModel = fullfile(paths.models.proxy, 'tank1_proxy_contact.slx');
paths.files.proxyContact2SphereModel = fullfile(paths.models.proxy, 'tank1_proxy_contact_2sphere.slx');
paths.files.importedModel = fullfile(paths.models.imported, 'tank1_simscape_multibody.slx');
paths.files.importData = fullfile(paths.data.imported, 'tank1_simscape_multibody_DataFile.m');
paths.files.importXml = fullfile(paths.data.imported, 'tank1_import.xml');
paths.files.legacyModel = fullfile(paths.models.legacy, 'tank1_tracked_vehicle.slx');
paths.files.legacyInit = fullfile(paths.models.legacy, 'tank1_tracked_vehicle_init.m');
end
