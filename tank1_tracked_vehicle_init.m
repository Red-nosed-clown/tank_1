function tank1_tracked_vehicle_init()
% Initialize a reference-based tracked vehicle model using tank1 XML-derived values.

repoRoot = 'D:\MATLAB\anzhuang\bin\simscape-Tracked-Vehicles-Simscape-23.1.1.0';
addpath(fullfile(repoRoot, 'Scripts_Data'));
addpath(fullfile(repoRoot, 'Models', 'Excavator_Tracks'));
addpath(fullfile(repoRoot, 'Libraries'));

sm_excv_track_param_load;

% XML-derived approximations from tank1_simscape_multibody_DataFile.m.
% The reference model topology is preserved, so only scalar geometry and
% mass-like terms are overridden here.
Excv.Frame.Sprk2LowerX = [0.30 0.58 0.87 1.16 1.45 1.74 2.03];
Excv.Frame.Sprk2UpperX = [0.70 1.50];
Excv.Frame.Sprk2UpperY = 0.32;
Excv.Frame.IdlerAssyX = 2.36;
Excv.Frame.IdlerRollerVoffset = 0.52;

Excv.Roller.Lower.rad = 0.14;
Excv.Roller.Lower.len = 0.254;
Excv.Roller.Upper.rad = 0.092;
Excv.Roller.Upper.len = 0.16;

Excv.Sprocket.sprocket_rPitch = 0.158;
Excv.Sprocket.ground_contact.rolling_radius = 0.158 + 0.11/2 + 0.01;

Excv.Idler.rad = 0.14;
Excv.Idler.ground_contact.rolling_radius = 0.14 + 0.11 + 0.01;

Excv.Vis.Track.m = 103.57989416020855;
Excv.Vis.Track.cg = [1.1753802492960194 0 0];
Excv.Vis.Track.moi = [13.625551209952762 76.79678212366916 89.5159583059549];
Excv.Vis.Track.poi = [0 0 2.345515406356505];
Excv.Vis.Track.opc = 0.15;

assignin('base', 'Excv', Excv);
assignin('base', 'Scene', Scene);
assignin('base', 'track_joint_targets', track_joint_targets);
end
