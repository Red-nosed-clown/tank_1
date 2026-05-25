%TANK1_BELT_PARAM_LOAD_CUSTOM Load belt parameters adapted to tank1 geometry.
%
% This script keeps the Tracked Vehicles belt-block variable names
% (Trac, CBO_TrSpr, CBO_TrRoll, CBO_Seg45, trac9x) but replaces the stock
% undercarriage offsets with values derived from the current tank1 visual
% belt contact model geometry.

tank1ProjectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tank1TrackedVehicleRoot = 'D:\MATLAB\anzhuang\bin\simscape-Tracked-Vehicles-Simscape-25.2.1.6';

addpath(genpath(tank1TrackedVehicleRoot));
addpath(fullfile(tank1ProjectRoot, 'project'));
tank1_add_project_paths(tank1ProjectRoot);

if ~exist('tank1Data', 'var')
    tank1_simscape_multibody_DataFile;
end

% Load the stock belt example first so dependent bus objects, contact point
% clouds, colors, and joint target variables remain available.
tank1BeltParamDir = fileparts(mfilename('fullpath'));
tank1PrevDir = pwd;
tank1Cleanup = onCleanup(@() cd(tank1PrevDir));
cd(tank1BeltParamDir);
sm_trackV_belt_param_load;

tank1Belt = tank1_belt_param_from_visual(tank1Data);
stock = tank1Belt.layout.stock_i2u0r3;

Trac.Belt.w = tank1Belt.layout.track_width_m;
Trac.Frame.SprkOffLon.Lower = stock.SprkOffLon.Lower;
Trac.Frame.SprkOffVer.Lower = mean(stock.SprkOffVer.Lower);
Trac.Frame.SprkOffLon.IdlerR = stock.SprkOffLon.IdlerR;
Trac.Frame.SprkOffVer.IdlerR = stock.SprkOffVer.IdlerR;
Trac.Frame.SprkOffLon.IdlerF = stock.SprkOffLon.IdlerF;
Trac.Frame.SprkOffVer.IdlerF = stock.SprkOffVer.IdlerF;

Trac.Sprocket.Roller.wid = max(0.05, Trac.Belt.w - 0.01);

Trac.Chassis.AxleSeparation = tank1Belt.layout.track_center_separation_m;
Trac.Chassis.Mass = sum([tank1Data.Solid.mass]);

tank1Belt.drive = struct();
tank1Belt.drive.max_track_speed_radps = 4.0;
tank1Belt.drive.sprocket_radius_m = Trac.Sprocket.Roller.rad;

assignin('base', 'tank1Belt', tank1Belt);
assignin('base', 'Trac', Trac);

clear stock tank1BeltParamDir tank1Cleanup tank1PrevDir tank1ProjectRoot tank1TrackedVehicleRoot
