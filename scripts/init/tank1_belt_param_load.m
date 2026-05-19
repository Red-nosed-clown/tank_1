%TANK1_BELT_PARAM_LOAD Load isolated parameters for the belt-track prototype.
%
% This script is the tank1-specific entry point for
% tank1_belt_track_prototype.slx. It keeps the prototype independent from
% the original Tracked Vehicles project startup script.

tank1BeltExampleRoot = 'D:\MATLAB\anzhuang\bin\simscape-Tracked-Vehicles-Simscape-25.2.1.6';
tank1BeltParamRoot = fileparts(mfilename('fullpath'));

addpath(genpath(tank1BeltExampleRoot));

tank1BeltOrigDir = pwd;
tank1BeltCleanup = onCleanup(@() cd(tank1BeltOrigDir));

% Scene setup uses relative files from the example Scripts_Data folder.
cd(fullfile(tank1BeltExampleRoot, 'Scripts_Data'));
sm_excv_track_param_load

% Belt parameters are copied into this project for prototype isolation.
cd(tank1BeltParamRoot);
sm_trackV_belt_param_load

clear tank1BeltCleanup tank1BeltOrigDir
