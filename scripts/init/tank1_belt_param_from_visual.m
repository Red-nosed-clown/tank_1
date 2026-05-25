function tank1Belt = tank1_belt_param_from_visual(tank1Data)
%TANK1_BELT_PARAM_FROM_VISUAL Build belt-track layout data from tank1 CAD import.
%
% The Tracked Vehicles belt examples define undercarriage offsets relative
% to the sprocket center.  This helper derives those offsets from the
% current tank1 visual belt contact CAD import instead of reusing the
% stock tracked-vehicle example geometry.
% dimensions.

arguments
    tank1Data struct
end

geom = local_extract_geometry(tank1Data);
layout = local_build_layout(geom);

tank1Belt = struct();
tank1Belt.geometry = geom;
tank1Belt.layout = layout;
tank1Belt.notes = [ ...
    "CAD import uses X as travel, Y as vertical, Z as lateral."; ...
    "Tracked Vehicles belt frame offsets are relative to sprocket center."; ...
    "The available stock belt library is i2u0r3, so five lower rollers must be reduced or the library must be extended."];
end

function geom = local_extract_geometry(tank1Data)
% Transform IDs come from data/imported/tank1_simscape_multibody_DataFile.m.
ids.lower_left = [22 14 9 24 17];
ids.lower_right = [7 2 3 6 1];
ids.upper_left = [21 26 10 11 27];
ids.upper_right = [16 12 13 18 20];
ids.sprocket_left = 23;
ids.sprocket_right = 8;
ids.track_visual = [4 15];
ids.body = 5;

geom = struct();
geom.ids = ids;
geom.lower_left_m = local_xyz(tank1Data, ids.lower_left);
geom.lower_right_m = local_xyz(tank1Data, ids.lower_right);
geom.upper_left_m = local_xyz(tank1Data, ids.upper_left);
geom.upper_right_m = local_xyz(tank1Data, ids.upper_right);
geom.sprocket_left_m = local_xyz(tank1Data, ids.sprocket_left);
geom.sprocket_right_m = local_xyz(tank1Data, ids.sprocket_right);
geom.track_visual_m = local_xyz(tank1Data, ids.track_visual);
geom.body_ref_m = local_xyz(tank1Data, ids.body);

lower_all = [geom.lower_left_m; geom.lower_right_m];
geom.lower_radius_m = 0.1403;
geom.lower_width_m = 0.24276;
geom.lower_x_span_m = [min(lower_all(:,1)) max(lower_all(:,1))];
geom.lower_y_span_m = [min(lower_all(:,2)) max(lower_all(:,2))];
geom.track_center_z_m = [mean(geom.lower_left_m(:,3)) mean(geom.lower_right_m(:,3))];
geom.track_center_separation_m = abs(diff(geom.track_center_z_m));
geom.ground_y_m = min(lower_all(:,2)) - geom.lower_radius_m;
end

function xyz = local_xyz(tank1Data, ids)
xyz = zeros(numel(ids), 3);
for idx = 1:numel(ids)
    xyz(idx,:) = tank1Data.RigidTransform(ids(idx)).translation ./ 1000.0;
end
end

function layout = local_build_layout(geom)
% Use the left-side CAD geometry as the canonical 2-D track profile.
% Right side should mirror the same X/Y profile with a lateral offset.
lower = sortrows(geom.lower_left_m(:,1:2), 1);
upper = sortrows(geom.upper_left_m(:,1:2), 1);
sprocket = geom.sprocket_left_m(1:2);

layout = struct();
layout.sprocket_center_m = sprocket;
layout.lower_centers_m = lower;
layout.upper_centers_m = upper;
layout.track_center_z_m = geom.track_center_z_m;
layout.track_width_m = geom.lower_width_m;
layout.track_center_separation_m = geom.track_center_separation_m;
layout.ground_y_m = geom.ground_y_m;

% Candidate reduction for the stock i2u0r3 library.  It preserves the rear,
% middle, and front lower roller locations while recording the full five
% roller set for a later r5 library extension.
pick = [1 ceil(size(lower,1)/2) size(lower,1)];
layout.stock_i2u0r3.lower_centers_m = lower(pick,:);
layout.stock_i2u0r3.omitted_lower_centers_m = lower(setdiff(1:size(lower,1), pick),:);

% Estimate the two idler locations from the end wheels in the upper path.
% The active sprocket remains the reference point for Tracked Vehicles
% belt-frame offsets.
layout.stock_i2u0r3.idler_rear_center_m = upper(1,:);
layout.stock_i2u0r3.idler_front_center_m = upper(end,:);

layout.stock_i2u0r3.SprkOffLon.Lower = ...
    (layout.stock_i2u0r3.lower_centers_m(:,1) - sprocket(1)).';
layout.stock_i2u0r3.SprkOffVer.Lower = ...
    (layout.stock_i2u0r3.lower_centers_m(:,2) - sprocket(2)).';
layout.stock_i2u0r3.SprkOffLon.IdlerR = ...
    layout.stock_i2u0r3.idler_rear_center_m(1) - sprocket(1);
layout.stock_i2u0r3.SprkOffVer.IdlerR = ...
    layout.stock_i2u0r3.idler_rear_center_m(2) - sprocket(2);
layout.stock_i2u0r3.SprkOffLon.IdlerF = ...
    layout.stock_i2u0r3.idler_front_center_m(1) - sprocket(1);
layout.stock_i2u0r3.SprkOffVer.IdlerF = ...
    layout.stock_i2u0r3.idler_front_center_m(2) - sprocket(2);

layout.stock_i2u0r3.sprocket_radius_est_m = ...
    max(0.12, mean(vecnorm(upper(end-1:end,:) - sprocket, 2, 2)));
layout.stock_i2u0r3.lower_radius_m = geom.lower_radius_m;
end
