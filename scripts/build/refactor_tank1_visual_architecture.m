function refactor_tank1_visual_architecture()
%REFACTOR_TANK1_VISUAL_ARCHITECTURE Reorganize visual model hierarchy.

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

modelPath = paths.files.mainModel;
modelName = 'tank1_visual_example';

open_system(modelPath);
load_system(modelPath);

local_rename_if_needed(modelName, 'Config', 'SimulationEnvironment');
local_rename_if_needed(modelName, 'Drive', 'DriveAndCommand');
local_rename_if_needed(modelName, 'Ground', 'GroundModel');
local_rename_if_needed(modelName, 'TankContact', 'VehicleDynamicsModel');
local_rename_if_needed(modelName, 'Scopes', 'MonitorAndOutputs');

vehiclePath = [modelName '/VehicleDynamicsModel'];
local_rename_if_needed(vehiclePath, 'TankAssembly', 'VehicleRunningGear');

local_create_group_if_missing(vehiclePath, 'BodyAssembly', { ...
    'BodyReference', ...
    'Body6DOFJoint'});

local_create_group_if_missing(vehiclePath, 'DriveTorqueDistribution', { ...
    'LeftPerWheelTorque', ...
    'RightPerWheelTorque', ...
    'WheelTorqueCmdMux'});

local_create_group_if_missing(vehiclePath, 'BodyStateOutputs', { ...
    'PxPos', ...
    'PyPos', ...
    'PzPos', ...
    'PxVel', ...
    'PyVel', ...
    'PzVel', ...
    'BodyQuaternion', ...
    'BodyAngularVelocity', ...
    'PoseMux', ...
    'DriveMux', ...
    'PoseLog', ...
    'DriveLog', ...
    'QuaternionLog', ...
    'AngularVelocityLog'});

local_rename_if_needed(vehiclePath, 'GroundReference', 'GroundInterfaceFrame');

local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn1', 'BodyFrame');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn2', 'PxSensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn3', 'VxSensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn4', 'PySensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn5', 'VySensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn6', 'PzSensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn7', 'VzSensor');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn8', 'WorldFrame');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn9', 'BodyOmega');
local_rename_if_needed([vehiclePath '/BodyAssembly'], 'Conn10', 'BodyQuat');

local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'In1', 'LeftCmd');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'In2', 'LeftPerWheelTorque');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'In3', 'RightPerWheelTorque');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'In4', 'RightCmd');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'Out1', 'Pose');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'output', 'BodyRate');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'Out3', 'Drive');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input', 'PxSensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input1', 'VxSensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input2', 'PySensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input3', 'VySensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input4', 'PzSensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input5', 'VzSensor');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input6', 'BodyOmega');
local_rename_if_needed([vehiclePath '/BodyStateOutputs'], 'input7', 'BodyQuat');

local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'In1', 'LeftCmd_PerWheel');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'In2', 'LeftCmd_Vector');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'In3', 'RightCmd_PerWheel');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'In4', 'RightCmd_Vector');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'Out1', 'WheelTorqueVector');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'Out2', 'LeftPerWheelTorqueOut');
local_rename_if_needed([vehiclePath '/DriveTorqueDistribution'], 'Out3', 'RightPerWheelTorqueOut');

runningGearPath = [vehiclePath '/VehicleRunningGear'];

local_create_group_if_missing(runningGearPath, 'WheelTorqueDistribution', { ...
    'WheelTorqueDemux', ...
    'LeftWheelTorqueShare', ...
    'RightWheelTorqueShare', ...
    'LeftWheelTorquePS', ...
    'RightWheelTorquePS'});

local_create_group_if_missing(runningGearPath, 'VisualizationAnchors', { ...
    'CamFollow_Aim_Frame', ...
    'CamFollow_Aim_Offset', ...
    'CamFollow_Pos_Frame', ...
    'CamFollow_Pos_Offset', ...
    'CamFollow_Up_Frame', ...
    'CamFollow_Up_Offset', ...
    'CamSide_Aim_Frame', ...
    'CamSide_Aim_Offset', ...
    'CamSide_Pos_Frame', ...
    'CamSide_Pos_Offset', ...
    'CamSide_Up_Frame', ...
    'CamSide_Up_Offset', ...
    'CamTop_Aim_Frame', ...
    'CamTop_Aim_Offset', ...
    'CamTop_Pos_Frame', ...
    'CamTop_Pos_Offset', ...
    'CamTop_Up_Frame', ...
    'CamTop_Up_Offset'});

local_create_group_if_missing(runningGearPath, 'GroundAndContactAssembly', { ...
    'GroundGridSurface', ...
    'GroundContactForce_01', ...
    'GroundContactForce_02', ...
    'GroundContactForce_03', ...
    'GroundContactForce_04', ...
    'GroundContactForce_05', ...
    'GroundContactForce_06', ...
    'GroundContactForce_07', ...
    'GroundContactForce_08', ...
    'GroundContactForce_09', ...
    'GroundContactForce_10', ...
    'GroundContactPointCloud_01', ...
    'GroundContactPointCloud_02', ...
    'GroundContactPointCloud_03', ...
    'GroundContactPointCloud_04', ...
    'GroundContactPointCloud_05', ...
    'GroundContactPointCloud_06', ...
    'GroundContactPointCloud_07', ...
    'GroundContactPointCloud_08', ...
    'GroundContactPointCloud_09', ...
    'GroundContactPointCloud_10', ...
    'GroundContactPose_01', ...
    'GroundContactPose_02', ...
    'GroundContactPose_03', ...
    'GroundContactPose_04', ...
    'GroundContactPose_05', ...
    'GroundContactPose_06', ...
    'GroundContactPose_07', ...
    'GroundContactPose_08', ...
    'GroundContactPose_09', ...
    'GroundContactPose_10'});

local_create_group_if_missing(runningGearPath, 'WheelsetAssembly', { ...
    'ProxyWheelAxisIn_01', ...
    'ProxyWheelAxisIn_02', ...
    'ProxyWheelAxisIn_03', ...
    'ProxyWheelAxisIn_04', ...
    'ProxyWheelAxisIn_05', ...
    'ProxyWheelAxisIn_06', ...
    'ProxyWheelAxisIn_07', ...
    'ProxyWheelAxisIn_08', ...
    'ProxyWheelAxisIn_09', ...
    'ProxyWheelAxisIn_10', ...
    'ProxyWheelAxisOut_01', ...
    'ProxyWheelAxisOut_02', ...
    'ProxyWheelAxisOut_03', ...
    'ProxyWheelAxisOut_04', ...
    'ProxyWheelAxisOut_05', ...
    'ProxyWheelAxisOut_06', ...
    'ProxyWheelAxisOut_07', ...
    'ProxyWheelAxisOut_08', ...
    'ProxyWheelAxisOut_09', ...
    'ProxyWheelAxisOut_10', ...
    'ProxyWheelJoint_01', ...
    'ProxyWheelJoint_02', ...
    'ProxyWheelJoint_03', ...
    'ProxyWheelJoint_04', ...
    'ProxyWheelJoint_05', ...
    'ProxyWheelJoint_06', ...
    'ProxyWheelJoint_07', ...
    'ProxyWheelJoint_08', ...
    'ProxyWheelJoint_09', ...
    'ProxyWheelJoint_10'});

local_create_group_if_missing(runningGearPath, 'SuspensionAssembly', { ...
    'SuspAnchor_LF', ...
    'SuspAnchor_LM', ...
    'SuspAnchor_LR', ...
    'SuspAnchor_RF', ...
    'SuspAnchor_RM', ...
    'SuspAnchor_RR', ...
    'SuspAlignIn_LF', ...
    'SuspAlignIn_LM', ...
    'SuspAlignIn_LR', ...
    'SuspAlignIn_RF', ...
    'SuspAlignIn_RM', ...
    'SuspAlignIn_RR', ...
    'Suspension_LF', ...
    'Suspension_LM', ...
    'Suspension_LR', ...
    'Suspension_RF', ...
    'Suspension_RM', ...
    'Suspension_RR', ...
    'SuspAlignOut_LF', ...
    'SuspAlignOut_LM', ...
    'SuspAlignOut_LR', ...
    'SuspAlignOut_RF', ...
    'SuspAlignOut_RM', ...
    'SuspAlignOut_RR'});

local_create_group_if_missing(runningGearPath, 'BodyGeometryAssembly', { ...
    'ReferenceFrame', ...
    'HeadingFlip', ...
    'Transform', ...
    'Transform1', ...
    'Transform2', ...
    'Transform3', ...
    'Transform4', ...
    'Transform5', ...
    'Transform6', ...
    'Transform7', ...
    'Transform8', ...
    'Transform9', ...
    'Transform10', ...
    'Transform11', ...
    'Transform12', ...
    'Transform13', ...
    'Transform14', ...
    'Transform15', ...
    'Transform16', ...
    'Transform17', ...
    'Transform18', ...
    'Transform19', ...
    'Transform20', ...
    'Transform21', ...
    'Transform22', ...
    'Transform23', ...
    'Transform24', ...
    'Transform25', ...
    'Transform26', ...
    'STEP_1_RIGID', ...
    'STEP_1_RIGID1', ...
    'STEP_1_RIGID2', ...
    'STEP_1_RIGID3', ...
    'STEP_1_RIGID4', ...
    'STEP_2_RIGID', ...
    'STEP_2_RIGID1', ...
    'STEP_2_RIGID2', ...
    'STEP_2_RIGID3', ...
    'STEP_3_RIGID', ...
    'STEP_3_RIGID1', ...
    'STEP_4_RIGID', ...
    'STEP_4_RIGID1', ...
    'STEP_5_RIGID', ...
    'STEP_5_RIGID1', ...
    'STEP_6_RIGID', ...
    'STEP_6_RIGID1', ...
    'STEP_7_RIGID', ...
    'STEP_7_RIGID1', ...
    'STEP_8_RIGID', ...
    'STEP_8_RIGID1', ...
    'STEP_9_RIGID', ...
    'STEP_9_RIGID1', ...
    'STEP_10_RIGID', ...
    'STEP_10_RIGID1', ...
    'STEP_11_RIGID', ...
    'STEP_12_RIGID'});

local_rename_if_needed([runningGearPath '/WheelTorqueDistribution'], 'In1', 'WheelTorqueVector');
local_rename_if_needed([runningGearPath '/WheelTorqueDistribution'], 'output', 'RightWheelTorquePSOut');
local_rename_if_needed([runningGearPath '/WheelTorqueDistribution'], 'output1', 'LeftWheelTorquePSOut');

visualizationPath = [runningGearPath '/VisualizationAnchors'];
local_delete_if_exists(visualizationPath, 'Conn1');
local_delete_if_exists(visualizationPath, 'Conn2');
local_delete_if_exists(visualizationPath, 'Conn3');
local_delete_if_exists(visualizationPath, 'Conn4');
local_delete_if_exists(visualizationPath, 'Conn5');
local_delete_if_exists(visualizationPath, 'Conn6');
local_delete_if_exists(visualizationPath, 'Conn7');
local_delete_if_exists(visualizationPath, 'Conn8');
local_delete_if_exists(visualizationPath, 'Conn9');
local_rename_if_needed(visualizationPath, 'Conn10', 'BodyAnchorFrame');

suspensionPath = [runningGearPath '/SuspensionAssembly'];
local_rebuild_suspension_architecture(suspensionPath, runningGearPath, visualizationPath);
local_refine_ground_contact_layout([runningGearPath '/GroundAndContactAssembly']);
local_repair_wheel_torque_routing([runningGearPath '/WheelsetAssembly']);
local_refine_body_geometry_layout([runningGearPath '/BodyGeometryAssembly']);
local_layout_running_gear(runningGearPath);

save_system(modelName);
fprintf('Refactored visual architecture: %s\n', modelPath);
end

function local_rename_if_needed(parentPath, oldName, newName)
if ~isempty(find_system(parentPath, 'SearchDepth', 1, 'Name', newName))
    return;
end

match = find_system(parentPath, 'SearchDepth', 1, 'Name', oldName);
if isempty(match)
    return;
end

set_param(match{1}, 'Name', newName);
end

function local_create_group_if_missing(parentPath, groupName, blockNames)
if ~isempty(find_system(parentPath, 'SearchDepth', 1, 'Name', groupName))
    return;
end

blockPaths = strings(0, 1);
for idx = 1:numel(blockNames)
    candidate = [parentPath '/' blockNames{idx}];
    if local_block_exists(candidate)
        blockPaths(end+1, 1) = string(candidate); %#ok<AGROW>
    end
end

if numel(blockPaths) < 2
    return;
end

handles = get_param(cellstr(blockPaths), 'Handle');
if iscell(handles)
    handles = cell2mat(handles);
end

Simulink.BlockDiagram.createSubsystem(handles, 'Name', groupName, 'MakeNameUnique', 'off');
end

function tf = local_block_exists(blockPath)
tf = ~isempty(find_system(fileparts(blockPath), 'SearchDepth', 1, 'Name', local_leaf_name(blockPath)));
end

function local_arrange_if_loaded(systemPath)
if isempty(find_system(fileparts(systemPath), 'SearchDepth', 1, 'Name', local_leaf_name(systemPath)))
    return;
end

try
    Simulink.BlockDiagram.arrangeSystem(systemPath);
catch
end
end

function local_set_position_if_exists(parentPath, blockName, position)
match = find_system(parentPath, 'SearchDepth', 1, 'Name', blockName);
if isempty(match)
    return;
end

set_param(match{1}, 'Position', position);
end

function local_delete_if_exists(parentPath, blockName)
match = find_system(parentPath, 'SearchDepth', 1, 'Name', blockName);
if isempty(match)
    return;
end

delete_block(match{1});
end

function local_rebuild_suspension_architecture(suspensionPath, ~, ~)
local_create_group_if_missing(suspensionPath, 'SuspensionPath_LF', { ...
    'SuspAnchor_LF', 'SuspAlignIn_LF', 'Suspension_LF', 'SuspAlignOut_LF'});
local_create_group_if_missing(suspensionPath, 'SuspensionPath_LM', { ...
    'SuspAnchor_LM', 'SuspAlignIn_LM', 'Suspension_LM', 'SuspAlignOut_LM'});
local_create_group_if_missing(suspensionPath, 'SuspensionPath_LR', { ...
    'SuspAnchor_LR', 'SuspAlignIn_LR', 'Suspension_LR', 'SuspAlignOut_LR'});
local_create_group_if_missing(suspensionPath, 'SuspensionPath_RF', { ...
    'SuspAnchor_RF', 'SuspAlignIn_RF', 'Suspension_RF', 'SuspAlignOut_RF'});
local_create_group_if_missing(suspensionPath, 'SuspensionPath_RM', { ...
    'SuspAnchor_RM', 'SuspAlignIn_RM', 'Suspension_RM', 'SuspAlignOut_RM'});
local_create_group_if_missing(suspensionPath, 'SuspensionPath_RR', { ...
    'SuspAnchor_RR', 'SuspAlignIn_RR', 'Suspension_RR', 'SuspAlignOut_RR'});

pathNames = {'LF','LM','LR','RF','RM','RR'};
for idx = 1:numel(pathNames)
    pathName = pathNames{idx};
    pathSys = [suspensionPath '/SuspensionPath_' pathName];
    local_rename_if_needed(pathSys, 'Conn1', 'BodyMount');
    local_rename_if_needed(pathSys, 'Conn2', 'WheelMount');
    local_configure_pmioport([pathSys '/BodyMount'], 'Left', 1);
    local_configure_pmioport([pathSys '/WheelMount'], 'Right', 2);
end

local_rename_if_needed(suspensionPath, 'Conn1', 'Body_RF');
local_rename_if_needed(suspensionPath, 'Conn2', 'Wheel_RF');
local_rename_if_needed(suspensionPath, 'Conn3', 'Wheel_RM');
local_rename_if_needed(suspensionPath, 'Conn4', 'Wheel_RR');
local_rename_if_needed(suspensionPath, 'Conn5', 'Body_Shared_LF_LM_RM');
local_rename_if_needed(suspensionPath, 'Conn6', 'Body_LR');
local_rename_if_needed(suspensionPath, 'Conn7', 'Body_RR');
local_rename_if_needed(suspensionPath, 'Conn8', 'Wheel_LR');
local_rename_if_needed(suspensionPath, 'Conn9', 'Wheel_LF');
local_rename_if_needed(suspensionPath, 'Conn10', 'Wheel_LM');

local_set_position_if_exists(suspensionPath, 'Body_RF', [20 320 100 336]);
local_set_position_if_exists(suspensionPath, 'Body_Shared_LF_LM_RM', [20 165 145 181]);
local_set_position_if_exists(suspensionPath, 'Body_LR', [20 245 100 261]);
local_set_position_if_exists(suspensionPath, 'Body_RR', [20 400 100 416]);

local_set_position_if_exists(suspensionPath, 'SuspensionPath_LF', [185 40 360 100]);
local_set_position_if_exists(suspensionPath, 'SuspensionPath_LM', [185 120 360 180]);
local_set_position_if_exists(suspensionPath, 'SuspensionPath_LR', [185 200 360 260]);
local_set_position_if_exists(suspensionPath, 'SuspensionPath_RF', [185 280 360 340]);
local_set_position_if_exists(suspensionPath, 'SuspensionPath_RM', [185 360 360 420]);
local_set_position_if_exists(suspensionPath, 'SuspensionPath_RR', [185 440 360 500]);

local_set_position_if_exists(suspensionPath, 'Wheel_LF', [430 60 505 76]);
local_set_position_if_exists(suspensionPath, 'Wheel_LM', [430 140 505 156]);
local_set_position_if_exists(suspensionPath, 'Wheel_LR', [430 220 505 236]);
local_set_position_if_exists(suspensionPath, 'Wheel_RF', [430 300 505 316]);
local_set_position_if_exists(suspensionPath, 'Wheel_RM', [430 380 505 396]);
local_set_position_if_exists(suspensionPath, 'Wheel_RR', [430 460 505 476]);

for idx = 1:numel(pathNames)
    pathTag = pathNames{idx};
    pathSys = [suspensionPath '/SuspensionPath_' pathTag];
    local_set_position_if_exists(pathSys, 'BodyMount', [20 22 55 36]);
    local_set_position_if_exists(pathSys, ['SuspAnchor_' pathTag], [75 10 115 48]);
    local_set_position_if_exists(pathSys, ['SuspAlignIn_' pathTag], [135 10 175 48]);
    local_set_position_if_exists(pathSys, ['Suspension_' pathTag], [195 10 235 48]);
    local_set_position_if_exists(pathSys, ['SuspAlignOut_' pathTag], [255 10 295 48]);
    local_set_position_if_exists(pathSys, 'WheelMount', [320 22 355 36]);
end
end

function local_refine_ground_contact_layout(groundPath)
local_rename_if_needed(groundPath, 'Conn1', 'ContactPose_08_In');
local_rename_if_needed(groundPath, 'Conn2', 'ContactPose_06_In');
local_rename_if_needed(groundPath, 'Conn3', 'ContactPose_04_In');
local_rename_if_needed(groundPath, 'Conn4', 'ContactPose_07_In');
local_rename_if_needed(groundPath, 'Conn5', 'ContactPose_01_In');
local_rename_if_needed(groundPath, 'Conn6', 'ContactPose_10_In');
local_rename_if_needed(groundPath, 'Conn7', 'GroundFrame');
local_rename_if_needed(groundPath, 'Conn8', 'ContactPose_09_In');
local_delete_if_exists(groundPath, 'Conn9');
local_delete_if_exists(groundPath, 'ContactFrame_05');
local_rename_if_needed(groundPath, 'Conn10', 'ContactPose_05_In');
local_rename_if_needed(groundPath, 'Conn11', 'ContactPose_02_In');
local_rename_if_needed(groundPath, 'Conn12', 'ContactPose_03_In');

local_set_position_if_exists(fileparts(groundPath), 'GroundAndContactAssembly', [1040 2440 1880 3720]);
local_set_position_if_exists(groundPath, 'GroundGridSurface', [50 420 210 560]);
local_set_position_if_exists(groundPath, 'GroundFrame', [760 470 790 484]);
local_connect_named_ports(groundPath, 'GroundGridSurface', 'G', 'GroundContactForce_04', 'B');
local_connect_named_ports(groundPath, 'GroundGridSurface', 'G', 'GroundContactForce_08', 'B');
local_connect_named_ports(groundPath, 'GroundGridSurface', 'G', 'GroundContactForce_09', 'B');

portRows = { ...
    'ContactPose_01_In', 1; ...
    'ContactPose_02_In', 2; ...
    'ContactPose_03_In', 3; ...
    'ContactPose_04_In', 4; ...
    'ContactPose_05_In', 5; ...
    'ContactPose_06_In', 6; ...
    'ContactPose_07_In', 7; ...
    'ContactPose_08_In', 8; ...
    'ContactPose_09_In', 9; ...
    'ContactPose_10_In', 10};
for idx = 1:size(portRows, 1)
    portName = portRows{idx, 1};
    row = portRows{idx, 2};
    y = 35 + (row - 1) * 95;
    local_set_position_if_exists(groundPath, portName, [760 y 790 y+14]);
end

for idx = 1:10
    y = 35 + (idx - 1) * 95;
    forceName = sprintf('GroundContactForce_%02d', idx);
    cloudName = sprintf('GroundContactPointCloud_%02d', idx);
    poseName = sprintf('GroundContactPose_%02d', idx);
    local_set_position_if_exists(groundPath, forceName, [250 y 340 y+72]);
    local_set_position_if_exists(groundPath, cloudName, [405 y 525 y+72]);
    local_set_position_if_exists(groundPath, poseName, [610 y 690 y+60]);
end
end

function local_repair_wheel_torque_routing(wheelsetPath)
% Keep all right-side proxy wheel joints on the same physical-signal torque node.
rightSource = 'ProxyWheelJoint_09';
rightJoints = {'ProxyWheelJoint_06', 'ProxyWheelJoint_07', 'ProxyWheelJoint_08', 'ProxyWheelJoint_10'};
for idx = 1:numel(rightJoints)
    local_connect_named_ports(wheelsetPath, rightSource, 'ti', rightJoints{idx}, 'ti');
end
end

function local_layout_running_gear(runningGearPath)
local_set_position_if_exists(runningGearPath, 'F', [20 210 50 224]);
local_set_position_if_exists(runningGearPath, 'H', [20 805 50 819]);
local_set_position_if_exists(runningGearPath, 'WheelSpeedCmd', [70 1235 170 1265]);
local_set_position_if_exists(runningGearPath, 'VisualizationAnchors', [500 20 760 130]);
local_set_position_if_exists(runningGearPath, 'BodyGeometryAssembly', [70 170 330 870]);
local_set_position_if_exists(runningGearPath, 'WheelsetAssembly', [500 170 760 870]);
local_set_position_if_exists(runningGearPath, 'GroundAndContactAssembly', [950 170 1220 870]);
local_set_position_if_exists(runningGearPath, 'SuspensionAssembly', [500 930 760 1160]);
local_set_position_if_exists(runningGearPath, 'WheelTorqueDistribution', [500 1210 760 1345]);
end

function local_refine_body_geometry_layout(bodyPath)
if ~isempty(find_system(bodyPath, 'SearchDepth', 1, 'Name', 'Conn30'))
    bodyFramePort = 'Conn30';
else
    bodyFramePort = 'BodyFrame_Out';
end

local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform3', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform7', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform10', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform11', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform12', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform15', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform17', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform18', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform19', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform9', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform20', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform22', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform24', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform25', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform26', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'Transform14', 'B');
local_connect_named_ports(bodyPath, bodyFramePort, 'RConn1', 'HeadingFlip', 'F');
local_rename_if_needed(bodyPath, 'Conn30', 'BodyFrame_Out');
local_delete_if_exists(bodyPath, 'Conn18');
local_delete_if_exists(bodyPath, 'Conn27');
local_delete_if_exists(bodyPath, 'Conn28');
local_delete_if_exists(bodyPath, 'Conn29');
end

function local_connect_named_ports(parentPath, sourceBlock, sourcePort, destBlock, destPort)
try
    add_line(parentPath, [sourceBlock '/' sourcePort], [destBlock '/' destPort], 'autorouting', 'on');
catch
    try
        src = local_get_named_port_handle([parentPath '/' sourceBlock], sourcePort);
        dst = local_get_named_port_handle([parentPath '/' destBlock], destPort);
        if ~isempty(src) && ~isempty(dst)
            add_line(parentPath, src, dst, 'autorouting', 'on');
        end
    catch
    end
end
end

function portHandle = local_get_named_port_handle(blockPath, portName)
portHandle = [];
ph = get_param(blockPath, 'PortHandles');
portName = char(portName);
tokens = regexp(portName, '^(LConn|RConn)(\d+)$', 'tokens', 'once');
if ~isempty(tokens)
    side = tokens{1};
    idx = str2double(tokens{2});
    if isfield(ph, side) && numel(ph.(side)) >= idx
        portHandle = ph.(side)(idx);
    end
    return;
end

switch portName
    case {'B', 'LConn'}
        if isfield(ph, 'LConn') && ~isempty(ph.LConn)
            portHandle = ph.LConn(1);
        end
    case {'F', 'RConn'}
        if isfield(ph, 'RConn') && ~isempty(ph.RConn)
            portHandle = ph.RConn(1);
        end
    case 'port'
        if isfield(ph, 'RConn') && ~isempty(ph.RConn)
            portHandle = ph.RConn(1);
        elseif isfield(ph, 'LConn') && ~isempty(ph.LConn)
            portHandle = ph.LConn(1);
        end
end
end

function local_copy_pmioport_if_missing(parentPath, sourceName, targetName)
if ~isempty(find_system(parentPath, 'SearchDepth', 1, 'Name', targetName))
    return;
end

src = find_system(parentPath, 'SearchDepth', 1, 'Name', sourceName);
if isempty(src)
    return;
end

add_block(src{1}, [parentPath '/' targetName], 'MakeNameUnique', 'off');
end

function local_configure_pmioport(blockPath, side, portNum)
if isempty(find_system(fileparts(blockPath), 'SearchDepth', 1, 'Name', local_leaf_name(blockPath)))
    return;
end

set_param(blockPath, 'Side', side, 'Port', num2str(portNum));
end

function local_delete_all_lines(systemPath)
lineHandles = get_param(systemPath, 'Lines');
if isstruct(lineHandles)
    lineHandles = [lineHandles.Handle];
end
lineHandles = lineHandles(:).';
lineHandles = lineHandles(isfinite(lineHandles));
if isempty(lineHandles)
    return;
end
lineHandles = unique(double(lineHandles));
for idx = 1:numel(lineHandles)
    if lineHandles(idx) == -1
        continue;
    end
    try
        delete_line(lineHandles(idx));
    catch
    end
end
end

function local_connect_pmio(systemPath, sourcePath, sourceSide, destPath, destSide)
sourcePath = local_resolve_block_path(systemPath, sourcePath);
destPath = local_resolve_block_path(systemPath, destPath);
src = local_get_conn_handle(sourcePath, sourceSide);
dst = local_get_conn_handle(destPath, destSide);
if isempty(src) || isempty(dst)
    return;
end

try
    add_line(systemPath, src, dst, 'autorouting', 'on');
catch
end
end

function blockPath = local_resolve_block_path(systemPath, blockPath)
if contains(blockPath, '/')
    return;
end
blockPath = [systemPath '/' blockPath];
end

function connHandle = local_get_conn_handle(blockPath, whichSide)
connHandle = [];
ph = get_param(blockPath, 'PortHandles');
switch lower(whichSide)
    case 'left'
        if isfield(ph, 'LConn') && ~isempty(ph.LConn)
            connHandle = ph.LConn(1);
        end
    case 'right'
        if isfield(ph, 'RConn') && ~isempty(ph.RConn)
            connHandle = ph.RConn(1);
        end
    otherwise
        if isfield(ph, 'RConn') && ~isempty(ph.RConn)
            connHandle = ph.RConn(1);
        elseif isfield(ph, 'LConn') && ~isempty(ph.LConn)
            connHandle = ph.LConn(1);
        end
end
end

function name = local_leaf_name(blockPath)
parts = regexp(blockPath, '/', 'split');
name = parts{end};
end
