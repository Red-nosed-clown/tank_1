function build_tank1_brake_platform(scenarioId)
%BUILD_TANK1_BRAKE_PLATFORM Build the first hybrid brake platform for tank1.

if nargin < 1 || isempty(scenarioId)
    scenarioId = 1;
end

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

srcPath = paths.files.proxyDriveModel;
tgtPath = paths.files.mainModel;
srcModel = 'tank1_proxy_drive';
tgtModel = 'tank1_brake_platform';

tank1_brake_platform_init(scenarioId);
tank1Brake = evalin('base', 'tank1Brake');

if bdIsLoaded(tgtModel)
    close_system(tgtModel, 0);
end

if ~bdIsLoaded(srcModel)
    load_system(srcPath);
end

save_system(srcModel, tgtPath);
load_system(tgtPath);

set_param(tgtModel, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode23t', ...
    'StopTime', 'tank1Brake.scenario.t_stop', ...
    'InitFcn', model_init_callback(), ...
    'PreLoadFcn', model_preload_callback());

set_param([tgtModel '/Solver Configuration'], ...
    'UseLocalSolver', 'on', ...
    'LocalSolverSampleTime', '0.001', ...
    'MultibodyUseLocalSolver', 'on', ...
    'MultibodyLocalSolverSampleTime', '0.001');

fix_geometry_paths(tgtModel, paths);
configure_root_pose_chain(tgtModel);
configure_wheel_visual_commands(tgtModel);
add_brake_platform_core(tgtModel, tank1Brake);

save_system(tgtModel, tgtPath);
set_param(tgtModel, 'SimulationCommand', 'update');
simOut = sim(tgtModel, 'StopTime', num2str(min(4.0, tank1Brake.scenario.t_stop)));
assignin('base', 'tank1BrakeLastSimOut', simOut);
open_system(tgtModel);

fprintf('MODEL=%s\n', tgtPath);
fprintf('SCENARIO=%d %s\n', scenarioId, tank1Brake.scenario.name);
end

function configure_root_pose_chain(model)
rootPath = model;

delete_if_exists(rootPath, { ...
    'ProxyZeroAccel', 'ProxyForwardSpeed', 'ProxyForwardDistance', ...
    'ProxyForwardDistancePS', 'ProxyForwardAxisIn', ...
    'ProxyForwardAxisOut', 'ProxyForwardJoint'});

add_actuated_joint(rootPath, 'BodyX', 'Prismatic', [120 40 320 110], 'x');
add_actuated_joint(rootPath, 'BodyY', 'Prismatic', [360 40 560 110], 'y');
add_actuated_joint(rootPath, 'BodyZ', 'Prismatic', [600 40 800 110], 'z');
add_actuated_joint(rootPath, 'BodyYaw', 'Revolute', [840 40 1040 110], 'y');
add_actuated_joint(rootPath, 'BodyPitch', 'Revolute', [1080 40 1280 110], 'z');
add_actuated_joint(rootPath, 'BodyRoll', 'Revolute', [1320 40 1520 110], 'x');

unlink_frame([rootPath '/Transform']);

connect_frame_chain(rootPath, ...
    {'Transform', 'BodyX_AxisIn', 'BodyX_Joint', 'BodyX_AxisOut', ...
     'BodyY_AxisIn', 'BodyY_Joint', 'BodyY_AxisOut', ...
     'BodyZ_AxisIn', 'BodyZ_Joint', 'BodyZ_AxisOut', ...
     'BodyYaw_AxisIn', 'BodyYaw_Joint', 'BodyYaw_AxisOut', ...
     'BodyPitch_AxisIn', 'BodyPitch_Joint', 'BodyPitch_AxisOut', ...
     'BodyRoll_AxisIn', 'BodyRoll_Joint', 'BodyRoll_AxisOut', 'STEP_1_RIGID'});
end

function configure_wheel_visual_commands(model)
subsystemPath = [model '/STEP_1_RIGID'];

delete_if_exists(subsystemPath, { ...
    'ProxyWheelZeroAccel', 'ProxyWheelSpeedState', ...
    'ProxyWheelAngleState', 'ProxyWheelCommandPS', ...
    'WheelAngleLeft', 'WheelAngleRight', ...
    'WheelLeftPS', 'WheelRightPS'});

ensure_inport(subsystemPath, 'WheelAngleLeft', [50 20 80 40]);
ensure_inport(subsystemPath, 'WheelAngleRight', [50 70 80 90]);

add_block('nesl_utility/Simulink-PS Converter', [subsystemPath '/WheelLeftPS'], ...
    'Unit', 'rad', ...
    'FilteringAndDerivatives', 'filter', ...
    'InputFilterTimeConstant', '0.01', ...
    'SimscapeFilterOrder', '2', ...
    'Position', [130 10 240 50]);
add_block('nesl_utility/Simulink-PS Converter', [subsystemPath '/WheelRightPS'], ...
    'Unit', 'rad', ...
    'FilteringAndDerivatives', 'filter', ...
    'InputFilterTimeConstant', '0.01', ...
    'SimscapeFilterOrder', '2', ...
    'Position', [130 60 240 100]);

safe_add_line(subsystemPath, 'WheelAngleLeft/1', 'WheelLeftPS/1');
safe_add_line(subsystemPath, 'WheelAngleRight/1', 'WheelRightPS/1');

leftJointIds = 1:5;
rightJointIds = 6:10;
for idx = leftJointIds
    connect_joint_ps_input(subsystemPath, 'WheelLeftPS', sprintf('ProxyWheelJoint_%02d', idx));
end
for idx = rightJointIds
    connect_joint_ps_input(subsystemPath, 'WheelRightPS', sprintf('ProxyWheelJoint_%02d', idx));
end
end

function add_brake_platform_core(model, tank1Brake)
rootPath = model;

delete_if_exists(rootPath, { ...
    'BrakeClock', 'BrakeStateMux', 'BrakeFcnInputMux', ...
    'BrakeRHS', 'BrakeOutputs', 'BrakeRHSDemux', 'BrakeOutDemux', ...
    'State_x', 'State_z', 'State_yaw', 'State_u', 'State_v', 'State_r', ...
    'State_pitch', 'State_pitch_rate', 'State_roll', 'State_roll_rate', ...
    'State_wL', 'State_wR', 'State_angleL', 'State_angleR', ...
    'BodyX_PS', 'BodyY_PS', 'BodyZ_PS', 'BodyYaw_PS', ...
    'BodyPitch_PS', 'BodyRoll_PS', 'ScenarioId', 'ScenarioDisplay', ...
    'MuDisplayLeft', 'MuDisplayRight', 'YawRateDisplay', ...
    'SpeedDisplay', 'MonitorScope', 'AttitudeScope', ...
    'MonitorMux', 'MotionMux', 'BrakeMonitorLog', 'BrakeMotionLog'});

add_block('simulink/Sources/Clock', [rootPath '/BrakeClock'], ...
    'Position', [70 320 100 340]);

stateNames = { ...
    'x', 'z', 'yaw', 'u', 'v', 'r', 'pitch', 'pitch_rate', ...
    'roll', 'roll_rate', 'wL', 'wR', 'angleL', 'angleR'};
initialValues = [ ...
    tank1Brake.params.initial_x, ...
    tank1Brake.params.initial_z, ...
    tank1Brake.params.initial_yaw, ...
    tank1Brake.params.initial_speed, ...
    0.0, ...
    0.0, ...
    tank1Brake.params.initial_pitch, ...
    0.0, ...
    tank1Brake.params.initial_roll, ...
    0.0, ...
    tank1Brake.params.initial_wheel_speed, ...
    tank1Brake.params.initial_wheel_speed, ...
    0.0, ...
    0.0];

baseY = 180;
for idx = 1:numel(stateNames)
    blockPath = [rootPath '/State_' stateNames{idx}];
    add_block('simulink/Continuous/Integrator', blockPath, ...
        'InitialCondition', num2str(initialValues(idx), 16), ...
        'Position', [220 baseY + 40 * (idx - 1) 260 baseY + 24 + 40 * (idx - 1)]);
end

add_block('simulink/Signal Routing/Mux', [rootPath '/BrakeStateMux'], ...
    'Inputs', num2str(numel(stateNames)), ...
    'Position', [330 300 335 300 + 20 * numel(stateNames)]);
add_block('simulink/Signal Routing/Mux', [rootPath '/BrakeFcnInputMux'], ...
    'Inputs', '2', ...
    'Position', [405 320 410 395]);

add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [rootPath '/BrakeRHS'], ...
    'MATLABFcn', 'tank1_brake_rhs(u)', ...
    'OutputDimensions', '14', ...
    'Position', [470 310 620 350]);
add_block('simulink/Signal Routing/Demux', [rootPath '/BrakeRHSDemux'], ...
    'Outputs', '14', ...
    'Position', [680 255 685 535]);

add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
    [rootPath '/BrakeOutputs'], ...
    'MATLABFcn', 'tank1_brake_outputs(u)', ...
    'OutputDimensions', '16', ...
    'Position', [470 390 620 430]);
add_block('simulink/Signal Routing/Demux', [rootPath '/BrakeOutDemux'], ...
    'Outputs', '16', ...
    'Position', [680 350 685 670]);

for idx = 1:numel(stateNames)
    safe_add_line(rootPath, sprintf('State_%s/1', stateNames{idx}), sprintf('BrakeStateMux/%d', idx));
    safe_add_line(rootPath, sprintf('BrakeRHSDemux/%d', idx), sprintf('State_%s/1', stateNames{idx}));
end
safe_add_line(rootPath, 'BrakeStateMux/1', 'BrakeFcnInputMux/1');
safe_add_line(rootPath, 'BrakeClock/1', 'BrakeFcnInputMux/2');
safe_add_line(rootPath, 'BrakeFcnInputMux/1', 'BrakeRHS/1');
safe_add_line(rootPath, 'BrakeFcnInputMux/1', 'BrakeOutputs/1');
safe_add_line(rootPath, 'BrakeRHS/1', 'BrakeRHSDemux/1');
safe_add_line(rootPath, 'BrakeOutputs/1', 'BrakeOutDemux/1');

add_pose_converter(rootPath, 'BodyX_PS', 'm', [760 80 880 110]);
add_pose_converter(rootPath, 'BodyY_PS', 'm', [760 125 880 155]);
add_pose_converter(rootPath, 'BodyZ_PS', 'm', [760 170 880 200]);
add_pose_converter(rootPath, 'BodyYaw_PS', 'rad', [760 215 880 245]);
add_pose_converter(rootPath, 'BodyPitch_PS', 'rad', [760 260 880 290]);
add_pose_converter(rootPath, 'BodyRoll_PS', 'rad', [760 305 880 335]);

safe_add_line(rootPath, 'BrakeOutDemux/1', 'BodyX_PS/1');
safe_add_line(rootPath, 'BrakeOutDemux/2', 'BodyY_PS/1');
safe_add_line(rootPath, 'BrakeOutDemux/3', 'BodyZ_PS/1');
safe_add_line(rootPath, 'BrakeOutDemux/4', 'BodyYaw_PS/1');
safe_add_line(rootPath, 'BrakeOutDemux/5', 'BodyPitch_PS/1');
safe_add_line(rootPath, 'BrakeOutDemux/6', 'BodyRoll_PS/1');

connect_joint_input(rootPath, 'BodyX_Joint', 'BodyX_PS');
connect_joint_input(rootPath, 'BodyY_Joint', 'BodyY_PS');
connect_joint_input(rootPath, 'BodyZ_Joint', 'BodyZ_PS');
connect_joint_input(rootPath, 'BodyYaw_Joint', 'BodyYaw_PS');
connect_joint_input(rootPath, 'BodyPitch_Joint', 'BodyPitch_PS');
connect_joint_input(rootPath, 'BodyRoll_Joint', 'BodyRoll_PS');

safe_add_line(rootPath, 'BrakeOutDemux/7', 'STEP_1_RIGID/1');
safe_add_line(rootPath, 'BrakeOutDemux/8', 'STEP_1_RIGID/2');

add_block('simulink/Sources/Constant', [rootPath '/ScenarioId'], ...
    'Value', 'tank1Brake.scenario.id', ...
    'Position', [760 370 820 390]);
add_block('simulink/Sinks/Display', [rootPath '/ScenarioDisplay'], ...
    'Position', [860 360 930 400]);
safe_add_line(rootPath, 'ScenarioId/1', 'ScenarioDisplay/1');

add_display(rootPath, 'MuDisplayLeft', [760 420 840 450], 'BrakeOutDemux/9');
add_display(rootPath, 'MuDisplayRight', [760 465 840 495], 'BrakeOutDemux/10');
add_display(rootPath, 'YawRateDisplay', [760 510 840 540], 'BrakeOutDemux/11');
add_display(rootPath, 'SpeedDisplay', [760 555 840 585], 'BrakeOutDemux/12');

add_block('simulink/Sinks/Scope', [rootPath '/MonitorScope'], ...
    'NumInputPorts', '4', ...
    'Position', [900 430 1060 560]);
safe_add_line(rootPath, 'BrakeOutDemux/9', 'MonitorScope/1');
safe_add_line(rootPath, 'BrakeOutDemux/10', 'MonitorScope/2');
safe_add_line(rootPath, 'BrakeOutDemux/11', 'MonitorScope/3');
safe_add_line(rootPath, 'BrakeOutDemux/12', 'MonitorScope/4');

add_block('simulink/Sinks/Scope', [rootPath '/AttitudeScope'], ...
    'NumInputPorts', '4', ...
    'Position', [1090 430 1250 560]);
safe_add_line(rootPath, 'BrakeOutDemux/5', 'AttitudeScope/1');
safe_add_line(rootPath, 'BrakeOutDemux/6', 'AttitudeScope/2');
safe_add_line(rootPath, 'BrakeOutDemux/13', 'AttitudeScope/3');
safe_add_line(rootPath, 'BrakeOutDemux/14', 'AttitudeScope/4');

add_block('simulink/Signal Routing/Mux', [rootPath '/MonitorMux'], ...
    'Inputs', '8', ...
    'Position', [900 610 905 760]);
for idx = 9:16
    safe_add_line(rootPath, sprintf('BrakeOutDemux/%d', idx), sprintf('MonitorMux/%d', idx - 8));
end
add_block('simulink/Sinks/To Workspace', [rootPath '/BrakeMonitorLog'], ...
    'VariableName', 'tank1BrakeMonitor', ...
    'SaveFormat', 'Structure With Time', ...
    'Position', [960 670 1070 700]);
safe_add_line(rootPath, 'MonitorMux/1', 'BrakeMonitorLog/1');

add_block('simulink/Signal Routing/Mux', [rootPath '/MotionMux'], ...
    'Inputs', '8', ...
    'Position', [1110 610 1115 760]);
for idx = 1:8
    safe_add_line(rootPath, sprintf('BrakeOutDemux/%d', idx), sprintf('MotionMux/%d', idx));
end
add_block('simulink/Sinks/To Workspace', [rootPath '/BrakeMotionLog'], ...
    'VariableName', 'tank1BrakeMotion', ...
    'SaveFormat', 'Structure With Time', ...
    'Position', [1170 670 1280 700]);
safe_add_line(rootPath, 'MotionMux/1', 'BrakeMotionLog/1');
end

function add_actuated_joint(parentPath, baseName, jointKind, position, axisName)
axisInPath = [parentPath '/' baseName '_AxisIn'];
jointPath = [parentPath '/' baseName '_Joint'];
axisOutPath = [parentPath '/' baseName '_AxisOut'];

add_block('sm_lib/Frames and Transforms/Rigid Transform', axisInPath, ...
    'Position', [position(1) position(2) position(1) + 60 position(4)]);
add_block(sprintf('sm_lib/Joints/%s Joint', jointKind), jointPath, ...
    'Position', [position(1) + 90 position(2) position(1) + 175 position(4)]);
add_block('sm_lib/Frames and Transforms/Rigid Transform', axisOutPath, ...
    'Position', [position(1) + 205 position(2) position(1) + 265 position(4)]);

switch axisName
    case 'x'
        set_axis_align(axisInPath, 90, [0 1 0]);
        set_axis_align(axisOutPath, -90, [0 1 0]);
    case 'y'
        set_axis_align(axisInPath, -90, [1 0 0]);
        set_axis_align(axisOutPath, 90, [1 0 0]);
    case 'z'
        set_axis_align(axisInPath, 0, [0 0 1]);
        set_axis_align(axisOutPath, 0, [0 0 1]);
    otherwise
        error('Unknown axis: %s', axisName);
end

set_param(jointPath, 'MotionActuationMode', 'InputMotion');
set_param(jointPath, 'TorqueActuationMode', 'ComputedTorque');
end

function set_axis_align(blockPath, angleDeg, axisVec)
set_param(blockPath, ...
    'RotationMethod', 'ArbitraryAxis', ...
    'RotationAngle', num2str(angleDeg), ...
    'RotationArbitraryAxis', mat2str(axisVec));
end

function connect_frame_chain(parentPath, blockNames)
for idx = 1:(numel(blockNames) - 1)
    srcPath = [parentPath '/' blockNames{idx}];
    dstPath = [parentPath '/' blockNames{idx + 1}];
    srcHandle = get_frame_out_port(srcPath);
    dstHandle = get_frame_in_port(dstPath);
    add_line(parentPath, srcHandle, dstHandle, 'autorouting', 'on');
end
end

function connect_joint_input(parentPath, jointName, converterName)
jointPath = [parentPath '/' jointName];
converterPath = [parentPath '/' converterName];
phJoint = get_param(jointPath, 'PortHandles');
phConv = get_param(converterPath, 'PortHandles');
add_line(parentPath, phConv.RConn(1), phJoint.LConn(2), 'autorouting', 'on');
end

function connect_joint_ps_input(parentPath, converterName, jointName)
jointPath = [parentPath '/' jointName];
converterPath = [parentPath '/' converterName];
phJoint = get_param(jointPath, 'PortHandles');
phConv = get_param(converterPath, 'PortHandles');
lineHandle = get_param(phJoint.LConn(2), 'Line');
if lineHandle ~= -1
    delete_line(lineHandle);
end
add_line(parentPath, phConv.RConn(1), phJoint.LConn(2), 'autorouting', 'on');
end

function add_pose_converter(parentPath, name, unitName, position)
add_block('nesl_utility/Simulink-PS Converter', [parentPath '/' name], ...
    'Unit', unitName, ...
    'FilteringAndDerivatives', 'filter', ...
    'InputFilterTimeConstant', '0.01', ...
    'SimscapeFilterOrder', '2', ...
    'Position', position);
end

function add_display(parentPath, displayName, position, srcSignal)
add_block('simulink/Sinks/Display', [parentPath '/' displayName], ...
    'Position', position);
safe_add_line(parentPath, srcSignal, [displayName '/1']);
end

function ensure_inport(parentPath, name, position)
if getSimulinkBlockHandle([parentPath '/' name]) ~= -1
    return;
end
add_block('simulink/Sources/In1', [parentPath '/' name], 'Position', position);
end

function safe_add_line(parentPath, src, dst)
try
    add_line(parentPath, src, dst, 'autorouting', 'on');
catch
end
end

function delete_if_exists(parentPath, blockNames)
for idx = 1:numel(blockNames)
    blockPath = [parentPath '/' blockNames{idx}];
    if getSimulinkBlockHandle(blockPath) ~= -1
        delete_block(blockPath);
    end
end
end

function unlink_frame(blockPath)
ph = get_param(blockPath, 'PortHandles');
for idx = 1:numel(ph.RConn)
    lineHandle = get_param(ph.RConn(idx), 'Line');
    if lineHandle ~= -1
        delete_line(lineHandle);
    end
end
end

function portHandle = get_frame_out_port(blockPath)
ph = get_param(blockPath, 'PortHandles');
if isfield(ph, 'RConn') && ~isempty(ph.RConn)
    portHandle = ph.RConn(1);
elseif isfield(ph, 'Outport') && ~isempty(ph.Outport)
    portHandle = ph.Outport(1);
else
    error('No output frame port for %s', blockPath);
end
end

function portHandle = get_frame_in_port(blockPath)
ph = get_param(blockPath, 'PortHandles');
if isfield(ph, 'LConn') && ~isempty(ph.LConn)
    portHandle = ph.LConn(1);
elseif isfield(ph, 'Inport') && ~isempty(ph.Inport)
    portHandle = ph.Inport(1);
else
    error('No input frame port for %s', blockPath);
end
end

function fix_geometry_paths(model, projectDir)
solidBlocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Solid');
for idx = 1:numel(solidBlocks)
    blockPath = solidBlocks{idx};
    try
        geomFile = get_param(blockPath, 'ExtGeomFileName');
    catch
        continue;
    end
    if isempty(geomFile)
        continue;
    end
    [~, name, ext] = fileparts(geomFile);
    fullGeomPath = fullfile(projectDir.data.geometry, [name ext]);
    if exist(fullGeomPath, 'file') == 2
        set_param(blockPath, 'ExtGeomFileName', fullGeomPath);
    end
end
end

function txt = model_preload_callback()
txt = [ ...
    'modelFile = get_param(bdroot,''FileName''); ' ...
    'projectRoot = fileparts(fileparts(fileparts(modelFile))); ' ...
    'addpath(fullfile(projectRoot,''project'')); ' ...
    'tank1_add_project_paths(projectRoot);'];
end

function txt = model_init_callback()
txt = [model_preload_callback() ' tank1_brake_platform_init;'];
end
