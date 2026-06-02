function simOut = run_tank1_visual_belt_contact_work(varargin)
%RUN_TANK1_VISUAL_BELT_CONTACT_WORK Run the visual belt contact work model.
% 中文说明：命令行运行一次 Panel 同源场景，并附加常用后处理结果。

state = apply_tank1_visual_brake_scene(varargin{:});

in = Simulink.SimulationInput(char(state.modelName));
in = in.setModelParameter('StopTime', num2str(state.scene.t_stop));

simOut = sim(in);
simOut.tank1DriveCommand = local_build_drive_command_struct(state.scene);
simOut = local_attach_postprocess_outputs(simOut);

assignin('base', 'tank1VisualBeltContactLastSimOut', simOut);
assignin('base', 'tank1DriveCommand', simOut.tank1DriveCommand);

fprintf('MODEL=%s\n', state.modelPath);
fprintf('SCENE=%s\n', state.scene.name);
fprintf('STOP_TIME=%.3f\n', state.scene.t_stop);
end

function commandStruct = local_build_drive_command_struct(scene)
timeVec = double(scene.command_t(:));
commandValues = [ ...
    double(scene.throttle_cmd(:)), ...
    double(scene.steer_cmd(:)), ...
    double(scene.brake_cmd(:))];

commandStruct = struct( ...
    'time', timeVec, ...
    'signals', struct( ...
        'values', commandValues, ...
        'dimensions', 3), ...
    'blockName', 'postprocess/tank1DriveCommand');
end

function simOut = local_attach_postprocess_outputs(simOut)
availableVars = simOut.who;
if any(strcmp(availableVars, 'tank1ContactPose'))
    try
        simOut.tank1BodyGroundSpeed = local_pose_to_ground_speed(simOut.tank1ContactPose);
        assignin('base', 'tank1BodyGroundSpeed', simOut.tank1BodyGroundSpeed);
    catch
    end
end

if any(strcmp(availableVars, 'tank1BodyQuaternion'))
    try
        simOut.tank1BodyEulerRPY = local_quaternion_to_euler_rpy(simOut.tank1BodyQuaternion);
        assignin('base', 'tank1BodyEulerRPY', simOut.tank1BodyEulerRPY);
    catch
    end
end

if any(strcmp(availableVars, 'tank1ContactNormalForce'))
    try
        simOut.tank1ContactNormalForceTotal = local_sum_contact_normal_force(simOut.tank1ContactNormalForce);
        assignin('base', 'tank1ContactNormalForceTotal', simOut.tank1ContactNormalForceTotal);
    catch
    end
end

if any(strcmp(availableVars, 'tank1ContactPenetrationDepth'))
    try
        simOut.tank1ContactMaxPenetrationDepth = local_max_contact_penetration(simOut.tank1ContactPenetrationDepth);
        assignin('base', 'tank1ContactMaxPenetrationDepth', simOut.tank1ContactMaxPenetrationDepth);
    catch
    end
end

if any(strcmp(availableVars, 'tank1ContactNormalForce')) && ...
        evalin('base', 'exist(''tank1Visual'', ''var'')') == 1
    try
        simOut.tank1ContactSupportMetrics = local_contact_support_metrics(simOut);
        assignin('base', 'tank1ContactSupportMetrics', simOut.tank1ContactSupportMetrics);
    catch
    end
end
end

function speedStruct = local_pose_to_ground_speed(poseStruct)
poseValues = double(poseStruct.signals.values);
vx = poseValues(:, 4);
vz = poseValues(:, 6);
groundSpeed = hypot(vx, vz);

speedStruct = struct( ...
    'time', poseStruct.time, ...
    'signals', struct( ...
        'values', groundSpeed, ...
        'dimensions', 1), ...
    'blockName', 'postprocess/tank1BodyGroundSpeed');
end

function eulerStruct = local_quaternion_to_euler_rpy(quatStruct)
quatValues = double(quatStruct.signals.values);
quatNorm = sqrt(sum(quatValues.^2, 2));
validMask = quatNorm > eps;

quatValues(validMask, :) = quatValues(validMask, :) ./ quatNorm(validMask);
quatValues(~validMask, :) = repmat([1.0 0.0 0.0 0.0], sum(~validMask), 1);

w = quatValues(:, 1);
x = quatValues(:, 2);
y = quatValues(:, 3);
z = quatValues(:, 4);

rollRad = atan2(2.0 .* (w .* x + y .* z), 1.0 - 2.0 .* (x.^2 + y.^2));
pitchArg = 2.0 .* (w .* y - z .* x);
pitchArg = min(max(pitchArg, -1.0), 1.0);
pitchRad = asin(pitchArg);
yawRad = atan2(2.0 .* (w .* z + x .* y), 1.0 - 2.0 .* (y.^2 + z.^2));

eulerStruct = struct( ...
    'time', quatStruct.time, ...
    'signals', struct( ...
        'values', [rollRad, pitchRad, yawRad], ...
        'dimensions', 3), ...
    'blockName', 'postprocess/tank1BodyEulerRPY');
end

function totalStruct = local_sum_contact_normal_force(forceStruct)
forceValues = double(forceStruct.signals.values);
if ~ismatrix(forceValues)
    forceValues = squeeze(forceValues);
end
if size(forceValues, 1) ~= numel(forceStruct.time)
    forceValues = forceValues.';
end
totalForce = sum(forceValues, 2, 'omitnan');

totalStruct = struct( ...
    'time', forceStruct.time, ...
    'signals', struct( ...
        'values', totalForce, ...
        'dimensions', 1), ...
    'blockName', 'postprocess/tank1ContactNormalForceTotal');
end

function maxStruct = local_max_contact_penetration(penetrationStruct)
penetrationValues = double(penetrationStruct.signals.values);
if ~ismatrix(penetrationValues)
    penetrationValues = squeeze(penetrationValues);
end
if size(penetrationValues, 1) ~= numel(penetrationStruct.time)
    penetrationValues = penetrationValues.';
end
maxPenetration = max(penetrationValues, [], 2, 'omitnan');

maxStruct = struct( ...
    'time', penetrationStruct.time, ...
    'signals', struct( ...
        'values', maxPenetration, ...
        'dimensions', 1), ...
    'blockName', 'postprocess/tank1ContactMaxPenetrationDepth');
end

function metrics = local_contact_support_metrics(simOut)
tank1Visual = evalin('base', 'tank1Visual');
forceTotal = double(simOut.tank1ContactNormalForceTotal.signals.values);
weightN = double(tank1Visual.params.mass) * double(tank1Visual.params.gravity);

metrics = struct();
metrics.weight_n = weightN;
metrics.normal_force_total_final_n = forceTotal(end);
metrics.normal_force_total_max_n = max(forceTotal);
metrics.support_ratio_final = forceTotal(end) / weightN;
metrics.support_ratio_max = max(forceTotal) / weightN;

if any(strcmp(simOut.who, 'tank1ContactMaxPenetrationDepth'))
    penetration = double(simOut.tank1ContactMaxPenetrationDepth.signals.values);
    metrics.penetration_final_m = penetration(end);
    metrics.penetration_max_m = max(penetration);
end

if any(strcmp(simOut.who, 'tank1ContactPose'))
    pose = double(simOut.tank1ContactPose.signals.values);
    metrics.pose_vertical_axis = "Py";
    metrics.py_final_m = pose(end, 2);
    metrics.py_min_m = min(pose(:, 2));
    metrics.py_max_m = max(pose(:, 2));
    metrics.vy_final_mps = pose(end, 5);
    metrics.vy_min_mps = min(pose(:, 5));
    metrics.vy_max_mps = max(pose(:, 5));
    metrics.pz_final_m = pose(end, 3);
    metrics.pz_min_m = min(pose(:, 3));
    metrics.pz_max_m = max(pose(:, 3));
    metrics.vz_final_mps = pose(end, 6);
    metrics.vz_min_mps = min(pose(:, 6));
    metrics.vz_max_mps = max(pose(:, 6));
end
end
