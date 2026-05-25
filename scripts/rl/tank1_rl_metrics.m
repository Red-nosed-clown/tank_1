function metrics = tank1_rl_metrics(simOut)
%TANK1_RL_METRICS Compute braking performance metrics from simulation output.

simOut = local_unpack_simulation_output(simOut);

metrics = struct( ...
    'stopDistance_m', NaN, ...
    'stopTime_s', NaN, ...
    'maxYawRate_radps', NaN, ...
    'maxPitch_rad', NaN, ...
    'maxLateralOffset_m', NaN, ...
    'meanDecel_mps2', NaN, ...
    'torqueRateRms_Nmps', NaN);

pose = local_get_logged(simOut, 'tank1ContactPose');
if isempty(pose)
    return;
end

t = double(pose.time(:));
values = double(pose.signals.values);
speed = hypot(values(:,4), values(:,6));
distance = values(:,1) - values(1,1);
lateral = values(:,3);
stopIdx = find(speed <= 0.35 & t > 0.5, 1, 'first');
if isempty(stopIdx)
    stopIdx = numel(t);
end
metrics.stopTime_s = t(stopIdx);
metrics.stopDistance_m = distance(stopIdx);
metrics.maxLateralOffset_m = max(abs(lateral(1:stopIdx)));
if metrics.stopTime_s > 0
    metrics.meanDecel_mps2 = (speed(1) - speed(stopIdx)) / metrics.stopTime_s;
end

bodyRate = local_get_logged(simOut, 'tank1BodyAngularVelocity');
if ~isempty(bodyRate)
    rateValues = double(bodyRate.signals.values);
    if size(rateValues,2) >= 2
        metrics.maxYawRate_radps = max(abs(rateValues(:,2)));
    end
end

euler = local_get_logged(simOut, 'tank1BodyEulerRPY');
if isempty(euler)
    quat = local_get_logged(simOut, 'tank1BodyQuaternion');
    euler = local_quaternion_to_euler_rpy(quat);
end
if ~isempty(euler)
    eulerValues = double(euler.signals.values);
    if size(eulerValues,2) >= 2
        metrics.maxPitch_rad = max(abs(eulerValues(:,2)));
    end
end

action = local_get_logged(simOut, 'tank1RLAction');
if ~isempty(action)
    actionValues = double(action.signals.values);
    if size(actionValues,1) > 1
        dt = max(eps, mean(diff(double(action.time(:)))));
        rate = diff(actionValues) ./ dt;
        metrics.torqueRateRms_Nmps = sqrt(mean(rate(:).^2));
    end
end
end

function simOut = local_unpack_simulation_output(simOut)
try
    if isstruct(simOut) && isfield(simOut, 'SimulationInfo')
        simOut = simOut.SimulationInfo.getSimulationData(1);
    end
catch
end
end

function value = local_get_logged(simOut, name)
value = [];
try
    value = simOut.(name);
catch
    try
        value = evalin('base', name);
    catch
    end
end
end

function eulerStruct = local_quaternion_to_euler_rpy(quatStruct)
eulerStruct = [];
if isempty(quatStruct)
    return;
end

quatValues = double(quatStruct.signals.values);
if size(quatValues, 2) < 4
    return;
end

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
