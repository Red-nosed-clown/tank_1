function simOut = run_tank1_visual_belt_contact_work(varargin)
%RUN_TANK1_VISUAL_BELT_CONTACT_WORK Run the visual belt contact work model.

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
