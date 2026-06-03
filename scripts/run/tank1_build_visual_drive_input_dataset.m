function inputData = tank1_build_visual_drive_input_dataset(scene)
%TANK1_BUILD_VISUAL_DRIVE_INPUT_DATASET Build ExternalInput Dataset.
% 中文说明：根据场景命令生成模型 ExternalInput 使用的 Dataset。

timeVec = double(scene.command_t(:));
throttleCmd = double(scene.throttle_cmd(:));
steerCmd = double(scene.steer_cmd(:));
brakeCmd = double(scene.brake_cmd(:));

sampleCount = numel(timeVec);
if numel(throttleCmd) ~= sampleCount || ...
        numel(steerCmd) ~= sampleCount || ...
        numel(brakeCmd) ~= sampleCount
    error('tank1:InvalidDriveCommand', ...
        'Drive command vectors must share the same length as scene.command_t.');
end

inputData = Simulink.SimulationData.Dataset;
inputData = addElement(inputData, timeseries(throttleCmd, timeVec), 'ThrottleCmd');
inputData = addElement(inputData, timeseries(steerCmd, timeVec), 'SteerCmd');
inputData = addElement(inputData, timeseries(brakeCmd, timeVec), 'BrakeCmd');
end
