function results = validate_tank1_visual_example()
%VALIDATE_TANK1_VISUAL_EXAMPLE Run a small validation suite for tank1.

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(fileparts(scriptDir));

addpath(fullfile(projectDir, 'project'));
tank1_add_project_paths(projectDir);

scenarios = [ ...
    struct('name', "Straight_Flat", 'description', "平地直线行驶"), ...
    struct('name', "Differential_Command", 'description', "差速命令与左右扭矩分配"), ...
    struct('name', "Brake_Stop", 'description', "加速后制动"), ...
    struct('name', "Rough_Docking_Road", 'description', "不平整对接路面")];

results = repmat(struct( ...
    'name', "", ...
    'description', "", ...
    'passed', false, ...
    'metrics', struct(), ...
    'checks', strings(0, 1)), numel(scenarios), 1);

fprintf('Running %d validation scenarios...\n', numel(scenarios));
for idx = 1:numel(scenarios)
    scenario = scenarios(idx);
    simOut = run_tank1_visual_example('Scene', scenario.name, 'OpenModel', false);
    metrics = local_collect_metrics(simOut);
    [passed, checks] = local_evaluate_scenario(scenario.name, metrics);

    results(idx).name = scenario.name;
    results(idx).description = scenario.description;
    results(idx).passed = passed;
    results(idx).metrics = metrics;
    results(idx).checks = checks;

    fprintf('[%s] %s\n', local_pass_fail_text(passed), scenario.name);
    fprintf('  final_x = %.3f m, final_yaw = %.3f rad, final_speed = %.3f m/s\n', ...
        metrics.final_x_m, metrics.final_yaw_rad, metrics.final_speed_mps);
    fprintf('  peak_speed = %.3f m/s, peak_torque_split = %.3f N*m\n', ...
        metrics.peak_speed_mps, metrics.peak_torque_split_n_m);
    for checkIdx = 1:numel(checks)
        fprintf('  - %s\n', checks(checkIdx));
    end
end

assignin('base', 'tank1ValidationResults', results);
end

function metrics = local_collect_metrics(simOut)
poseValues = double(simOut.tank1ContactPose.signals.values);
rpyValues = double(simOut.tank1BodyEulerRPY.signals.values);
groundSpeed = double(simOut.tank1BodyGroundSpeed.signals.values);

metrics = struct();
metrics.final_x_m = poseValues(end, 1);
metrics.final_y_m = poseValues(end, 2);
metrics.final_z_m = poseValues(end, 3);
metrics.final_vx_mps = poseValues(end, 4);
metrics.final_vy_mps = poseValues(end, 5);
metrics.final_vz_mps = poseValues(end, 6);
metrics.final_speed_mps = groundSpeed(end);
metrics.peak_speed_mps = max(groundSpeed);
driveValues = double(simOut.tank1ContactDrive.signals.values);
metrics.final_left_net_torque_n_m = driveValues(end, 1);
metrics.final_right_net_torque_n_m = driveValues(end, 2);
metrics.final_left_per_wheel_torque_n_m = driveValues(end, 3);
metrics.final_right_per_wheel_torque_n_m = driveValues(end, 4);
metrics.peak_torque_split_n_m = max(abs(driveValues(:, 3) - driveValues(:, 4)));
metrics.final_roll_rad = rpyValues(end, 1);
metrics.final_pitch_rad = rpyValues(end, 2);
metrics.final_yaw_rad = rpyValues(end, 3);
metrics.max_abs_roll_rad = max(abs(rpyValues(:, 1)));
metrics.max_abs_pitch_rad = max(abs(rpyValues(:, 2)));
metrics.max_abs_yaw_rad = max(abs(rpyValues(:, 3)));
end

function [passed, checks] = local_evaluate_scenario(sceneName, metrics)
switch string(sceneName)
    case "Straight_Flat"
        checkList = [ ...
            local_check(metrics.final_x_m < -5.0, "Vehicle advances forward by more than 5 m"), ...
            local_check(metrics.max_abs_yaw_rad < 0.10, "Yaw stays within 0.10 rad on straight flat road"), ...
            local_check(metrics.peak_speed_mps > 1.0, "Peak ground speed exceeds 1.0 m/s")];

    case "Differential_Command"
        checkList = [ ...
            local_check(metrics.peak_torque_split_n_m > 5.0, "Differential command creates visible left-right torque split"), ...
            local_check(metrics.peak_speed_mps > 0.5, "Ground speed remains above 0.5 m/s under differential command"), ...
            local_check(abs(metrics.final_left_net_torque_n_m - metrics.final_right_net_torque_n_m) > 1.0, "Final left-right net torque remains asymmetric")];

    case "Brake_Stop"
        checkList = [ ...
            local_check(metrics.peak_speed_mps > 1.0, "Vehicle accelerates before braking"), ...
            local_check(metrics.final_speed_mps < 0.50 * metrics.peak_speed_mps, "Final ground speed drops below 50% of peak speed after braking"), ...
            local_check(metrics.final_x_m < -3.0, "Vehicle translates forward before speed reduction completes")];

    otherwise
        checkList = [ ...
            local_check(metrics.final_x_m < -10.0, "Vehicle completes docking-road traversal direction"), ...
            local_check(metrics.max_abs_pitch_rad > 0.02, "Road excitation produces measurable pitch response"), ...
            local_check(metrics.peak_speed_mps > 1.0, "Ground speed remains above 1.0 m/s on rough road")];
end

passed = all(startsWith(checkList, "PASS"));
checks = checkList;
end

function text = local_check(condition, description)
if condition
    text = "PASS: " + description;
else
    text = "FAIL: " + description;
end
end

function text = local_pass_fail_text(passed)
if passed
    text = "PASS";
else
    text = "FAIL";
end
end
