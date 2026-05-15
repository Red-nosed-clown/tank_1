function results = validate_tank1_reduced_order_example()
%VALIDATE_TANK1_REDUCED_ORDER_EXAMPLE Run a reduced-order braking suite.

scenarios = [ ...
    struct('name', "Brake_HighMu_Flat", 'description', "高附平路直线制动"), ...
    struct('name', "Brake_SplitMu", 'description', "分路附着制动"), ...
    struct('name', "Brake_Downhill", 'description', "下坡制动"), ...
    struct('name', "Brake_Docking_Road", 'description', "对接路面制动"), ...
    struct('name', "Diff_Brake_Turn", 'description', "差速制动转向")];

results = repmat(struct( ...
    'name', "", ...
    'description', "", ...
    'passed', false, ...
    'summary', struct(), ...
    'checks', strings(0, 1)), numel(scenarios), 1);

fprintf('Running %d reduced-order validation scenarios...\n', numel(scenarios));
for idx = 1:numel(scenarios)
    scenario = scenarios(idx);
    simOut = run_tank1_reduced_order_example('Scene', scenario.name, 'OpenModel', false);
    summary = simOut.tank1ReducedSummary;
    [passed, checks] = local_evaluate_scenario(scenario.name, summary);

    results(idx).name = scenario.name;
    results(idx).description = scenario.description;
    results(idx).passed = passed;
    results(idx).summary = summary;
    results(idx).checks = checks;

    fprintf('[%s] %s\n', local_pass_fail_text(passed), scenario.name);
    fprintf('  final_speed = %.3f m/s, peak_speed = %.3f m/s, final_yaw_rate = %.3f rad/s\n', ...
        summary.final_speed_mps, summary.peak_speed_mps, summary.final_yaw_rate_radps);
    fprintf('  final_pitch = %.3f rad, final_roll = %.3f rad, muL/muR = %.2f / %.2f\n', ...
        summary.final_pitch_rad, summary.final_roll_rad, summary.mu_left, summary.mu_right);
    for checkIdx = 1:numel(checks)
        fprintf('  - %s\n', checks(checkIdx));
    end
end

assignin('base', 'tank1ReducedValidationResults', results);
end

function [passed, checks] = local_evaluate_scenario(sceneName, summary)
switch string(sceneName)
    case "Brake_HighMu_Flat"
        checkList = [ ...
            local_check(summary.peak_speed_mps > 0.6, "Vehicle accelerates before braking"), ...
            local_check(summary.final_speed_mps < 0.50 * summary.peak_speed_mps, "Final speed drops below 50% of peak speed"), ...
            local_check(abs(summary.final_yaw_rate_radps) < 0.25, "Yaw response remains small on symmetric high-mu road")];

    case "Brake_SplitMu"
        checkList = [ ...
            local_check(abs(summary.mu_left - summary.mu_right) > 0.30, "Scene keeps clear left-right mu split"), ...
            local_check(abs(summary.final_yaw_rate_radps) > 0.02, "Split-mu braking creates measurable yaw response"), ...
            local_check(summary.final_speed_mps < summary.peak_speed_mps, "Vehicle slows down under split-mu braking")];

    case "Brake_Downhill"
        checkList = [ ...
            local_check(summary.grade_long_deg < -1.0, "Scene applies downhill grade"), ...
            local_check(summary.peak_speed_mps > 0.6, "Vehicle reaches moving state before braking"), ...
            local_check(summary.final_speed_mps < summary.peak_speed_mps, "Vehicle still decelerates on downhill road")];

    case "Brake_Docking_Road"
        checkList = [ ...
            local_check(summary.peak_abs_pitch_rad > 0.01, "Docking road excites pitch response"), ...
            local_check(summary.final_speed_mps < summary.peak_speed_mps, "Vehicle slows down after docking-road braking"), ...
            local_check(summary.final_world_x_m < -0.5 || summary.final_world_x_m > 0.5, "Vehicle translates across the docking scene")];

    otherwise
        checkList = [ ...
            local_check(summary.peak_abs_yaw_rate_radps > 0.05, "Differential braking generates visible yaw rate"), ...
            local_check(summary.final_speed_mps < summary.peak_speed_mps, "Vehicle slows down under differential braking"), ...
            local_check(abs(summary.final_left_brake_torque_n_m - summary.final_right_brake_torque_n_m) > 1.0, "Left-right brake torque remains asymmetric")];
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
