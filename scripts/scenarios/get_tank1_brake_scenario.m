function scenario = get_tank1_brake_scenario(id)
%GET_TANK1_BRAKE_SCENARIO Return a named brake scenario for tank1.

if nargin < 1 || isempty(id)
    id = 1;
end

scenario = struct( ...
    'id', id, ...
    'name', "", ...
    'description', "", ...
    'mu_static_left', 0.80, ...
    'mu_dynamic_left', 0.70, ...
    'mu_static_right', 0.80, ...
    'mu_dynamic_right', 0.70, ...
    'mu_static_left_after', 0.80, ...
    'mu_dynamic_left_after', 0.70, ...
    'mu_static_right_after', 0.80, ...
    'mu_dynamic_right_after', 0.70, ...
    'transition_x', inf, ...
    'grade_deg', 0.0, ...
    'grade_rad', 0.0, ...
    'brake_start_t', 2.0, ...
    'drive_torque_left', 350.0, ...
    'drive_torque_right', 350.0, ...
    'brake_torque_left', -800.0, ...
    'brake_torque_right', -800.0, ...
    't_stop', 8.0);

switch id
    case 1
        scenario.name = "HighMu_Flat_MediumBrake";
        scenario.description = "平地高附着中等制动";

    case 2
        scenario.name = "LowMu_Flat_MediumBrake";
        scenario.description = "平地低附着中等制动";
        scenario.mu_static_left = 0.30;
        scenario.mu_dynamic_left = 0.25;
        scenario.mu_static_right = 0.30;
        scenario.mu_dynamic_right = 0.25;
        scenario.mu_static_left_after = scenario.mu_static_left;
        scenario.mu_dynamic_left_after = scenario.mu_dynamic_left;
        scenario.mu_static_right_after = scenario.mu_static_right;
        scenario.mu_dynamic_right_after = scenario.mu_dynamic_right;

    case 3
        scenario.name = "SplitMu_Flat_Brake";
        scenario.description = "左右 split-mu 制动";
        scenario.mu_static_right = 0.20;
        scenario.mu_dynamic_right = 0.15;
        scenario.mu_static_right_after = scenario.mu_static_right;
        scenario.mu_dynamic_right_after = scenario.mu_dynamic_right;

    case 4
        scenario.name = "Downhill_HighMu_Brake";
        scenario.description = "下坡高附着制动";
        scenario.grade_deg = -8.0;

    case 5
        scenario.name = "Uphill_HighMu_Brake";
        scenario.description = "上坡高附着制动";
        scenario.grade_deg = 8.0;

    case 6
        scenario.name = "TransitionMu_Brake";
        scenario.description = "前后对接路面 mu 过渡";
        scenario.mu_static_left_after = 0.30;
        scenario.mu_dynamic_left_after = 0.25;
        scenario.mu_static_right_after = 0.30;
        scenario.mu_dynamic_right_after = 0.25;
        scenario.transition_x = 8.0;

    case 7
        scenario.name = "DifferentialBrakeTurn";
        scenario.description = "差速制动转向";
        scenario.brake_torque_left = -600.0;
        scenario.brake_torque_right = -1000.0;

    case 8
        scenario.name = "EmergencyBrake_HighMu";
        scenario.description = "高附着紧急制动";
        scenario.brake_torque_left = -1400.0;
        scenario.brake_torque_right = -1400.0;

    otherwise
        error('get_tank1_brake_scenario:UnknownScenario', ...
            'Unknown scenario id: %g', id);
end

scenario.grade_rad = deg2rad(scenario.grade_deg);
end
