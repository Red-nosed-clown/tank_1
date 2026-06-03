function scene = tank1_sample_brake_training_scene(sceneSet, varargin)
%TANK1_SAMPLE_BRAKE_TRAINING_SCENE Randomize one TD3 brake-training scene.
% 中文说明：每个 episode 随机生成一个制动工况，用于训练通用 TD3 策略。

p = inputParser;
addParameter(p, 'InitialSpeedMps', NaN, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'StopTime', NaN, @(x) isnumeric(x) && isscalar(x));
parse(p, varargin{:});
opts = p.Results;

sceneNames = tank1_general_brake_scenario_set(sceneSet);
sceneName = sceneNames(randi(numel(sceneNames)));
scene = get_tank1_visual_scene(sceneName);

scene.initial_speed_mps = local_pick_with_spread(opts.InitialSpeedMps, 5.0 + 5.0 * rand(), 0.70, 1.30);
scene.t_stop = local_pick_with_spread(opts.StopTime, max(6.0, min(12.0, 1.25 * scene.initial_speed_mps)), 0.85, 1.15);
scene.brake_start_time_s = 0.05;
scene.control_mode = "RLBrake";
scene.target_throttle_level = 0.0;
scene.target_brake_level = 0.0;
scene.command_t = [0 scene.t_stop];
scene.throttle_cmd = [0 0];
scene.steer_cmd = [0 0];
scene.brake_cmd = [0 0];

switch string(scene.name)
    case "Brake_HighMu_Flat"
        mu = 0.70 + 0.20 * rand();
        scene.surface_mu_left = mu;
        scene.surface_mu_right = mu;

    case "Brake_LowMu_Flat"
        mu = 0.18 + 0.20 * rand();
        scene.surface_mu_left = mu;
        scene.surface_mu_right = mu;

    case "Brake_SplitMu"
        highMu = 0.65 + 0.25 * rand();
        lowMu = 0.16 + 0.18 * rand();
        if rand() < 0.5
            scene.surface_mu_left = highMu;
            scene.surface_mu_right = lowMu;
        else
            scene.surface_mu_left = lowMu;
            scene.surface_mu_right = highMu;
        end

    case "Brake_Uphill"
        scene.grade_longitudinal_deg = 2.0 + 5.0 * rand();

    case "Brake_Downhill"
        scene.grade_longitudinal_deg = -(1.0 + 5.0 * rand());

    case {"Brake_Docking_Road", "Brake_Step_Joint_Bump", "Rough_Docking_Road"}
        scene.dock_step_height_m = 0.010 + 0.045 * rand();
        scene.joint_bump_height_m = 0.004 + 0.018 * rand();
        scene.base_rough_amp_m = 0.001 + 0.008 * rand();
        scene.joint_rough_amp_m = 0.002 + 0.010 * rand();
        scene.surface_mu_left = 0.45 + 0.30 * rand();
        scene.surface_mu_right = 0.45 + 0.30 * rand();

    case "Diff_Brake_Turn"
        scene.target_steer_level = 0.15 + 0.30 * rand();
        scene.diff_brake_bias = -0.20 + 0.40 * rand();

    case "Brake_Torque_Asymmetry"
        scene.left_brake_capacity_scale = 0.55 + 0.45 * rand();
        scene.right_brake_capacity_scale = 0.55 + 0.45 * rand();
end

scene.surface_mu_left = min(max(scene.surface_mu_left, 0.08), 1.00);
scene.surface_mu_right = min(max(scene.surface_mu_right, 0.08), 1.00);
scene.left_brake_capacity_scale = min(max(scene.left_brake_capacity_scale, 0.35), 1.25);
scene.right_brake_capacity_scale = min(max(scene.right_brake_capacity_scale, 0.35), 1.25);
end

function value = local_pick_with_spread(candidate, fallback, lowScale, highScale)
if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate)
    scale = lowScale + (highScale - lowScale) * rand();
    value = double(candidate) * scale;
else
    value = double(fallback);
end
end
