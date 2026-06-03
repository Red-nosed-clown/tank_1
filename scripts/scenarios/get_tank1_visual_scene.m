function scene = get_tank1_visual_scene(selector)
%GET_TANK1_VISUAL_SCENE Return a named validation, braking, or demo scene.
% 中文说明：集中定义平地、坡道、低附着等可运行场景默认参数。

if nargin < 1 || isempty(selector)
    selector = "Rough_Docking_Road";
end

if isstruct(selector)
    scene = selector;
    return;
end

selector = lower(strrep(string(selector), " ", "_"));
scene = local_base_scene();

switch selector
    case {"rough_docking_road", "rough_docking", "dock_crossing", "default"}
        scene.name = "Rough_Docking_Road";
        scene.description = "可自定义不平整对接路面";
        scene.scene_group = "visual_demo";
        scene.terrain_style = "tracked_vehicle_hills";
        scene.road_profile_mode = "docking";

    case {"straight_flat", "straight_line"}
        scene = local_make_flat_scene(scene);
        scene.id = 2;
        scene.name = "Straight_Flat";
        scene.description = "平地直线行驶验证";
        scene.scene_group = "visual_validation";
        scene.command_t = [0 1 3 6 8 10];
        scene.throttle_cmd = [0 0.4 0.8 0.8 0.3 0];
        scene.steer_cmd = [0 0 0 0 0 0];
        scene.brake_cmd = [0 0 0 0 0 0];

    case {"differential_command", "differential_left_turn", "left_turn"}
        scene = local_make_flat_scene(scene);
        scene.id = 3;
        scene.name = "Differential_Command";
        scene.description = "差速命令与左右扭矩分配验证";
        scene.scene_group = "visual_validation";
        scene.command_t = [0 1 3 6 8 10];
        scene.throttle_cmd = [0 0.4 0.8 0.8 0.3 0];
        scene.steer_cmd = [0 0 0.20 0.20 0.08 0];
        scene.brake_cmd = [0 0 0 0 0 0];
        scene.target_steer_level = 0.20;

    case {"brake_stop", "braking"}
        scene = local_make_flat_scene(scene);
        scene.id = 4;
        scene.name = "Brake_Stop";
        scene.description = "加速后制动减速验证";
        scene.scene_group = "visual_validation";
        scene = local_apply_brake_profile(scene, 0.90, 1.00, 0.0, 10.0);

    case {"brake_high_mu_flat", "brake_highmu_flat", "high_mu_brake", "flat_high_mu"}
        scene = local_make_flat_scene(scene);
        scene.id = 11;
        scene.name = "Brake_HighMu_Flat";
        scene.description = "高附平路直线制动";
        scene.scene_group = "brake_realtime";
        scene.surface_mu_left = 0.85;
        scene.surface_mu_right = 0.85;
        scene.target_brake_level = 0.95;
        scene = local_apply_brake_profile(scene, 0.95, 0.95, 0.0, 10.0);

    case {"brake_low_mu_flat", "brake_lowmu_flat", "low_mu_brake", "flat_low_mu"}
        scene = local_make_flat_scene(scene);
        scene.id = 12;
        scene.name = "Brake_LowMu_Flat";
        scene.description = "低附平路直线制动";
        scene.scene_group = "brake_realtime";
        scene.surface_mu_left = 0.28;
        scene.surface_mu_right = 0.28;
        scene.target_brake_level = 0.75;
        scene = local_apply_brake_profile(scene, 0.80, 0.75, 0.0, 10.0);

    case {"brake_split_mu", "brake_splitmu", "split_mu_brake", "opposite_road"}
        scene = local_make_flat_scene(scene);
        scene.id = 13;
        scene.name = "Brake_SplitMu";
        scene.description = "对开路面分路附着制动";
        scene.scene_group = "brake_realtime";
        scene.surface_mu_left = 0.80;
        scene.surface_mu_right = 0.22;
        scene.target_brake_level = 0.85;
        scene = local_apply_brake_profile(scene, 0.85, 0.85, 0.0, 10.0);

    case {"brake_uphill", "uphill_brake"}
        scene = local_make_flat_scene(scene);
        scene.id = 14;
        scene.name = "Brake_Uphill";
        scene.description = "上坡制动场景";
        scene.scene_group = "brake_realtime";
        scene.grade_longitudinal_deg = 4.0;
        scene.terrain_style = "slope_plane";
        scene.surface_mu_left = 0.70;
        scene.surface_mu_right = 0.70;
        scene.max_side_drive_torque_n_m = 500.0;
        scene.target_brake_level = 0.85;
        scene = local_apply_brake_profile(scene, 0.90, 0.85, 0.0, 10.0);

    case {"brake_downhill", "downhill_brake"}
        scene = local_make_flat_scene(scene);
        scene.id = 15;
        scene.name = "Brake_Downhill";
        scene.description = "下坡制动场景";
        scene.scene_group = "brake_realtime";
        scene.grade_longitudinal_deg = -2.0;
        scene.terrain_style = "slope_plane";
        scene.surface_mu_left = 0.70;
        scene.surface_mu_right = 0.70;
        scene.target_brake_level = 0.50;
        scene = local_apply_brake_profile(scene, 1.00, 0.50, 0.0, 10.0);

    case {"brake_docking_road", "brake_dockingroad", "dock_brake", "docking_brake"}
        scene.id = 16;
        scene.name = "Brake_Docking_Road";
        scene.description = "对接路面制动场景";
        scene.scene_group = "brake_realtime";
        scene.terrain_style = "docking_road";
        scene.road_profile_mode = "docking";
        scene.surface_mu_left = 0.65;
        scene.surface_mu_right = 0.65;
        scene.target_brake_level = 0.85;
        scene = local_apply_brake_profile(scene, 0.85, 0.85, 0.0, 12.0);

    case {"diff_brake_turn", "diff_braketurn", "differential_brake_turn", "diff_brake"}
        scene = local_make_flat_scene(scene);
        scene.id = 17;
        scene.name = "Diff_Brake_Turn";
        scene.description = "差速制动转向场景";
        scene.scene_group = "brake_realtime";
        scene.surface_mu_left = 0.72;
        scene.surface_mu_right = 0.72;
        scene.diff_brake_bias = 0.55;
        scene.target_brake_level = 0.90;
        scene.target_steer_level = 0.35;
        scene = local_apply_brake_profile(scene, 0.75, 0.90, 0.35, 10.0);

    case {"brake_torque_asymmetry", "torque_asymmetry", "left_right_torque_diff"}
        scene = local_make_flat_scene(scene);
        scene.id = 18;
        scene.name = "Brake_Torque_Asymmetry";
        scene.description = "左右制动能力差异制动场景";
        scene.scene_group = "brake_realtime";
        scene.surface_mu_left = 0.72;
        scene.surface_mu_right = 0.72;
        scene.left_brake_capacity_scale = 1.00;
        scene.right_brake_capacity_scale = 0.65;
        scene.target_brake_level = 0.90;
        scene = local_apply_brake_profile(scene, 0.90, 0.90, 0.0, 10.0);

    case {"brake_step_joint_bump", "step_joint_bump", "joint_bump_brake"}
        scene.id = 19;
        scene.name = "Brake_Step_Joint_Bump";
        scene.description = "台阶和接缝凸起制动场景";
        scene.scene_group = "brake_realtime";
        scene.terrain_style = "docking_road";
        scene.road_profile_mode = "docking";
        scene.dock_step_height_m = 0.045;
        scene.joint_bump_height_m = 0.018;
        scene.base_rough_amp_m = 0.002;
        scene.surface_mu_left = 0.65;
        scene.surface_mu_right = 0.65;
        scene.target_brake_level = 0.85;
        scene = local_apply_brake_profile(scene, 0.85, 0.85, 0.0, 12.0);

    otherwise
        error('tank1:UnknownScene', 'Unknown scene selector: %s', selector);
end
end

function scene = local_base_scene()
scene = struct( ...
    'id', 1, ...
    'name', "Rough_Docking_Road", ...
    'description', "可自定义不平整对接路面", ...
    'scene_group', "visual_demo", ...
    'terrain_mode', "grid_surface", ...
    'terrain_style', "flat_plane", ...
    'terrain_length_m', 80.0, ...
    'terrain_width_m', 8.0, ...
    'terrain_height_scale_m', 0.25, ...
    'terrain_grid_x_count', 80, ...
    'terrain_grid_y_count', 36, ...
    'road_profile_mode', "docking", ...
    't_stop', 12.0, ...
    'road_length', 40.0, ...
    'road_width', 4.2, ...
    'road_grid_step_m', 0.10, ...
    'marker_count', 8, ...
    'marker_spacing', 4.0, ...
    'dock_joint_center_s_m', 11.5, ...
    'dock_step_height_m', 0.030, ...
    'dock_transition_half_len_m', 0.18, ...
    'joint_bump_height_m', 0.010, ...
    'joint_bump_width_m', 0.12, ...
    'base_rough_amp_m', 0.004, ...
    'base_rough_wave_len_m', 1.80, ...
    'joint_rough_amp_m', 0.008, ...
    'joint_rough_wave_len_m', 0.30, ...
    'joint_rough_span_m', 1.20, ...
    'travel_direction_sign', 1, ...
    'rear_margin', 4.0, ...
    'command_t', [0 1 3 8 10 12], ...
    'throttle_cmd', [0 0.5 1.0 1.0 0.5 0], ...
    'steer_cmd', [0 0 0 0 0 0], ...
    'brake_cmd', [0 0 0 0 0 0], ...
    'max_side_drive_torque_n_m', 225.0, ...
    'manual_drive_torque_cap_n_m', 3000.0, ...
    'max_side_brake_torque_n_m', 225.0, ...
    'contact_body_vertical_equilibrium_y_m', -0.160, ...
    'contact_normal_stiffness', 5.0e4, ...
    'contact_normal_damping', 8.0e3, ...
    'contact_normal_transition_region_width', 5.0e-3, ...
    'surface_mu_left', 0.70, ...
    'surface_mu_right', 0.70, ...
    'left_brake_capacity_scale', 1.0, ...
    'right_brake_capacity_scale', 1.0, ...
    'grade_longitudinal_deg', 0.0, ...
    'grade_lateral_deg', 0.0, ...
    'target_throttle_level', 1.00, ...
    'target_brake_level', 0.0, ...
    'brake_start_time_s', 0.20, ...
    'target_steer_level', 0.0, ...
    'diff_brake_bias', 0.0, ...
    'steer_drive_split_gain', 0.35, ...
    'steer_brake_split_gain', 1.00, ...
    'initial_speed_mps', 0.0, ...
    'control_mode', "Manual", ...
    'rl_sample_time_s', 0.05, ...
    'rl_stop_speed_threshold_mps', 0.35, ...
    'rl_min_stop_time_s', 0.50, ...
    'rl_max_lateral_offset_m', 1.60, ...
    'max_brake_torque_slew_n_mps', 900.0);
end

function scene = local_make_flat_scene(scene)
scene.terrain_style = "flat_plane";
scene.road_profile_mode = "flat";
scene.road_length = 30.0;
scene.marker_count = 6;
scene.dock_step_height_m = 0.0;
scene.joint_bump_height_m = 0.0;
scene.base_rough_amp_m = 0.0;
scene.joint_rough_amp_m = 0.0;
scene.joint_rough_span_m = 0.0;
end

function scene = local_apply_brake_profile(scene, throttleLevel, brakeLevel, steerLevel, stopTime)
scene.t_stop = stopTime;
scene.target_throttle_level = throttleLevel;
scene.target_brake_level = brakeLevel;
scene.brake_start_time_s = min(5.8, max(0.20, 0.58 * stopTime));
scene.target_steer_level = steerLevel;
scene.command_t = [0 0.8 2.0 3.8 5.8 8.0 stopTime];
scene.throttle_cmd = [0 0.35 throttleLevel throttleLevel 0.0 0.0 0.0];
scene.steer_cmd = [0 0 0 steerLevel steerLevel 0 0];
scene.brake_cmd = [0 0 0 0 brakeLevel brakeLevel 0.20 * brakeLevel];
end
