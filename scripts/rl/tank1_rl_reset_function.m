function simIn = tank1_rl_reset_function(simIn, scene)
%TANK1_RL_RESET_FUNCTION Reset scene variables before each RL episode.

scene.control_mode = "RLBrake";
scene.target_throttle_level = 0.0;
scene.target_steer_level = 0.0;
scene.target_brake_level = 0.0;
scene.command_t = [0 scene.t_stop];
scene.throttle_cmd = [0 0];
scene.steer_cmd = [0 0];
scene.brake_cmd = [0 0];

simIn = simIn.setVariable('tank1SceneOverride', scene);
simIn = simIn.setModelParameter('StopTime', num2str(scene.t_stop));
end

