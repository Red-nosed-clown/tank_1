function [obsInfo, actInfo] = tank1_rl_specs(tank1Visual)
%TANK1_RL_SPECS Return observation and action specs for brake control.
% 中文说明：定义 ObservationRewardDone 输出和 TD3 制动动作的维度/范围。

if nargin < 1 || isempty(tank1Visual)
    if evalin('base', 'exist(''tank1Visual'', ''var'')') == 1
        tank1Visual = evalin('base', 'tank1Visual');
    else
        tank1_visual_belt_contact_work_init;
        tank1Visual = evalin('base', 'tank1Visual');
    end
end

obsDim = 20;
obsInfo = rlNumericSpec([obsDim 1], ...
    LowerLimit=-inf(obsDim,1), ...
    UpperLimit=inf(obsDim,1));
obsInfo.Name = "tank1BrakeObservation";
obsInfo.Description = "speed, body rates, lateral state, brake torques, road mu, grade, road features, targets, brake capacity";

maxBrakeTorque = max(1.0, double(tank1Visual.drive.max_side_brake_torque_n_m));
actInfo = rlNumericSpec([2 1], ...
    LowerLimit=zeros(2,1), ...
    UpperLimit=maxBrakeTorque * ones(2,1));
actInfo.Name = "leftRightBrakeTorqueNm";
actInfo.Description = "left and right braking torque commands in N*m";
end
