function [dx, aux] = tank1_brake_eval(u)
%TANK1_BRAKE_EVAL Shared nonlinear tracked-braking dynamics evaluation.

state = u(:);
if numel(state) < 15
    error('tank1_brake_eval:BadInput', ...
        'Expected 15 inputs, got %d.', numel(state));
end

timeS = state(15);
tank1Brake = evalin('base', 'tank1Brake');
params = tank1Brake.params;
scenario = tank1Brake.scenario;

xWorld = state(1);
zWorld = state(2);
yaw = state(3);
uBody = state(4);
vBody = state(5);
yawRate = state(6);
pitch = state(7);
pitchRate = state(8);
roll = state(9);
rollRate = state(10);
wheelSpeedLeft = state(11);
wheelSpeedRight = state(12);

[muLeftStatic, muLeftDynamic] = select_surface_mu(xWorld, scenario, true);
[muRightStatic, muRightDynamic] = select_surface_mu(xWorld, scenario, false);

[torqueLeft, torqueRight] = commanded_track_torque(timeS, scenario);

vxLeft = uBody - yawRate * params.half_track;
vxRight = uBody + yawRate * params.half_track;

slipLeft = compute_slip(vxLeft, wheelSpeedLeft, params.wheel_radius, params.speed_epsilon);
slipRight = compute_slip(vxRight, wheelSpeedRight, params.wheel_radius, params.speed_epsilon);

muLeftEff = effective_mu(muLeftStatic, muLeftDynamic, slipLeft, params.static_transition_slip);
muRightEff = effective_mu(muRightStatic, muRightDynamic, slipRight, params.static_transition_slip);

normalLoadBase = 0.5 * params.mass * params.gravity * cos(scenario.grade_rad);
normalShift = params.roll_normal_load_gain * roll + ...
    params.roll_rate_load_gain * rollRate;
fZLeft = max(params.min_normal_load, normalLoadBase - normalShift);
fZRight = max(params.min_normal_load, normalLoadBase + normalShift);

fXLeft = muLeftEff * fZLeft * tanh(params.slip_gain * slipLeft);
fXRight = muRightEff * fZRight * tanh(params.slip_gain * slipRight);

lateralSlipLeft = vBody - params.half_track * yawRate;
lateralSlipRight = vBody + params.half_track * yawRate;
fYLeft = clamp(-params.lateral_damping * lateralSlipLeft, muLeftDynamic * fZLeft);
fYRight = clamp(-params.lateral_damping * lateralSlipRight, muRightDynamic * fZRight);

uDot = (fXLeft + fXRight) / params.mass - params.gravity * sin(scenario.grade_rad) ...
    + vBody * yawRate;
vDot = (fYLeft + fYRight) / params.mass - uBody * yawRate;

yawMoment = params.half_track * (fXRight - fXLeft) ...
    + 0.35 * params.contact_length * (fYLeft - fYRight) ...
    - params.yaw_damping * yawRate;
yawAcc = yawMoment / params.Iyy;

pitchMoment = -params.mass * params.cg_height * uDot ...
    - params.pitch_stiffness * (pitch - scenario.grade_rad) ...
    - params.pitch_damping * pitchRate;
pitchAcc = pitchMoment / params.Izz;

lateralAccBody = vDot + uBody * yawRate;
rollMoment = params.mass * params.cg_height * lateralAccBody ...
    - params.roll_stiffness * roll ...
    - params.roll_damping * rollRate;
rollAcc = rollMoment / params.Ixx;

wheelAccLeft = (torqueLeft - fXLeft * params.wheel_radius ...
    - params.wheel_spin_damping * wheelSpeedLeft) / params.track_inertia;
wheelAccRight = (torqueRight - fXRight * params.wheel_radius ...
    - params.wheel_spin_damping * wheelSpeedRight) / params.track_inertia;

xDot = uBody * cos(yaw) - vBody * sin(yaw);
zDot = uBody * sin(yaw) + vBody * cos(yaw);

dx = [ ...
    xDot; ...
    zDot; ...
    yawRate; ...
    uDot; ...
    vDot; ...
    yawAcc; ...
    pitchRate; ...
    pitchAcc; ...
    rollRate; ...
    rollAcc; ...
    wheelAccLeft; ...
    wheelAccRight; ...
    wheelSpeedLeft; ...
    wheelSpeedRight];

aux = struct();
aux.mu_left_surface = muLeftDynamic;
aux.mu_right_surface = muRightDynamic;
aux.mu_left_effective = muLeftEff;
aux.mu_right_effective = muRightEff;
aux.torque_left = torqueLeft;
aux.torque_right = torqueRight;
aux.y_world = params.body_ref_height + xWorld * tan(scenario.grade_rad);
end

function [muStatic, muDynamic] = select_surface_mu(xWorld, scenario, isLeft)
useAfter = xWorld >= scenario.transition_x;

if isLeft
    muStatic = scenario.mu_static_left;
    muDynamic = scenario.mu_dynamic_left;
    if useAfter
        muStatic = scenario.mu_static_left_after;
        muDynamic = scenario.mu_dynamic_left_after;
    end
else
    muStatic = scenario.mu_static_right;
    muDynamic = scenario.mu_dynamic_right;
    if useAfter
        muStatic = scenario.mu_static_right_after;
        muDynamic = scenario.mu_dynamic_right_after;
    end
end
end

function [torqueLeft, torqueRight] = commanded_track_torque(timeS, scenario)
if timeS < scenario.brake_start_t
    torqueLeft = scenario.drive_torque_left;
    torqueRight = scenario.drive_torque_right;
else
    torqueLeft = scenario.brake_torque_left;
    torqueRight = scenario.brake_torque_right;
end
end

function slip = compute_slip(vTrack, wheelSpeed, wheelRadius, speedEps)
refSpeed = max(abs(vTrack), speedEps);
slip = (wheelRadius * wheelSpeed - vTrack) / refSpeed;
end

function muEff = effective_mu(muStatic, muDynamic, slip, slipWidth)
muEff = muDynamic + (muStatic - muDynamic) * exp(-abs(slip) / max(slipWidth, 1.0e-6));
end

function y = clamp(x, limit)
y = min(max(x, -abs(limit)), abs(limit));
end
