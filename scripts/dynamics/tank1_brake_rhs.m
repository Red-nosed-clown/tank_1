function out = tank1_brake_rhs(u)
%TANK1_BRAKE_RHS State derivatives for the brake-platform core.

[dx, ~] = tank1_brake_eval(u);
out = dx(:);
end
