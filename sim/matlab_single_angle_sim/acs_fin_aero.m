function [dCD, Mq] = acs_fin_aero(delta, acs, A)
    % Tags [E#] (equation) and [A#] (assumption) are defined in the legend at the top of acs_init.m
% Drag-plate fin aerodynamics.  delta = vector of fin angles [rad] (sums over all fins)
%   dCD : added drag coefficient, referenced to the vehicle body area A (same convention as vehicle.Ascent_CD)
%   Mq  : roll moment per unit dynamic pressure [N m / Pa]   (multiply by q to get torque)
% Each fin is a stalling flat plate:  CN = CNmax*tanh(CNa*delta/CNmax)
%   axial component CN*sin(delta) -> drag (even in delta);  tangential CN*cos(delta) -> roll (odd in delta)
    cn  = acs.CNmax * tanh(acs.CNa * delta / acs.CNmax);  % [E15][A9][A22]
    dCD = acs.fin_drag_scale * acs.Sf * sum(cn .* sin(delta), 1) / A;  % [E16]
    Mq  = acs.roll_gain * acs.r_cp * acs.Sf * sum(cn .* cos(delta), 1);  % [E16][A11][A20]
end
