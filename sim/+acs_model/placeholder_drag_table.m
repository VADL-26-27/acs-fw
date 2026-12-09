function table = placeholder_drag_table(P)
% ACS_MODEL.PLACEHOLDER_DRAG_TABLE  Drag table to use until the CFD table is ready.
%
%   table = acs_model.placeholder_drag_table(P)
%
%   P      struct with P.A, the C_D reference area [m^2]
%   table  struct .ang [rad], .vel [m/s], .cd (see acs_model.drag_coefficient)
%
% Samples the simulation's fin model (acs_init.m / acs_fin_aero.m), which ignores velocity:
%   C_D = 0.391 + 3 * S_f * C_Nf(delta) * sin(delta) / A,   C_Nf = C_Nmax * tanh(C_Na * delta / C_Nmax)
% The grid is only where this placeholder is sampled; the CFD table brings its own angles and velocities.
% GOOD

    in_to_m = 1 / 39.3701;
    fin_area = (3.65 * in_to_m) * (4.24 * in_to_m);          % S_f, one fin's planform area [m^2]
    aspect_ratio = 2 * (4.24 * in_to_m) / (3.65 * in_to_m);
    beta = sqrt(1 - 0.4^2);                                  % compressibility factor at Mach 0.4
    cn_slope = 2 * pi * aspect_ratio / (2 + sqrt(4 + (beta * aspect_ratio)^2));   % C_N_alpha [1/rad]
    cn_max = 1.28;                                           % broadside plateau

    table.ang = (0:18) * (5 * pi / 180);                     % [rad] 0, 5, ..., 90 deg
    table.vel = 0:10:160;                                    % [m/s] 0 .. 160 (covers 500 ft/s)
    cd_vs_angle = 0.391 + 3 * fin_area * cn_max * tanh(cn_slope * table.ang(:) / cn_max) ...
                  .* sin(table.ang(:)) / P.A;
    table.cd = cd_vs_angle * ones(1, numel(table.vel));      % velocity independent: every column the same
end
