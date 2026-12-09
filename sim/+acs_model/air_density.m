function rho = air_density(h, P)
% ACS_MODEL.AIR_DENSITY  Air density at altitude above the pad [E1] (spec Section 6).
%
%   rho = acs_model.air_density(h, P)
%
%   h    [m AGL]   altitude above the pad: a scalar or a row of altitudes (one per candidate plan)
%   P    struct    pad conditions: P.h_launch [m MSL] pad elevation, P.T0 [K] pad temperature
%   rho  [kg/m^3]  same size as h
%
% Standard 6.5 K/km lapse from the pad conditions, identical to rho_h in simulate_ascent.m:
%   p(h) = 101325 * (1 - 0.0065 (h + h_launch) / T0)^5.255     [Pa]
%   T(h) = T0 - 0.0065 h                                       [K]
%   rho  = p / (287.058 T)
% Used by acs_controller (drag correction) and acs_mpc_step (every prediction step).
% P.h_launch and P.T0 are read on every call, so setting them on the pad takes effect everywhere.
% GOOD

    pressure    = 101325 * (1 - 0.0065 * (h + P.h_launch) / P.T0).^5.255;   % [Pa]
    temperature = P.T0 - 0.0065 * h;                                         % [K]
    rho = pressure ./ (287.058 * temperature);
end
