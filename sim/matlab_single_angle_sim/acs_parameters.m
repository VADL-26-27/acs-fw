function model = acs_parameters()
%ACS_PARAMETERS Default parameters for the one-shot ACS model.
    diameter = 6.158 / 39.3701;
    model = struct( ...
        'g', single(9.80665), ...                % gravity [m/s^2]
        'm', single(37.48 * 0.453592), ...      % dry mass [kg]
        'A', single(pi / 4 * diameter^2), ...   % drag reference area [m^2]
        'dmax', deg2rad(single(90)), ...        % maximum fin deflection [rad]
        'tau', single(0.04), ...                % servo lag [s]
        'rate_max', single(5.6), ...            % servo slew limit [rad/s]
        'dt', single(0.05), ...                 % control period [s]
        'p_db0', single(2 * pi), ...            % roll direction deadband [rad/s]
        's_default', single(1));                % default fin direction
end
