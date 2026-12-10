function table = load_drag_table(file)
% ACS_MODEL.LOAD_DRAG_TABLE  Load the CFD drag table from a CSV (spec Section 6). Call once at boot.
%
%   table = acs_model.load_drag_table('acs_cd_table.csv')
%
% CSV layout (open it in Excel):
%   row 1      : blank corner cell, then the velocities [m/s], increasing (1 or more, any spacing)
%   column 1   : fin angles [deg], increasing, starting at 0 (2 or more, any spacing)
%   the rest   : TOTAL vehicle C_D at that angle and velocity (not the fin increment),
%                referenced to the body cross-section area P.A
%
%          ,   0,  10,  20, ...      <- velocity [m/s]
%       0  , CD , CD , CD , ...
%       5  , CD , CD , CD , ...      <- one row per fin angle [deg]
%      ...
% Add or remove rows and columns as CFD runs come in; no code changes are needed.
% Returns the struct acs_model.drag_coefficient reads: .ang [rad], .vel [m/s], .cd.
% GOOD

    if ~exist(file, 'file')
        error('acs_model:table', 'Drag table not found: %s', file);
    end
    M = single(readmatrix(file, 'Delimiter', ','));              % the blank corner cell is unused
    vel = M(1, 2:end);
    ang = M(2:end, 1)';
    cd  = M(2:end, 2:end);

    check_axis(ang, 2, 'fin angle', file);
    check_axis(vel, 1, 'velocity', file);
    if ang(1) ~= 0
        error('acs_model:table', '%s: the first fin angle must be 0 deg', file);
    end
    if any(~isfinite(cd(:))) || any(cd(:) <= 0)
        error('acs_model:table', '%s: every C_D must be a positive number', file);
    end

    table.ang = deg2rad(ang);                     % [rad]
    table.vel = vel;                             % [m/s]
    table.cd  = cd;                              % rows = angle, columns = velocity
end

function check_axis(x, min_count, name, file)
% Each axis needs enough values, all finite and strictly increasing (no repeats); spacing is free.
    if numel(x) < min_count || any(~isfinite(x))
        error('acs_model:table', '%s: need at least %d %s value(s)', file, min_count, name);
    end
    if any(diff(x) <= 0)
        error('acs_model:table', '%s: %s values must be increasing (no repeats)', file, name);
    end
end
