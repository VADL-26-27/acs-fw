function cd = drag_coefficient(fin_angle, v, table)
% ACS_MODEL.DRAG_COEFFICIENT  Total-vehicle C_D from the drag table (spec Section 6).
%
%   cd = acs_model.drag_coefficient(fin_angle, v, table)
%
%   fin_angle  [rad]  signed fin angle; drag is the same at +angle and -angle, so |fin_angle| is used
%   v          [m/s]  velocity
%                     fin_angle and v may be scalars or rows of the same length (one per candidate plan)
%   table      struct drag table, loaded once at boot (acs_model.load_drag_table or placeholder_drag_table):
%                .ang  fin angles [rad], increasing, at least 2 values   (one per row of .cd)
%                .vel  velocities [m/s], increasing, at least 1 value    (one per column of .cd)
%                .cd   numel(.ang) x numel(.vel) TOTAL vehicle C_D; .cd(r, c) is at .ang(r), .vel(c)
%   cd         [-]    total vehicle C_D, same size as the larger input
%
% Bilinear interpolation: blend along velocity, then along angle. Outside the table the edge value is
% used (no extrapolation). The table may have any number of angles and velocities at any spacing.
% GOOD

    angle = abs(fin_angle) + 0 * v;              % same size for both inputs (a scalar expands)
    v = v + 0 * fin_angle;
    out_size = size(angle);
    angle = angle(:)';  v = v(:)';               % work on rows, restore the shape at the end

    [row_lo, row_hi, angle_frac] = bracket(table.ang(:)', angle);   % rows around |fin_angle|
    [col_lo, col_hi, vel_frac]   = bracket(table.vel(:)', v);       % columns around v

    cd_row_lo = (1 - vel_frac) .* table_at(table.cd, row_lo, col_lo) + vel_frac .* table_at(table.cd, row_lo, col_hi);
    cd_row_hi = (1 - vel_frac) .* table_at(table.cd, row_hi, col_lo) + vel_frac .* table_at(table.cd, row_hi, col_hi);
    cd = (1 - angle_frac) .* cd_row_lo + angle_frac .* cd_row_hi;
    cd = reshape(cd, out_size);
end

function [k_lo, k_hi, frac] = bracket(axis_vals, x)
% Grid lines just below and just above x, and how far x lies between them (0 to 1).
% x outside the axis is clamped to the first or last value. An axis with one value gives
% k_lo = k_hi = 1 and frac = 0 (no interpolation along it).
% In C: walk the axis (or binary search) for the last value <= x, stopping one short of the end.
    n = numel(axis_vals);
    if n == 1
        k_lo = ones(size(x));  k_hi = k_lo;  frac = zeros(size(x));
        return
    end
    x = min(max(x, axis_vals(1)), axis_vals(n));
    inner = axis_vals(2:n - 1);                  % interior grid lines
    k_lo = 1 + sum(x >= inner(:), 1);            % 1 .. n-1: count of interior lines at or below x
    k_hi = k_lo + 1;
    frac = (x - axis_vals(k_lo)) ./ (axis_vals(k_hi) - axis_vals(k_lo));
end

function vals = table_at(T, rows, cols)
% T(rows(k), cols(k)) for each k, returned as a row (works for any table shape, even one column).
    vals = reshape(T(sub2ind(size(T), rows, cols)), 1, []);
end
