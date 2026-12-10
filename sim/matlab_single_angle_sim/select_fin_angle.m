function [command, apogee, mode] = select_fin_angle(inputs, P, dragScale)
%SELECT_FIN_ANGLE Choose one signed command for the rest of ascent.
    direction = P.s_default;
    if abs(inputs.roll_rate) > P.p_db0
        direction = -sign(inputs.roll_rate);
    end
    initial = [inputs.altitude; inputs.vertical_vel; inputs.fin_angle];
    angles = P.lut.ang(P.lut.ang <= P.dmax);
    predictions = zeros(size(angles), 'single');
    for index = 1:numel(angles)
        predictions(index) = rk4_apogee(initial, direction * angles(index), dragScale, P);
    end
    % The table is sorted, so min picks the smaller deflection on a tie.
    [~, best] = min(abs(predictions - inputs.target_apogee));
    command = direction * angles(best);
    apogee = predictions(best);

    if best == 1 && inputs.target_apogee > apogee
        mode = 'target_above_stowed';
    elseif inputs.target_apogee < min(predictions)
        mode = 'target_below_max_drag';
    else
        mode = 'angle_selected';
    end
end

