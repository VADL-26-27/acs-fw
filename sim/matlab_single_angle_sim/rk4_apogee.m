function height = rk4_apogee(initial, command, dragScale, model)
%RK4_APOGEE Predict coast apogee from [height; upward speed; fin angle].
    dt = single(0.01); % Predictor step in seconds, independent of the flight step.
    current = single(initial);
    command = single(command);
    dragScale = single(dragScale);
    rho = acs_model.constant_density();
    height = current(1);
    if current(2) <= 0
        return
    end

    % Positive drag during ascent bounds the coast time by v0/g.
    maxSteps = ceil(current(2) / (model.g * dt)) + 1;
    for step = 1:maxSteps
        next = advance(current, dt);
        if next(2) <= 0
            % Refine the zero of vertical speed inside the final RK4 step.
            low = single(0);
            high = dt;
            for iteration = 1:14
                middle = (low + high) / 2;
                atMiddle = advance(current, middle);
                if atMiddle(2) > 0
                    low = middle;
                else
                    high = middle;
                end
            end
            apogee = advance(current, (low + high) / 2);
            height = apogee(1);
            return
        end
        current = next;
    end
    error('RK4 coast prediction did not reach apogee.');

    function next = advance(current, stepSize)
        k1 = derivatives(current);
        k2 = derivatives(current + stepSize/2 * k1);
        k3 = derivatives(current + stepSize/2 * k2);
        k4 = derivatives(current + stepSize * k3);
        next = current + stepSize/6 * (k1 + 2*k2 + 2*k3 + k4);
    end

    function change = derivatives(current)
        speed = current(2);
        cd = acs_model.drag_coefficient(current(3), abs(speed), model.lut);
        drag = 0.5 * rho * model.A * cd * dragScale * speed * abs(speed);
        rate = (command - current(3)) / model.tau;
        rate = min(max(rate, -model.rate_max), model.rate_max);
        change = [speed; -model.g - drag / model.m; rate];
    end
end
