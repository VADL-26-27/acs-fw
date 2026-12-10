function states = simulate_descent(vehicle, launch_params, states)

% CHECK DIRECTION OF FORCES
    uc = unit_conversions();
    dt = states.dt;
    step = states.step_apogee;
    g = single(9.80665);
    A_body_tumbling = vehicle.L * vehicle.d / 2;

    % Instantaneous Drogue Deployment at Apogee:
    while states.y(step) > vehicle.main_deploy
        assert(step < length(states.t), 'Simulation ended before landing.');
        step = step + 1;

        % Step 1: Calculate Independent Vars
        states.m(step) = vehicle.m_dry;

        % Keep CG/SSM/I_yy
        states.CG(step) = vehicle.CG_dry;
        states.I_yy(step) = vehicle.I_yy_dry;

        % Step 2: Calculate Apparent Winds

        % Wind velocity (ground frame)
        wind_x = -launch_params.constant_wind_speed;
        wind_y = 0;  % No vertical wind
        
        % Apparent wind (rocket velocity relative to air)
        v_x_apparent = states.v_x(step-1) - wind_x;
        v_y_apparent = states.v_y(step-1) - wind_y;
        
        % Apparent wind magnitude
        v_apparent = sqrt(v_x_apparent^2 + v_y_apparent^2);


        % Step 3: Calculate Drag Force from Drogue and Tumbling Rocket Body
        q = 0.5 * states.rho(step) * v_apparent^2;
        A_drogue = vehicle.drogue_d^2 * (pi/4);
        D_drogue = q * A_drogue * vehicle.drogue_CD;

        % Step 4: Drag from tumbling body
        D_body = q * A_body_tumbling * vehicle.CD_tumbling;

        D_total = D_body + D_drogue;
        states.drag(step) = D_total;

        % Step 5: Resolve drag components
        if v_apparent > 0.01
            F_drag_x = -D_total * (v_x_apparent/v_apparent);
            F_drag_y = -D_total * (v_y_apparent/v_apparent);
        else
            F_drag_x = 0;
            F_drag_y = 0;
        end

        % Step 6: Add Grav Force
        F_grav_y = -states.m(step) * g;

        % Step 7: Sum forces
        F_total_x = F_drag_x;
        F_total_y = F_drag_y + F_grav_y;

        % Step 8: Calculate Accels
        states.a_x(step) = F_total_x / vehicle.m_dry;
        states.a_y(step) = F_total_y / vehicle.m_dry;
        states.a(step) = sqrt(states.a_x(step)^2 + states.a_y(step)^2);

        % Step 9: Calculate Velocities
        states.v_x(step) = states.v_x(step - 1) + states.a_x(step) * dt;
        states.v_y(step) = states.v_y(step - 1) + states.a_y(step) * dt;
        states.v(step) = sqrt(states.v_x(step)^2 + states.v_y(step)^2);

        % Step 10: Calculate position
        states.x(step) = states.x(step-1) + states.v_x(step) * dt;
        states.y(step) = states.y(step-1) + states.v_y(step) * dt;
    end

    states.step_main_deploy = step;
    states.t_main_deploy = states.t(step);

    % Descent under main
    A_main = vehicle.main_d ^ 2 * (pi/4);

    CdA_main_final = vehicle.main_CD * A_main;
    t_ramp = 0.05;   % seconds to reach full inflation (tweak as desired)    

    while states.y(step) > 0
        assert(step < length(states.t), 'Simulation ended before landing.');
        step = step + 1;

        % Step 1: Calculate Independent Vars
        states.m(step) = vehicle.m_dry;

        % Keep CG/SSM/I_yy
        states.CG(step) = vehicle.CG_dry;
        states.I_yy(step) = vehicle.I_yy_dry;

        % Step 2: Calculate Apparent Winds
        % Wind velocity (ground frame)
        wind_x = -launch_params.constant_wind_speed;
        wind_y = 0;  % No vertical wind
        
        % Apparent wind (rocket velocity relative to air)
        v_x_apparent = states.v_x(step-1) - wind_x;
        v_y_apparent = states.v_y(step-1) - wind_y;
        
        % Apparent wind magnitude
        v_apparent = sqrt(v_x_apparent^2 + v_y_apparent^2);

        % Step 3: Calculate Drag Force from Drogue and Tumbling Rocket Body
        q = 0.5 * states.rho(step) * v_apparent^2;

        t_since_main = states.t(step) - states.t_main_deploy;  % seconds since main command
        CdA_main_eff = main_CdA_transient(t_since_main, CdA_main_final, t_ramp, "smoothstep");
        
        D_main = q * CdA_main_eff;

        % Step 4: Drag from tumbling body
        D_body = q * A_body_tumbling * vehicle.CD_tumbling;

        D_total = D_body + D_main;
        states.drag(step) = D_total;

        % Step 5: Resolve drag components
        if v_apparent > 0.01
            F_drag_x = -D_total * (v_x_apparent/v_apparent);
            F_drag_y = -D_total * (v_y_apparent/v_apparent);
        else
            F_drag_x = 0;
            F_drag_y = 0;
        end

        % Step 6: Add Grav Force
        F_grav_y = -states.m(step) * g;

        % Step 7: Sum forces
        F_total_x = F_drag_x;
        F_total_y = F_drag_y + F_grav_y;

        % Step 8: Calculate Accels
        states.a_x(step) = F_total_x / states.m(step);
        states.a_y(step) = F_total_y / states.m(step);
        states.a(step) = sqrt(states.a_x(step)^2 + states.a_y(step)^2);

        % Step 9: Calculate Velocities
        states.v_x(step) = states.v_x(step - 1) + states.a_x(step) * dt;
        states.v_y(step) = states.v_y(step - 1) + states.a_y(step) * dt;
        states.v(step) = sqrt(states.v_x(step)^2 + states.v_y(step)^2);

        % Step 10: Calculate position
        states.x(step) = states.x(step-1) + states.v_x(step) * dt;
        states.y(step) = states.y(step-1) + states.v_y(step) * dt;
    end

    states.step_landing = step;
    states.t_landing = states.t(step);
    
    % Trim arrays to actual simulation length
    fields = fieldnames(states);
    states_len = length(states.t);
    for i = 1:length(fields)
        if length(states.(fields{i})) == states_len
            states.(fields{i}) = states.(fields{i})(1:step);
        end
    end

end

function CdA_eff = main_CdA_transient(t_since, CdA_final, t_ramp, shape)
% main_CdA_transient
% Returns an effective CdA for main parachute during opening transient.
%
% Inputs:
%   t_since  - time since main deployment command (s)
%   CdA_final - fully inflated CdA (m^2 * dimensionless = m^2)
%   t_ramp   - ramp duration to reach full CdA (s)
%   shape    - "linear" or "smoothstep"
%
% Output:
%   CdA_eff  - effective CdA to use at this time

    if t_since <= 0
        CdA_eff = 0;
        return;
    end

    if t_since >= t_ramp
        CdA_eff = CdA_final;
        return;
    end

    x = t_since / t_ramp;  % normalized 0->1

    switch lower(shape)
        case "linear"
            f = x+100;
        otherwise
            s = 3*x^2 - 2*x^3;
            f = 0.10 + 0.90 * s;
    end

    CdA_eff = CdA_final * f;
end
