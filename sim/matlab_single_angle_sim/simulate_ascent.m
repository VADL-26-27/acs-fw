function states = simulate_ascent(vehicle, launch_params, dragTable)
    % Tags [E#] (equation) and [A#] (assumption) are defined in the legend at the top of acs_init.m
    
    uc = unit_conversions();

    ascent_cd = @(speed) acs_model.drag_coefficient(0, abs(speed), dragTable);

    % Setup states struct
    states = struct;

    dt = single(0.001);  % [A7]
    states.t = single((0:350000) * 0.001);
    states.x = zeros(size(states.t), 'single');
    states.y = zeros(size(states.t), 'single');
    states.alpha = zeros(size(states.t), 'single');
    states.omega = zeros(size(states.t), 'single');
    states.pitch = ones(size(states.t), 'single') .* launch_params.launch_angle_deg;
    states.v = zeros(size(states.t), 'single');
    states.v_x = zeros(size(states.t), 'single');
    states.v_y = zeros(size(states.t), 'single');
    states.a = zeros(size(states.t), 'single');
    states.a_x = zeros(size(states.t), 'single');
    states.a_y = zeros(size(states.t), 'single');
    states.m = ones(size(states.t), 'single') .* vehicle.m_wet;
    states.drag = zeros(size(states.t), 'single');
    states.rho = repmat(acs_model.constant_density(), size(states.t));
    states.CG = ones(size(states.t), 'single') .* vehicle.CG_wet;
    states.CP = ones(size(states.t), 'single') .* vehicle.CP;
    states.SSM = ones(size(states.t), 'single') .* (vehicle.CP - vehicle.CG_wet) / vehicle.d;
    states.M_pitch = zeros(size(states.t), 'single');
    states.C_n = zeros(size(states.t), 'single');
    states.AoA = zeros(size(states.t), 'single');
    states.I_yy = ones(size(states.t), 'single') .* vehicle.I_yy_wet;
    % ---- ACS logging (new) ----
    states.CD_now   = ones(size(states.t), 'single') .* ascent_cd(0);    % drag coefficient actually used
    states.acs_cmd  = zeros(size(states.t), 'single');    % signed fin command, all 3 fins [deg]
    states.acs_sign = zeros(size(states.t), 'single');    % direction s (sign of the roll torque)
    states.fin_angle = zeros(size(states.t), 'single');   % ACTUAL signed servo/fin angle, all 3 fins [deg] (negative = mirrored side)
    states.fin_max  = zeros(size(states.t), 'single');    % max |actual fin angle| [deg]
    states.phi      = zeros(size(states.t), 'single');    % roll angle [deg]
    states.p_roll   = zeros(size(states.t), 'single');    % roll rate [deg/s]
    states.roll_freq = zeros(size(states.t), 'single');   % roll frequency = roll rate / 360 [Hz] (signed: sign = spin direction)
    states.apo_pred = nan(size(states.t), 'single');      % held-angle RK4 predicted apogee [m AGL]
    states.acs_active = zeros(size(states.t), 'single');  % 1 after the one-shot decision
    step = 1;
    rail_distance = single(0);

    g = single(9.80665);

    ACS_deployed = false;
    states.ACS_deployed = false;

    if ~isfield(vehicle, 'target_apogee')
        vehicle.target_apogee = inf;
    end
    
    if ~isfield(vehicle, 'ACS_deployment_alt')
        vehicle.ACS_deployment_alt = inf;
    end
    
    % load thrust curve and interpolate values
    motor_curve = readtable(fullfile(fileparts(mfilename('fullpath')), "Motor Data", vehicle.motortype + ".csv"), "VariableNamingRule","preserve");
    thrust_time = single(motor_curve.("Time (s)"));
    thrust_N_original = single(motor_curve.("Thrust (N)"));
    thrust_time_spaced_dt = states.t(states.t <= thrust_time(end));
    thrust = single(interp1(thrust_time, thrust_N_original, thrust_time_spaced_dt, "pchip"));

    thrust = thrust .* (1- launch_params.motor_loss_factor);

    % assume prop loss is linear over burn time:
    % Need to calculate out burn time from thrust curve
    vehicle.burn_time = thrust_time(end - 1);  % [A4]
    dmdt = -vehicle.m_prop0/vehicle.burn_time;  % [E2][A4]
    
    % Calculate out CG based on ORK slope:
    CG_t = (vehicle.CG_dry - vehicle.CG_wet)/vehicle.burn_time;  % [E3]

    % Calculate I_yy based on ORK slope:
    I_yy_t = (vehicle.I_yy_dry - vehicle.I_yy_wet) / vehicle.burn_time;  % [E3]

    % Configure the one-shot ACS and its sampling rates.
    [control, controlState] = acs_controller('defaults', dragTable);
    control.model.A = vehicle.A;
    control.model.m = vehicle.m_dry;
    control.motor_burn_time = vehicle.burn_time;
    control.min_altitude = vehicle.ACS_deployment_alt * uc.ft_to_m;

    imuTicks = round(0.01 / dt);
    controlTicks = round(control.model.dt / dt);
    roll = single_parameters(acs_init(vehicle, launch_params));
    roll.p = roll.p0;
    roll.phi = single(0);
    command = single(0);
    finAngle = single(0);
    active = false;
    prediction = NaN('single');
    mode = "";
    states.controller_tick = false(size(states.t));
    states.angle_selected_now = false(size(states.t));
    states.controller_mode = strings(size(states.t));
    imu = struct('time_s', zeros(1, 0, 'single'), 'altitude_m', zeros(1, 0, 'single'), 'vertical_speed_mps', zeros(1, 0, 'single'), ...
        'specific_force_mps2', zeros(1, 0, 'single'), 'roll_rate_radps', zeros(1, 0, 'single'), 'motor_cutoff', false(1, 0));
    imuCount = 0;

    % Simulate launch rail ascent
    while rail_distance < launch_params.effective_rail_length
        assert(step < length(states.t), 'Simulation ended before rail exit.');
        step = step + 1;
        
        updateController(step - 1);
        dm = dmdt * dt;
        states.m(step) = states.m(step-1) + dm;  % [E2]
        states.CG(step) = states.CG(step - 1) + CG_t * dt;  % [E3]
        states.SSM(step) = (states.CP(step) - states.CG(step)) / vehicle.d;
        states.I_yy(step) = states.I_yy(step - 1) + I_yy_t * dt;  % [E3]

        wind_x = launch_params.constant_wind_speed;  % [A1]
        v_x_apparent = states.v_x(step - 1) + wind_x;  % [E4]
        v_y_apparent = states.v_y(step - 1);
        v_apparent = sqrt(v_x_apparent^2 + v_y_apparent^2);

        velocity_angle_deg = atan2d(v_x_apparent, v_y_apparent);  % [E5]
        states.AoA(step) = abs(velocity_angle_deg - states.pitch(step - 1));  % [E5]

        pitch_rad = deg2rad(states.pitch(step - 1));
        v_axial = v_x_apparent * sin(pitch_rad) + v_y_apparent * cos(pitch_rad);  % [E6]
        
        q_axial = 0.5 * states.rho(step) * v_axial^2;  % [E6]

        CD = ascent_cd(v_axial);
        states.CD_now(step) = CD;
        states.drag(step) = q_axial * vehicle.A * CD;  % [E7][A2]

        q_total = 0.5 * states.rho(step) * v_apparent^2;  % [E8]
        states.C_n(step) = vehicle.C_Nalpha * states.AoA(step);  % [E8][A3]
        N = q_total * vehicle.A * states.C_n(step);  % [E8]

        F_aero_x = - states.drag(step) * sin(pitch_rad) - N * (cos(pitch_rad)) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]
        F_aero_y = -states.drag(step) * cos(pitch_rad) + N * sin(pitch_rad) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]

        F_thrust_x = thrust(step) * sin(pitch_rad);  % [E9]
        F_thrust_y = thrust(step) * cos(pitch_rad);  % [E9]
        F_grav_y = -states.m(step) * g;  % [E9]

        F_total_x = F_thrust_x + F_aero_x;  % [E9]
        F_total_y = F_grav_y + F_aero_y + F_thrust_y;  % [E9]

        rail_angle_rad = deg2rad(launch_params.launch_angle_deg);
        F_along_rail = F_total_x * sin(rail_angle_rad) + F_total_y * cos(rail_angle_rad);  % [E12][A5]

        a_rail = F_along_rail / states.m(step);  % [E12]

        states.a_x(step) = a_rail * sin(rail_angle_rad);  % [E10]
        states.a_y(step) = a_rail * cos(rail_angle_rad);  % [E10]
        states.a(step) = sqrt(states.a_x(step)^2 + states.a_y(step)^2);

        states.v_x(step) = states.v_x(step - 1) + states.a_x(step) * dt;  % [E10][A7]
        states.v_y(step) = states.v_y(step - 1) + states.a_y(step) * dt;  % [E10][A7]
        states.v(step) = sqrt(states.v_x(step)^2 + states.v_y(step)^2);

        states.x(step) = states.x(step - 1) + states.v_x(step) * dt;  % [E10]
        states.y(step) = states.y(step - 1) + states.v_y(step) * dt;  % [E10]

        moment_arm = states.SSM(step) * vehicle.d;  % [E11]
        states.M_pitch(step) = N * moment_arm;  % [E11]
        states.alpha(step) = states.M_pitch(step) / states.I_yy(step);  % [E11]
        states.pitch(step) = launch_params.launch_angle_deg;  % [A5]
        states.omega(step) = 0;

        rail_distance = states.x(step) * sin(rail_angle_rad) + states.y(step) * cos(rail_angle_rad);  % [E12][A5]
    end
    states.t_LRE = states.t(step);
    states.step_LRE = step;

    %simulate ascent while motor burns
    while states.t(step) < vehicle.burn_time
        if step >= length(states.t)
            warning('Simulation time exceeded pre-allocation. Truncating results.');
            break;
        end
        
        step = step + 1;
        
        updateController(step - 1);
        dm = dmdt * dt;
        states.m(step) = states.m(step-1) + dm;  % [E2]
        states.CG(step) = states.CG(step - 1) + CG_t * dt;  % [E3]
        states.SSM(step) = (states.CP(step) - states.CG(step)) / vehicle.d;
        states.I_yy(step) = states.I_yy(step - 1) + I_yy_t * dt;  % [E3]

        wind_x = launch_params.constant_wind_speed;  % [A1]
        v_x_apparent = states.v_x(step - 1) + wind_x;  % [E4]
        v_y_apparent = states.v_y(step - 1);
        v_apparent = sqrt(v_x_apparent^2 + v_y_apparent^2);

        velocity_angle_deg = atan2d(v_x_apparent, v_y_apparent);  % [E5]
        states.AoA(step) = abs(velocity_angle_deg - states.pitch(step - 1));  % [E5]

        pitch_rad = deg2rad(states.pitch(step - 1));
        v_axial = v_x_apparent * sin(pitch_rad) + v_y_apparent * cos(pitch_rad);  % [E6]
        
        q_axial = 0.5 * states.rho(step) * v_axial^2;  % [E6]

        CD = ascent_cd(v_axial);
        states.CD_now(step) = CD;
        states.drag(step) = q_axial * vehicle.A * CD;  % [E7][A2]

        q_total = 0.5 * states.rho(step) * v_apparent^2;  % [E8]
        states.C_n(step) = vehicle.C_Nalpha * states.AoA(step);  % [E8][A3]
        N = q_total * vehicle.A * states.C_n(step);  % [E8]

        F_aero_x = - states.drag(step) * sin(pitch_rad) - N * (cos(pitch_rad)) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]
        F_aero_y = -states.drag(step) * cos(pitch_rad) + N * sin(pitch_rad) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]

        F_thrust_x = thrust(step) * sin(pitch_rad);  % [E9]
        F_thrust_y = thrust(step) * cos(pitch_rad);  % [E9]
        F_grav_y = -states.m(step) * g;  % [E9]

        F_total_x = F_thrust_x + F_aero_x;  % [E9]
        F_total_y = F_grav_y + F_aero_y + F_thrust_y;  % [E9]

        states.a_x(step) = F_total_x / states.m(step);  % [E10]
        states.a_y(step) = F_total_y / states.m(step);  % [E10]
        states.a(step) = sqrt(states.a_x(step)^2 + states.a_y(step)^2);

        states.v_x(step) = states.v_x(step - 1) + states.a_x(step) * dt;  % [E10][A7]
        states.v_y(step) = states.v_y(step - 1) + states.a_y(step) * dt;  % [E10][A7]
        states.v(step) = sqrt(states.v_x(step)^2 + states.v_y(step)^2);

        states.x(step) = states.x(step - 1) + states.v_x(step) * dt;  % [E10]
        states.y(step) = states.y(step - 1) + states.v_y(step) * dt;  % [E10]

        moment_arm = states.SSM(step) * vehicle.d;  % [E11]
        states.M_pitch(step) = N * moment_arm * sign(velocity_angle_deg - states.pitch(step-1));  % [E11]
        states.alpha(step) = states.M_pitch(step) / states.I_yy(step);  % [E11]
        states.omega(step) = states.omega(step - 1) + states.alpha(step) * dt;  % [E11]
        states.pitch(step) = states.pitch(step - 1) + rad2deg(states.omega(step) * dt);  % [E11]
    end

    states.t_burnout = states.t(step);
    states.step_burnout = step;

    % simulate post burn ascent 
    while states.v_y(step) > 0
        assert(step < length(states.t), 'Simulation ended before apogee.');
        step = step + 1;
        
        updateController(step - 1);
        states.m(step) = vehicle.m_dry;  % [E2][A4]

        states.CG(step) = vehicle.CG_dry;  % [E3]
        states.SSM(step) = (states.CP(step) - states.CG(step)) / vehicle.d;
        states.I_yy(step) = vehicle.I_yy_dry;  % [E3]

        wind_x = launch_params.constant_wind_speed;  % [A1]
        v_x_apparent = states.v_x(step - 1) + wind_x;  % [E4]
        v_y_apparent = states.v_y(step - 1);
        v_apparent = sqrt(v_x_apparent^2 + v_y_apparent^2);

        velocity_angle_deg = atan2d(v_x_apparent, v_y_apparent);  % [E5]
        states.AoA(step) = abs(velocity_angle_deg - states.pitch(step - 1));  % [E5]

        pitch_rad = deg2rad(states.pitch(step - 1));
        v_axial = v_x_apparent * sin(pitch_rad) + v_y_apparent * cos(pitch_rad);  % [E6]
        
        q_axial = 0.5 * states.rho(step) * v_axial^2;  % [E6]

        CD_now = acs_model.drag_coefficient(finAngle, abs(v_axial), dragTable);
        states.CD_now(step) = CD_now;
        [~, momentPerPressure] = acs_fin_aero(repmat(finAngle, 3, 1), roll, vehicle.A);
        torque = q_axial * (momentPerPressure + roll.k_dist) + ...
            0.25 * states.rho(step) * abs(v_axial) * vehicle.A * vehicle.d^2 * roll.Clp * roll.p;
        roll.p = roll.p + dt * torque / roll.Ixx;
        roll.phi = roll.phi + dt * roll.p;
        states.drag(step) = q_axial * vehicle.A * CD_now;  % [E7][A2]

        q_total = 0.5 * states.rho(step) * v_apparent^2;  % [E8]
        states.C_n(step) = vehicle.C_Nalpha * states.AoA(step);  % [E8][A3]
        N = q_total * vehicle.A * states.C_n(step);  % [E8]

        F_aero_x = - states.drag(step) * sin(pitch_rad) - N * (cos(pitch_rad)) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]
        F_aero_y = -states.drag(step) * cos(pitch_rad) + N * sin(pitch_rad) * sign(velocity_angle_deg - states.pitch(step-1));  % [E9]

        F_grav_y = -states.m(step) * g;  % [E9]
        F_total_x = F_aero_x;  % [E9]
        F_total_y = F_grav_y + F_aero_y;  % [E9]

        states.a_x(step) = F_total_x / states.m(step);  % [E10]
        states.a_y(step) = F_total_y / states.m(step);  % [E10]
        states.a(step) = sqrt(states.a_x(step)^2 + states.a_y(step)^2);

        states.v_x(step) = states.v_x(step - 1) + states.a_x(step) * dt;  % [E10][A7]
        states.v_y(step) = states.v_y(step - 1) + states.a_y(step) * dt;  % [E10][A7]
        states.v(step) = sqrt(states.v_x(step)^2 + states.v_y(step)^2);

        states.x(step) = states.x(step - 1) + states.v_x(step) * dt;  % [E10]
        states.y(step) = states.y(step - 1) + states.v_y(step) * dt;  % [E10]

        moment_arm = states.SSM(step) * vehicle.d;  % [E11]
        states.M_pitch(step) = N * moment_arm * sign(velocity_angle_deg - states.pitch(step-1));  % [E11]
        states.alpha(step) = states.M_pitch(step) / states.I_yy(step);  % [E11]
        states.omega(step) = states.omega(step - 1) + states.alpha(step) * dt;  % [E11]
        states.pitch(step) = states.pitch(step - 1) + rad2deg(states.omega(step) * dt);  % [E11]
    end
    updateController(step);
    states.t_apogee = states.t(step);
    states.step_apogee = step;
    states.dt = dt;
    states.acs_fault = controlState.fault;
    states.acs_c_final = controlState.drag_scale;
    states.selected_angle_deg = rad2deg(controlState.selected_angle);
    states.selected_apogee_m = controlState.selected_apogee;
    states.selection_mode = string(controlState.selection_mode);
    states.imu = imu;

    function updateController(index)
        if mod(index - 1, imuTicks) == 0
            pitch = deg2rad(states.pitch(index));
            specificForce = g;
            if index > 1
                specificForce = states.a_x(index) * sin(pitch) + ...
                    (states.a_y(index) + g) * cos(pitch);
            end
            imuCount = imuCount + 1;
            imu.time_s(imuCount) = states.t(index);
            imu.altitude_m(imuCount) = states.y(index);
            imu.vertical_speed_mps(imuCount) = states.v_y(index);
            imu.specific_force_mps2(imuCount) = specificForce;
            imu.roll_rate_radps(imuCount) = roll.p;
            imu.motor_cutoff(imuCount) = states.t(index) >= vehicle.burn_time;
        end
        if mod(index - 1, controlTicks) == 0 && vehicle.ACS_enabled
            inputs = struct('time', imu.time_s(imuCount), ...
                'target_apogee', vehicle.target_apogee * uc.ft_to_m, ...
                'fin_angle', finAngle, 'altitude', imu.altitude_m(imuCount), ...
                'vertical_vel', imu.vertical_speed_mps(imuCount), ...
                'accel', imu.specific_force_mps2(imuCount), ...
                'roll_rate', imu.roll_rate_radps(imuCount), ...
                'motor_cutoff', imu.motor_cutoff(imuCount), 'fault', false);
            [command, controlState, status] = acs_controller(inputs, controlState, control);
            active = controlState.angle_selected;
            states.angle_selected_now(index) = status.angle_selected_now;
            prediction = status.apogee_pred;
            mode = string(status.mode);
            states.controller_tick(index) = true;
            if active && ~ACS_deployed
                ACS_deployed = true;
                states.ACS_deployed = true;
                states.ACS_deployed_alt = inputs.altitude;
                states.ACS_deployed_time = inputs.time;
            end
        end
        states.acs_cmd(index) = rad2deg(command);
        states.acs_sign(index) = sign(command);
        states.fin_angle(index) = rad2deg(finAngle);
        states.fin_max(index) = abs(states.fin_angle(index));
        states.phi(index) = rad2deg(roll.phi);
        states.p_roll(index) = rad2deg(roll.p);
        states.roll_freq(index) = states.p_roll(index) / 360;
        states.apo_pred(index) = prediction;
        states.acs_active(index) = active;
        states.controller_mode(index) = mode;
        rate = (command - finAngle) / control.model.tau;
        rate = min(max(rate, -control.model.rate_max), control.model.rate_max);
        finAngle = finAngle + dt * rate;
    end
end


