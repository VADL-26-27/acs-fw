function [states, summary] = run_full_flight(motor, altitudeFloorFt, targetApogeeFt, enableACS, showPlots)
%RUN_FULL_FLIGHT Simulate launch, controlled ascent, and parachute recovery.
% Run from the bundle folder, or add that folder to the MATLAB path.
    arguments
        motor (1,1) string {mustBeMember(motor, ["K1800", "L1720"])} = "K1800"
        altitudeFloorFt (1,1) double {mustBeFinite, mustBeNonnegative} = 800
        targetApogeeFt (1,1) double {mustBeFinite, mustBePositive} = 2000
        enableACS (1,1) logical = true
        showPlots (1,1) logical = true
    end
    uc = unit_conversions();


    %% Setup Rocket
    % Select Vehicle Config

    vehicle = Proposal_full_scale(motor);

    %% --- Mass, CG & Inertia Override ---
    enable_cg_mass_override = true; % Toggle to true/false

    if enable_cg_mass_override
        % 1. Target mass setup
        dry_mass_normal = 35.48;
        mass_ballast = 2;
        mass_flux_design = 0.00;
        target_dry_mass_lbm = dry_mass_normal+ mass_ballast + mass_flux_design; % Rocket without propellant
        station_modified_mass = 42.4745 * uc.in_to_m; % Station where weight is removed

        % Store original values prior to override
        m_dry_old  = vehicle.m_dry;
        m_wet_old  = vehicle.m_wet;
        CG_dry_old = vehicle.CG_dry;
        CG_wet_old = vehicle.CG_wet;

        % Calculate new exact masses in kg
        new_m_dry  = target_dry_mass_lbm * uc.lbm_to_kg;

        % The wet mass is simply your exact dry mass plus this specific motor's propellant!
        new_m_wet  = new_m_dry + vehicle.m_prop0;

        % Calculate mass delta (based on dry mass difference)
        mass_delta = new_m_dry - m_dry_old;

        % 2. Calculate new composite CGs
        vehicle.CG_dry = ((m_dry_old * CG_dry_old) + (mass_delta * station_modified_mass)) / new_m_dry;
        vehicle.CG_wet = ((m_wet_old * CG_wet_old) + (mass_delta * station_modified_mass)) / new_m_wet;

        % 3. Calculate new Moments of Inertia via Parallel Axis Theorem
        vehicle.I_yy_dry = vehicle.I_yy_dry ...
            + m_dry_old * (CG_dry_old - vehicle.CG_dry)^2 ...
            + mass_delta * (station_modified_mass - vehicle.CG_dry)^2;

        vehicle.I_yy_wet = vehicle.I_yy_wet ...
            + m_wet_old * (CG_wet_old - vehicle.CG_wet)^2 ...
            + mass_delta * (station_modified_mass - vehicle.CG_wet)^2;

        % 4. Update mass properties
        vehicle.m_dry = new_m_dry;
        vehicle.m_wet = new_m_wet;
        vehicle.tail_section = vehicle.tail_section + mass_delta;
    end
    %% ------------------------------------
    %% --------------------------

    % Setup Parachutes
    vehicle.drogue_CD = 1.55; %Fix this 3.156
    vehicle.drogue_d = 24 * uc.in_to_m;
    vehicle.drogue_deploy = "apogee";
    vehicle.main_CD = 2.2; % 3
    vehicle.main_d = 96 * uc.in_to_m;
    vehicle.main_deploy = 550 * uc.ft_to_m;

    %% Setup Sim Params
    launch_params = struct;
    % Set Wind
    launch_params.constant_wind_speed = 0 * uc.mph_to_mps; % Positive is downrange meaning in the (-x) dir
    % Set Launch Rail
    launch_params.rail_length = 144 * uc.in_to_m;
    launch_params.effective_rail_length = 114.72 * uc.in_to_m; % positive is into the wind
    launch_params.launch_angle_deg = 0;
    % Motor loss Factor
    % Set Motor Factor
    launch_params.motor_loss_factor = 0.0; % percent lost

    %% Setup ACS
    vehicle.ACS_enabled = enableACS;

    vehicle.ACS_deployment_alt = altitudeFloorFt;
    vehicle.target_apogee = targetApogeeFt;


    root = fileparts(mfilename('fullpath'));
    dragTable = acs_model.load_drag_table(fullfile(root, 'CD_velo_chart.csv'));
    vehicle = single_parameters(vehicle);
    launch_params = single_parameters(launch_params);
    states = simulate_ascent(vehicle, launch_params, dragTable);
    states = simulate_descent(vehicle, launch_params, states);

    ascent = 1:states.step_apogee;
    summary = struct('motor', motor, 'target_ft', vehicle.target_apogee, ...
        'apogee_ft', max(states.y(ascent)) * uc.m_to_ft, ...
        'time_to_apogee_s', states.t_apogee, 'landing_time_s', states.t_landing, ...
        'altitude_floor_ft', altitudeFloorFt, 'burnout_time_s', states.t_burnout, ...
        'burnout_altitude_ft', states.y(states.step_burnout) * uc.m_to_ft, ...
        'burnout_speed_ft_s', states.v_y(states.step_burnout) * uc.m_to_ft, ...
        'controller_fault', states.acs_fault, ...
        'angle_selected', any(states.angle_selected_now), ...
        'selection_mode', states.selection_mode, ...
        'angle_deg', NaN, 'decision_altitude_ft', NaN, 'decision_time_s', NaN, ...
        'decision_speed_ft_s', NaN, ...
        'predicted_apogee_ft', states.selected_apogee_m * uc.m_to_ft);
    decision = find(states.angle_selected_now, 1);
    if ~isempty(decision)
        summary.angle_deg = states.selected_angle_deg;
        summary.decision_altitude_ft = states.y(decision) * uc.m_to_ft;
        summary.decision_time_s = states.t(decision);
        summary.decision_speed_ft_s = states.v_y(decision) * uc.m_to_ft;
    elseif enableACS
        summary.selection_mode = "no_eligible_coast_sample";
    else
        summary.selection_mode = "disabled";
    end
    summary.apogee_error_ft = summary.apogee_ft - targetApogeeFt;
    fprintf('%s | Apogee %.1f ft AGL | Error %+.1f ft | Landing %.2f s\n', ...
        motor, summary.apogee_ft, summary.apogee_error_ft, summary.landing_time_s);
    fprintf('MECO | Time %.3f s | Altitude %.1f ft AGL | Vertical velocity %.2f ft/s\n', ...
        summary.burnout_time_s, summary.burnout_altitude_ft, summary.burnout_speed_ft_s);
    fprintf('Selection %s | Command %.2f deg | Predicted apogee %.1f ft AGL\n', ...
        summary.selection_mode, summary.angle_deg, summary.predicted_apogee_ft);
    if isempty(decision)
        fprintf('ACS deployment | No command selected (%s)\n', summary.selection_mode);
    else
        if summary.angle_deg == 0
            event = 'ACS decision (fins stowed)';
        else
            event = 'ACS deployment command';
        end
        fprintf('%s | Altitude %.1f ft AGL | Vertical velocity %.2f ft/s | Time %.3f s | Step %d\n', ...
            event, summary.decision_altitude_ft, summary.decision_speed_ft_s, ...
            summary.decision_time_s, decision - 1);
    end
    if showPlots
        figure('Name', 'Full flight simulation');
        tiledlayout(3, 1);
        nexttile;
        plot(states.t, states.y * uc.m_to_ft);
        ylabel('Altitude (ft AGL)');
        grid on;
        nexttile;
        plot(states.t, states.v_y * uc.m_to_ft);
        ylabel('Vertical speed (ft/s)');
        grid on;
        nexttile;
        plot(states.t(ascent), states.acs_cmd(ascent), '--', ...
             states.t(ascent), states.fin_angle(ascent));
        legend('Command', 'Actual');
        xlabel('Time (s)');
        ylabel('Fin angle (deg)');
        grid on;
    end
end

