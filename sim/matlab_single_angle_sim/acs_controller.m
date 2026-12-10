function [fin_cmd, state, status] = acs_controller(inputs, state, params)
%ACS_CONTROLLER One 20 Hz tick of the one-shot apogee controller.
%
%   [params, state]            = acs_controller('defaults', dragTable) % once at boot
%   [fin_cmd, state, status]   = acs_controller(inputs, state, params) % every 20 Hz tick
%
% Estimates drag scale and chooses one fin angle during ascending coast.
%
% INPUTS  (SI units, angles in radians)
%   inputs.target_apogee   [m AGL]  target apogee above the pad (4250 ft = 1295.4 m)
%   inputs.fin_angle       [rad]    current signed fin angle, the mean of the 3 encoder angles
%   inputs.altitude        [m AGL]  altitude above the pad
%   inputs.vertical_vel    [m/s]    vertical velocity, positive up
%   inputs.accel           [m/s^2]  accelerometer reading along the nose, positive toward the nose.
%                                   By default this is SPECIFIC FORCE: +9.81 on the pad, negative in
%                                   coast (drag only). If the source already removed gravity (0 on the
%                                   pad), set params.accel_is_specific_force = false.
%   inputs.roll_rate       [rad/s]  roll rate about the long axis (chooses the fin direction only)
%   inputs.fault           logical  true when anything outside this function has faulted
%                                   (fin sync monitor, encoders, motor drivers)
%   inputs.time            [s]      OPTIONAL time since boot. If absent, an internal clock adds
%                                   params.model.dt (0.05 s) per call.
%   state                  struct   returned by the previous call (from 'defaults' at boot)
%   params                 struct   from 'defaults'; edit fields before flight, not during it
%
% OUTPUTS
%   fin_cmd   [rad]  signed fin command for all three fins. Always finite and within +-params.model.dmax.
%                    Hold it until the next tick. The motor layer still rounds it to the mechanism
%                    resolution and limits its rate at 1 kHz (spec Section 8).
%   state     struct pass into the next call
%   status    struct for logging:
%     .mode          Flight phase, selection outcome, or fault state
%     .flight_phase   'PAD' | 'BOOST' | 'COAST'
%     .angle_selected_now  true on the tick that chooses the one held angle
%     .drag_scale     drag correction factor c [E20] after this tick
%     .apogee_pred    [m AGL] predicted apogee at the selected angle (NaN before selection)
%     .fault          true once a fault is latched (never clears in flight)
%     .fault_reason   text describing the fault ('' if none)
%
% EACH TICK, IN ORDER
%   1. Fault       : outside fault, or one latched earlier -> freeze the command at the fin angle
%                    at the moment of the fault, for the rest of the flight (spec Section 9).
%   2. Input check : NaN, Inf or out of range -> hold the last command. Still bad after
%                    params.invalid_fault_time (0.5 s) once launched -> latch a fault (Section 3).
%   3. Flight phase: detect launch and burnout from the accelerometer (Section 4).
%   4. Drag scale  : update c from measured vs table drag (Section 4, [E20]).
%   5. Selection: solve once on ascending coast at or above the altitude floor.
%   6. Hold the selected command through apogee.
%   7. Output guard: never send NaN, never command past the travel limit (Section 8).

    if ischar(inputs) && strcmp(inputs, 'defaults')
        dragTable = [];
        if nargin >= 2
            dragTable = state;
        end
        [fin_cmd, state] = default_params_and_state(dragTable);
        return
    end
    model = params.model;

    % ---- time since the previous tick ------------------------------------------------------------------
    if isfield(inputs, 'time') && ~isempty(inputs.time)
        now_s = inputs.time;
    else
        now_s = state.clock;                                % internal clock
    end
    state.clock = now_s + model.dt;
    if isnan(state.last_tick_time)
        tick_interval = single(0);                          % first call
    else
        tick_interval = now_s - state.last_tick_time;
    end
    state.last_tick_time = now_s;

    status = struct('mode', '', 'flight_phase', state.flight_phase, 'angle_selected_now', false, ...
                    'drag_scale', state.drag_scale, 'apogee_pred', NaN('single'), ...
                    'fault', state.fault, 'fault_reason', state.fault_reason);

    % ---- 1. fault: freeze at the fin angle where it happened --------------------------------------------
    if ~state.fault && isfield(inputs, 'fault') && inputs.fault
        state = latch_fault(state, 'external fault', inputs.fin_angle);
    end
    if state.fault
        [fin_cmd, status] = report_fault(state, status);
        return
    end

    % ---- 2. input check ------------------------------------------------------------------------------
    if params.accel_is_specific_force
        specific_force = inputs.accel;                      % raw accelerometer: drag and thrust only
    else
        specific_force = inputs.accel + model.g;       % gravity was removed upstream: add it back
    end
    if inputs_are_valid(inputs, specific_force, now_s, params)
        state.invalid_duration = single(0);
    else
        state.invalid_duration = state.invalid_duration + tick_interval;
        launched = ~strcmp(state.flight_phase, 'PAD');
        if launched && state.invalid_duration > params.invalid_fault_time
            state = latch_fault(state, 'inputs invalid too long', state.last_cmd);   % freeze at last good command
            [fin_cmd, status] = report_fault(state, status);
            return
        end
        fin_cmd = state.last_cmd;                           % hold the last command
        status.mode = 'hold_invalid';
        return
    end

    % ---- 3. flight phase: launch and burnout detection ------------------------------------------------
    if isfield(inputs, 'motor_cutoff')
        % The simulator supplies its modeled main-engine cutoff.
        if inputs.motor_cutoff && ~strcmp(state.flight_phase, 'COAST')
            state.flight_phase = 'COAST';
            state.burnout_time = now_s;
        elseif ~inputs.motor_cutoff && strcmp(state.flight_phase, 'PAD')
            state = detect_flight_phase(state, specific_force, inputs.altitude, now_s, tick_interval, params);
        end
    else
        state = detect_flight_phase(state, specific_force, inputs.altitude, now_s, tick_interval, params);
    end
    status.flight_phase = state.flight_phase;

    % ---- 4. drag correction factor c [E20] ---------------------------------------------------------------
    state = update_drag_scale(state, inputs, specific_force, now_s, params);
    status.drag_scale = state.drag_scale;

    cutoffConfirmed = ~isfield(inputs, 'motor_cutoff') || inputs.motor_cutoff;
    if ~state.angle_selected && strcmp(state.flight_phase, 'COAST') && ...
            cutoffConfirmed && inputs.vertical_vel >= params.deploy_speed(1) && ...
            inputs.vertical_vel <= params.deploy_speed(2) && inputs.altitude >= params.min_altitude
        [state.selected_angle, state.selected_apogee, state.selection_mode] = ...
            select_fin_angle(inputs, model, state.drag_scale);
        state.angle_selected = true;
        status.angle_selected_now = true;
    end
    new_cmd = single(0);
    if state.angle_selected
        new_cmd = state.selected_angle;
        status.apogee_pred = state.selected_apogee;
        status.mode = state.selection_mode;
    else
        status.mode = lower(state.flight_phase);
    end
    % ---- 7. output guard ------------------------------------------------------------------------------------
    if ~isfinite(new_cmd)
        new_cmd = state.last_cmd;                          % never pass NaN on (fmax(NaN, x) returns x in C)
    end
    fin_cmd = min(max(new_cmd, -model.dmax), model.dmax);
    state.last_cmd = fin_cmd;
end

% =====================================================================================================
% HELPERS
% =====================================================================================================
function ok = inputs_are_valid(inputs, specific_force, now_s, params)
% Spec Section 3: every value finite and inside its physical range.
    values = [now_s, inputs.target_apogee, inputs.fin_angle, inputs.altitude, ...
              inputs.vertical_vel, specific_force, inputs.roll_rate];
    ok = all(isfinite(values)) ...
         && inputs.altitude >= params.altitude_range(1) && inputs.altitude <= params.altitude_range(2) ...
         && abs(inputs.vertical_vel) <= params.max_abs_speed ...
         && abs(inputs.roll_rate) <= params.max_abs_roll_rate ...
         && abs(inputs.fin_angle) <= params.model.dmax + params.fin_angle_margin;
end

function state = detect_flight_phase(state, specific_force, altitude, now_s, tick_interval, params)
% Spec Section 4. PAD -> BOOST on launch, BOOST -> COAST on burnout. Persistence is timed in seconds,
% so it works at any call rate (run it at the IMU rate in firmware for sharper timing).
    switch state.flight_phase
        case 'PAD'
            if specific_force > params.launch_accel
                state.launch_timer = state.launch_timer + tick_interval;
            else
                state.launch_timer = single(0);
            end
            if state.launch_timer >= params.launch_hold_time || altitude > params.launch_altitude
                state.flight_phase = 'BOOST';
                state.launch_time = now_s;
            end

        case 'BOOST'
            past_min_burn = (now_s - state.launch_time) >= params.min_time_to_burnout;
            decelerating  = specific_force < 0;            % thrust has dropped below drag
            if past_min_burn && decelerating
                state.burnout_timer = state.burnout_timer + tick_interval;
            else
                state.burnout_timer = single(0);
            end
            backup_time = state.launch_time + params.motor_burn_time + params.burnout_backup_margin;
            if state.burnout_timer >= params.burnout_hold_time
                state.flight_phase = 'COAST';
                state.burnout_time = now_s;
            elseif now_s > backup_time                     % burnout never seen: use the motor's burn time
                state.flight_phase = 'COAST';
                state.burnout_time = backup_time;
            end
    end
end

function state = update_drag_scale(state, inputs, specific_force, now_s, params)
% Spec Section 4, [E20]. Compares the drag the rocket actually feels with the drag the table predicts:
%   D_model = 1/2 * rho * v^2 * A * C_D(|fin angle|, v)
%   c_meas  = -specific_force * m_dry / D_model      (specific force excludes gravity, so no g term)
%   c      <- c + gain * (clip(c_meas, c_min, c_max) - c)
% Only runs while coasting, shortly after burnout, above params.drag_scale_min_speed; otherwise c holds.
    coasting  = strcmp(state.flight_phase, 'COAST');
    started   = (now_s - state.burnout_time) > params.drag_scale_delay;
    fast      = inputs.vertical_vel > params.drag_scale_min_speed;
    if ~(coasting && started && fast)
        return
    end
    model = params.model;
    rho_now    = acs_model.constant_density();                                  % [kg/m^3]
    table_cd   = acs_model.drag_coefficient(inputs.fin_angle, inputs.vertical_vel, model.lut);
    model_drag = 0.5 * rho_now * inputs.vertical_vel^2 * model.A * table_cd;   % [N]
    if ~(model_drag > 0)
        return
    end
    measured_scale = -specific_force * model.m / model_drag;
    measured_scale = min(max(measured_scale, params.drag_scale_limits(1)), params.drag_scale_limits(2));
    state.drag_scale = state.drag_scale + params.drag_scale_gain * (measured_scale - state.drag_scale);
end

function state = latch_fault(state, reason, freeze_angle)
% Latch the fault for the rest of the flight and pick the angle the fins freeze at (spec Section 9).
    state.fault = true;
    state.fault_reason = reason;
    if isfinite(freeze_angle)
        state.frozen_cmd = freeze_angle;
    else
        state.frozen_cmd = state.last_cmd;                 % angle unknown: keep the last command
    end
    state.last_cmd = state.frozen_cmd;
end

function [fin_cmd, status] = report_fault(state, status)
    fin_cmd = state.frozen_cmd;
    status.mode = 'fault';
    status.fault = true;
    status.fault_reason = state.fault_reason;
end

% =====================================================================================================
% PARAMETERS AND STATE
% =====================================================================================================
function [params, state] = default_params_and_state(dragTable)
    g = 9.80665;  ft = 0.3048;  deg = pi / 180;

    params.model = acs_parameters();

    if isempty(dragTable)
        dragTable = acs_model.placeholder_drag_table(params.model);
    end
    params.model.lut = dragTable;

    params.accel_is_specific_force = true;      % inputs.accel is the raw accelerometer (+9.81 on the pad)

    % Input check, spec Section 3 (placeholders, set from flight data)
    params.altitude_range     = [-100, 3000];   % [m AGL]
    params.max_abs_speed      = 1000 * ft;      % [m/s]
    params.max_abs_roll_rate  = 50;             % [rad/s]
    params.fin_angle_margin   = 5 * deg;        % fin angle beyond dmax + this is a bad reading
    params.invalid_fault_time = 0.5;            % [s] bad inputs this long after launch -> fault

    % Launch and burnout detection, spec Section 4 (check against recorded launches)
    params.launch_accel          = 3 * g;       % [m/s^2] specific force that means "launched"
    params.launch_hold_time      = 0.10;        % [s] must persist this long
    params.launch_altitude       = 30;          % [m] or simply climb above this
    params.min_time_to_burnout   = 0.5;         % [s] after launch before burnout can be detected
    params.burnout_hold_time     = 0.05;        % [s] specific force < 0 this long
    params.motor_burn_time       = 2.12;        % [s] L1720 in the sim; set per motor
    params.burnout_backup_margin = 1.0;         % [s] backup: burnout = launch + burn time + this

    % Drag correction factor c, spec Section 4 [E20]
    params.drag_scale_initial   = 1.0;
    params.drag_scale_gain      = 0.2;          % fraction of the way toward the new measurement per tick
    params.drag_scale_limits    = [0.5, 1.5];   % clip on each measurement
    params.drag_scale_min_speed = 30;           % [m/s]
    params.drag_scale_delay     = 0.03;         % [s] after burnout (simulation value; spec text says 1.0 s)

    % Minimum altitude for one-shot selection
    params.min_altitude = 0;                    % [m AGL] optional ACS floor
    params.deploy_speed = [300, 330] * ft;     % [m/s] upward velocity window

    state = struct( ...
        'clock',            0, ...              % internal clock [s], used when inputs.time is absent
        'last_tick_time',   NaN, ...            % [s]
        'flight_phase',     'PAD', ...          % 'PAD' | 'BOOST' | 'COAST'
        'launch_time',      NaN, ...            % [s]
        'burnout_time',     NaN, ...            % [s]
        'launch_timer',     0, ...              % [s] launch condition persistence
        'burnout_timer',    0, ...              % [s] burnout condition persistence
        'invalid_duration', 0, ...              % [s] how long inputs have been bad
        'drag_scale',       params.drag_scale_initial, ...
        'angle_selected',   false, ...
        'selected_angle',   0, ...
        'selected_apogee',  NaN, ...
        'selection_mode',  '', ...
        'last_cmd',         0, ...              % [rad] last command sent
        'fault',            false, ...
        'fault_reason',     '', ...
        'frozen_cmd',       0);                 % [rad] command held after a fault
    params = single_parameters(params);
    state = single_parameters(state);
end



