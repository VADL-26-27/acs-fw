function acs = acs_init(vehicle, launch_params)
    % ================================================================================
    % TAG LEGEND: [E#] = equation, [A#] = assumption.  Search any file for the tag to find where it is used.
    % --- Equations ---
    % [E1] Air density is fixed at acs_model.constant_density() throughout flight.
    % [E2] Vehicle mass: boost: m = m_wet + mdot*t, mdot = -m_prop0/burn_time;  coast: m = m_dry
    % [E3] CG and pitch inertia: CG and I_yy vary linearly from wet to dry values over the burn (OpenRocket slopes)
    % [E4] Apparent velocity: v_x_app = v_x + w_wind;  v_y_app = v_y
    % [E5] Flight-path angle, angle of attack: gamma = atan2(v_x_app, v_y_app);  AoA = |gamma - pitch|  (deg)
    % [E6] Axial velocity, axial dynamic pressure: v_ax = v_x_app*sin(pitch) + v_y_app*cos(pitch);  q_ax = 0.5*rho*v_ax^2
    % [E7] Drag: D = q_ax*A*C_D;  C_D = Ascent_CD + dCD_fins
    % [E8] Normal force: C_N = C_Nalpha*AoA(deg);  N = q_tot*A*C_N;  q_tot = 0.5*rho*|v_app|^2
    % [E9] Force resolution: Fx = T sin(th) - D sin(th) - N cos(th) s;  Fy = T cos(th) - D cos(th) + N sin(th) s - m g;  s = sign(gamma - pitch)
    % [E10] Translation (explicit Euler): a = F/m;  v <- v + a*dt;  x <- x + v*dt;  dt = 1 ms
    % [E11] Pitch dynamics: M = s*N*(SSM*d);  alpha = M/I_yy;  omega <- omega + alpha*dt;  pitch <- pitch + omega*dt
    % [E12] Launch rail: a_rail = (F . rail_dir)/m; pitch fixed at launch angle until distance along rail >= effective_rail_length
    % [E13] Original ACS step logic: predict apogee with C_D = CD_post_ACS (explicit Euler, dt = 0.1 s, vertical only); deploy (C_D <- CD_post_ACS) if prediction > target or alt > ACS_deployment_alt
    % [E14] Fin mixing (3 fins, one angle): delta_1 = delta_2 = delta_3 = delta = s*b;  b = |delta| in [0, dmax] sets drag, s = +-1 sets the sign of the roll torque
    % [E15] Fin normal-force coefficient: C_Nf(delta) = C_Nmax*tanh(C_Nalpha*delta/C_Nmax)  (odd in delta)
    % [E16] Fin drag and roll moment: dCD = nfin*S_f*C_Nf*sin(delta)/A  (even in delta);  M_q = roll_gain*nfin*r_cp*S_f*C_Nf*cos(delta)  (odd);  roll torque = q*M_q
    % [E17] Fin planform & max drag: S_f = c*s;  dCD_max = nfin*S_f*C_Nmax/A;  CD_post_ACS_max = CD_body + dCD_max
    % [E18] Servo model: delta_cmd quantised to res, clipped to +-dmax;  d(delta)/dt = clip((delta_cmd - delta)/tau, +-rate_max)
    % [E19] Roll dynamics: I_xx*pdot = q*M_q + 0.25*rho*|v_ax|*A*d^2*C_lp*p + k_dist*q;  phidot = p
    % [E20] Effective drag-scale adaptation: c_meas = (-a_y - g)*m/D_model;  D_model = 0.5*rho*v_y^2*A*(CD_body + dCD);  c <- c + 0.2*(clip(c_meas) - c)
    % [E21] MPC prediction model: hdot=v; vdot=-g-q*A*c*(CD_body+dCD)/m; phidot=p; pdot=(q*M_q+0.25*rho*|v|*A*d^2*C_lp*p)/I_xx; delta_s_dot=(delta_cmd-delta_s)/tau;  RK4, dt=0.05, N=20, ZOH
    % [E22] MPC terminal apogee uses 24 midpoint steps with fixed density and the last fin angle held.
    % [E23] MPC cost (sum of squared residuals): J = w_apo(h_apo-h_tgt)^2 + sum_k[w_phi(1-cos(phi-phi_ref)) + w_p p^2 + w_dd(delta_k-delta_k-1)^2];  w_phi = w_p = 0 by default
    % [E24] Constraints by saturation inside the rollout: delta_cmd = s*b with 0 <= b <= dmax;  |delta_k - delta_k-1| <= rate_max*dt
    % [E25] Move blocking: blocks = [1 1 2 4 4 8] steps -> 6 free drag magnitudes b over the 20-step horizon
    % [E26] Levenberg-Marquardt solve: (JJ + lam*diag(JJ)) dz = -Jr;  J by one-sided finite differences (2e-3 rad);  5 trial lam values evaluated together
    % [E27] Gate / straighten logic: MPC runs only if t-t_burnout > t_settle (1 s), v_min < v_y < max_velocity, alt > min_alt, target finite, no fault;  else all fins to 0
    % [E28] Roll-opposing direction s: s = -sign(p) at engagement;  latch: keep it;  track (DEFAULT): flip to -sign(p) when |p| > p_flip and t_dwell has passed;  mpc: solve s = +1 and s = -1, keep the cheaper
    % --- Assumptions ---
    % [A1] Wind is constant, horizontal (x only); no gusts, shear or altitude profile.
    % [A2] Body C_D is a constant (Ascent_CD): no Mach, Reynolds or AoA dependence.
    % [A3] Normal force is linear in AoA (C_Nalpha*AoA), valid for small angles only.
    % [A4] Thrust curve interpolated; propellant burns linearly; mass is constant (m_dry) after burnout.
    % [A5] Launch rail is frictionless; pitch is held at the launch angle on the rail.
    % [A6] Constant air density for ascent, coast, and descent.
    % [A7] Plant integrated with explicit Euler at dt = 1 ms.
    % [A8] Roll is a separate DOF decoupled from pitch, simulated only from burnout; I_xx, k_dist, and initial roll rate are placeholders.
    % [A9] Each fin is modeled by a fixed subsonic lifting-surface slope + Hoerner broadside plateau (tanh curve): no real-time Mach scheduling, local flow angle, or body wake.
    % [A10] All three fins move together to one signed angle, so drag (|delta|) and roll torque (size and sign of delta) cannot be set independently; with 3 fins at 120 deg, zero side force needs equal tangential forces, so drag without roll torque is impossible.
    % [A11] Equal deflection of 3 symmetric fins gives no side force or pitch/yaw moment; CP/CG shift from deployed fins is ignored.
    % [A12] Servo = first-order lag + slew limit + quantisation: no latency, backlash or torque limit; a direction flip means swinging through flat at the slew limit (drag drops while crossing).
    % [A13] Controller sees perfect states (no sensor noise, EKF or latency); 20 Hz sample, zero-order hold between ticks.
    % [A14] MPC internal model is vertical flight + roll only: v = v_y, constant mass, same atmosphere model, zero roll disturbance, one scalar c for drag mismatch.
    % [A15] Apogee predictor holds the last fin angle, constant c, vertical flight only.
    % [A16] Solver is local (warm-started LM, finite-difference Jacobian, <= 8 iterations); 3 failed solves in a row latch a fault.
    % [A17] Gate thresholds (1 s settle, 25 m/s minimum speed, 400 fps max speed, minimum altitude) are design choices / load limits, not derived.
    % [A18] Straighten = command 0 deg; the real fins still need servo time to get there.
    % [A19] In mpc mode ACS_deployment_alt is reused as the minimum altitude (ft); target_apogee is ft AGL.
    % [A20] Fin travel, lag, slew, and resolution are placeholders until the mechanism is measured.
    % [A21] CD_post_ACS is treated as the total C_D at full deployment, so the fins add CD_post_ACS - CD_body.
    % [A22] Fin travel is symmetric about flat (+-dmax) and the fin gives mirror-image forces at -delta (C_N odd, drag even).
    % [A23] Direction choice uses the measured roll rate (perfect measurement) with fixed thresholds p_db0 / p_flip / t_dwell; no estimator.
    % ================================================================================
% Builds the ACS parameter/state struct.  Everything marked PLACEHOLDER must be replaced with real data.
% 3-fin version: all three fins deflect together by the same signed angle delta = s*b.
%   b >= 0 (magnitude) sets the drag;  s = +-1 (direction) sets the sign of the roll torque.
    uc = unit_conversions();

    % ---- controller timing / horizon ------------------------------------------------------
    acs.dt_controller = 0.05;                    % s, MPC sample time (20 Hz)  [E21][A13]
    acs.pred_steps    = 20;                      % prediction steps (1 s)  [E21]
    acs.blocks        = [1 1 2 4 4 8];           % move blocking: 6 free drag moves spread over the N steps  [E25]
    acs.max_iter      = 8;                       % solver iterations per tick  [E26][A16]
    acs.t_settle      = 1;                       % s after burnout before the ACS may act (drag-scale settle)  [E27][A17]
    acs.v_min         = 25;                      % m/s, straighten fins below this vertical speed  [E27][A17]
    acs.min_alt       = 3000 * uc.ft_to_m;       % m AGL, ACS may not act below this altitude  [E27]
    acs.max_velocity  = 350 * uc.ft_to_m;        % m/s (400 fps), ACS may not act above this speed  [E27][A17]
    if isfield(vehicle,'ACS_max_velocity') && isfinite(vehicle.ACS_max_velocity) % for sweeps
        acs.max_velocity = vehicle.ACS_max_velocity;
    end
    if isfield(vehicle,'ACS_deployment_alt') && isfinite(vehicle.ACS_deployment_alt)
        acs.min_alt = vehicle.ACS_deployment_alt * uc.ft_to_m;      % reuse your existing setting (ft)  [E27][A19]
    end

    % ---- movable ACS fin geometry (3x double-wedge diamond) -------------------------------
    acs.c    = 3.65 * uc.in_to_m;                % fin chord length [m] (3.65 in)
    acs.s    = 4.24 * uc.in_to_m;                % exposed fin semi-span [m] (4.24 in)
    acs.t    = 0.50 * uc.in_to_m;                % maximum thickness [m] (0.50 in)
    acs.nfin = 3;                                % number of movable fins, equally spaced, all deflected together  [E14][A10][A11]

    beta      = sqrt(1 - 0.4^2);                 % subsonic coast compressibility factor (M ~ 0.4)
    acs.Sf    = acs.c * acs.s;                   % single-fin planform area [m^2] (0.009984 m^2)  [E17]
    AR_acs    = 2 * acs.s / acs.c;               % mirrored-pair aerodynamic aspect ratio [-] (2.323)
    acs.CNa   = (2 * pi * AR_acs) / (2 + sqrt(4 + (beta * AR_acs)^2));  % subsonic normal-force slope [1/rad] (2.97 rad^-1)  [E15][A9]
    acs.CNmax = 1.11 + 0.018 * AR_acs;           % broadside post-stall plateau [-] (1.15, ref. Sf)  [E15][A9]
    acs.CNmax = 1.28;

    acs.CD_body         = vehicle.Ascent_CD;     % drag coefficient the CONTROLLER believes (truth is vehicle.Ascent_CD)  [A2][A14]
    if isfield(vehicle,'ACS_model_CD'), acs.CD_body = vehicle.ACS_model_CD; end
    acs.dCD_max         = acs.nfin * acs.Sf * acs.CNmax / vehicle.A;     % max incremental fin drag at 90 deg  [E17]
    acs.CD_post_ACS_max = acs.CD_body + acs.dCD_max;                     % max total vehicle C_D at 90 deg  [E17][A21]

    % ---- fin-servo mechanism --------------------------------------------------------------
    acs.dmax     = deg2rad(90);                  % fin travel each side [rad]  [E24][A20][A22]
    % Calibrate incremental drag at full travel when a sweep supplies total CD.
    acs.fin_drag_scale = 1;
    if isfield(vehicle, 'ACS_full_travel_CD')
        cnAtFullTravel = acs.CNmax * tanh(acs.CNa * acs.dmax / acs.CNmax);
        fullTravelDrag = acs.nfin * acs.Sf * cnAtFullTravel * sin(acs.dmax) / vehicle.A;
        acs.dCD_max = vehicle.ACS_full_travel_CD - vehicle.Ascent_CD;
        acs.fin_drag_scale = acs.dCD_max / fullTravelDrag;
        acs.CD_post_ACS_max = acs.CD_body + acs.dCD_max;
    end
    acs.tau      = 0.04;                         % PLACEHOLDER servo+gear first-order lag [s]  [E18][A12][A20]
    acs.rate_max = 5.6;                          % fin slew limit [rad/s]  [E18][A12][A20]
    acs.res      = deg2rad(0.27);                % fin-angle resolution [rad]  [E18][A12][A20]

    % ---- fixed aft tail fins (3x clipped delta, for roll damping) -------------------------
    n_tail   = 3;
    cr_tail  = 13.00 * uc.in_to_m;               % tail root chord [m] (13.00 in)
    ct_tail  = 7.75  * uc.in_to_m;               % tail tip chord [m] (7.75 in)
    s_tail   = 8.00  * uc.in_to_m;               % tail exposed semi-span [m] (8.00 in)
    sweep_LE = deg2rad(33.0);                    % tail leading-edge sweep angle [rad]

    Sf_tail  = 0.5 * (cr_tail + ct_tail) * s_tail;              % 0.05355 m^2 per tail fin
    AR_tail  = 2 * s_tail^2 / Sf_tail;                          % mirrored-pair AR = 1.542
    tan_Lm   = tan(sweep_LE) - (cr_tail - ct_tail) / (2 * s_tail);
    cos_Lm   = 1 / sqrt(1 + tan_Lm^2);
    CNa_tail = (2 * pi * AR_tail) / (2 + sqrt(4 + (beta * AR_tail / cos_Lm)^2));  % 2.16 rad^-1

    % ---- roll -----------------------------------------------------------------------------
    R_body        = vehicle.d / 2;               % airframe outer radius [m]
    y_cp          = 0.45 * acs.s;                % spanwise CP location outboard of root [m] (0.0485 m)
    acs.r_cp      = R_body + y_cp;               % radial arm of fin centre of pressure [m]  [E16]
    r_c           = R_body + acs.s;
    r_t           = R_body + s_tail;
    eta_washout   = max(0, 1 - (r_c / r_t)^2);   % canard-on-tail vortex washout efficiency [-]
    acs.roll_gain = 1.06 * eta_washout;          % sealed-root K_roll (1.06) * canard-on-tail washout  [E16][E19]
    if isfield(vehicle,'ACS_roll_gain'), acs.roll_gain = vehicle.ACS_roll_gain; end   % set from your main script  [E16]

    % Analytical 3-fin strip-theory roll damping (ACS + clipped-delta tail fins)  [E19]
    Clp_acs  = -(acs.nfin / 3) * acs.CNa * acs.c * ((R_body + acs.s)^3 - R_body^3) / (2 * pi * R_body^4);
    Clp_tail = -(n_tail * CNa_tail * s_tail / (24 * pi * R_body^4)) * ...
               (6 * R_body^2 * (cr_tail + ct_tail) + ...
                4 * R_body * s_tail * (cr_tail + 2 * ct_tail) + ...
                s_tail^2 * (cr_tail + 3 * ct_tail));
    acs.Clp  = Clp_acs + Clp_tail;

    if isfield(vehicle,'I_xx')
        acs.Ixx = vehicle.I_xx;
    else
        acs.Ixx = 0.5 * vehicle.m_dry * (vehicle.d/2)^2;     % PLACEHOLDER NEED [E19][A8]
        warning('acs_init:Ixx', 'vehicle.I_xx not set: using placeholder roll inertia %.3f kg m^2', acs.Ixx);
    end
    acs.k_dist = 1e-6;                           % PLACEHOLDER roll disturbance torque per unit q (plant only) [N m/Pa]  [E19][A8]
    acs.p0     = deg2rad(0);                   % PLACEHOLDER roll rate at MECO [rad/s] (your sim has no roll DOF before coast)  [A8]
    acs.phi0   = 0;

    % ---- roll-direction logic ("turn opposite the initial roll") --------------------------
    acs.roll_mode = 'track';                     % 'track' (default) = oppose the initial roll, and if the roll overshoots and reverses, swing the  [E28]
                                                 %    fins through flat to the MIRRORED configuration (same drag, opposite roll torque);
                                                 % 'latch' = oppose the initial roll only, never flip;  'mpc' = pick the cheaper side by MPC cost
    if isfield(vehicle,'ACS_roll_mode'), acs.roll_mode = vehicle.ACS_roll_mode; end  % [E28]
    acs.p_db0     = 6.28;                  % rad/s: if |roll rate| is below this at engagement the direction is s_default  [E28][A23]
    acs.p_flip    = 6.28;                         % rad/s: 'track' mode flips to the mirrored configuration only after the roll  [E28][A23]
                                                 %        has reversed past this rate (smaller = more flips = more drag lost)
    if isfield(vehicle,'ACS_p_flip_dps'), acs.p_flip = deg2rad(vehicle.ACS_p_flip_dps); end   % [E28][A23]
    acs.s_default = +1;                          % direction used if the roll rate is inside the deadband at engagement  [E28]
    acs.t_dwell   = 1;                         % s, minimum time between direction changes ('track' mode)  [E28][A23]

    % ---- MPC cost weights (m / rad/s / rad units) -----------------------------------------
    % apogee error dominates.  The roll-rate penalty (w.p) is OFF: roll torque comes with the drag, and even a
    % modest w.p makes the MPC hold the fins back (apogee misses).  Needed > 0 only for roll_mode = 'mpc'.
    acs.weights = struct('apo',1.0, 'phi',0.0, 'p',0.0, 'dd',3);  % [E23]

    % ---- move-blocking maps ---------------------------------------------------------------
    nb = numel(acs.blocks);  assert(sum(acs.blocks) == acs.pred_steps, 'blocks must sum to N');
    acs.bidx = repelem((1:nb)', acs.blocks(:));  % [E25]
    acs.E    = zeros(acs.pred_steps, nb);
    for i = 1:acs.pred_steps, acs.E(i, acs.bidx(i)) = 1; end
    acs.Bavg = diag(1 ./ acs.blocks(:)) * acs.E';

    % ---- run-time state -------------------------------------------------------------------
    acs.c = 1.0;                                 % online effective-drag scale (adapted from measured accel)  [E20][A14]
    acs.Z = zeros(nb, 1);  acs.have_plan = false;  acs.lam = 0.1;
    acs.d_prev = 0;  acs.d_cmd = 0;  acs.apo_pred = NaN;      % signed fin command [rad]
    acs.s = NaN;  acs.t_s = -inf;  acs.n_flips = 0;           % roll-opposing direction (NaN = not chosen yet)
    acs.phi = acs.phi0;  acs.p = acs.p0;  acs.phi_ref = NaN;
    acs.delta = zeros(acs.nfin,1);  acs.dCD_last = 0;
    acs.active = false;  acs.fault = false;  acs.fails = 0;
    acs.step0 = NaN;  acs.n_ctl = round(acs.dt_controller / 0.001);   % overwritten with the real sim dt by acs_update
    acs.solve_ms = [];
end
