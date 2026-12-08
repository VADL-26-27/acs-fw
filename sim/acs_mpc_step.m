function [d_cmd, apo_pred, state, info] = acs_mpc_step(meas, state, P, csv_file)
% ACS_MPC_STEP  One 20 Hz tick of the ACS MPC, as a single callable function.
%
%   [d_cmd, apo_pred, state, info] = acs_mpc_step(meas, state, P, csv_file)
%   [P0, state0]                    = acs_mpc_step('defaults')      % default parameters and a fresh state
%
%   Extracted from the sims team (acs_update.m MPC branch + acs_mpc_step.m + acs_fin_aero.m) and
%   brought in line with "ACS Flight Software: Math & Logic Specification for C Implementation":
%     * MPC model is vertical motion + fin lag only. Roll states are removed (their cost weights were 0,
%       so the plan is unchanged). Roll rate p is used only to pick the fin direction s [E28].
%     * Total-vehicle drag coefficient comes from a lookup table C_D(|delta|, v) (bilinear, clamped).
%       It REPLACES the body C_D; nothing is added to it. This replaces acs_fin_aero.m.
%     * Optional actuation check: skip the MPC (fins stowed) when the stowed apogee is already at or
%       below target + h_band, with hysteresis.
%   The caller owns the gate (spec Section 5): call this only on ticks where the gate is open.
%   When the gate closes for a normal reason, pass state = [] next time (clears plan, d_prev, s).
%
% INPUTS (SI units, radians)
%   meas      struct, this tick's measurements
%     .t        [s]      monotonic time
%     .h        [m]      altitude above the pad (AGL)
%     .v        [m/s]    vertical velocity, + up
%     .p        [rad/s]  roll rate about the long axis (fin direction only)
%     .delta_s  [rad]    current signed fin angle = mean of the 3 encoder angles
%     .c        [-]      drag scale from the estimator [E20], > 0
%     .case_id  (optional, char) label copied to the CSV row
%   state     struct returned by the previous call, or [] for a fresh start
%   P         parameter struct, or [] for defaults (see default_params below)
%   csv_file  (optional, char) if non-empty, one row is appended per call (header written if new)
%
% OUTPUTS
%   d_cmd     [rad]  signed fin command for all three fins this tick, always |d_cmd| <= P.dmax
%   apo_pred  [m]    predicted apogee AGL of the chosen plan (stowed apogee when skipped, NaN on failure)
%   state     struct to pass into the next call
%   info      struct with diagnostics:
%     .mode        'mpc' | 'mpc_unreachable' | 'skip_stowed' | 'bad_input' | 'solve_fail' | 'fault'
%     .ok          true if this tick produced a valid new command
%     .cost        final cost J = r'r (NaN if MPC not run)
%     .iters       Levenberg-Marquardt iterations used
%     .apo_stowed  apogee predicted with fins held at 0
%     .apo_full    apogee predicted with fins held at dmax
%     .s           fin direction (+1/-1)
%     .z           6x1 solved block magnitudes [rad] (NaN if MPC not run)
%     .lambda      LM damping saved for next tick
%     .fails       consecutive failed ticks
%     .fault       latched fault flag (3 consecutive failures)
%
% Equation tags [E#]/[A#] match acs_init.m and the spec. Math: spec Sections 6 and 7.

    % ---------------------------------------------------------------- defaults / bookkeeping
    if ischar(meas) && strcmp(meas, 'defaults')
        d_cmd = default_params();  apo_pred = init_state();  state = [];  info = [];
        return
    end
    if nargin < 2 || isempty(state), state = init_state(); end
    if nargin < 3 || isempty(P),     P = default_params(); end
    if nargin < 4, csv_file = ''; end
    if ~isfield(meas, 'case_id'), meas.case_id = ''; end

    state.tick = state.tick + 1;
    apo_pred = NaN;
    info = struct('mode', '', 'ok', false, 'cost', NaN, 'iters', 0, 'apo_stowed', NaN, ...
                  'apo_full', NaN, 's', state.s, 'z', NaN(P.nb, 1), 'lambda', state.lam, ...
                  'fails', state.fails, 'fault', state.fault);

    % ---------------------------------------------------------------- 0a. latched fault [A16]
    % MPC stays off for the rest of the flight. The actuator layer freezes the fins (spec Section 9);
    % here we just repeat the last command so nothing new is commanded.
    if state.fault
        d_cmd = state.d_prev;  info.mode = 'fault';
        [state, info] = finish(state, info);
        write_row(csv_file, meas, state, info, d_cmd, apo_pred);
        return
    end

    % ---------------------------------------------------------------- 0b. input validity
    x_in = [meas.t, meas.h, meas.v, meas.p, meas.delta_s, meas.c];
    if any(~isfinite(x_in)) || meas.c <= 0
        state = count_failure(state, P);
        d_cmd = state.d_prev;  info.mode = 'bad_input';
        [state, info] = finish(state, info);
        write_row(csv_file, meas, state, info, d_cmd, apo_pred);
        return
    end

    % ---------------------------------------------------------------- 1. fin direction s [E28][A23]
    if isnan(state.s)
        if abs(meas.p) > P.p_db0, state.s = -sign(meas.p); else, state.s = P.s_default; end
        state.t_s = meas.t;
    elseif P.track && abs(meas.p) > P.p_flip && -sign(meas.p) ~= state.s && (meas.t - state.t_s) > P.t_dwell
        state.s = -sign(meas.p);  state.t_s = meas.t;  state.n_flips = state.n_flips + 1;
    end
    s = state.s;

    % ---------------------------------------------------------------- actuation check (spec Section 5)
    info.apo_stowed = apogee_hold(meas.h, meas.v, 0,      meas.c, P);
    info.apo_full   = apogee_hold(meas.h, meas.v, P.dmax, meas.c, P);
    if P.skip_if_not_needed && isfinite(info.apo_stowed)
        if state.skip_latched, thr = P.h_tgt + 2*P.h_band; else, thr = P.h_tgt + P.h_band; end
        if info.apo_stowed <= thr
            state.skip_latched = true;
            state.have_plan = false;  state.d_prev = 0;  state.fails = 0;
            d_cmd = 0;  apo_pred = info.apo_stowed;
            info.mode = 'skip_stowed';  info.ok = true;
            [state, info] = finish(state, info);
            write_row(csv_file, meas, state, info, d_cmd, apo_pred);
            return
        end
        state.skip_latched = false;
    end
    if info.apo_full > P.h_tgt, info.mode = 'mpc_unreachable'; else, info.mode = 'mpc'; end

    % ---------------------------------------------------------------- 2-3. move blocking + warm start [E25][A16]
    lb = zeros(P.nb, 1);  ub = P.dmax * ones(P.nb, 1);
    if state.have_plan
        zs = state.Z(P.bidx);                         % expand block values (6) to per-step values (20) using P.bidx
        zs = [zs(2:end); zs(end)];                    % shift block plan forward in time: discard oldest value, repeat last value, to provide a warm start for the optimizer
        z  = accumarray(P.bidx(:), zs(:)) ./ P.blocks(:);   % average back into blocks
    else
        z = 0.25 * P.dmax * ones(P.nb, 1);
    end
    z = min(max(z, lb), ub);
    z = max(z, 0.03 * P.dmax);                        % keep off the flat drag curve at 0

    x0 = [meas.h; meas.v; meas.delta_s];
    ctx = struct('x0', x0, 'd_prev', state.d_prev, 's', s, 'c', meas.c);

    % ---------------------------------------------------------------- 6. Levenberg-Marquardt [E23][E26]
    r = rollout(z, ctx, P);  cost = r' * r;  lam = state.lam;  h_fd = 2e-3;  iters = 0;
    for it = 1:P.max_iter
        iters = it;
        stp = h_fd * ones(P.nb, 1);  stp(z + stp > ub) = -h_fd;            % one-sided FD, away from ub
        Rp  = rollout(z * ones(1, P.nb) + diag(stp), ctx, P);
        J   = (Rp - r * ones(1, P.nb)) ./ (ones(numel(r), 1) * stp');
        g   = J' * r;  H = J' * J;  dH = diag(H) + 1e-9;
        lams = lam * [0.1 1 10 100 1000];
        Zt = zeros(P.nb, numel(lams));
        for i = 1:numel(lams)
            Zt(:, i) = min(max(z - (H + lams(i) * diag(dH)) \ g, lb), ub);
        end
        Rt = rollout(Zt, ctx, P);  Jt = sum(Rt.^2, 1);
        [Jb, ib] = min(Jt);
        if Jb < cost
            dzn = norm(Zt(:, ib) - z, inf);  gain = cost - Jb;
            z = Zt(:, ib);  r = Rt(:, ib);  cost = Jb;  lam = max(0.3 * lams(ib), 1e-6);
            if dzn < 1e-4 || gain < 1e-5 * (1 + cost), break; end
        else
            lam = min(lam * 1e3, 1e8);  break;
        end
    end

    % ---------------------------------------------------------------- 7. output and failure handling [A16]
    [~, U, h_apo] = rollout(z, ctx, P);
    d_new = U(1);
    info.cost = cost;  info.iters = iters;  info.z = z;
    if all(isfinite([d_new, h_apo, cost]))
        d_cmd = min(max(d_new, -P.dmax), P.dmax);     % output guard, clips the command to the physical limit
        apo_pred = h_apo;
        state.Z = z;  state.have_plan = true;  state.lam = lam;  state.d_prev = d_cmd;  state.fails = 0;
        info.ok = true;
    else
        state = count_failure(state, P);
        d_cmd = state.d_prev;                         % keep last tick's command
        info.mode = 'solve_fail';
    end
    [state, info] = finish(state, info);
    write_row(csv_file, meas, state, info, d_cmd, apo_pred);
end

% =================================================================================================
function [R, U, h_apo] = rollout(Z, ctx, P)
% Predict the next N steps for K candidate plans (columns of Z) [E21][E24].
% Returns residuals R ((N+1) x K, cost = sum(R.^2)), commands U (N x K) and predicted apogee (1 x K).
    K = size(Z, 2);  N = P.N;  dt = P.dt;  rdt = P.rate_max * dt;
    o = ones(1, K);
    X = ctx.x0 * o;                                   % rows: h, v, delta_s
    d_prev = ctx.d_prev * o;
    R = zeros(N + 1, K);  U = zeros(N, K);
    for k = 1:N
        d = min(max(ctx.s * Z(P.bidx(k), :), d_prev - rdt), d_prev + rdt);   % signed target, slew limit
        U(k, :) = d;
        R(k, :) = sqrt(P.w_dd) * (d - d_prev);                               % smooth fin motion [E23]
        k1 = fmodel(X,               d, ctx.c, P);                           % RK4, ZOH on d [E21]
        k2 = fmodel(X + 0.5*dt*k1,   d, ctx.c, P);
        k3 = fmodel(X + 0.5*dt*k2,   d, ctx.c, P);
        k4 = fmodel(X + dt*k3,       d, ctx.c, P);
        X  = X + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
        d_prev = d;
    end
    h_apo = apogee_hold(X(1, :), X(2, :), d_prev, ctx.c, P);                 % hold last angle [E22][A15]
    R(N + 1, :) = sqrt(P.w_apo) * (h_apo - P.h_tgt);                         % apogee error [E23]
end

function Xd = fmodel(X, d_cmd, c, P)
% Vertical flight + fin lag [E21][A14]. X = [h; v; delta_s], one column per candidate.
    h = X(1, :);  v = X(2, :);  ds = X(3, :);
    q  = 0.5 * rho(h, P) .* v.^2;
    vd = -P.g - q .* P.A .* c .* cd_lut(ds, v, P.lut) / P.m;
    Xd = [v; vd; (d_cmd - ds) / P.tau];
end

function hh = apogee_hold(h, v, d, c, P)
% Apogee holding fin angle d: h + integral_0^v w/(g + k(h,w) w^2) dw, 24 midpoint steps [E22].
% k uses the table at each integration velocity w.
    n = 24;
    v0 = max(v, 1);  dw = v0 / n;  hh = h;
    for j = 1:n
        w  = v0 - (j - 1) * dw;
        k1 = rho(hh, P) .* c .* cd_lut(d, w, P.lut) * P.A / (2 * P.m);
        f1 = w ./ (P.g + k1 .* w.^2);
        hm = hh + 0.5 * dw .* f1;  wm = w - 0.5 * dw;
        k2 = rho(hm, P) .* c .* cd_lut(d, wm, P.lut) * P.A / (2 * P.m);
        hh = hh + dw .* wm ./ (P.g + k2 .* wm.^2);
    end
end

function r = rho(h, P)
% Air density [E1], identical to rho_h in simulate_ascent.m. h in m AGL.
    pr = 101325 * (1 - 0.0065 * (h + P.h_launch) / P.T0).^5.255;
    r  = pr ./ (287.058 * (P.T0 - 0.0065 * h));
end

function cd = cd_lut(delta, v, L)
% Total-vehicle C_D from the table, bilinear on a uniform grid, inputs clamped (spec Section 6).
% L.cd is n_ang x n_vel: row j = angle L.ang0 + (j-1)*L.dang [rad], column i = velocity L.vel0 + (i-1)*L.dvel [m/s].
    a = abs(delta);
    a = min(max(a, L.ang0), L.ang0 + (L.n_ang - 1) * L.dang);
    v = min(max(v, L.vel0), L.vel0 + (L.n_vel - 1) * L.dvel);
    j = min(floor((a - L.ang0) / L.dang), L.n_ang - 2);       % 0-based row below
    i = min(floor((v - L.vel0) / L.dvel), L.n_vel - 2);       % 0-based column below
    ta = (a - (L.ang0 + j * L.dang)) / L.dang;
    tv = (v - (L.vel0 + i * L.dvel)) / L.dvel;
    T  = L.cd;  sz = size(T);
    c00 = T(sub2ind(sz, j + 1, i + 1));  c01 = T(sub2ind(sz, j + 1, i + 2));
    c10 = T(sub2ind(sz, j + 2, i + 1));  c11 = T(sub2ind(sz, j + 2, i + 2));
    c_lo = (1 - tv) .* c00 + tv .* c01;
    c_hi = (1 - tv) .* c10 + tv .* c11;
    cd = (1 - ta) .* c_lo + ta .* c_hi;
end

% =================================================================================================
function state = count_failure(state, P)
    state.fails = state.fails + 1;
    if state.fails >= P.max_fails, state.fault = true; end
end

function [state, info] = finish(state, info)
    info.s = state.s;  info.lambda = state.lam;  info.fails = state.fails;  info.fault = state.fault;
end

function state = init_state()
    state = struct('tick', 0, 'Z', zeros(6, 1), 'have_plan', false, 'lam', 0.1, 'd_prev', 0, ...
                   's', NaN, 't_s', -inf, 'n_flips', 0, 'fails', 0, 'fault', false, 'skip_latched', false);
end

function P = default_params()
% Values from the spec's constants table (Section 10). Placeholders are marked.
    ft = 0.3048;  in = 1 / 39.3701;     % unit factors as in unit_conversions.m
    P.g        = 9.80665;
    P.h_tgt    = 4250 * ft;            % [m AGL] target apogee
    P.h_launch = 650 * ft;             % [m MSL] pad elevation (set per site)
    P.T0       = 24 + 273.15;          % [K] pad temperature (set on pad)
    P.m        = 37.48 * 0.453592;       % [kg] dry mass (verify by weighing)
    P.d        = 6.158 * in;           % [m] body diameter
    P.A        = pi / 4 * P.d^2;       % [m^2] C_D reference area (must match CFD)
    P.dmax     = 90 * (pi / 180);               % [rad] fin travel each side (placeholder [A20])
    P.tau      = 0.04;                 % [s] fin lag (placeholder [A20])
    P.rate_max = 5.6;                  % [rad/s] slew limit [A20]
    P.dt       = 0.05;                 % [s] MPC step = control period
    P.N        = 20;                   % horizon steps at 20Hz (1 s)
    P.blocks   = [1 1 2 4 4 8];        % move blocking [E25]
    P.nb       = numel(P.blocks);
    P.bidx     = repelem((1:P.nb)', P.blocks(:));   % step -> block (1-based)
    P.max_iter = 8;                    % LM iterations per tick [E26]
    P.w_apo    = 1.0;                  % cost weights [E23]
    P.w_dd     = 3.0;
    P.p_db0    = 2 * pi;               % [rad/s] direction deadband at engagement [E28]
    P.p_flip   = 2 * pi;               % [rad/s] flip threshold, track mode
    P.t_dwell  = 1.0;                  % [s] min time between flips
    P.s_default = +1;                  % default direction
    P.track    = true;                 % false = latch mode (never flip)
    P.skip_if_not_needed = true;       % actuation check (spec Section 5)
    P.h_band   = 5;                    % [m] accepted overshoot (placeholder)
    P.max_fails = 3;                   % consecutive failures that latch the fault
    P.lut      = default_lut(P);
end

function L = default_lut(P)
% PLACEHOLDER table until CFD is loaded: the simulation's model, velocity independent:
%   C_D = 0.391 + 3*S_f*C_Nf(delta)*sin(delta)/A,  C_Nf = C_Nmax*tanh(C_Na*delta/C_Nmax)
    in = 1 / 39.3701;
    Sf = (3.65 * in) * (4.24 * in);    % fin planform area [m^2]
    AR = 2 * (4.24 * in) / (3.65 * in);
    beta = sqrt(1 - 0.4^2);
    CNa = 2 * pi * AR / (2 + sqrt(4 + (beta * AR)^2));
    CNmax = 1.28;
    L.ang0 = 0;  L.dang = 5 * pi / 180;  L.n_ang = 19;     % 0..90 deg
    L.vel0 = 0;  L.dvel = 10;            L.n_vel = 17;     % 0..160 m/s (covers 500 ft/s)
    ang = L.ang0 + (0:L.n_ang - 1)' * L.dang;
    cd_ang = 0.391 + 3 * Sf * CNmax * tanh(CNa * ang / CNmax) .* sin(ang) / P.A;
    L.cd = cd_ang * ones(1, L.n_vel);
end

% =================================================================================================
function write_row(csv_file, meas, state, info, d_cmd, apo_pred)
    % inputs are written with 17 significant digits so a replay reproduces them exactly
    if isempty(csv_file), return; end
    is_new = ~exist(csv_file, 'file');
    fid = fopen(csv_file, 'a');
    if fid < 0, error('acs_mpc_step:csv', 'Cannot open %s', csv_file); end
    if is_new
        fprintf(fid, ['case_id,tick,t,h,v,p,delta_s,c,mode,ok,d_cmd,apo_pred,apo_stowed,apo_full,' ...
                      's,n_flips,skip_latched,fails,fault,cost,iters,lambda,z1,z2,z3,z4,z5,z6\n']);
    end
    z = info.z;
    fprintf(fid, '%s,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%s,%d,%.12g,%.12g,%.12g,%.12g,%g,%d,%d,%d,%d,%.12g,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n', ...
        meas.case_id, state.tick, meas.t, meas.h, meas.v, meas.p, meas.delta_s, meas.c, info.mode, info.ok, ...
        d_cmd, apo_pred, info.apo_stowed, info.apo_full, info.s, state.n_flips, state.skip_latched, ...
        info.fails, info.fault, info.cost, info.iters, info.lambda, z(1), z(2), z(3), z(4), z(5), z(6));
    fclose(fid);
end
