function gen_reference(sim_dir, out_dir, table_csv)
% GEN_REFERENCE  Run the MATLAB/Octave reference (acs_mpc_step + +acs_model in sim_dir) over a set of
% closed-loop scenarios and log every tick with acs_mpc_step's own CSV logger.
%   gen_reference('<root>/sim', '<root>/build/validation', '<root>/sim/CD_velo_chart.csv')   % 3rd arg '' = placeholder table
% Writes  ref.csv        (one row per tick, acs_mpc_step log format; inputs at 17 digits)
%         alt_table.csv  (velocity-dependent drag table used by the "alt_*" cases; load_drag_table layout)
    addpath(sim_dir);
    % LM solve is legitimately near-singular when slew-limited blocks have zero Jacobian columns
    warning('off', 'Octave:nearly-singular-matrix');  warning('off', 'Octave:singular-matrix');
    warning('off', 'MATLAB:nearlySingularMatrix');    warning('off', 'MATLAB:singularMatrix');
    if ~exist(out_dir, 'dir'), mkdir(out_dir); end
    csv = fullfile(out_dir, 'ref.csv');
    if exist(csv, 'file'), delete(csv); end

    P = acs_mpc_step('defaults');
    P_ph = P;
    if nargin >= 3 && ~isempty(table_csv)
        P_ph.lut = read_drag_csv(table_csv);              % same table the C code compiles in
    else
        P_ph.lut = acs_model.placeholder_drag_table(P);
    end
    alt  = alt_table();
    P_alt = P;  P_alt.lut = alt;
    write_alt_csv(alt, fullfile(out_dir, 'alt_table.csv'));

    none = @(k, m) m;
    spin = @(t) 12 * (t < 2) - 12 * (t >= 2);          % roll rate flips sign at 2 s
    nan_h = @(k, m) setfield_if(m, any(k == [10, 30, 31, 32]), 'h', NaN);   % 1 isolated + 3 in a row -> fault
    c_zero = @(k, m) setfield_if(m, k == 5, 'c', 0);

    %        name              params  h0    v0   ds0  c     p(t)           mods
    cases = { ...
      'unreachable',       P_ph,  1100, 140, 0.0, 1.00, @(t) 0.5,      none; ...
      'mid',               P_ph,  1000,  95, 0.0, 1.00, @(t) 0.5,      none; ...
      'mid_c090',          P_ph,  1000,  95, 0.0, 0.90, @(t) 0.5,      none; ...
      'mid_c115',          P_ph,  1000,  95, 0.0, 1.15, @(t) 0.5,      none; ...
      'lowenergy_skip',    P_ph,  1100,  45, 0.0, 1.00, @(t) 0.5,      none; ...
      'start_fin_open',    P_ph,  1050, 120, 0.5, 1.00, @(t) 0.5,      none; ...
      'spin_flip',         P_ph,  1050, 110, 0.0, 1.00, spin,          none; ...
      'bad_inputs_fault',  P_ph,  1050, 120, 0.0, 1.00, @(t) 0.5,      nan_h; ...
      'bad_c_recovers',    P_ph,  1050, 120, 0.0, 1.00, @(t) 0.5,      c_zero; ...
      'alt_unreachable',   P_alt, 1100, 140, 0.0, 1.00, @(t) 0.5,      none; ...
      'alt_mid',           P_alt, 1000,  95, 0.0, 1.00, @(t) 0.5,      none; ...
      'alt_spin_flip',     P_alt, 1050, 110, 0.0, 1.05, spin,          none; ...
      'alt_lowenergy',     P_alt, 1100,  50, 0.0, 1.00, @(t) 0.5,      none};

    for i = 1:size(cases, 1)
        run_case(cases{i, :}, csv, cases{i, 1});
    end
    fprintf('reference written: %s\n', csv);
end

function run_case(name, P, h, v, ds, c, p_fun, mods, csv, ~)
    state = [];
    for k = 0:399
        t = k * P.dt;
        meas = struct('t', t, 'h', h, 'v', v, 'p', p_fun(t), 'delta_s', ds, 'c', c, 'case_id', name);
        meas = mods(k, meas);
        [d, ~, state, ~] = acs_mpc_step(meas, state, P, csv);
        % plant: first-order fin lag + the same drag physics
        ds = ds + (d - ds) * (1 - exp(-P.dt / P.tau));
        rho = acs_model.air_density(h, P);
        cd  = acs_model.drag_coefficient(ds, v, P.lut);
        v = v + (-P.g - 0.5 * rho * v^2 * P.A * c * cd / P.m) * P.dt;
        h = h + v * P.dt;
        if v < 8, break; end
    end
end

function m = setfield_if(m, cond, name, val)
    if cond, m.(name) = val; end
end

function T = alt_table()
% Irregular spacing, velocity dependent: exercises the bilinear lookup far harder than the placeholder.
    ang_deg = [0 7 15 30 45 60 90];
    vel     = [0 25 60 100 160 220];
    cd = zeros(numel(ang_deg), numel(vel));
    for i = 1:numel(ang_deg)
        for j = 1:numel(vel)
            cd(i, j) = 0.39 + 0.0003 * vel(j) + (1 - exp(-ang_deg(i) / 20)) * (0.55 + 0.004 * vel(j));
        end
    end
    T = struct('ang', ang_deg * pi / 180, 'vel', vel, 'cd', cd);
end

function write_alt_csv(T, file)
    fid = fopen(file, 'w');
    fprintf(fid, ',');
    fprintf(fid, '%.17g,', T.vel(1:end-1));  fprintf(fid, '%.17g\n', T.vel(end));
    for i = 1:numel(T.ang)
        fprintf(fid, '%.17g,', T.ang(i) * 180 / pi);
        fprintf(fid, '%.17g,', T.cd(i, 1:end-1));  fprintf(fid, '%.17g\n', T.cd(i, end));
    end
    fclose(fid);
end