function single_step_ref(sim_dir, out_file, t, h, v, p, delta_s, c, h_tgt, table_csv)
% One acs_mpc_step call on a fresh state, written as "name value" lines (same names as single_step.c).
    addpath(sim_dir);
    warning('off', 'Octave:nearly-singular-matrix');  warning('off', 'Octave:singular-matrix');
    warning('off', 'MATLAB:nearlySingularMatrix');    warning('off', 'MATLAB:singularMatrix');
    P = acs_mpc_step('defaults');
    if nargin >= 10 && ~isempty(table_csv)
        P.lut = read_drag_csv(table_csv);
    else
        P.lut = acs_model.placeholder_drag_table(P);
    end
    if nargin >= 9 && ~isnan(h_tgt), P.h_tgt = h_tgt; end
    meas = struct('t', t, 'h', h, 'v', v, 'p', p, 'delta_s', delta_s, 'c', c);
    [d, apo, ~, info] = acs_mpc_step(meas, [], P);
    fid = fopen(out_file, 'w');
    fprintf(fid, 'd_cmd %.17g\napo_pred %.17g\nout_ok %d\nout_fault %d\n', d, apo, info.ok, info.fault);
    fprintf(fid, 'mode %s\ninfo_ok %d\ncost %.17g\niters %d\n', info.mode, info.ok, info.cost, info.iters);
    fprintf(fid, 'apo_stowed %.17g\napo_full %.17g\ns %.17g\n', info.apo_stowed, info.apo_full, info.s);
    for k = 1:6, fprintf(fid, 'z%d %.17g\n', k, info.z(k)); end
    fprintf(fid, 'lambda %.17g\nfails %d\ninfo_fault %d\n', info.lambda, info.fails, info.fault);
    fclose(fid);
end