function sim_parity_sweep_ref(out_file)
    repo_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    sim_dir = fullfile(repo_root, 'sim', 'matlab_single_angle_sim');
    this_dir = fileparts(mfilename('fullpath'));
    addpath(sim_dir);

    if exist('readmatrix', 'builtin') == 0 && exist('readmatrix', 'file') == 0
        addpath(fullfile(this_dir, 'compat'));
    end

    ft = 0.3048;
    drag_table = acs_model.load_drag_table(fullfile(sim_dir, 'CD_velo_chart.csv'));
    [params, state0] = acs_controller('defaults', drag_table);

    fid = fopen(out_file, 'w');
    if fid < 0
        error('Cannot open output file: %s', out_file);
    end
    cleanup = onCleanup(@() fclose(fid));

    cases = {
        'low_speed_out',      single(250), single(80),   single(0), single(1.0), false, single(1.00);
        'in_window_pos_roll', single(300), single(95),   single(8), single(1.05), true,  single(1.05);
        'hold_after_select',  single(304), single(92),   single(0), single(1.10), true,  single(1.10)
    };

    state = state0;
    for k = 1:size(cases, 1)
        row = cases(k, :);
        inputs = struct( ...
            'target_apogee', single(2000 * ft), ...
            'fin_angle', single(0), ...
            'altitude', row{2}, ...
            'vertical_vel', row{3}, ...
            'accel', single(-12), ...
            'roll_rate', row{4}, ...
            'fault', false, ...
            'time', row{7}, ...
            'motor_cutoff', row{6});
        [fin_cmd, state, status] = acs_controller(inputs, state, params);
        fprintf(fid, '%s d_cmd %.9g apo_pred %.9g fault %d\n', ...
            row{1}, double(fin_cmd), double(status.apogee_pred), double(status.fault));
    end
end