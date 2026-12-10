function sim_parity_ref(out_file)
    repo_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    sim_dir = fullfile(repo_root, 'sim', 'matlab_single_angle_sim');
    addpath(sim_dir);

    if exist('readmatrix', 'builtin') == 0 && exist('readmatrix', 'file') == 0
        this_dir = fileparts(mfilename('fullpath'));
        addpath(fullfile(this_dir, 'compat'));
    end

    ft = 0.3048;
    drag_table = acs_model.load_drag_table(fullfile(sim_dir, 'CD_velo_chart.csv'));
    [params, state] = acs_controller('defaults', drag_table);

    inputs = struct( ...
        'target_apogee', single(2000 * ft), ...
        'fin_angle', single(0), ...
        'altitude', single(300), ...
        'vertical_vel', single(95), ...
        'accel', single(-12), ...
        'roll_rate', single(0), ...
        'fault', false, ...
        'time', single(2.5), ...
        'motor_cutoff', false);

    % 1. Coast before motor cutoff -> no selection yet
    [~, state, ~] = acs_controller(inputs, state, params);

    % 2. Coast with motor_cutoff = true inside 300..330 ft/s -> one-shot selection
    inputs.motor_cutoff = true;
    inputs.time = single(2.55);
    [fin_cmd, state, status] = acs_controller(inputs, state, params);

    % 3. Next tick -> hold selected angle
    inputs.time = single(2.60);
    inputs.vertical_vel = single(93.8);
    [fin_cmd, ~, status] = acs_controller(inputs, state, params);

    fid = fopen(out_file, 'w');
    if fid < 0
        error('Cannot open output file: %s', out_file);
    end
    cleanup = onCleanup(@() fclose(fid));

    fprintf(fid, 'd_cmd %.9g\n', double(fin_cmd));
    fprintf(fid, 'apo_pred %.9g\n', double(status.apogee_pred));
    fprintf(fid, 'out_ok %d\n', double(~status.fault));
    fprintf(fid, 'out_fault %d\n', double(status.fault));
    fprintf(fid, 'mode %d\n', double(3));
    fprintf(fid, 'info_ok %d\n', double(~status.fault));
    fprintf(fid, 'info_fault %d\n', double(status.fault));
end