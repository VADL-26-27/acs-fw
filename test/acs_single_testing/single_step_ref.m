function single_step_ref(out_file)
% Expected outputs for the inert stub smoke test, not a flight model.
    fid = fopen(out_file, 'w');
    if fid < 0, error('Cannot open output file'); end
    cleanup = onCleanup(@() fclose(fid));
    fprintf(fid, 'd_cmd 0\napo_pred NaN\nout_ok 1\nout_fault 0\nmode 3\ninfo_ok 1\ninfo_fault 0\n');
end
