function T = read_drag_csv(file)
% Tolerant reader for the drag table CSV (same layout/units as acs_model.load_drag_table):
% handles LF / CRLF / bare-CR line endings (Excel for Mac), a UTF-8 BOM, blank lines and trailing commas,
% and errors with a clear message if the table is not usable.
    txt = fileread(file);
    txt(txt == 239 | txt == 187 | txt == 191) = [];                  % drop UTF-8 BOM bytes
    txt = strrep(txt, [char(13) char(10)], char(10));
    txt = strrep(txt, char(13), char(10));
    lines = strsplit(txt, char(10));
    lines = lines(~cellfun(@(s) isempty(strtrim(s)), lines));
    if numel(lines) < 3, error('read_drag_csv:format', '%s: need a velocity row and >= 2 angle rows', file); end

    rows = cell(numel(lines), 1);
    for i = 1:numel(lines)
        parts = strtrim(strsplit(lines{i}, ','));
        while numel(parts) > 1 && isempty(parts{end}), parts(end) = []; end   % trailing commas
        rows{i} = str2double(parts);                                           % blank corner cell -> NaN
    end
    vel = rows{1}(2:end);
    n = numel(vel);
    ang = zeros(1, numel(rows) - 1);  cd = zeros(numel(rows) - 1, n);
    for i = 2:numel(rows)
        r = rows{i};
        if numel(r) ~= n + 1, error('read_drag_csv:format', '%s: line %d has %d values, expected %d', file, i, numel(r), n + 1); end
        ang(i - 1) = r(1);  cd(i - 1, :) = r(2:end);
    end
    if any(~isfinite(vel)) || any(~isfinite(ang)) || any(~isfinite(cd(:))) || any(cd(:) <= 0)
        error('read_drag_csv:values', '%s: non-numeric or non-positive entries found', file);
    end
    if ang(1) ~= 0 || any(diff(ang) <= 0) || any(diff(vel) <= 0)
        error('read_drag_csv:axes', '%s: angles must start at 0 and both axes must strictly increase', file);
    end
    T = struct('ang', ang * pi / 180, 'vel', vel, 'cd', cd);
    fprintf('drag table: %d angles x %d speeds from %s\n', numel(ang), n, file);
end
