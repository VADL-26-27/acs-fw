function M = readmatrix(filename, varargin)
    % Octave fallback for CSV numeric matrices with optional blank header cells.
    raw = strtrim(fileread(filename));
    lines = regexp(raw, '\r?\n', 'split');
    n_rows = numel(lines);
    cells = cell(n_rows, 1);
    max_cols = 0;

    for r = 1:n_rows
        parts = strsplit(lines{r}, ',', 'CollapseDelimiters', false);
        cells{r} = parts;
        if numel(parts) > max_cols
            max_cols = numel(parts);
        end
    end

    M = nan(n_rows, max_cols);
    for r = 1:n_rows
        parts = cells{r};
        for c = 1:numel(parts)
            token = strtrim(parts{c});
            if ~isempty(token)
                val = str2double(token);
                if ~isnan(val)
                    M(r, c) = val;
                end
            end
        end
    end
end