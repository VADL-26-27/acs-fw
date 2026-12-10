function params = single_parameters(params)
%SINGLE_PARAMETERS Convert floating-point configuration fields to single.
    names = fieldnames(params);
    for index = 1:numel(names)
        name = names{index};
        value = params.(name);
        if isa(value, 'double')
            params.(name) = single(value);
        elseif isstruct(value)
            params.(name) = single_parameters(value);
        end
    end
end
