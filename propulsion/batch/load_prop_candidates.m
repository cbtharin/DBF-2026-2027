function props = load_prop_candidates(apc_folder, D_min_in, D_max_in, electric_only, only_these)
% Finds APC PER3 files, filters them, and parses each one with the
% existing extract_dimensions and extract_rpm_performance functions.

files = dir(fullfile(apc_folder, "PER3_*.dat"));
if isempty(files)
    error("No PER3_*.dat files found in %s", apc_folder);
end

props = struct([]);

for k = 1:numel(files)
    fname = string(files(k).name);
    label = erase(erase(fname, "PER3_"), ".dat");   % e.g. "17x10E"

    use_list = ~isempty(only_these);
    if use_list
        if ~any(strcmpi(label, only_these)), continue; end
    elseif electric_only && isempty(regexp(fname, '^PER3_[\d.]+x[\d.]+W?E', 'once'))
        continue;   % keeps E, WE, EPN, E-3, etc.
    end

    try
        [D_in, pitch_in] = extract_dimensions(fname);
    catch
        continue;
    end
    if ~use_list && (D_in < D_min_in || D_in > D_max_in)
        continue;
    end

    [rpm_list, perf] = extract_rpm_performance(fullfile(files(k).folder, fname));

    p.name = label;
    p.file = fname;
    p.D_in = D_in;
    p.pitch_in = pitch_in;
    p.D_m = D_in * 0.0254;
    p.rpm_list = rpm_list;
    p.perf = perf;

    if isempty(props), props = p; else, props(end+1) = p; end %#ok<AGROW>
end
end