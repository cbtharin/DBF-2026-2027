function [motors, skipped] = load_motor_candidates(xlsx_path, current_derate)
% Reads the motor spec tracker into motor structs with the same fields
% calculate_motor_performance expects (Kv, Rm, I0, Imax, Pmax, mass in kg).

if nargin < 2
    current_derate = 1.0;
end
if ~isfile(xlsx_path)
    error("Motor spreadsheet not found: %s", xlsx_path);
end

T = readtable(xlsx_path, "Sheet", "Motor Candidates", ...
    "VariableNamingRule", "preserve");
headers = string(T.Properties.VariableNames);

name  = text_col(T, headers, "Motor candidate");
Kv    = num_col(T, headers, "Kv");
Rm    = num_col(T, headers, "Resistance");
I0    = num_col(T, headers, "No-load I");
Imax  = num_col(T, headers, "Current limit");
Pcont = num_col(T, headers, "Continuous power");
mass  = num_col(T, headers, "Mass");
price = num_col(T, headers, "Est. price");

motors = struct([]);
skipped = strings(0, 1);

for i = 1:height(T)
    if ismissing(name(i)) || strlength(name(i)) == 0
        continue;
    end
    if any(isnan([Kv(i), Rm(i), I0(i), Imax(i)]))
        skipped(end+1, 1) = name(i) + " (missing Kv, Rm, I0, or current limit)"; %#ok<AGROW>
        continue;
    end

    m.name = name(i);
    m.Kv = Kv(i);
    m.Rm = Rm(i);
    m.I0 = I0(i);
    m.Imax_sheet = Imax(i);
    m.Imax = Imax(i) * current_derate;
    if isnan(Pcont(i))
        m.Pmax = Inf;   % otherwise power_ok is always false
        m.note = "no continuous power rating, power check skipped";
    else
        m.Pmax = Pcont(i);
        m.note = "";
    end
    m.mass = mass(i) / 1000;   % g to kg, matches motor_db.m
    m.price = price(i);

    if isempty(motors), motors = m; else, motors(end+1) = m; end %#ok<AGROW>
end
end

function v = num_col(T, headers, prefix)
idx = find(startsWith(headers, prefix), 1);
if isempty(idx)
    error("No column starting with '%s' in the motor sheet.", prefix);
end
v = T{:, idx};
if iscell(v)
    v = cellfun(@to_num, v);
elseif isstring(v)
    v = str2double(v);
end
v = double(v);
end

function x = to_num(c)
if isnumeric(c) && isscalar(c)
    x = double(c);
elseif ischar(c) || isstring(c)
    x = str2double(c);
else
    x = NaN;
end
end

function v = text_col(T, headers, prefix)
idx = find(startsWith(headers, prefix), 1);
if isempty(idx)
    error("No column starting with '%s' in the motor sheet.", prefix);
end
v = strtrim(string(T{:, idx}));
end