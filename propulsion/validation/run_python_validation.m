%% Validate the MATLAB motor/prop solver against Truit's Python optimizer
% Runs the six stall-sweep picks (stallsweep_picks.m) through
% solve_motor_prop_match and compares them with python_reference.csv.
%
% The "matched" rows in python_reference.csv are the Python model run with
% this model's assumptions: 21.6 V at the motor, rho 1.075 kg/m^3, no pack
% sag, constant I0. So the motor physics is the same on both sides and any
% gap left comes from the propeller data:
%   - MATLAB reads APC's PER3 files (APC's own simulation).
%   - Python uses UIUC wind tunnel data for the 18x12E, and APC data scaled
%     to match nearby UIUC-measured props for the other four.
% The 18x12E (no-limit pick) is the cleanest check: there Python is
% straight UIUC measurement.
%
% To regenerate python_reference.csv after the optimizer changes:
%   python3 make_python_reference.py ../../optimizer_stallsweeps .

clear;
clc;

here = fileparts(mfilename('fullpath'));    % propulsion/validation
propulsion_dir = fileparts(here);           % propulsion
addpath(here, propulsion_dir);
apc_folder = fullfile(propulsion_dir, "data", "apc-performance-files", "PERFILES2");

%% 1. Settings (keep these equal to the "matched" rows in the CSV)
voltage = 21.6;               % V at the motor
rho = 1.075;                  % kg/m^3
airspeeds = [0 5 10 15 20 25];   % m/s
use_uiuc_correction = true;   % false = raw APC data (see apply_uiuc_correction.m)

%% 2. Load picks and the Python reference
picks = stallsweep_picks();
ref = readtable(fullfile(here, "python_reference.csv"), "TextType", "string");
ref = ref(ref.mode == "matched", :);

%% 3. Run every pick at every airspeed
R = [];
for i = 1:numel(picks)
    pk = picks(i);
    motor = pk.motor;
    fname = "PER3_" + pk.apc_label + ".dat";
    [D_in, ~] = extract_dimensions(fname);
    [rpm_list, perf] = extract_rpm_performance(fullfile(apc_folder, fname));
    if use_uiuc_correction
        perf = apply_uiuc_correction(perf, D_in);
    end
    D_m = D_in * 0.0254;

    for v = airspeeds
        r = struct();
        try
            evalc('r = solve_motor_prop_match(motor, voltage, perf, rpm_list, v, D_m, rho);');
        catch ME
            r.rpm = NaN;
            fprintf("%s at %g m/s: %s\n", pk.limit, v, ME.message);
        end
        if ~isfield(r, 'current'), r.rpm = NaN; r.current = NaN; r.thrust = NaN; r.shaft_power = NaN; end

        py = ref(ref.limit == pk.limit & ref.airspeed_mps == v, :);

        rec.limit = pk.limit;
        rec.motor = motor.name;
        rec.prop = pk.apc_label;
        rec.airspeed_mps = v;
        rec.rpm_matlab = r.rpm;
        rec.rpm_python = py.rpm;
        rec.current_matlab_A = r.current;
        rec.current_python_A = py.current_A;
        rec.thrust_matlab_N = r.thrust;
        rec.thrust_python_N = py.thrust_N;
        rec.shaft_power_matlab_W = r.shaft_power;
        rec.shaft_power_python_W = py.shaft_power_W;
        rec.rpm_diff_pct = pct(r.rpm, py.rpm);
        rec.current_diff_pct = pct(r.current, py.current_A);
        rec.thrust_diff_pct = pct(r.thrust, py.thrust_N);

        if isempty(R), R = rec; else, R(end+1) = rec; end %#ok<AGROW>
    end
end

results = struct2table(R);

%% 4. Show and save
show = {'limit', 'prop', 'airspeed_mps', 'rpm_matlab', 'rpm_python', ...
    'current_matlab_A', 'current_python_A', 'thrust_matlab_N', 'thrust_python_N', 'thrust_diff_pct'};
disp(results(:, show));

if use_uiuc_correction, label = "corrected"; else, label = "raw_apc"; end
fprintf("\nAPC data: %s\n", label);
fprintf("Mean thrust difference (MATLAB vs Python): static %.1f%%, 20 m/s %.1f%%\n", ...
    mean(results.thrust_diff_pct(results.airspeed_mps == 0), 'omitnan'), ...
    mean(results.thrust_diff_pct(results.airspeed_mps == 20), 'omitnan'));

out_dir = fullfile(here, "results");
if ~isfolder(out_dir), mkdir(out_dir); end
stamp = string(datetime('now', 'Format', 'yyyy-MM-dd_HHmm'));
writetable(results, fullfile(out_dir, "validation_" + label + "_" + stamp + ".csv"));
fprintf("Saved to %s\n", fullfile(out_dir, "validation_" + label + "_" + stamp + ".csv"));

%% Local function
function d = pct(matlab_val, python_val)
d = 100 * (matlab_val - python_val) / python_val;
end
