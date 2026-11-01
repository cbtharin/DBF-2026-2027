%% DBF Propulsion - Batch Motor x Prop Comparison
% New entry point. Does not modify any existing propulsion code.
% Calls the existing solver (solve_motor_prop_match) for every
% motor x prop x voltage x flight case and ranks the results.

clear;
clc;

here = fileparts(mfilename('fullpath'));   % propulsion/batch
propulsion_dir = fileparts(here);          % propulsion
addpath(here, propulsion_dir);

%% 1. Settings (edit these)

cfg.motor_file = fullfile(propulsion_dir, "data", "DBF_Motor_Specs_Researched.xlsx");
cfg.apc_folder = fullfile(propulsion_dir, "data", "apc-performance-files", "PERFILES2");

% Battery voltages to test (V). 6S nominal = 22.2. Try [22.2 29.6] for 6S vs 8S.
cfg.voltages = 22.2;

cfg.rho = 1.212;   % kg/m^3, same reference density as run_all.m

% Flight cases at full throttle. Climb and cruise speeds are placeholders
% until aero sets V_c. Names must be valid MATLAB variable names.
cfg.cases = struct( ...
    'name',     {"static", "climb", "cruise"}, ...
    'airspeed', {0,        15,      20});      % m/s

% Spreadsheet current limits are SATURATION amps, not continuous.
% 1.0 uses them as-is. 0.8 is a more conservative check.
cfg.current_derate = 1.0;

% Self-imposed system limit for full-throttle static current (ESC rating).
cfg.system_current_limit_A = 100;

% Prop filter
cfg.D_min_in = 14;
cfg.D_max_in = 22;
cfg.electric_only = true;
% To test specific props only, list them here, e.g. ["17x10E", "18x12E"].
% When this is not empty it overrides the diameter and electric filters.
cfg.only_props = strings(0, 1);

%% 2. Load candidates

[motors, skipped] = load_motor_candidates(cfg.motor_file, cfg.current_derate);
props = load_prop_candidates(cfg.apc_folder, cfg.D_min_in, cfg.D_max_in, ...
    cfg.electric_only, cfg.only_props);

if isempty(motors), error("No usable motors loaded."); end
if isempty(props),  error("No props matched the filter."); end

fprintf("Loaded %d motors and %d props.\n", numel(motors), numel(props));
if ~isempty(skipped)
    fprintf("Skipped motors:\n");
    fprintf("  %s\n", skipped);
end

%% 3. Run every combination

R = [];
n_total = numel(cfg.voltages) * numel(motors) * numel(props);
count = 0;
tic;

for v = cfg.voltages
    for i = 1:numel(motors)
        fprintf("[%.1f V] Motor %d/%d: %s\n", v, i, numel(motors), motors(i).name);
        for j = 1:numel(props)
            count = count + 1;

            rec = struct();
            rec.motor = motors(i).name;
            rec.prop = props(j).name;
            rec.voltage_V = v;
            rec.Kv = motors(i).Kv;
            rec.motor_mass_g = motors(i).mass * 1000;
            rec.price_USD = motors(i).price;
            rec.prop_D_in = props(j).D_in;
            rec.prop_pitch_in = props(j).pitch_in;

            for c = 1:numel(cfg.cases)
                s = solve_combo_quiet(motors(i), props(j), v, ...
                    cfg.cases(c).airspeed, cfg.rho);
                pre = char(cfg.cases(c).name) + "_";
                rec.(char(pre + "rpm"))          = s.rpm;
                rec.(char(pre + "current_A"))    = s.current_A;
                rec.(char(pre + "thrust_N"))     = s.thrust_N;
                rec.(char(pre + "elec_power_W")) = s.elec_power_W;
                rec.(char(pre + "motor_eff"))    = s.motor_eff;
                rec.(char(pre + "prop_eff"))     = s.prop_eff;
                rec.(char(pre + "feasible"))     = s.feasible;
                rec.(char(pre + "status"))       = s.status;
            end

            % Methodology check: full-throttle static current is the worst case
            rec.pass = rec.static_feasible && ...
                rec.static_current_A <= cfg.system_current_limit_A;
            rec.static_g_per_W = rec.static_thrust_N / 9.81 * 1000 / rec.static_elec_power_W;
            rec.motor_note = motors(i).note;

            if isempty(R), R = rec; else, R(end+1) = rec; end %#ok<AGROW>
        end
    end
end

fprintf("\nRan %d combinations in %.1f s.\n", n_total, toc);

%% 4. Rank and save

results = struct2table(R);
results = sortrows(results, {'pass', 'static_thrust_N'}, {'descend', 'descend'});

fprintf("%d of %d combinations pass the static current check.\n\n", ...
    sum(results.pass), height(results));

show = {'motor', 'prop', 'voltage_V', 'pass', 'static_current_A', ...
    'static_thrust_N', 'cruise_thrust_N', 'cruise_current_A', 'cruise_prop_eff'};
disp(results(1:min(15, height(results)), show));

results_dir = fullfile(here, "results");
if ~isfolder(results_dir), mkdir(results_dir); end
writetable(results, fullfile(results_dir, "motor_prop_comparison.csv"));
save(fullfile(results_dir, "motor_prop_comparison.mat"), "results", "cfg");
fprintf("Saved results to %s\n", results_dir);

%% 5. Plots

% Static thrust vs static current, pass vs fail
ok = results.pass;
figure('Name', 'Static thrust vs current');
scatter(results.static_current_A(~ok), results.static_thrust_N(~ok), 18, [0.85 0.35 0.35]);
hold on;
scatter(results.static_current_A(ok), results.static_thrust_N(ok), 30, [0.20 0.60 0.30], 'filled');
xline(cfg.system_current_limit_A, '--', 'System current limit');
top = find(ok, 5);
for k = top.'
    text(results.static_current_A(k), results.static_thrust_N(k), ...
        "  " + results.motor(k) + " / " + results.prop(k), 'FontSize', 8);
end
xlabel('Full-throttle static current (A)');
ylabel('Static thrust (N)');
legend({'Fails', 'Passes'}, 'Location', 'best');
grid on;
hold off;

% Heatmap of static thrust for passing combos (blank = fails)
H = results;
H.static_thrust_pass_N = H.static_thrust_N;
H.static_thrust_pass_N(~H.pass) = NaN;
H.motor = categorical(H.motor);
H.prop = categorical(H.prop);
figure('Name', 'Static thrust map');
heatmap(H, 'prop', 'motor', 'ColorVariable', 'static_thrust_pass_N', ...
    'ColorMethod', 'max');
title('Static thrust (N), passing combos only, best across voltages');