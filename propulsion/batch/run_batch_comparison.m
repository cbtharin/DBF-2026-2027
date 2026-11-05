%% DBF Propulsion - Batch Motor x Prop Comparison
% New entry point. Does not modify any existing propulsion code.
% 1) Filters combos on current limits and cruise thrust needed.
% 2) Ranks passing combos by thrust per watt.
% 3) Summarizes the best prop for each motor (props are cheap to swap).
% Each run saves to its own folder in batch/results.

clear;
clc;

here = fileparts(mfilename('fullpath'));   % propulsion/batch
propulsion_dir = fileparts(here);          % propulsion
addpath(here, propulsion_dir);

%% 1. Settings (edit these)

cfg.motor_file = fullfile(propulsion_dir, "data", "DBF_Motor_Specs_Researched.xlsx");
cfg.apc_folder = fullfile(propulsion_dir, "data", "apc-performance-files", "PERFILES2");

cfg.voltages = 21.6;   % 6S (22.2 V nominal) under load, from Simulink
cfg.rho = 1.075;       % kg/m^3, Arizona

% Full-throttle cases (m/s). Cruise 20 m/s per the lead, verify with aero.
cfg.cases = struct('name', {"static", "cruise"}, 'airspeed', {0, 20});

% Limits from the rules
cfg.current_derate = 1.0;           % sheet current is saturation amps
cfg.system_current_limit_A = 100;   % fuse limit, rules 3.2.3.2

% Thrust requirements
cfg.W_N = 35 * 4.44822;       % 155.7 N, 35 lb with payload
cfg.min_static_TW = 0;        % T/W is reported, not required
cfg.LD_cruise = 10;           % lift-to-drag at cruise, GET FROM AERO (optimizer had 10.2)
cfg.cruise_drag_N = cfg.W_N / cfg.LD_cruise;
cfg.thrust_margin = 1.2;      % extra thrust at cruise for climb and turns

% Energy: pack drains to 0 at 7.5 min (1.5 x 5 min mission window)
cfg.pack_Wh = 100;
cfg.usable_frac = 1.0;
cfg.target_minutes = 7.5;
cfg.power_budget_W = cfg.pack_Wh * cfg.usable_frac / (cfg.target_minutes / 60);   % 800 W
cfg.require_energy = false;   % true = full-throttle cruise power must be under budget

% Prop filter
cfg.D_min_in = 14;
cfg.D_max_in = 22;
cfg.electric_only = true;
cfg.only_props = strings(0, 1);   % e.g. ["17x10E", "18x12E"] overrides the filter

cfg.top_n = 15;                   % combos in the meeting heatmap
cfg.run_label = "35lb_6S";        % added to the run folder name, "" for none
cfg.use_uiuc_correction = true;   % false = raw APC data (see apply_uiuc_correction.m)

%% 2. Load candidates

[motors, skipped] = load_motor_candidates(cfg.motor_file, cfg.current_derate);
props = load_prop_candidates(cfg.apc_folder, cfg.D_min_in, cfg.D_max_in, ...
    cfg.electric_only, cfg.only_props);
if cfg.use_uiuc_correction
    for j = 1:numel(props)
        props(j).perf = apply_uiuc_correction(props(j).perf, props(j).D_in);
    end
    cfg.run_label = cfg.run_label + "_corrected";
end

if isempty(motors), error("No usable motors loaded."); end
if isempty(props),  error("No props matched the filter."); end

fprintf("Loaded %d motors and %d props.\n", numel(motors), numel(props));
if ~isempty(skipped)
    fprintf("Skipped motors:\n");
    fprintf("  %s\n", skipped);
end
fprintf("Weight %.1f N (%.1f lb). Thrust needed at %.0f m/s: %.1f N (drag %.1f N x %.2f margin)\n", ...
    cfg.W_N, cfg.W_N / 4.44822, cfg.cases(2).airspeed, ...
    cfg.thrust_margin * cfg.cruise_drag_N, cfg.cruise_drag_N, cfg.thrust_margin);
fprintf("Average power budget: %.0f W (%d Wh over %.1f min)\n\n", ...
    cfg.power_budget_W, cfg.pack_Wh, cfg.target_minutes);

%% 3. Run every combination

R = [];
tic;

for v = cfg.voltages
    for i = 1:numel(motors)
        fprintf("[%.1f V] Motor %d/%d: %s\n", v, i, numel(motors), motors(i).name);
        for j = 1:numel(props)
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

            % Thrust per watt (grams of thrust per watt of battery power)
            rec.static_g_per_W = rec.static_thrust_N / 9.81 * 1000 / rec.static_elec_power_W;
            rec.cruise_g_per_W = rec.cruise_thrust_N / 9.81 * 1000 / rec.cruise_elec_power_W;
            rec.static_TW = rec.static_thrust_N / cfg.W_N;
            rec.pitch_speed_mps = props(j).pitch_in * 0.0254 * rec.static_rpm / 60;

            % Minutes the pack lasts at full-throttle cruise (worst case)
            rec.cruise_min_full_throttle = cfg.pack_Wh * cfg.usable_frac ...
                / rec.cruise_elec_power_W * 60;

            % Checks
            rec.current_ok = rec.static_feasible && ...
                rec.static_current_A <= cfg.system_current_limit_A;
            rec.takeoff_ok = rec.static_TW >= cfg.min_static_TW;
            rec.cruise_ok  = rec.cruise_thrust_N >= cfg.thrust_margin * cfg.cruise_drag_N;
            rec.energy_ok  = rec.cruise_elec_power_W <= cfg.power_budget_W;
            rec.pass = rec.current_ok && rec.takeoff_ok && rec.cruise_ok && ...
                (rec.energy_ok || ~cfg.require_energy);
            rec.motor_note = motors(i).note;

            if isempty(R), R = rec; else, R(end+1) = rec; end %#ok<AGROW>
        end
    end
end

fprintf("\nRan %d combinations in %.1f s.\n", numel(R), toc);

%% 4. Rank combos

results = struct2table(R);
results = sortrows(results, {'pass', 'cruise_g_per_W'}, {'descend', 'descend'}, ...
    'MissingPlacement', 'last');

fprintf("%d of %d combinations pass.\n\n", sum(results.pass), height(results));

show = {'motor', 'prop', 'voltage_V', 'pass', 'static_thrust_N', 'static_TW', ...
    'cruise_thrust_N', 'cruise_elec_power_W', 'cruise_g_per_W', 'cruise_min_full_throttle'};
disp(results(1:min(cfg.top_n, height(results)), show));

%% 5. Motor summary (best prop per motor)

motor_names = unique(results.motor, 'stable');
rows = cell(numel(motor_names), 1);

for k = 1:numel(motor_names)
    Tm = results(results.motor == motor_names(k), :);
    Tp = Tm(Tm.pass, :);

    row = table();
    row.motor = motor_names(k);
    row.Kv = Tm.Kv(1);
    row.mass_g = Tm.motor_mass_g(1);
    row.price_USD = Tm.price_USD(1);
    row.any_pass = height(Tp) > 0;
    row.n_props_pass = height(Tp);
    row.max_cruise_thrust_N = max(Tm.cruise_thrust_N, [], 'omitnan');

    if isempty(Tp)
        row.best_prop = "none";
        row.best_static_thrust_N = NaN;
        row.best_static_TW = NaN;
        row.best_cruise_thrust_N = NaN;
        row.best_cruise_power_W = NaN;
        row.best_cruise_g_per_W = NaN;
        row.best_min_full_throttle = NaN;
    else
        [~, b] = max(Tp.cruise_g_per_W);
        row.best_prop = Tp.prop(b);
        row.best_static_thrust_N = Tp.static_thrust_N(b);
        row.best_static_TW = Tp.static_TW(b);
        row.best_cruise_thrust_N = Tp.cruise_thrust_N(b);
        row.best_cruise_power_W = Tp.cruise_elec_power_W(b);
        row.best_cruise_g_per_W = Tp.cruise_g_per_W(b);
        row.best_min_full_throttle = Tp.cruise_min_full_throttle(b);
    end
    rows{k} = row;
end

motor_summary = vertcat(rows{:});
motor_summary = sortrows(motor_summary, {'any_pass', 'best_cruise_g_per_W', 'max_cruise_thrust_N'}, ...
    {'descend', 'descend', 'descend'}, 'MissingPlacement', 'last');

fprintf("\n===== MOTOR SUMMARY (best passing prop per motor) =====\n");
fprintf("Thrust needed at cruise: %.1f N. If no motor passes, max_cruise_thrust_N shows how close each one gets.\n\n", ...
    cfg.thrust_margin * cfg.cruise_drag_N);
disp(motor_summary);

%% 6. Save this run to its own folder

stamp = string(datetime('now', 'Format', 'yyyy-MM-dd_HHmm'));
run_name = "run_" + stamp;
if strlength(cfg.run_label) > 0
    run_name = run_name + "_" + cfg.run_label;
end
run_dir = fullfile(here, "results", run_name);
if ~isfolder(run_dir), mkdir(run_dir); end

writetable(results, fullfile(run_dir, "results.csv"));
writetable(motor_summary, fullfile(run_dir, "motor_summary.csv"));
save(fullfile(run_dir, "results.mat"), "results", "motor_summary", "cfg");

fid = fopen(fullfile(run_dir, "settings.json"), 'w');
try
    fprintf(fid, "%s\n", jsonencode(cfg, 'PrettyPrint', true));
catch
    fprintf(fid, "%s\n", jsonencode(cfg));   % older MATLAB
end
fclose(fid);

%% 7. Plots

% Yellow (low) -> orange -> red (high)
cmap = interp1([0 0.5 1], [1.00 0.95 0.55; 1.00 0.55 0.00; 0.75 0.00 0.00], ...
    linspace(0, 1, 256));

% Cruise thrust vs cruise power, with the thrust needed
ok = results.pass;
f1 = figure('Name', 'Cruise thrust vs power');
scatter(results.cruise_elec_power_W(~ok), results.cruise_thrust_N(~ok), 18, [0.6 0.6 0.6]);
hold on;
scatter(results.cruise_elec_power_W(ok), results.cruise_thrust_N(ok), 30, [0.85 0.30 0.00], 'filled');
yline(cfg.thrust_margin * cfg.cruise_drag_N, '--', 'Thrust needed at cruise');
xline(cfg.power_budget_W, ':', 'Avg power budget');
xlabel(sprintf('Full-throttle power at %.0f m/s (W)', cfg.cases(2).airspeed));
ylabel(sprintf('Thrust at %.0f m/s (N)', cfg.cases(2).airspeed));
legend({'Fails', 'Passes'}, 'Location', 'best');
grid on;
hold off;
exportgraphics(f1, fullfile(run_dir, "scatter.png"), 'Resolution', 200);

% Heatmap 1: every combo (for the report)
f2 = make_heatmap(results, cmap, true, ... % change to false to erase the numbers
    'Static thrust (N), all combos, gray = fails');
exportgraphics(f2, fullfile(run_dir, "heatmap_full.png"), 'Resolution', 200);

% Heatmap 2: motors and props in the top N ranked combos (for the meeting)
passing = results(results.pass, :);
if isempty(passing)
    fprintf("No passing combos, skipping top-N heatmap.\n");
else
    best = passing(1:min(cfg.top_n, height(passing)), :);
    keep = ismember(results.prop, best.prop) & ismember(results.motor, best.motor);
    f3 = make_heatmap(results(keep, :), cmap, true, ...
        sprintf('Static thrust (N), motors/props in top %d by thrust per watt', cfg.top_n));
    exportgraphics(f3, fullfile(run_dir, "heatmap_top.png"), 'Resolution', 200);
end

fprintf("\nSaved run to %s\n", run_dir);

%% Local function

function fig = make_heatmap(T, cmap, show_values, title_text)
T.thrust_pass_N = T.static_thrust_N;
T.thrust_pass_N(~T.pass) = NaN;
T.motor = categorical(T.motor);
T.prop = categorical(T.prop);
fig = figure('Name', title_text);
h = heatmap(T, 'prop', 'motor', 'ColorVariable', 'thrust_pass_N', ...
    'ColorMethod', 'max');
h.Colormap = cmap;
h.MissingDataColor = [0.85 0.85 0.85];
h.MissingDataLabel = 'Fails';
h.Title = title_text;
if show_values
    h.CellLabelFormat = '%.0f';
else
    h.CellLabelColor = 'none';
end
end

% Heatmap 3: every motor that passes, with its best props (for the meeting)
cfg.props_per_motor = 5;
passing = results(results.pass, :);
if isempty(passing)
    fprintf("No passing combos, skipping meeting heatmap.\n");
else
    pass_motors = unique(passing.motor, 'stable');
    pick_props = strings(0, 1);
    for k = 1:numel(pass_motors)
        Pm = passing(passing.motor == pass_motors(k), :);   % already sorted by g/W
        pick_props = [pick_props; Pm.prop(1:min(cfg.props_per_motor, height(Pm)))]; %#ok<AGROW>
    end
    keep = ismember(results.motor, pass_motors) & ismember(results.prop, unique(pick_props));
    f3 = make_heatmap(results(keep, :), cmap, true, ...
        sprintf('Static thrust (N), each passing motor with its best %d props', cfg.props_per_motor));
    exportgraphics(f3, fullfile(run_dir, "heatmap_top.png"), 'Resolution', 200);
end

% table 1 is the top 15 prop motor passes 

% table 2 is the motor summary 

% both sorted by efficiency -> (grams of thrust per watt at cruise)

% the #1 row (19x12WE) makes 19.1 N, only 2% above the 18.7 N needed. The #2 ...
% row (20x13E) makes 23.8 N, 27% above, for only 1% less efficiency. ...
% In practice, #2 is the safer pick.