function picks = stallsweep_picks()
% Motor, prop and pack from each pick in Truit's stall-limit sweep (v6).
% Copied from optimizer_stallsweeps/dbf2027/components.py (catalogue keys in
% motor_key). Motor fields match motor_db.m, so each picks(i).motor goes
% straight into calculate_motor_performance / solve_motor_prop_match.
% apc_label is the PER3 file in data/apc-performance-files/PERFILES2.
% The 45 and 50 mph picks use the same motor and prop.

picks = struct([]);

% 30mph
p.limit = "30mph";
p.motor_key = "NEU_6510M_11_242";
p.motor = struct('name', "Neu Motors 6510/11/242 (Neu 6510M series)", 'Kv', 242, 'Rm', 0.063, 'I0', 0.45, ...
    'Imax', 65, 'Pmax', 1350, 'mass', 0.275);   % I0 at 10 V, mass kg
p.apc_label = "20x13E";
p.pack = "Tattu R-Line 4500mAh 6S 95C AS150";
if isempty(picks), picks = p; else, picks(end+1) = p; end

% 35mph
p.limit = "35mph";
p.motor_key = "NEU_6514M_9P5_200";
p.motor = struct('name', "Neu Motors 6514/9.5/200 (Neu 6514M series)", 'Kv', 200, 'Rm', 0.06, 'I0', 0.52, ...
    'Imax', 76, 'Pmax', 1900, 'mass', 0.375);   % I0 at 10 V, mass kg
p.apc_label = "25x125E";
p.pack = "Tattu R-Line 4500mAh 6S 95C AS150";
if isempty(picks), picks = p; else, picks(end+1) = p; end

% 40mph
p.limit = "40mph";
p.motor_key = "SCORPION_S5028_220";
p.motor = struct('name', "Scorpion S-5028-220KV (F3A Limited, special order)", 'Kv', 220, 'Rm', 0.032, 'I0', 0.98, ...
    'Imax', 70, 'Pmax', 2590, 'mass', 0.576);   % I0 at 10 V, mass kg
p.apc_label = "22x12WE";
p.pack = "Tattu R-Line 4500mAh 6S 95C AS150";
if isempty(picks), picks = p; else, picks(end+1) = p; end

% 45mph
p.limit = "45mph";
p.motor_key = "NEU_6514M_8_237";
p.motor = struct('name', "Neu Motors 6514/8/237 (Neu 6514M series)", 'Kv', 237, 'Rm', 0.043, 'I0', 0.61, ...
    'Imax', 90, 'Pmax', 1900, 'mass', 0.375);   % I0 at 10 V, mass kg
p.apc_label = "205x14EPN";
p.pack = "Ovonic 4500mAh 6S 100C (XT90S)";
if isempty(picks), picks = p; else, picks(end+1) = p; end

% 50mph
p.limit = "50mph";
p.motor_key = "NEU_6514M_8_237";
p.motor = struct('name', "Neu Motors 6514/8/237 (Neu 6514M series)", 'Kv', 237, 'Rm', 0.043, 'I0', 0.61, ...
    'Imax', 90, 'Pmax', 1900, 'mass', 0.375);   % I0 at 10 V, mass kg
p.apc_label = "205x14EPN";
p.pack = "Ovonic 4500mAh 6S 100C (XT90S)";
if isempty(picks), picks = p; else, picks(end+1) = p; end

% none
p.limit = "none";
p.motor_key = "NEU_6514M_6P5_292";
p.motor = struct('name', "Neu Motors 6514/6.5/292 (Neu 6514M series)", 'Kv', 292, 'Rm', 0.029, 'I0', 0.75, ...
    'Imax', 111, 'Pmax', 1900, 'mass', 0.375);   % I0 at 10 V, mass kg
p.apc_label = "18x12E";
p.pack = "Tattu R-Line 4500mAh 6S 95C AS150";
if isempty(picks), picks = p; else, picks(end+1) = p; end

end
