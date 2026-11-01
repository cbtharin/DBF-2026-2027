function s = solve_combo_quiet(motor, prop, voltage, airspeed, rho)
% Runs the existing solve_motor_prop_match for one motor/prop/airspeed,
% hides its printed output, and always returns the same fields.

s.rpm = NaN;
s.current_A = NaN;
s.thrust_N = NaN;
s.elec_power_W = NaN;
s.shaft_power_W = NaN;
s.motor_eff = NaN;
s.prop_eff = NaN;
s.feasible = false;
s.status = "";

r = struct();
try
    evalc('r = solve_motor_prop_match(motor, voltage, prop.perf, prop.rpm_list, airspeed, prop.D_m, rho);');
catch ME
    s.status = "solver error: " + string(ME.message);
    return;
end

if ~isfield(r, 'rpm') || isnan(r.rpm) || ~isfield(r, 'current')
    s.status = "no torque balance in APC data range";
    return;
end

s.rpm = r.rpm;
s.current_A = r.current;
s.thrust_N = r.thrust;
s.shaft_power_W = r.shaft_power;
s.elec_power_W = voltage * r.current;
s.motor_eff = r.efficiency;
if airspeed > 0 && r.shaft_power > 0
    s.prop_eff = r.thrust * airspeed / r.shaft_power;   % eta_p = T*V/P
else
    s.prop_eff = 0;
end
s.feasible = logical(r.feasible);

if r.current < 0
    s.status = "negative current";
elseif r.current > motor.Imax
    s.status = "over motor current limit";
elseif s.elec_power_W > motor.Pmax
    s.status = "over motor power rating";
else
    s.status = "ok";
end
end