"""Rebuilds python_reference.csv from the stall-sweep picks.
Run from propulsion/validation:
  python3 make_python_reference.py ../../optimizer_stallsweeps .
"matched" rows use the MATLAB model's assumptions (21.6 V at the motor, rho 1.075,
no pack sag, constant I0). "full_model" rows are the optimizer as it really runs
(Tucson 28 C, full pack with sag, I0 rising with speed), thrust in free air."""
import sys, csv, json, glob, os
root = sys.argv[1]; out = sys.argv[2]
sys.path.insert(0, root)
from dataclasses import replace
from dbf2027 import components as c
from dbf2027.config import Environment
from dbf2027.propulsion import PropulsionSystem

PICKS = [("30mph","stall30mph.json"),("35mph","stall35mph.json"),("40mph","stall40mph.json"),
         ("45mph","stall45mph.json"),("50mph","stall50mph.json"),("none","nolimit.json")]
APC_FILE = {"APC_20x13":"20x13E","APC_25x12.5":"25x125E","APC_22x12W":"22x12WE",
            "APC_20.5x14EPN":"205x14EPN","APC_18x12":"18x12E"}
V_TERM, RHO = 21.6, 1.075          # her batch settings
SPEEDS = [0, 5, 10, 15, 20, 25]
esc = next(iter(c.ESCS.values()))
rows, picks = [], []
for lim, fn in PICKS:
    d = json.load(open(os.path.join(root, "examples/stall_limits_v6", fn)))
    m, p, pk = c.MOTORS[d["motor"]], c.PROPS[d["prop"]], c.PACKS[d["pack"]]
    picks.append(dict(limit=lim, motor_key=m.key, motor=m.name, Kv=m.kv, Rm=m.rm, I0=m.i0,
                      Imax=m.i_max_a, Pmax=m.p_max_w, mass_kg=m.mass_kg, prop_key=p.key,
                      apc_label=APC_FILE[p.key], pack=pk.name, prop_source=p.source))
    # A: matched to the MATLAB model's assumptions
    ps = PropulsionSystem(m, p, 1, pk, replace(Environment(), rho=RHO), esc=esc, i0_speed_share=0.0)
    ps.r_sys = 0.0; ps.r_lead = 0.0
    thr = V_TERM / pk.ocv(1.0)
    for v in SPEEDS:
        op = ps.solve(v, 1.0, thr)
        rows.append(dict(limit=lim, mode="matched", motor=m.name, prop=APC_FILE[p.key], rho=RHO,
                         volts=V_TERM, airspeed_mps=v, rpm=round(op.rpm,1), current_A=round(op.motor_current_a,2),
                         thrust_N=round(op.thrust_total_n,2), shaft_power_W=round(op.p_shaft_w,1)))
    # B: the optimizer's own full model (sag, I0 vs speed, full pack), Tucson nominal
    ps2 = PropulsionSystem(m, p, 1, pk, Environment(), esc=esc)
    for v in SPEEDS:
        op = ps2.solve(v, 1.0, 1.0)
        rows.append(dict(limit=lim, mode="full_model", motor=m.name, prop=APC_FILE[p.key], rho=round(Environment().rho,4),
                         volts=round(op.pack_voltage_v,2), airspeed_mps=v, rpm=round(op.rpm,1), current_A=round(op.motor_current_a,2),
                         thrust_N=round(op.thrust_total_n,2), shaft_power_W=round(op.p_shaft_w,1)))
os.makedirs(out, exist_ok=True)
with open(os.path.join(out, "python_reference.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
