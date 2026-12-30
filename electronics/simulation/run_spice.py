#!/usr/bin/env python3
"""ngspice checks of the Brain power section. Component values are the ones in electronics/brain/design.py.
The bucks are averaged models: this verifies filters, protection and timing, not control-loop stability."""
import json, re, subprocess, tempfile, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
FETS = """.model NM NMOS(LEVEL=1 VTO=1.9 KP=0.25 LAMBDA=0.01 RD=0.8 CGSO=30p CGDO=5p)
.model PM PMOS(LEVEL=1 VTO=-1.7 KP=60 LAMBDA=0.01 RD=4m RS=2m CGSO=1n CGDO=0.25n)
.model PMD D(IS=1e-9 RS=10m)"""


def spice(net, ctrl, vecs):
    with tempfile.TemporaryDirectory() as t:
        Path(t, "a.cir").write_text(f"* xivix\n{net}\n.options reltol=1e-4\n.control\n{ctrl}\nwrdata {t}/o {' '.join(vecs)}\n.endc\n.end\n")
        r = subprocess.run(["ngspice", "-b", f"{t}/a.cir"], capture_output=True, text=True)
        if not Path(t, "o").exists() and not Path(t, "o.data").exists(): sys.exit(r.stdout[-1500:] + r.stderr[-1500:])
        d = np.loadtxt(Path(t, "o.data") if Path(t, "o.data").exists() else Path(t, "o")); return d[:, 0], [d[:, 2*i+1] for i in range(len(vecs))]


def estop(iload):
    """Button opens at 5 ms: time until the servo rail is below 3.0 V (servos drop out at 3.7 V) and 0.5 V."""
    n = f"""Vb bat 0 12.6
Rw bat vs 25m
Vloop loop 0 PWL(0 3.3 5m 3.3 5.001m 0)
R100 loop eok 100
R10k eok 0 10k
C10n eok 0 10n
Ven en 0 3.3
M3 esd eok esm 0 NM W=1 L=1
M4 esm en 0 0 NM W=1 L=1
R1k esg esd 1k
R10g vs esg 10k
M2 vmot esg vs vs PM W=1 L=1
D2b vmot vs PMD
Cin vmot 0 44u
Ren vmot 0 3.05k
Bin vmot 0 I = V(run) > 0.5 ? {iload}*5/(0.9*max(V(vmot),1)) + 3m : 100u*tanh(V(vmot))
* enable pin with its hysteresis: on above 7.47 V, off below 6.73 V
Vone one 0 1
Sen one run vmot 0 SWEN
Rrun run 0 10k
.model SWEN SW(VT=7.10 VH=0.37 RON=10 ROFF=1e9)
* averaged converter: 5 V behind 10 mohm while VMOT is above the 7.35 V enable threshold, diode-like output
Bref ref 0 V = V(run) > 0.5 ? 5.0 : 0
Dbk ref r1 DI
.model DI D(IS=1e-6 N=0.05 RS=8m)
L1 r1 rail 1n
Co rail 0 120u
Rs rail servo 5m
Cs servo 0 80u
Bl servo 0 I = {iload} * tanh(V(servo)/1.0)
R100d esg disg 100k
R220d disg 0 220k
Cg disg 0 50p
M5 disa disg 0 0 NM W=1 L=1
Rdis servo disa 22
{FETS}"""
    t, (v, vm) = spice(n, "tran 5u 120m uic", ["v(servo)", "v(vmot)"]); on = v[(t > 4e-3) & (t < 5e-3)].mean(); f = lambda lim: float((t[(t > 5e-3) & (v < lim)][0] - 5e-3) * 1e3)
    return dict(rail_before_v=round(float(on), 2), to_3v0_ms=round(f(3.0), 2), to_0v5_ms=round(f(.5), 2))


def ripple():
    """Rail A at 8 A, 400 kHz: inductor and output capacitor ripple (ceramics derated to 60 %)."""
    n = """Vs sw 0 PULSE(0 12 0 5n 5n 1.0417u 2.5u)
Rdc sw a 12m
L1 a r 2.2u IC=8
C1 r x 85u IC=5
Resr x 0 1.5m
Rs r s 5m
C2 s y 60u IC=5
Re2 y 0 1.5m
Il s 0 8"""
    t, (v, i) = spice(n, "tran 20n 900u uic", ["v(s)", "i(L1)"]); k = t > 850e-6; return dict(ripple_mv=round(float(np.ptp(v[k])*1e3), 1), inductor_ripple_a=round(float(np.ptp(i[k])), 2), inductor_peak_a=round(float(i[k].max()), 2))


def reverse():
    """Battery connected backwards: leakage into the board."""
    n = f"""Vb bat 0 -12.6
M1 bat g load load PM W=1 L=1
D1 bat load PMD
R1 g 0 100k
Rl load 0 10
{FETS}"""
    t, (v,) = spice(n, "tran 10u 5m", ["v(load)"]); return dict(load_v=round(float(v[-1]), 4))


if __name__ == "__main__":
    out = dict(estop_walking=estop(1.5), estop_idle=estop(.4), estop_no_load=estop(1e-6), rail_ripple_8a=ripple(), reverse_battery=reverse())
    out["pass"] = dict(estop_under_100ms=all(out[k]["to_0v5_ms"] < 100 for k in out if k.startswith("estop")), ripple_under_100mv=out["rail_ripple_8a"]["ripple_mv"] < 100, reverse_safe=abs(out["reverse_battery"]["load_v"]) < .3)
    (HERE / "results.json").write_text(json.dumps(out, indent=1)); print(json.dumps(out, indent=1)); sys.exit(not all(out["pass"].values()))
