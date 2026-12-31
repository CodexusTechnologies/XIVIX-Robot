"""Scalability study: the same firmware core walks every size; reports torque, power, runtime and KPIs.
   python -m xivix.study            writes simulation/reports/*.json"""
import json, math, sys
import multiprocessing as mp
import numpy as np
from .model import Robot, SIZES, ROOT
from .sim import Sim
OUT = ROOT / "simulation/reports"
GROUPS = ["hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll", "shoulder", "elbow", "arm", "head", "wrist"]


def unit(r): return r.s / r.gait["step_time"]                     # speed unit: scaled step length per step time


def torque(size):
    """Mixed duty: 40 % slow walk, 30 % fast walk, 15 % turning, 15 % standing."""
    s = Sim(size, seed=3); s.stand_up(); k, T = unit(s.r), s.r.gait["step_time"]; n = 60 * T / .358
    s.hist[:] = 0; s.sq[:] = 0; s.nstat = 0; s.peak[:] = 0; e0, t0 = s.energy, s.t
    s.walk(.10*k, 0, 0, .4*n); s.walk(.17*k, 0, 0, .3*n); s.walk(.06*k, 0, .10/T, .15*n); s.ctl.command("stop"); s.run(.15*n)
    P = (s.energy - e0) / (s.t - t0); p99, rms = s.torque_percentile(99), s.rms; b = s.r.sz["battery"]; J = {}
    for g in GROUPS:
        i = [j for j, x in enumerate(s.r.joints) if x.group == g]; a = s.r.act(g); p, q = float(p99[i].max()), float(rms[i].max())
        J[g] = dict(actuator=s.r.sz["actuators"][g], p99_nm=round(p, 3), rms_nm=round(q, 3), stall_nm=a["stall"], rated_nm=a["rated"], peak_margin=round(a["stall"]/p, 2), thermal_use=round(q/a["rated"], 2))
    return size, dict(ok=bool(s.upright), mass_kg=round(s.r.mass, 3), height_m=round(s.r.g["height"], 3), walk_power_w=round(P, 1), battery_wh=round(b["voltage"]*b["capacity_ah"], 1), runtime_min=round(b["voltage"]*b["capacity_ah"]*.85/P*60, 0),
                      fast_speed_cm_s=round(.17*k*100, 1), step_time_s=round(T, 3), max_temp_c=round(float(s.temp.max()), 1), joints=J)


def walk_trial(a):
    """Randomised 3 m walk (scaled with size): masses +-3 %, servo stiffness +-15 %, floor friction 0.6-0.9, sensor noise."""
    size, seed = a; s = Sim(size, seed=seed, mass_error=.03, stiffness_error=.15, friction=float(np.random.default_rng(seed).uniform(.6, .9))); s.stand_up(); k = unit(s.r); goal = 3.0 * max(1, s.r.s / .2 * .5); t0 = s.t
    while s.pos[0] < goal and s.upright and s.t - t0 < 90 * (s.r.s/.2)**.5: s.walk(.14*k, 0, 0, 1.0)
    d = s.pos; ok = s.upright and d[0] >= goal; s.ctl.command("stop"); s.run(2.5); return size, seed, bool(ok and s.upright), round(float(d[0]), 2), round(float(d[1]), 2), round(float(s.t - t0), 1)


def push_trial(a):
    size, frac, ang, moving = a; s = Sim(size, seed=int(ang*10)); s.stand_up(); w = math.sqrt(9.81 / s.r.com_nominal()[0]); half = s.r.g["foot_width"]/2
    v = frac * w * half; I = s.r.mass * v                      # 1.0 = velocity whose capture point reaches the foot edge
    if moving: s.walk(.08*unit(s.r), 0, 0, 2.0)
    s.push_trunk((I*math.cos(ang), I*math.sin(ang)), .08*(s.r.s/.2)**.5)
    (s.walk(.08*unit(s.r), 0, 0, 4.0) if moving else s.run(4.0)); return size, frac, moving, bool(s.upright), I


def stand10(size): s = Sim(size, seed=1, mass_error=.03); s.stand_up(); s.run(600); return size, bool(s.upright), [round(float(x), 4) for x in s.pos[:2]], s.ctl.state


def main():
    OUT.mkdir(parents=True, exist_ok=True); full = "--quick" not in sys.argv
    with mp.Pool(max(1, mp.cpu_count())) as p:
        t = dict(p.map(torque, SIZES, 1)); (OUT/"torque.json").write_text(json.dumps(t, indent=1)); print("torque done", flush=True)
        for s in SIZES: print(s, t[s]["ok"], t[s]["mass_kg"], "kg", t[s]["walk_power_w"], "W", t[s]["runtime_min"], "min", {g: (v["p99_nm"], v["peak_margin"], v["thermal_use"]) for g, v in t[s]["joints"].items()}, flush=True)
        w = p.map(walk_trial, [(s, i) for s in SIZES for i in range(30)], 1); walk = {s: dict(passed=sum(r[2] for r in w if r[0] == s), trials=30, runs=[r[1:] for r in w if r[0] == s]) for s in SIZES}; print({s: walk[s]["passed"] for s in SIZES}, flush=True)
        F = (.2, .4, .6, .8); q = p.map(push_trial, [(s, f, a, m) for s in SIZES for f in F for a in np.linspace(0, 2*np.pi, 8, endpoint=False) for m in (False, True)], 1)
        push = {s: {("walking" if m else "standing"): {str(f): sum(r[3] for r in q if r[:3] == (s, f, m)) for f in F} for m in (False, True)} | dict(unit_impulse_ns=round(next(r[4] for r in q if r[0] == s and r[1] == .2)/.2, 3), directions=8) for s in SIZES}; print(push, flush=True)
        st = p.map(stand10, SIZES, 1) if full else []
    (OUT/"kpi.json").write_text(json.dumps(dict(walk=walk, push=push, stand_10min={r[0]: dict(ok=r[1], drift_m=r[2], state=r[3]) for r in st}), indent=1)); print(st)


if __name__ == "__main__": main()
