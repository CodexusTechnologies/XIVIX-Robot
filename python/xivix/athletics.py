"""Finds and tests the jump, turning-jump and running parameters of each size (CMA-ES in MuJoCo).

    python -m xivix.athletics tune human jump 600    search for 600 s (jump, leap, turn180, turn360, up, roll; run takes the speed too)
    python -m xivix.athletics test [size] [skill]    30 randomised trials per skill (10 for carrying), approve what passes, write the report

Every trial has its own mass errors, joint stiffness errors, floor friction and sensor noise. Motors keep their real
torque-speed limits. A skill is approved for a size only if at least 29 of 30 trials end standing.
"""
import json, math, sys, time
import multiprocessing as mp
import numpy as np
from .model import ROOT, Robot
from .core import SKILLS
from .sim import Sim
import mujoco

from .study import OUT
FILE = ROOT / "config/athletics.json"
J0 = dict(crouch=(.22, .08, .42), t_crouch=(.45, .25, .8), t_push=(.20, .08, .4), extend=(.012, .003, .06), x_crouch=(0, -.08, .08), x_push=(0, -.1, .1), lean_crouch=(.25, -.1, .7), lean_push=(0, -.2, .3),
          toe=(.35, 0, .6), arm_back=(.7, 0, 1.0), arm_up=(-1.6, -2.8, 0), arm_lead=(.1, -.3, .6), tuck=(.05, .01, .25), x_land=(0, -.12, .12), absorb=(.22, .08, .4), t_absorb=(.22, .08, .5), k_tilt=(.6, 0, 2.5), k_rate=(.12, 0, .5),
          t_rise=(.8, .4, 1.5), windup=(0, -.65, .65), twist=(0, -.65, .65), sep=(1.0, .8, 1.5), elbow=(-.8, -1.4, -.1), lean_land=(.12, -.1, .5), spread=(.05, 0, .9), t_twist=(.1, 0, .6))
R0 = dict(t_stance=(.26, .14, .42), t_flight=(.06, .02, .16), drop=(.09, .03, .22), dip=(.03, 0, .10), push=(.03, 0, .12), clear=(.12, .04, .3), kv=(.05, -.05, .3), kvy=(.06, -.05, .3), kp_pitch=(1.0, 0, 3), kd_pitch=(.12, 0, .6), kp_roll=(1.0, 0, 3), kd_roll=(.12, 0, .6),
          lean=(.1, -.2, .6), sep=(.8, .4, 1.2), x=(0, -.08, .08), toe=(.1, 0, .5), arm=(.4, 0, 1.4), sweep=(.5, 0, 1.2), lean0=(.05, -.1, .3), ysweep=(1., 0, 1.3), kyaw=(.4, 0, 1.), soft=(.3, 0, .8))
SPACE = {k: (R0 if k == "run" else J0) for k in SKILLS}
GOAL = {"jump": 0, "leap": 0, "turn180": math.pi, "turn360": 2*math.pi, "backflip": 0}
_sims = {}


class Trial:
    """A standing robot that can be put back to the same moment again and again."""
    def __init__(self, size, seed):
        self.seed = seed; rng = np.random.default_rng(1000 + seed); e = 0 if seed == 0 else .04
        self.s = s = Sim(size, seed=seed, mass_error=e, stiffness_error=e*2.5, friction=float(rng.uniform(.75, 1.0)) if seed else .9, tune={"dyn": {k: [0]*26 for k in SKILLS}, "run_vmax": 9.})
        assert s.stand_up() == "stand"; s.run(.3); d = s.d
        self.keep = (d.qpos.copy(), d.qvel.copy(), d.qacc_warmstart.copy(), d.time, bytes(s.ctl.mem), s.q_cmd.copy(), s.lim.copy(), s.temp.copy(), s.q_used, s.tau.copy())
        self.com = float(d.subtree_com[1][2])

    def reset(self, skill, p, vmax=9.):
        s, d = self.s, self.s.d
        d.qpos[:], d.qvel[:], d.qacc_warmstart[:], d.time, mem, qc, lim, temp, s.q_used, tau = self.keep; d.xfrc_applied[:] = 0
        import ctypes; ctypes.memmove(s.ctl.mem, mem, len(mem)); s.q_cmd, s.lim, s.temp, s.tau = qc.copy(), lim.copy(), temp.copy(), tau.copy()
        s.rng = np.random.default_rng(7 + self.seed); s.ctl.cfg.dyn[SKILLS.index(skill)][:] = (list(map(float, p)) + [0]*26)[:26]; s.ctl.cfg.run_vmax = vmax; mujoco.mj_forward(s.m, d)
        if self.seed: s.run(.6 * float(s.rng.random()))         # the command never comes at the same moment of the balance sway
        return s


def feet_z(s): return min(s.d.geom(f"{a}_pad{i}").xpos[2] for a in "lr" for i in range(4))


def jump(size, seed, skill, p):
    T = _sims.get((size, seed)) or _sims.setdefault((size, seed), Trial(size, seed)); s = T.reset(skill, p); k = s.r.s
    x0 = s.pos; yaw0 = s.rpy[2]; yaw = 0; last = yaw0; top = 0; air = 0; bounce = 0; landed = False; clear = 0; hit = 0; tilt = 0; rot = 0; imax = 0; end = (7.5 if skill == "backflip" else 5.2) * math.sqrt(k); t0 = s.t; ok = s.ctl.command("jump", skill); assert ok
    pad0 = s.d.geom("l_pad0").xpos[2]
    while 0 <= s.t - t0 < end:
        s.step(); r = s.rpy; yaw += (r[2] - last + math.pi) % (2*math.pi) - math.pi; last = r[2]
        c = s.d.ncon == 0; imax = max(imax, s.i_bat)
        if c and not landed: air += s.CTRL_DT
        elif c: bounce += s.CTRL_DT
        elif air > .08 * math.sqrt(k): landed = True; hit = max(hit, float(s.d.sensordata[6:14].sum()) / (s.r.mass * 9.81))
        if c: clear = max(clear, feet_z(s) - pad0); top = max(top, s.d.subtree_com[1][2] - T.com)
        if c or skill != "backflip" or landed: tilt = max(tilt, abs(r[0]), abs(r[1]) if skill != "backflip" or landed else 0)
        rot += s.d.qvel[4] * s.CTRL_DT
        if s.ctl.state in ("falling", "fallen", "fault") or s.pos[2] < .5 * s.r.hip_z: break
    d = s.pos - x0; ok = s.ctl.state == "stand" and s.upright
    return dict(ok=bool(ok), t=(s.t - t0) / end, air=air, clear=clear / k, top=top / k, dx=d[0] / k, dy=d[1] / k, yaw=yaw, tilt=tilt, amps=imax, bounce=bounce / math.sqrt(k), hit=hit, rot=rot)


def run(size, seed, p, v, secs=6.0, stop=False, wz=0.):
    T = _sims.get((size, seed)) or _sims.setdefault((size, seed), Trial(size, seed)); s = T.reset("run", p, v); s.ctl.cfg.dyn[0][:] = ((load().get(size, {}).get("jump") or [v[0] for v in J0.values()]) + [0]*26)[:26]; k = s.r.s; q = math.sqrt(k); secs *= q
    x0 = s.pos; t0 = s.t; air = 0; tilt = 0; xs = []; n = 0; amps = 0; shake = 0
    while 0 <= s.t - t0 < secs + (4 * q if stop else 0):
        if n % 50 == 0 and s.t - t0 < secs: s.ctl.command("run", v, 0, wz)
        if n and stop and abs(s.t - t0 - secs) < .0011: s.ctl.command("stop")
        s.step(); n += 1; air += (s.d.ncon == 0) * s.CTRL_DT; tilt = max(tilt, abs(s.rpy[0]), abs(s.rpy[1])); shake += float(s.d.qvel[3]**2 + s.d.qvel[4]**2); xs.append((s.t - t0, *s.pos[:2])); amps = max(amps, s.i_bat)
        if s.ctl.state in ("falling", "fallen", "fault", "estop") or s.pos[2] < .5 * s.r.hip_z: break
    X = np.array(xs); dur = X[-1, 0]; h = X[X[:, 0] > min(.5 * secs, .6 * dur)]; h = h[h[:, 0] < secs + .01] if (h[:, 0] < secs).any() else h
    sp = float(np.hypot(h[-1, 1] - h[0, 1], h[-1, 2] - h[0, 2]) / max(h[-1, 0] - h[0, 0], .05))
    return dict(ok=bool(dur > secs - .01 and s.upright and (not stop or s.ctl.state == "stand")), t=dur / (secs + (4*q if stop else 0)), v=sp, air=air / dur, dx=float(X[-1, 1]), dy=float(X[-1, 2] - x0[1]), tilt=tilt, amps=amps, shake=math.sqrt(shake / max(n, 1)) * q, state=s.ctl.state)


def score(a):
    size, skill, seed, p, v = a
    try:
        if skill == "run":
            f, wz = CASES[seed % 5]; v *= f; o = run(size, seed, p, v, stop=True, wz=wz / math.sqrt(Robot_h[size] / 1.7)); q = math.sqrt(G_ * Robot_h[size]); 
            return 10 * o["t"] + (3 if o["ok"] else 0) + 6 * min(o["v"] / v, 1.05) * min(1, o["t"] * 2) + 4 * min(o["air"], .15) / .15 * o["t"] - (1.5 * abs(o["dy"]) / Robot_h[size] if not wz else 0) - 2 * o["tilt"] - 2.5 * o["shake"]
        o = jump(size, seed, skill, p); g = GOAL[skill]
        if skill == "backflip":            # first learn to turn; everything else counts only once it goes round
            w = min(max(-o["rot"], -1.) / 6.0, 1.); z = max(0., w - .6) / .4
            return 20 * w + 12 * min(o["top"], .4) * w + z * (6 * o["t"] + 14 * o["ok"] - 3 * abs(o["rot"] + 2 * math.pi) - 2 * o["tilt"] - 1.5 * abs(o["dx"]) - 2 * abs(o["dy"]) - abs(o["yaw"]) * o["ok"] - 6 * o["bounce"] - .25 * max(0, o["hit"] - 6))
        f = 6 * o["t"] + (8 if o["ok"] else 0) + 25 * min(o["clear"], .30) + 20 * min(o["top"], .30) + 4 * min(o["air"], .1) / .1 - 3 * o["tilt"] - 2 * abs(o["dy"]) - 14 * o["bounce"] - .7 * max(0, o["hit"] - 4)
        f -= 4 * abs(o["dx"] - (.45 if skill == "leap" else 0)) * (3 if skill == "leap" else 1)
        if g: f -= (34 if g > 4 else 9) * abs(o["yaw"] - g) / math.pi; f += 6 * (abs(o["yaw"] - g) < .35)
        else: f -= 2 * abs(o["yaw"])
        return f
    except Exception as e:
        return -20.


CASES = [(1., 0.), (1., .25), (.7, 0.), (.7, -.25), (.85, .2)]      # share of top speed, turn rate at full scale: what users can ask for
G_ = 9.81
Robot_h = {"mini": .425, "junior": .85, "human": 1.7}


def names(skill): return [k for k in SPACE[skill] if k != "_"]


def tune(size, skill, gens=60, pop=16, seeds=(0, 1, 2), v=None, start=None, sigma=.18, budget=None):
    import cma
    sp = SPACE[skill]; n = names(skill); lo, hi = (np.array([sp[k][i] for k in n], float) for i in (1, 2)); x0 = np.array([sp[k][0] for k in n], float) if start is None else np.array((list(start) + [0]*len(n))[:len(n)], float)
    es = cma.CMAEvolutionStrategy(np.clip((x0 - lo) / (hi - lo), .01, .99), sigma, dict(bounds=[0, 1], popsize=pop, verbose=-9, seed=3)); best = (-1e9, None); t0 = time.time()
    with mp.get_context("fork").Pool(mp.cpu_count()) as P:
        for g in range(gens):
            X = es.ask(); R = P.map(score, [(size, skill, s, lo + np.array(x) * (hi - lo), v) for x in X for s in seeds], 1)
            f = np.array(R).reshape(len(X), -1); f = f.mean(1) * .6 + f.min(1) * .4; es.tell(X, list(-f)); i = int(np.argmax(f))
            if f[i] > best[0]: best = (float(f[i]), lo + np.array(X[i]) * (hi - lo))
            if g % 10 == 0: print(g, round(best[0], 2), round(float(f.mean()), 2), f"{time.time()-t0:.0f}s", flush=True)
            if budget and time.time() - t0 > budget: break
    m = lo + np.clip(es.result.xfavorite, 0, 1) * (hi - lo); return best, m


# ---------------------------------------------------------------- getting up
# per key pose: s | hip pitch, knee, ankle, shoulder pitch, shoulder roll, elbow [deg]; both sides alike
UP0 = [[.7, 0, 10, -50, 0, 68, -5], [.8, -20, 40, -52, 0, 68, -84], [1.0, -80, 97, -53, -10, 68, -84], [.9, -90, 97, -53, -50, 35, -45], [.7, -80, 80, -50, -95, 10, -10], [.3, -104, 98, -50, -120, 8, 0], [.5, -90, 98, -52, -80, 8, -10]]
UP_LO, UP_HI = [.12, -104, 0, -54, -165, 2, -84], [1.6, 30, 98, 38, 58, 69, 0]
# rolling from the back to the front: s | left hip roll, hip pitch, knee, ankle, shoulder pitch, shoulder roll, elbow | right ...
ROLL0 = [[.6, 0, 0, 0, 0, -10, 5, 0, 0, 0, 0, 0, -10, 5, 0], [.6, -15, -60, 40, 0, -90, -3, 0, 0, 0, 0, 0, -20, 0, 0], [.8, -20, -40, 30, 0, -120, -3, 0, 10, 10, 0, 0, 0, 0, 0], [.7, 0, 0, 5, 0, 10, 5, -20, 0, 0, 5, 0, 10, 5, -20]]
RL_LO = [.12] + [-19, -100, 0, -54, -165, -3, -84]*2; RL_HI = [1.4] + [38, 38, 98, 38, 58, 68, 0]*2
_lie = {}


def lying(size, seed, front):
    """A robot that was standing, got pushed over and has just hit the floor: the moment it decides to get up."""
    key = (size, seed, front)
    if key not in _lie:
        rng = np.random.default_rng(500 + seed); e = .04 if seed else 0; s = Sim(size, seed=seed, mass_error=e, stiffness_error=2.5*e, friction=float(rng.uniform(.75, 1.)) if seed else .9); d = s.d; k = s.r.s; s.stand_up(); s.ctl.command("auto_up", 0)
        a = (0 if front else math.pi) + (rng.uniform(-.5, .5) if seed else 0); J = s.r.mass * math.sqrt(9.81 * k) * .55 * (1 + .3 * rng.random())
        s.push_trunk((J * math.cos(a), J * math.sin(a))); t = s.t
        while s.ctl.state != "fallen" and s.t - t < 6: s.step()
        assert s.ctl.state == "fallen", s.ctl.state
        s.push = None; _lie[key] = s, (d.qpos.copy(), d.qvel.copy(), d.qacc_warmstart.copy(), d.time, bytes(s.ctl.mem), s.q_cmd.copy(), s.lim.copy(), s.temp.copy(), s.q_used, s.tau.copy())
    s, keep = _lie[key]; d = s.d
    d.qpos[:], d.qvel[:], d.qacc_warmstart[:], d.time, mem, qc, lim, temp, s.q_used, tau = keep
    import ctypes; ctypes.memmove(s.ctl.mem, mem, len(mem)); s.q_cmd, s.lim, s.temp, s.tau = qc.copy(), lim.copy(), temp.copy(), tau.copy(); s.rng = np.random.default_rng(7 + seed); mujoco.mj_forward(s.m, d); return s


def up_table(x):
    x = np.asarray(x, float); return [[r[0], 0, *np.radians(r[1:]), 0, *np.radians(r[1:])] for r in x[:49].reshape(7, 7)], float(x[49])
def roll_table(x): return [[r[0], *np.radians(r[1:])] for r in np.asarray(x, float).reshape(4, 15)]


def getup(size, seed, up, roll=None, cb=None):
    """up = 50 numbers, roll = 60 numbers or None to start on the front."""
    s = lying(size, seed, roll is None); c = s.ctl.cfg; T, c.t_getup = up_table(up); k = s.r.s; q = math.sqrt(k)
    for i, r in enumerate(T): c.getup[i][:] = r
    if roll is not None:
        for i, r in enumerate(roll_table(roll)): c.roll[i][:] = r
    ok = s.ctl.command("getup"); assert ok; t0 = s.t; end = 16 * q; W = s.r.mass * 9.81; hist = []; amps = 0; feet = [s.m.body(f"{a}_foot").id for a in "lr"]; stood = 0
    while 0 <= s.t - t0 < end:
        s.step(); amps = max(amps, s.i_bat)
        if cb: cb(s)
        if s.n % 10 == 0:
            R = s.d.xmat[1].reshape(3, 3); c0 = s.d.subtree_com[1]; f = (s.d.xpos[feet[0]] + s.d.xpos[feet[1]]) / 2; load = min(1., float(s.d.sensordata[6:14].sum()) / W)
            hist.append((R[2, 2], c0[2] / k, load, math.hypot(c0[0] - f[0], c0[1] - f[1]) / k, -R[2, 0], R[2, 1]))
        if s.ctl.state in ("falling", "fallen", "fault", "estop"): break
        if s.ctl.state == "stand":
            stood += s.CTRL_DT
            if stood > 2.0 * q: break
    H = np.array(hist); ok = s.ctl.state == "stand" and s.upright and stood > 2.0 * q - .01
    return dict(ok=bool(ok), t=s.t - t0, H=H, stood=stood / q, state=s.ctl.state, amps=amps, front=float(s.d.xmat[1].reshape(3, 3)[2, 0]))


def score_up(a):
    size, seed, x, roll = a
    try:
        if roll == "roll":                     # rolling over alone: end flat on the front, arms and legs quiet
            s = lying(size, seed, False); o = getup(size, seed, [v for r in UP0 for v in r] + [1.2], x); H = o["H"]; f = H[:, 4]         # +1 = on the front
            n = int(sum(r[0] for r in np.reshape(x, (4, 15))) * math.sqrt(s.r.s) / .02); e = H[min(n, len(H) - 1)]
            return 10 * e[4] + 4 * max(f[:n + 1]) - 1.5 * sum(r[0] for r in np.reshape(x, (4, 15))) - 3 * abs(e[5])
        o = getup(size, seed, x, roll); H = o["H"]; e = H[-10:].mean(0); q = np.asarray(x)
        return 10 * o["ok"] + 3 * min(o["stood"], 2) + 3 * (e[0] + 1) + 4 * min(e[1] / .9, 1) * max(0, e[0]) + 5 * max(0, 1 - e[3] / .7) + 2 * e[2] * max(0, e[0]) - 1.0 * o["t"] / math.sqrt({"mini": .25, "junior": .5, "human": 1.}[size]) - .01 * max(0, o["amps"] - 60)
    except Exception: return -20.


def tune_up(size, start, what="up", gens=200, pop=20, seeds=(0, 1), sigma=.15, budget=600):
    import cma
    if what == "up": lo, hi = np.array(UP_LO*7 + [.6]), np.array(UP_HI*7 + [2.2])
    else: lo, hi = np.array(RL_LO*4), np.array(RL_HI*4)
    lo, hi = lo.astype(float), hi.astype(float); x0 = np.clip((np.array(start, float) - lo) / (hi - lo), .02, .98)
    es = cma.CMAEvolutionStrategy(x0, sigma, dict(bounds=[0, 1], popsize=pop, verbose=-9, seed=4, CMA_diagonal=30)); best = (-1e9, None); t0 = time.time()
    with mp.get_context("fork").Pool(mp.cpu_count()) as P:
        for g in range(gens):
            X = es.ask(); R = P.map(score_up, [(size, s, lo + np.array(x) * (hi - lo), "roll" if what == "roll" else None) for x in X for s in seeds], 1)
            f = np.array(R).reshape(len(X), -1); f = f.mean(1) * .6 + f.min(1) * .4; es.tell(X, list(-f)); i = int(np.argmax(f))
            if f[i] > best[0]: best = (float(f[i]), lo + np.array(X[i]) * (hi - lo))
            if g % 10 == 0: print(g, round(best[0], 2), round(float(f.mean()), 2), f"{time.time()-t0:.0f}s", flush=True)
            if time.time() - t0 > budget: break
    return best, lo + np.clip(es.result.xfavorite, 0, 1) * (hi - lo)


# ---------------------------------------------------------------- backflip
FL = dict(t_crouch=(.8, .4, 1.4), arm_back=(.35, 0, 2.), arm_lead=(.08, 0, .4), lead=(1., .3, 2.), speed=(1., .85, 1.15), force=(1., 0, 1.6), land_force=(1., 0, 1.6), t_rise=(1., .6, 2.))      # arm_back, arm_lead: pitch and rate feedback at the ankles
FN, FO = 12, 4          # correction nodes in time x joints (hip, knee, ankle, shoulder)


def flip_table(size, plan, x):
    """Joint references for the firmware from the planned motion, led by the lag of the joint controllers and corrected by x."""
    k = {"mini": .25, "junior": .5, "human": 1.}[size]; h = dict(zip(FL, x)); T = np.cumsum([0, *plan["T"]]); t, q, v = [], [], []
    for i in range(4): n = len(plan["q"][i]); t += list(T[i] + (T[i+1] - T[i]) * np.arange(n) / (n - 1))[0 if i == 0 else 1:]; q += plan["q"][i][0 if i == 0 else 1:]; v += plan["v"][i][0 if i == 0 else 1:]
    t, q, v = np.array(t), np.array(q), np.array(v); lag = (.018 * (k / .2) ** .25 + .003) * h["lead"]; te = T[4]; g = np.linspace(0, te, 72); o = np.zeros((72, 6)); o[:, 0] = np.interp(g, t, q[:, 2])
    for j in range(5): o[:, j + 1] = np.interp(g, t, q[:, 3 + j] + lag * v[:, 3 + j])
    st = (.07 if size == "mini" else .05) * h["force"]; tu = np.concatenate([T[i] + (T[i+1] - T[i]) * (np.arange(len(plan["u"][i])) + .5) / len(plan["u"][i]) for i in range(4)]); u = np.concatenate([np.array(plan["u"][i]) * (h["land_force"] / max(h["force"], .01) if i == 3 else 1) for i in range(4)])
    for j in range(5): o[:, j + 1] += st * np.interp(g, tu, u[:, j])         # position error that makes the joint controller give the planned torque
    c = np.array(x[len(FL):]).reshape(FN, FO); nodes = np.linspace(.2 * T[3], te, FN)
    for j in range(FO): o[:, j + 1] += np.interp(g, nodes, c[:, j], left=0)
    return o, te / h["speed"], T[3] / h["speed"], h["t_rise"], [h[a] if a in h else SPACE["jump"][a][0] for a in names("jump")]


def flip_jump(size, seed, plan, x):
    T = _sims.get((size, seed)) or _sims.setdefault((size, seed), Trial(size, seed)); o, te, tt, rise, p = flip_table(size, plan, x); c = T.s.ctl.cfg; c.t_flip, c.t_touch = te, tt
    for i, r in enumerate(o): c.flip[i][:] = list(map(float, r))
    return jump(size, seed, "backflip", p)


def score_flip(a):
    size, seed, plan, x = a
    try: o = flip_jump(size, seed, plan, x)
    except Exception: return -20.
    w = min(max(-o["rot"], -1.) / 6.0, 1.); z = min(1., max(0., -o["rot"] - 3.9) / 1.)
    return 20 * w + z * (8 * o["t"] + 16 * o["ok"] - 2 * abs(o["rot"] + 2 * math.pi) - 1.5 * o["tilt"] - abs(o["dy"]) - abs(o["yaw"]) * o["ok"] - .15 * max(0, o["hit"] - 8)) - .3 * float(np.abs(x[len(FL):]).mean())


def recover(size, seed):
    """Knocked over from any side while standing; gets up without being told. Time from lying still to standing."""
    rng = np.random.default_rng(900 + seed); s = Sim(size, seed=seed, mass_error=.04, stiffness_error=.1, friction=float(rng.uniform(.75, 1.))); q = math.sqrt(s.r.s); s.stand_up(); s.run(rng.uniform(0, 1))
    a = seed * 2 * math.pi / 30 + rng.uniform(-.1, .1); J = s.r.mass * math.sqrt(9.81 * s.r.s) * rng.uniform(.5, .75); s.push_trunk((J * math.cos(a), J * math.sin(a))); t0 = s.t; down = None; falls = 0; was = ""
    while s.t - t0 < 25 * q:
        s.step(); st = s.ctl.state; falls += st == "falling" and was != st; was = st
        if st == "fallen" and down is None: down = s.t
        if down and st == "stand":
            s.run(1.5 * q)
            if s.ctl.state == "stand" and s.upright: return dict(ok=True, t=s.t - down - 1.5 * q, falls=falls)
    return dict(ok=False)


# ---------------------------------------------------------------- acceptance
def load(): return json.loads(FILE.read_text()) if FILE.exists() else {s: {} for s in ("mini", "junior", "human")}


def store(size, skill, x, **more):
    """Keep a set of numbers as the size's parameters. It is offered to users only after `test` approves it."""
    a = load(); d = a.setdefault(size, {}); r = lambda v: [round(float(q), 5) for q in v]
    if skill == "up": T, d["t_getup"] = up_table(x); d["getup"] = [r(v) for v in T]
    elif skill == "flip":
        plan, x = x; o, d["t_flip"], d["t_touch"], _, p = flip_table(size, plan, x); d["flip"] = [r(v) for v in o]; d["backflip"] = r(p)
    elif skill == "roll": d["roll"] = [r(v) for v in roll_table(x)]
    else: d[skill] = r(x)
    d.update(more); FILE.write_text(json.dumps(a, indent=1) + "\n")


def accept(a):
    """One acceptance trial of the shipped parameters: other seeds than the search used, so nothing is tested on what it was tuned on."""
    size, skill, seed = a; seed += 100; cfg = load()[size]
    try:
        if skill == "run": f, wz = CASES[seed % 5]; o = run(size, seed, cfg["run"], f * cfg["run_vmax"], secs=8, stop=True, wz=wz / math.sqrt(Robot_h[size] / 1.7)); return dict(ok=o["ok"], v=o["v"], top_speed=o["v"] if f == 1 else None, air=o["air"], amps=o["amps"])
        if skill in ("getup", "getup_back"):
            flat = [v for r in cfg["getup"] for v in (r[0], *np.degrees(r[2:5]), *np.degrees(r[5:8]))] + [cfg["t_getup"]]
            o = getup(size, seed, flat, None if skill == "getup" else [v for r in cfg["roll"] for v in (r[0], *np.degrees(r[1:]))]); return dict(ok=o["ok"], t=o["t"], amps=o["amps"])
        if skill == "recover": return recover(size, seed - 100)
        if skill == "carry":
            from .workcell import main as job
            ok, j = job(size, {"mini": .1, "junior": 1., "human": 5.}[size], seed, say=lambda *_: None, mass_error=.04, stiffness_error=.1); return dict(ok=ok, t=j.s.t)
        if skill == "backflip":
            T = _sims.get((size, seed)) or _sims.setdefault((size, seed), Trial(size, seed)); c = T.s.ctl.cfg; c.t_flip, c.t_touch = cfg["t_flip"], cfg["t_touch"]
            for i, r in enumerate(cfg["flip"]): c.flip[i][:] = r
        o = jump(size, seed, skill, cfg[skill]); g = GOAL[skill]
        return dict(ok=o["ok"] and o["clear"] > .015 and (not g or abs(o["yaw"] - g) < .5) and (skill != "leap" or o["dx"] > .12) and (skill != "backflip" or o["rot"] < -5.7), clear=o["clear"], air=o["air"], dx=o["dx"], yaw=math.degrees(o["yaw"]), hit=o["hit"], rot=math.degrees(o["rot"]), amps=o["amps"])
    except Exception as e: return dict(ok=False, error=repr(e))


def test(n=30, sizes=("mini", "junior", "human"), only=()):
    out = OUT / "athletics.json"; a, rep = load(), json.loads(out.read_text()) if out.exists() else {}
    with mp.get_context("fork").Pool(mp.cpu_count()) as P:
        for s in sizes:
            d = a[s]; rep[s] = rep.get(s, {}) if only else {}; ks = [k for k in SKILLS if k in d or (k == "backflip" and "flip" in d)] + (["getup"] if "getup" in d else []) + (["getup_back"] if "roll" in d and "getup" in d else []) + (["recover"] if "getup" in d else []) + ["carry"]
            for k in (k for k in ks if not only or k in only):
                m = 10 if k == "carry" else n; R = P.map(accept, [(s, k, i) for i in range(m)], 1); good = [r for r in R if r["ok"]]
                rep[s][k] = dict(passed=len(good), trials=m, **{q: round(float(np.mean([r[q] for r in good if r[q] is not None] or [0])), 3) for q in (good[0] if good else {}) if q != "ok"}, worst_amps=round(max((float(r.get("amps", 0)) for r in R)), 1))
                print(s, k, rep[s][k], flush=True)
            if rep[s].get("run", {}).get("passed"): d["run_speed"] = rep[s]["run"]["top_speed"]
            d["approved"] = [k for k, v in rep[s].items() if k != "recover" and v["passed"] >= math.ceil(v["trials"] * 29 / 30)]
            if rep[s].get("recover", {}).get("passed", 0) >= 29: d["approved"] += [k for k in ("getup", "getup_back") if k in rep[s] and k not in d["approved"]]      # it tries again if the first attempt fails
            FILE.write_text(json.dumps(a, indent=1) + "\n")
    out.write_text(json.dumps(rep, indent=1) + "\n"); return rep


def main():
    a = sys.argv[1:]
    if a[:1] == ["test"]: Z = ("mini", "junior", "human"); test(sizes=[x for x in a[1:] if x in Z] or Z, only=[x for x in a[1:] if x not in Z]); return
    if a[:1] != ["tune"] or len(a) < 3: print(__doc__); return
    size, skill, secs = a[1], a[2], float(a[3]) if len(a) > 3 else 600
    if skill in ("up", "roll"): b, _ = tune_up(size, [v for r in (UP0 if skill == "up" else ROLL0) for v in r] + ([1.2] if skill == "up" else []), skill, budget=secs); store(size, skill, b[1])
    else:
        v = float(a[4]) if skill == "run" else None; b, m = tune(size, skill, 999, v=v, budget=secs); store(size, skill, m, **({"run_vmax": v} if v else {}))
    print("score", b[0], "- now run: python -m xivix.gen_config && python -m xivix.athletics test", size)


if __name__ == "__main__": main()
