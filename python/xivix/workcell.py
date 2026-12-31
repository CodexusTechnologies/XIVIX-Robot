"""A small factory job in MuJoCo: walk to a stand, pick up a tote, carry it to a second stand and put it down.

    python -m xivix.workcell [size] [kg]

The tote is a free rigid body. Nothing glues it to the hands: it is held by the friction of the
rubber palm pads (0.9) and by its rim resting on
the thumbs, as a person holds it. Sizes scale with the robot (Human: 400 x 300 mm tote).
"""
import math, sys
import numpy as np
from .sim import Sim


def scene(k, kg, a=(.62, 0), b=(.62, 1.6), z=.86):
    """Tote with a rim, on stand A; stand B is empty. Positions in full-scale metres."""
    f = lambda *v: " ".join(f"{x*k:.5g}" for x in v)
    con = 'contype="5" conaffinity="7" friction="0.9 0.01 0.0001"'
    stand = lambda n, p: f'<geom name="{n}" type="box" size="{f(.12, .15, .015)}" pos="{f(p[0], p[1], z - .125)}" {con} rgba=".30 .33 .38 1"/><geom type="box" size="{f(.04, .10, (z - .14)/2)}" pos="{f(p[0] + .06, p[1], (z - .14)/2)}" {con} rgba=".30 .33 .38 1"/>'
    parts = [((.15, .20, .008), (0, 0, -.102)), ((.15, .006, .11), (0, .194, 0)), ((.15, .006, .11), (0, -.194, 0)), ((.006, .19, .11), (.144, 0, 0)), ((.006, .19, .11), (-.144, 0, 0)), ((.15, .025, .008), (0, .218, .092)), ((.15, .025, .008), (0, -.218, .092))]
    tote = "".join(f'<geom type="box" size="{f(*s)}" pos="{f(*p)}" mass="0" {con} rgba=".10 .45 .75 1"/>' for s, p in parts)
    I = [kg * k*k * (p*p + q*q) / 12 for p, q in ((.40, .22), (.30, .22), (.30, .40))]
    return f'{stand("stand_a", a)}{stand("stand_b", b)}<body name="tote" pos="{f(a[0], a[1], z + .001)}"><freejoint/><inertial pos="0 0 {-.04*k:.5g}" mass="{kg}" diaginertia="{I[0]:.5g} {I[1]:.5g} {I[2]:.5g}"/>{tote}</body>'


class Job:
    def __init__(self, size="human", kg=5., seed=0, z=.86, **kw):
        k = {"mini": .25, "junior": .5, "human": 1.}[size]; self.k, self.z, self.kg = k, z, kg; self.q = math.sqrt(k); self.cb = None; self.carrying = False
        self.s = Sim(size, seed=seed, extra=scene(k, kg, z=z), **kw); self.log = []

    def tote(self): b = self.s.d.body("tote"); return b.xpos.copy(), b.xmat.reshape(3, 3)[2, 2]

    def steps(self, n):
        for _ in range(n):
            self.s.step()
            if self.cb: self.cb(self.s)

    def wait(self, state="stand", secs=8.):
        t = self.s.t
        while self.s.t - t < secs * self.q:
            self.steps(10)
            if self.s.ctl.state == state: return True
            if self.s.ctl.state in ("falling", "fallen", "fault"): return False
        return False

    def where(self): d = self.s.d; return (d.body("l_foot").xpos[:2] + d.body("r_foot").xpos[:2]) / 2      # between the feet: free of the walking sway

    def go(self, x, y, yaw, tol=(.015, .02, .03), secs=60., again=3):
        """Drive the trunk to a floor pose with small closed-loop walk commands, as an operator or a camera would."""
        s, k = self.s, self.k; t = s.t; vm = .2 * k / (.8 * self.q); ga = .45 / (.6 if self.carrying else 1)
        while s.t - t < secs * self.q:
            r = s.rpy; e = np.array([x*k, y*k]) - self.where(); c, n = math.cos(r[2]), math.sin(r[2]); fx, fy = c*e[0] + n*e[1], -n*e[0] + c*e[1]; w = (yaw - r[2] + math.pi) % (2*math.pi) - math.pi
            if abs(fx) < tol[0]*k and abs(fy) < tol[1]*k and abs(w) < tol[2]: break
            v = [np.clip(ga*fx/self.q, -.5*vm, .8*vm), np.clip(.6*ga*fy/self.q, -.25*vm, .25*vm), np.clip(.5*w/self.q, -.25/self.q, .25/self.q)]
            s.ctl.command("walk", *map(float, v)); self.steps(50)
            if s.ctl.state not in ("stand", "walk"): return False
        s.ctl.command("stop")
        if not self.wait(): return False
        e = np.array([x*k, y*k]) - self.where()                     # settled: correct what the last steps added
        return True if again == 0 or np.hypot(*e) < 1.2*tol[0]*k and abs((yaw - s.rpy[2] + math.pi) % (2*math.pi) - math.pi) < 1.5*tol[2] else self.go(x, y, yaw, tol, secs, again - 1)

    def box(self, what):
        if not self.s.ctl.command(what, .20*self.k, self.z*self.k): return False
        self.carrying = what == "pick"; self.steps(int((4.5 if what == "pick" else 4.6) * self.q / .002)); return True


def main(size="human", kg=5., seed=0, cb=None, z=.86, say=print, **kw):
    j = Job(size, kg, seed, z, **kw); s = j.s; k = j.k; assert s.stand_up() == "stand"; j.cb = cb; q0 = s.pos
    note = lambda n, ok: (say(f"  {n:22s} {'ok' if ok else 'FAILED'}  t {s.t:6.1f} s  tote {np.round(j.tote()[0]/k, 3)}  {s.ctl.state} faults {s.ctl.o.faults:#x}"), ok)[1]
    x0 = .62 - .40
    ok = note("walk to stand A", j.go(x0, 0, 0)) and note("pick", j.box("pick")) and note("lifted", j.tote()[0][2] > (z + .05) * k)
    ok = ok and note("step back", j.go(x0 - .35, 0, 0, tol=(.06, .06, .06), again=0)) and note("turn", j.go(x0 - .35, 0, math.pi/2, tol=(.06, .06, .06), again=0)) and note("carry", j.go(x0 - .35, 1.6, math.pi/2, tol=(.06, .06, .06), again=0)) and note("turn back", j.go(x0 - .35, 1.6, 0, tol=(.06, .06, .06), again=0)) and note("to stand B", j.go(x0 + .05, 1.6, 0)) and note("place", j.box("place"))
    p, up = j.tote(); ok = ok and note("on stand B", abs(p[2] - z*k) < .02*k and abs(p[1] - 1.6*k) < .09*k and up > .99) and note("walk away", j.go(x0 - .3, 1.6, 0))
    return ok, j


if __name__ == "__main__":
    a = sys.argv[1:]; size = a[0] if a else "human"
    ok, _ = main(size, float(a[1]) if len(a) > 1 else {"mini": .1, "junior": 1., "human": 5.}[size]); print("job", "done" if ok else "failed"); sys.exit(not ok)
