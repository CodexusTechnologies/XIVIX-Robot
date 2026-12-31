#!/usr/bin/env python3
"""Films physics runs with the real robot model. No titles, no captions: just the robot.

    python3 tools/film.py out.mp4 [scene ...]        needs ffmpeg, node, playwright and a Chrome (XIVIX_CHROME)
Every movement on screen is a MuJoCo run of the firmware control core, shown at real speed.
"""
import base64, math, os, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "python"))
from xivix import athletics as A
from xivix.sim import Sim
FPS = 30; D = math.radians


class Rec:
    def __init__(self, tote=False): self.f, self.b, self.n, self.tote, self.on = [], [], 0, tote, True
    def __call__(self, s):
        if s.t < getattr(self, "t", -1e9): self.n = 0
        if self.on and self.n * s.CTRL_DT * FPS >= len(self.f):
            self.f.append([round(float(v), 5) for v in (*s.d.qpos[:7], *s.d.qpos[s.qi])])
            if self.tote: b = s.d.body("tote"); self.b.append([round(float(v), 5) for v in (*b.xpos, *b.xquat)])
        if self.on: self.n += 1
    def scene(self, size, cam, **kw): return dict(size=size, fps=FPS, frames=self.f, cam=cam, **(dict(tote=self.b) if self.tote else {}), **kw)


def standing(size, seed=1): s = Sim(size, seed=seed); s.stand_up(); s.run(.3); return s


def jumps(size, names, cam):
    s, r = standing(size), Rec(); q = math.sqrt(s.r.s); s.run(.4*q, r)
    for n in names:
        assert s.ctl.command("jump", n), n
        while True:
            s.run(.02, r)
            if s.ctl.state == "stand": break
            assert s.ctl.state in ("jump", "getup"), (n, s.ctl.state)
        s.run(.35*q, r)
    return r.scene(size, cam)


def running(size, cam, secs=5.):
    s, r = standing(size), Rec(); v = A.load()[size]["run_vmax"]; q = math.sqrt(s.r.s); t0 = s.t; s.run(.3*q, r); n = 0
    while s.t - t0 < secs*q: s.ctl.command("run", v); s.run(.1, r)
    s.ctl.command("stop")
    while s.ctl.state == "run": s.run(.02, r)
    s.run(1.2*q, r); assert s.upright; return r.scene(size, cam)


def knocked(size, cam, angle, seed=2):
    """Pushed over while standing. Nobody tells it to get up."""
    s, r = standing(size, seed), Rec(); s.run(.5, r); a = D(angle); J = s.r.mass * math.sqrt(9.81 * s.r.s) * .6; s.push_trunk((J * math.cos(a), J * math.sin(a))); t0 = s.t; down = False
    while s.t - t0 < 20 and not (down and s.ctl.state == "stand"): s.run(.02, r); down |= s.ctl.state == "fallen"
    assert s.ctl.state == "stand"; s.run(1.1, r); return r.scene(size, cam)


def carrying(size, cam, kg=5.):
    from xivix.workcell import Job; r = Rec(True); j = Job(size, kg, 0); s = j.s; k = j.k; s.stand_up(); j.go(.22, 0, 0); s.run(.2); j.cb = r
    assert j.box("pick") and j.go(-.13, 0, 0, tol=(.06, .06, .06), again=0) and j.go(-.13, 0, math.pi/2, tol=(.06, .06, .06), again=0)
    r.f, r.b = r.f[:24*FPS], r.b[:24*FPS]; return r.scene(size, cam, stands=[[.62*k, 0, .86*k], [.62*k, 1.6*k, .86*k]])


def gesture(size, name, cam):
    s, r = standing(size), Rec(); s.run(.2, r); s.ctl.command("gesture", name)
    while True:
        s.run(.02, r)
        if s.ctl.state == "stand": break
    s.run(.3, r); return r.scene(size, cam)


def cam(az, el, d, up=.86, spin=0., ease=.1): return dict(az=D(az), el=D(el), d=d, up=up, spin=D(spin), ease=ease)
SCENES = dict(
    run=lambda: running("human", cam(-62, 5, 4.3, .84, 6)),
    backflip=lambda: jumps("human", ["backflip"], cam(-55, 3, 4.4, .92)),
    turn180=lambda: jumps("human", ["turn180"], cam(-25, 4, 4.4, .92)),
    leap=lambda: jumps("human", ["leap", "leap"], cam(-65, 4, 4.5, .88)),
    front=lambda: knocked("human", cam(-60, 10, 4.6, .62), 0),
    back=lambda: knocked("human", cam(-60, 10, 4.6, .62), 180),
    carry=lambda: carrying("human", cam(-42, 9, 4.8, .82, .5)),
    hello=lambda: gesture("human", "ayubowan", cam(-18, 4, 3.8, .92)))


def main():
    out = Path(sys.argv[1]).resolve(); names = sys.argv[2:] or list(SCENES); W, H = 1280, 720; tmp = Path(tempfile.mkdtemp())
    from playwright.sync_api import sync_playwright
    srv = subprocess.Popen(["npx", "vite", "--port", "5197", "--strictPort"], cwd=ROOT / "dashboard", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        with sync_playwright() as w:
            exe = os.environ.get("XIVIX_CHROME"); b = w.chromium.launch(**({"executable_path": exe} if exe else {}), args=["--no-sandbox", "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
            for i, n in enumerate(names):
                f = out.with_name(f"{out.stem}_{n}.mp4")
                if f.exists() and len(names) > 1: print(n, "kept", flush=True); continue
                sc = SCENES[n](); print(n, len(sc["frames"]) / FPS, "s", flush=True)
                g = b.new_page(viewport=dict(width=W, height=H)); g.on("pageerror", lambda e: print("page:", e))
                for _ in range(40):
                    try: g.goto("http://localhost:5197/film/"); break
                    except Exception: __import__("time").sleep(.5)
                g.wait_for_function("window.ready"); N = g.evaluate("s => load(s)", sc)
                ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg", "-framerate", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", str(tmp / "s.mp4")], stdin=subprocess.PIPE)
                for k in range(N): ff.stdin.write(base64.b64decode(g.evaluate("i => draw(i)", k).split(",")[1]))
                ff.stdin.close(); assert ff.wait() == 0; (tmp / "s.mp4").replace(f) if tmp.stat().st_dev == f.parent.stat().st_dev else subprocess.run(["mv", tmp / "s.mp4", f], check=True); g.close()
            b.close()
    finally: srv.terminate()
    lst = tmp / "l.txt"; lst.write_text("".join(f"file '{out.with_name(f'{out.stem}_{n}.mp4')}'\n" for n in names)); subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", str(out)], check=True); print("wrote", out)


if __name__ == "__main__": main()
