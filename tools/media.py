#!/usr/bin/env python3
"""Regenerates the pictures used in the documentation from the CAD and the simulation."""
import sys
from pathlib import Path
import numpy as np
from PIL import Image
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "python")); OUT = ROOT / "docs/images"
from xivix.render import pose, shot
from xivix.sim import Sim
Q = {"l_shoulder_roll": .06, "r_shoulder_roll": -.06, "l_elbow": -.14, "r_elbow": -.14, "head_yaw": .12, "l_hip_roll": .04, "r_hip_roll": -.04, "l_ankle_roll": -.04, "r_ankle_roll": .04}


def black(im): a = im.astype(int); return im


tiles = []
for n in ("mini", "junior", "human"):
    s = Sim(n, meshes=True); s.m.vis.headlight.ambient[:] = .10; s.m.tex_data[:] = (s.m.tex_data * .25).astype(np.uint8); pose(s, Q); im = shot(s, 700, 1050, az=158, el=-5, dist=1.62, floor=False); tiles.append(im); Image.fromarray(im).save(OUT / f"xivix_{n}.png", optimize=True)
    if n == "human": Image.fromarray(np.hstack([shot(s, 520, 1000, az=a, el=-4, floor=False) for a in (180, 90, 0)])).save(OUT / "xivix_views.png", optimize=True)
Image.fromarray(np.hstack(tiles)).save(OUT / "xivix_family.png", optimize=True)
s = Sim("mini", meshes=True, seed=1); s.stand_up(); fr = []
def grab(q):
    if q.n % 40 == 0: fr.append(Image.fromarray(shot(q, 420, 420, az=140, el=-12, dist=1.9, target=(q.pos[0], q.pos[1], .165))))
s.ctl.command("gesture", "ayubowan"); s.run(4.5, grab); s.walk(.07, 0, .12, 5, grab); s.ctl.command("stop"); s.run(1, grab)
fr = [f.quantize(96, dither=Image.Dither.NONE) for f in fr]; fr[0].save(OUT / "xivix_mini_walk.gif", save_all=True, append_images=fr[1:], duration=80, loop=0, optimize=True)
