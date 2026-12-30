#!/usr/bin/env python3
"""Regenerates the walking animation from the simulation. Still pictures come from tools/studio.py."""
import sys
from pathlib import Path
from PIL import Image
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "python")); OUT = ROOT / "docs/images"
from xivix.render import shot
from xivix.sim import Sim
s = Sim("mini", meshes=True, seed=1); s.stand_up(); fr = []
def grab(q):
    if q.n % 40 == 0: fr.append(Image.fromarray(shot(q, 420, 420, az=140, el=-12, dist=1.9, target=(q.pos[0], q.pos[1], .165))))
s.ctl.command("gesture", "ayubowan"); s.run(4.5, grab); s.walk(.07, 0, .12, 5, grab); s.ctl.command("stop"); s.run(1, grab)
fr = [f.quantize(96, dither=Image.Dither.NONE) for f in fr]; fr[0].save(OUT / "xivix_mini_walk.gif", save_all=True, append_images=fr[1:], duration=80, loop=0, optimize=True)
