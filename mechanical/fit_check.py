#!/usr/bin/env python3
"""Packaging check: every actuator, the board and the battery against each other and against the outer shells."""
import json, sys
from itertools import combinations
from pathlib import Path
import numpy as np, trimesh, cadquery as cq
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "python"))
from xivix.model import Robot, SIZES
SHELL = {"hip_yaw": "pelvis", "hip_pitch": "l_thigh", "knee": "l_thigh", "ankle_pitch": "l_shin", "shoulder_pitch": "torso", "shoulder_roll": "l_pauldron", "shoulder_yaw": "l_upper_arm", "elbow": "l_forearm", "head_pitch": "head", "brain_board": "torso", "battery": "torso"}


def check(size):
    c = json.loads((HERE / f"generated/cad_{size}.json").read_text()); r = Robot(size); T = r.fk(); A = c["actuators"]; box = {}
    for k, a in A.items(): lo, hi = np.array(a["lo"])/1000, np.array(a["hi"])/1000; o = T[a["link"]][:3, 3]; box[k] = (lo + o, hi + o, k)
    clash = []
    for a, b in combinations(box.values(), 2):
        d = np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])
        if (d > 2e-4).all(): clash.append(dict(a=a[2], b=b[2], overlap_mm=[round(float(x)*1000, 1) for x in d]))
    out = {}
    for k, a in A.items():
        key = k[2:] if k[:2] in ("l_", "r_") else k
        if key not in SHELL or k.startswith("r_"): continue
        v, f = cq.importers.importStep(str(HERE / f"generated/step/{size}_{SHELL[key].removeprefix('l_')}.step")).val().tessellate(.2); hull = trimesh.Trimesh([p.toTuple() for p in v], f).convex_hull; lo, hi = np.array(a["lo"]), np.array(a["hi"]); g = np.stack(np.meshgrid(*[np.linspace(l, h, 9) for l, h in zip(lo, hi)]), -1).reshape(-1, 3)
        if r.sz["bus"] == "can" and key not in ("brain_board", "battery"):      # joint modules are round: ignore the box corners
            ax = int(np.argmin(hi - lo)); q = [i for i in range(3) if i != ax]; mid = (lo + hi)/2; g = g[np.linalg.norm((g - mid)[:, q], axis=1) <= (hi - lo)[q].max()/2 + 1e-6]
        out[k] = round(float(hull.contains(g).mean()), 3)
    return dict(clashes=clash, inside_shell=out)


if __name__ == "__main__":
    res = {s: check(s) for s in SIZES}; (HERE / "generated/fit.json").write_text(json.dumps(res, indent=1))
    for s, r in res.items(): print(s, "clashes:", r["clashes"] or "none"); print("   ", r["inside_shell"])
