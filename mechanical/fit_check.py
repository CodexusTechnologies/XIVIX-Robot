#!/usr/bin/env python3
"""Packaging and motion check.

1. Every motor, the board and the battery against each other (boxes, straight pose).
2. How much of each lies inside the shared exterior (computed by the CAD build, exact solids).
3. Armour against armour while the joints move: the poses the robot really uses, and how far each joint goes alone.
4. The three exteriors are the same mesh times the scale."""
import json, math, sys
from itertools import combinations
from pathlib import Path
import numpy as np, trimesh, manifold3d as mf
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "python"))
from xivix.model import Robot, SIZES
MESH = HERE / "generated/meshes"


def packaging(size):
    c = json.loads((HERE / f"generated/cad_{size}.json").read_text()); T = Robot(size).fk(); box = []
    for k, a in c["actuators"].items(): o = T[a["link"]][:3, 3]; box.append((np.array(a["lo"])/1000 + o, np.array(a["hi"])/1000 + o, k))
    clash, ax = [], {k: a["axis"] for k, a in c["actuators"].items()}
    for a, b in combinations(box, 2):
        if ax.get(a[2]) and ax.get(b[2]): continue              # round modules: exact test below
        d = np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])
        if (d > 2e-4).all(): clash.append(dict(a=a[2], b=b[2], overlap_mm=[round(float(x)*1000, 1) for x in d]))
    return dict(clashes=clash, inside_shell={k: a["inside"] for k, a in c["actuators"].items() if not k.startswith("r_")})


def motors(size):
    """Motors as exact solids in their link frames, in metres."""
    out = {}
    for k, a in json.loads((HERE / f"generated/cad_{size}.json").read_text())["actuators"].items():
        lo, hi = np.array(a["lo"])/1000, np.array(a["hi"])/1000; e = hi - lo - 2e-5
        if a["axis"]:
            i = "xyz".index(a["axis"]); m = mf.Manifold.cylinder(float(e[i]), float(np.delete(e, i).max()/2), quality=96, center=True)
            if i == 0: m = m.rotate((0, 90, 0))
            if i == 1: m = m.rotate((90, 0, 0))
        else: m = mf.Manifold.cube([float(x) for x in e], center=True)
        out[k] = (a["link"], m.translate([float(x) for x in (lo + hi)/2]))
    return out


def motor_hits(M, r, q):
    T = r.fk(q); P = {k: m.transform(T[l][:3]) for k, (l, m) in M.items()}
    return [f"{a} / {b}" for a, b in combinations(P, 2) if (P[a] ^ P[b]).volume() > 1e-9 * r.s**3 * 1e3]


def solids():
    """White armour of the full-size robot as solids. Each file holds several closed pieces, so they are united."""
    out = {}
    for f in (MESH / "human").glob("*_white.stl"):
        m = trimesh.load(f); m.merge_vertices(); u = mf.Manifold()
        for p in (q for q in m.split(only_watertight=False) if len(q.faces) > 3): u += mf.Manifold(mf.Mesh(np.asarray(p.vertices/1000, np.float32), np.asarray(p.faces, np.uint32)))
        assert u.volume() > 0, f"{f.name}: armour mesh not closed"; out[f.stem[:-6]] = u
    return out


def overlap(S, r, q, pairs):
    """cm3 of armour inside other armour, per pair, for the full-size robot."""
    T = r.fk(q); P = {}
    for a, b in pairs:
        for n in (a, b):
            if n not in P: P[n] = S[n].transform(T[n][:3])
        v = (P[a] ^ P[b]).volume() * 1e6
        if v > 1.0: yield a, b, round(v, 1)


HINGE = (.094, .118)          # x, z of the hip plates' hinge line in the trunk
def plate_region(sg):          # same outline as wing() in skin.py
    p = np.array([(18, -140), (18, -20), (42, 118), (200, 118), (200, -140)], float)[::-1] / 1000
    if sg < 0: p = (p * [-1, 1])[::-1]
    return mf.Manifold.extrude(mf.CrossSection([p]), .3).transform(np.array([[0, 0, 1, .014], [1, 0, 0, 0], [0, 1, 0, 0]], float))


def plate_opening(S, r, plate, hip):
    """How far the thigh has to push the hip plate open [deg]."""
    th = S["l_thigh"].transform(r.fk(dict(l_hip_pitch=math.radians(hip)))["l_thigh"][:3])
    for a in range(0, 151, 2):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); x, z = HINGE        # swing forward and up about the hinge
        if (plate.transform(np.array([[c, 0, -s, x - c*x + s*z], [0, 1, 0, 0], [s, 0, c, z - s*x - c*z]])) ^ th).volume() * 1e6 < 1: return a
    return None


def main():
    res = {s: packaging(s) for s in SIZES}; S, r = solids(), Robot("human"); plate = S["trunk"] ^ plate_region(1); S["trunk"] -= plate_region(1) + plate_region(-1); D = math.radians
    allp = list(combinations(S, 2)); base = {(a, b) for a, b, _ in overlap(S, r, {}, allp)}
    walk = dict(l_hip_pitch=D(-38), l_knee=D(62), l_ankle_pitch=D(-26), r_hip_pitch=D(-8), r_knee=D(24), r_ankle_pitch=D(-16), l_shoulder_pitch=D(12), r_shoulder_pitch=D(-12), l_elbow=D(-20), r_elbow=D(-20), l_shoulder_roll=D(7), r_shoulder_roll=D(-7))
    pose = lambda sp, sr, sy, e: {f"{k}_{n}": D(v) for k, sg in (("l", 1), ("r", -1)) for n, v in (("shoulder_pitch", sp), ("shoulder_roll", sg*sr), ("shoulder_yaw", sg*sy), ("elbow", e))}
    sway = lambda a: {**walk, **{f"{k}_{n}": D(v) for k in "lr" for n, v in (("hip_roll", a), ("ankle_roll", -a), ("hip_yaw", a))}}
    poses = dict(straight={}, stand=r.crouch_pose(), walk=walk, sway=sway(8), sway_back=sway(-8), arms_out=pose(0, 70, 0, -10), ayubowan={**pose(-66, -3, -88, -85), "l_wrist": D(80), "r_wrist": D(-80)}, wave=pose(-150, 26, 0, -40), celebrate=pose(-160, 20, 0, -15), celebrate_out=pose(-140, 27, 0, -60), point=pose(-88, 6, 0, -3), look_left=dict(head_yaw=D(80)), look_down=dict(head_pitch=D(24)), look_up=dict(head_pitch=D(-15)))
    motion = {k: [dict(a=a, b=b, cm3=v) for a, b, v in overlap(S, r, q, allp)] for k, q in poses.items()}
    for s in SIZES:
        M, rs = motors(s), Robot(s); res[s]["clashes_moving"] = {k: h for k, q in poses.items() if (h := motor_hits(M, rs, q))}
        back = 0
        for d in range(1, 41):
            if any("hip" in h for h in motor_hits(M, rs, dict(l_hip_pitch=D(d)))): break
            back = d
        res[s]["hip_back_free_deg"] = back
    free = {}
    for j in r.joints:
        if j.name.startswith("r_"): continue
        lim = []
        for end in (j.lo, j.hi):
            ok = 0.0
            for f in np.linspace(0, 1, 26)[1:]:
                if any((a, b) not in base for a, b, v in overlap(S, r, {j.name: end*f}, allp)): break
                ok = end*f
            lim.append(round(math.degrees(ok)))
        free[j.name] = dict(armour_free_deg=lim, limit_deg=[round(math.degrees(j.lo)), round(math.degrees(j.hi))])
    d = 0.0
    for f in (MESH / "human").glob("*.stl"):
        h = trimesh.load(f, process=False).vertices
        for n in ("mini", "junior"): d = max(d, float(np.abs(trimesh.load(MESH / n / f.name, process=False).vertices / Robot(n).s - h).max()))
    res["hip_plate_opening_deg"] = {str(h): plate_opening(S, r, plate, h) for h in (-30, -45, -60, -75, -90, -105)}; print("hip plate opening", res["hip_plate_opening_deg"])
    res["motion"] = motion; res["range"] = free; res["same_shape_error_mm"] = round(d, 4)
    (HERE / "generated/fit.json").write_text(json.dumps(res, indent=1))
    for s in SIZES: print(s, "clashes:", res[s]["clashes"] or "none", "| moving:", res[s]["clashes_moving"] or "none", "| leg back", res[s]["hip_back_free_deg"], "| least inside:", sorted(res[s]["inside_shell"].items(), key=lambda x: x[1])[:3])
    for k, v in motion.items(): print(" ", k, v or "clear")
    for k, v in free.items(): print("   ", k, v)
    print("largest shape difference between sizes, at full scale:", res["same_shape_error_mm"], "mm")


if __name__ == "__main__": main()
