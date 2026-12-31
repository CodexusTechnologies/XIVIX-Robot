#!/usr/bin/env python3
"""Stress check of the knee bracket (the most loaded printed part) for every size: STEP -> gmsh -> CalculiX.

Load case: a hard landing after a jump. The full stall torque of the knee drive on the horn holes (never less than
twice the walking torque), plus 11x body weight through the web: the peak seen on one leg when a backflip lands, 8.5x, and a third more. The web screw hole face is the fixed support."""
import json, re, subprocess, sys, tempfile
from pathlib import Path
import numpy as np, gmsh
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "python"))
from xivix.model import Robot, SIZES
MAT = {"mini": ("Aluminium 5052-H32 sheet, 2 mm", 70300, .33, 193), "junior": ("Aluminium 6061-T6", 69000, .33, 276), "human": ("Aluminium 7075-T6", 71700, .33, 503)}   # MPa


def run(size, torque):
    r = Robot(size); name, E, nu, fy = MAT[size]; tb = r.sz["bracket"]*1000; W = r.mass*9.81*11
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0); gmsh.model.occ.importShapes(str(HERE / f"generated/step/{size}_knee_bracket.step")); gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", tb*.75); gmsh.option.setNumber("Mesh.MeshSizeMin", tb*.25); gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 14); gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
    ids, xyz, _ = gmsh.model.mesh.getNodes(); X = dict(zip(ids, xyz.reshape(-1, 3))); et, en, enn = gmsh.model.mesh.getElements(3); tet = enn[0].reshape(-1, 10)
    z0 = min(p[2] for p in X.values()); used = set(tet.ravel()); gmsh.finalize()
    fix = [n for n in used if X[n][2] < z0 + 1e-3]                                   # underside of the web, clamped by the shin frame
    w = r.knee_yoke[0]*1000; R = w*.09
    horn = [n for n in used if abs(np.hypot(X[n][0], X[n][2]) - R) < R*.04]          # both horn holes
    ang = np.array([np.arctan2(X[n][2], X[n][0]) for n in horn]); ft = torque*1000/R/len(horn); fz = -W/len(horn)
    inp = ["*NODE"] + [f"{n}, {X[n][0]:.6f}, {X[n][1]:.6f}, {X[n][2]:.6f}" for n in sorted(used)] + ["*ELEMENT, TYPE=C3D10, ELSET=E"]
    inp += [f"{i}, " + ", ".join(str(int(q[k])) for k in (0, 1, 2, 3, 4, 5, 6, 7, 9, 8)) for i, q in enumerate(tet, 1)] + ["*NSET, NSET=FIX"] + [f"{int(n)}," for n in fix]
    inp += ["*MATERIAL, NAME=M", "*ELASTIC", f"{E}, {nu}", "*SOLID SECTION, ELSET=E, MATERIAL=M", "*BOUNDARY", "FIX, 1, 3", "*STEP", "*STATIC", "*CLOAD"]
    for n, a in zip(horn, ang): inp += [f"{int(n)}, 1, {ft*np.sin(a):.6g}", f"{int(n)}, 3, {-ft*np.cos(a)+fz:.6g}"]
    inp += ["*NODE FILE", "U", "*EL PRINT, ELSET=E", "S", "*END STEP"]
    with tempfile.TemporaryDirectory() as t:
        (Path(t)/"j.inp").write_text("\n".join(inp) + "\n"); o = subprocess.run(["ccx", "j"], cwd=t, capture_output=True, text=True)
        if not (Path(t)/"j.dat").exists(): sys.exit(o.stdout[-1500:])
        S = np.array([[float(v) for v in l.split()[2:8]] for l in (Path(t)/"j.dat").read_text().splitlines() if re.match(r"\s*\d+\s+\d+\s+[-\d]", l)])
        frd = (Path(t)/"j.frd").read_text().split("DISP")[1]; U = max(np.hypot(np.hypot(float(l[13:25]), float(l[25:37])), float(l[37:49])) for l in frd.splitlines() if l.startswith(" -1"))
    vm = np.sqrt(.5*((S[:,0]-S[:,1])**2 + (S[:,1]-S[:,2])**2 + (S[:,2]-S[:,0])**2) + 3*(S[:,3]**2 + S[:,4]**2 + S[:,5]**2)); peak = float(np.percentile(vm, 99.9))
    return dict(material=name, elements=len(tet), torque_nm=round(torque, 3), axial_n=round(W, 1), stress_mpa=round(peak, 1), yield_mpa=fy, safety=round(fy/peak, 2), deflection_mm=round(float(U), 3))


if __name__ == "__main__":
    t = json.loads((HERE.parent / "simulation/reports/torque.json").read_text()); out = {s: run(s, max(2*t[s]["joints"]["knee"]["p99_nm"], t[s]["joints"]["knee"]["stall_nm"])) for s in SIZES}
    (HERE / "generated/fem.json").write_text(json.dumps(out, indent=1)); print(json.dumps(out, indent=1))
