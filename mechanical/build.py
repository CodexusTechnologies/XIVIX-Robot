#!/usr/bin/env python3
"""Regenerate the CAD: parameters -> FreeCAD master model -> STEP, STL, meshes and mass data."""
import json, os, shutil, subprocess, sys, tempfile
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "python"))
from xivix.model import Robot, SIZES


ACT = dict(hyaw="hip_yaw", hroll="hip_roll", hpitch="hip_pitch", knee="knee", apitch="ankle_pitch", aroll="ankle_roll", spitch="shoulder", sroll="shoulder", syaw="arm", elbow="elbow", wrist="wrist", hdyaw="head", hdpitch="head")


def params():
    """Spreadsheet rows. The exterior needs only `s`; everything else is motors, board, battery and brackets."""
    rows, axes = {}, {}
    def put(k, v): rows.setdefault(k, []).append(round(float(v), 5))
    for n in SIZES:
        r = Robot(n, use_cad=False); s, m, mini = r.s, 1000, n == "mini"
        put("s", s); put("tb", r.sz["bracket"]*m); put("ky_w", r.knee_yoke[0]*m); put("ky_d", r.knee_yoke[1]*m); put("ky_h", (r.act("knee")["axis_from_end"] if mini else .040*s)*m)
        for k, (p, e, ax) in r.pl.items():
            for c, x in zip("xyz", p): put(f"{k}_{c}", x*m)
            for c, x in zip("xyz", e): put(f"{k}_e{c}", x*m)
            put(f"{k}_r", r.act(ACT[k])["size"][0]*m/2 if ax else 200)
            if ax: axes[k] = ax
        put("board_w", 52 if mini else 170*s); put("board_h", 58 if mini else 170*s); put("board_t", 8 if mini else 14*s); put("board_x", 70*s); put("board_z", 425*s)
        put("batt_w", 57 if mini else 200*s); put("batt_h", 30 if mini else 130*s); put("batt_d", 21 if mini else 90*s); put("batt_x", -20*s); put("batt_z", 265*s)
    return rows, axes


def main():
    fc = os.environ.get("FREECADCMD") or shutil.which("freecadcmd") or shutil.which("FreeCADCmd")
    if not fc: sys.exit("FreeCAD 1.0+ not found; set FREECADCMD=/path/to/freecadcmd")
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        p, ax = params(); json.dump(dict(out=str(HERE), params=p, axes=ax), f)
    r = subprocess.run([fc, str(HERE / "xivix_master.py")], env={**os.environ, "XIVIX_JOB": f.name, "QT_QPA_PLATFORM": "offscreen"}, capture_output=True, text=True)
    out = r.stdout + r.stderr
    print("\n".join(l for l in out.splitlines() if any(k in l for k in ("SIZE", "DONE", "INVALID", "OUTSIDE", "Error", "error", "Traceback", "SOFTEN"))))
    if "DONE" not in out: sys.exit(out[-3000:])
    # shell masses for the simulator, keyed by the names used in model.py
    for n in SIZES:
        c = json.loads((HERE / f"generated/cad_{n}.json").read_text())["parts"]
        vol = {k.removeprefix("l_"): v for k, v in c.items() if not k.startswith("r_") and not k.endswith("bracket")}
        (HERE / f"generated/mass_{n}.json").write_text(json.dumps(dict(parts=vol), indent=1))


if __name__ == "__main__":
    main()
