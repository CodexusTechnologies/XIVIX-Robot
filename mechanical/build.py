#!/usr/bin/env python3
"""Regenerate the CAD: parameters -> FreeCAD master model -> STEP, STL, meshes and mass data."""
import json, os, shutil, subprocess, sys, tempfile
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "python"))
from xivix.model import Robot, SIZES


def params():
    rows = {}
    def put(k, v): rows.setdefault(k, []).append(round(float(v), 5))
    for n in SIZES:
        r = Robot(n, use_cad=False); g, s = r.g, r.s; m = 1000
        put("s", s); put("t", r.sz["shell"]["thickness"]*m); put("tw", r.sz["fit"]["torso"]); put("tb", r.sz["fit"]["bracket"]*m)
        for k, v in dict(hip_y="hip_offset_y", thigh_l="thigh", shin_l="shin", ankle_h="ankle_height", foot_l="foot_length", foot_w="foot_width", foot_cx="foot_center_x",
                         sh_y="shoulder_offset_y", sh_z="shoulder_height", uarm_l="upper_arm", farm_l="forearm", neck_z="neck_height").items(): put(k, g[v]*m)
        for k, l in dict(thigh="thigh", shin="shin", uarm="upper_arm", farm="forearm").items():
            w, d = r.limb_need(l); put(f"{k}_w", w*m); put(f"{k}_d", d*m)
        put("servo", 1 if r.sz["bus"] == "servo" else 0); put("flare", 3.0 if r.sz["bus"] == "servo" else 0)
        put("limb_f", r.sz["fit"]["limb_corner"]); put("n2h", g["neck_to_head"]*m)
        for k, v in r.pl.items():
            for c, x in zip("xyz", v): put(f"{k}_{c}", x*m) if f"{k}_{c}" not in ("hyaw_h",) else None
        for k, grp in dict(hyaw="hip_yaw", hroll="hip_roll", hpitch="hip_pitch", knee="knee", apitch="ankle_pitch", aroll="ankle_roll", arm="arm", head="head").items():
            a = r.act(grp)
            for c, v in zip("whd", a["size"]): put(f"{k}_{c}", v*m)
            put(f"{k}_a", a["axis_from_end"]*m); put(f"{k}_r", 200 if a["bus"] == "servo" else a["size"][0]*m/2)
        put("head_k", max(1.0, (r.act("head")["size"][2] + 2*r.sz["shell"]["thickness"] + .0015)*m / (150*s)))
        mini = n == "mini"
        put("board_w", 52 if mini else 170*s); put("board_h", 58 if mini else 170*s); put("board_t", 8 if mini else 14*s); put("board_z", 71 if mini else 400*s)
        put("batt_w", 57 if mini else 200*s); put("batt_h", 30 if mini else 130*s); put("batt_d", 21 if mini else 90*s); put("batt_x", -5 if mini else -20*s); put("batt_z", 57 if mini else 290*s)
    return rows


def main():
    fc = os.environ.get("FREECADCMD") or shutil.which("freecadcmd") or shutil.which("FreeCADCmd")
    if not fc: sys.exit("FreeCAD 1.0+ not found; set FREECADCMD=/path/to/freecadcmd")
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        json.dump(dict(out=str(HERE), params=params()), f)
    r = subprocess.run([fc, str(HERE / "xivix_master.py")], env={**os.environ, "XIVIX_JOB": f.name, "QT_QPA_PLATFORM": "offscreen"}, capture_output=True, text=True)
    out = r.stdout + r.stderr
    print("\n".join(l for l in out.splitlines() if any(k in l for k in ("SIZE", "DONE", "INVALID", "Error", "error", "Traceback", "line"))))
    if "DONE" not in out: sys.exit(out[-3000:])
    # shell masses for the simulator, keyed by the names used in model.py
    for n in SIZES:
        c = json.loads((HERE / f"generated/cad_{n}.json").read_text())["parts"]
        vol = {k.removeprefix("l_"): v for k, v in c.items() if not k.startswith("r_") and not k.endswith("bracket")}
        (HERE / f"generated/mass_{n}.json").write_text(json.dumps(dict(parts=vol), indent=1))


if __name__ == "__main__":
    main()
