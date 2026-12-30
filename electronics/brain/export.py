#!/usr/bin/env python3
"""Fabrication outputs: Gerbers, drill, placement, BOM, STEP and preview pictures."""
import csv, json, re, shutil, subprocess, zipfile
from pathlib import Path
from design import PARTS
HERE = Path(__file__).resolve().parent; F = HERE / "fabrication"; shutil.rmtree(F, ignore_errors=True); (F / "gerber").mkdir(parents=True); B = str(HERE / "xivix_brain.kicad_pcb")
run = lambda *a: subprocess.run(["kicad-cli", *a], check=True, capture_output=True, text=True)
LAY = "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"
run("pcb", "export", "gerbers", "-l", LAY, "-o", str(F / "gerber") + "/", B); run("pcb", "export", "drill", "-o", str(F / "gerber") + "/", B); run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "-o", str(F / "placement.csv"), B)
with zipfile.ZipFile(F / "xivix_brain_revA_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z: [z.write(p, p.name) for p in sorted((F / "gerber").iterdir())]
g = {}
for r, p in PARTS.items():
    if p["mpn"] or p["val"] not in ("M2", "CAN TERM"): g.setdefault((p["val"], p["fp"].split(":")[1], p["mpn"]), []).append(r)
tot = 0
with open(F / "bom.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["Qty", "References", "Value", "Footprint", "MPN", "Unit USD (estimate, qty 10)", "Line USD"])
    for (v, fp, m), refs in sorted(g.items(), key=lambda k: -PARTS[k[1][0]]["usd"]*len(k[1])): u = PARTS[refs[0]]["usd"]; tot += u*len(refs); w.writerow([len(refs), " ".join(sorted(refs, key=lambda s: (re.sub(r"\d", "", s), int(re.sub(r"\D", "", s))))), v, fp, m, f"{u:.2f}", f"{u*len(refs):.2f}"])
for side, l in (("top", "F.Cu,F.Mask,F.Silkscreen,Edge.Cuts"), ("bottom", "B.Cu,B.Mask,B.Silkscreen,Edge.Cuts"), ("inner_signal", "In2.Cu,Edge.Cuts"), ("inner_power", "In3.Cu,Edge.Cuts")): run("pcb", "export", "svg", "-l", l, "--page-size-mode", "2", "--exclude-drawing-sheet", *(["--mirror"] if side == "bottom" else []), "-o", str(F / f"{side}.svg"), B)
try: run("pcb", "export", "step", "--subst-models", "--force", "-o", str(F / "xivix_brain.step"), B)
except subprocess.CalledProcessError as e: print("STEP export:", e.stderr[-200:])
rows = len(g); n = sum(map(len, g.values())); (F / "summary.json").write_text(json.dumps(dict(lines=rows, parts=n, parts_usd=round(tot, 2)))); print("BOM lines", rows, "parts", n, "USD", round(tot, 2))
