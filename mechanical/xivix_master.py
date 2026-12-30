"""FreeCAD master model of XIVIX. Run through build.py (freecadcmd).

Creates XIVIX_master.FCStd. The exterior comes from skin.py and is the same for every size: each part is one solid of the
1.70 m robot, shown through a clone whose scale is the `s` cell of the Params spreadsheet. Motors, knee bracket, board
and battery are real parts with their own sizes, so those follow their own cells. Change Params.size (1 = Mini,
2 = Junior, 3 = Human), recompute, and the whole robot follows.
"""
import json, os, shutil, sys
import FreeCAD as App
import Part, Draft, Mesh, MeshPart
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import skin

JOB = json.load(open(os.environ["XIVIX_JOB"])); OUT, SIZES = JOB["out"], ("mini", "junior", "human")
doc = App.newDocument("XIVIX_master")

# ------------------------------------------------------------------ spreadsheet
sh = doc.addObject("Spreadsheet::Sheet", "Params")
for c, t in zip("ABCDE", ("Parameter", "Mini", "Junior", "Human", "Active")): sh.set(f"{c}1", t)
sh.set("A2", "size (1 Mini, 2 Junior, 3 Human) - change this cell"); sh.set("E2", "1"); sh.setAlias("E2", "size")
for i, (k, v) in enumerate(JOB["params"].items(), start=3):
    sh.set(f"A{i}", k)
    for c, x in zip("BCD", v): sh.set(f"{c}{i}", repr(float(x)))
    sh.set(f"E{i}", f"=size == 1 ? B{i} : (size == 2 ? C{i} : D{i})"); sh.setAlias(f"E{i}", "p_" + k)
doc.recompute()
P = lambda k: f"Params.p_{k}"      # prefix keeps names clear of FreeCAD unit symbols

# ------------------------------------------------------------------ hardware, driven by the spreadsheet
def place(o, *xyz):
    for ax, v in zip("xyz", xyz):
        if v != 0: o.setExpression(f".Placement.Base.{ax}", f"({v}) * 1 mm")
    return o
def box(name, c, d):
    b = doc.addObject("Part::Box", name)
    for k, v in zip(("Length", "Width", "Height"), d): b.setExpression(k, f"({v}) * 1 mm")
    return place(b, *[f"({a}) - ({q}) / 2" for a, q in zip(c, d)])
def cyl(name, ax, c, r, h):
    o = doc.addObject("Part::Cylinder", name); o.setExpression("Radius", f"({r}) * 1 mm"); o.setExpression("Height", f"({h}) * 1 mm"); c = list(c); i = "xyz".index(ax); c[i] = f"({c[i]}) - ({h}) / 2"
    if ax == "x": o.Placement.Rotation = App.Rotation(App.Vector(0, 1, 0), 90)
    if ax == "y": o.Placement.Rotation = App.Rotation(App.Vector(1, 0, 0), -90)
    return place(o, *c)
def boolean(kind, name, a, b): o = doc.addObject("Part::" + kind, name); o.Base, o.Tool = a, b; return o

ACTS, PRINT, KEY = {}, {}, {}
def motor(link, name, key, sg=1):
    """Square servo or round joint module (the radius cell is 200 for servos, which leaves the box as it is)."""
    c = [P(f"{key}_x"), f"{sg} * {P(key + '_y')}", P(f"{key}_z")]; ax = JOB["axes"][key]; e = [P(f"{key}_e{a}") for a in "xyz"]
    o = doc.addObject("Part::MultiCommon", name + "_motor"); o.Shapes = [box(name + "_e", c, e), cyl(name + "_f", ax, c, P(f"{key}_r"), f"{e['xyz'.index(ax)]} + 2")]; ACTS[name] = (link, o.Name); KEY[name] = key
for sd, sg in (("l", 1), ("r", -1)):
    motor("trunk", f"{sd}_hip_yaw", "hyaw", sg); motor(f"{sd}_thigh", f"{sd}_hip_roll", "hroll"); motor(f"{sd}_thigh", f"{sd}_hip_pitch", "hpitch"); motor(f"{sd}_thigh", f"{sd}_knee", "knee")
    motor(f"{sd}_shin", f"{sd}_ankle_pitch", "apitch"); motor(f"{sd}_shin", f"{sd}_ankle_roll", "aroll"); motor("trunk", f"{sd}_shoulder_pitch", "spitch", sg)
    motor(f"{sd}_arm_a", f"{sd}_shoulder_roll", "sroll", sg); motor(f"{sd}_arm_a", f"{sd}_shoulder_yaw", "syaw", sg); motor(f"{sd}_upper_arm", f"{sd}_elbow", "elbow"); motor(f"{sd}_forearm", f"{sd}_wrist", "wrist")
motor("trunk", "head_yaw", "hdyaw"); motor("head", "head_pitch", "hdpitch")
ACTS["brain_board"] = ("trunk", box("brain_board", (P("board_x"), "0", P("board_z")), (P("board_t"), P("board_w"), P("board_h"))).Name)
ACTS["battery"] = ("trunk", box("battery", (P("batt_x"), "0", P("batt_z")), (P("batt_d"), P("batt_w"), P("batt_h"))).Name)
def bracket(name):
    """Knee U bracket: straddles the servo (Mini) or belt pulley, axis at the origin, web below."""
    tb, d, w, h = P("tb"), P("ky_d"), P("ky_w"), f"({P('ky_h')} + {P('tb')} + {P('s')} * 8)"; out, W = f"({d} + 2 * {tb} + 0.6)", f"({w} * 0.8)"
    body = box(name + "_b", ("0", "0", f"({h} - {w} * 0.4) / -2"), (W, out, f"({h} + {w} * 0.4)")); slot = box(name + "_s", ("0", "0", f"{tb} / 2 - ({h} - {w} * 0.6) / 2"), (f"{W} + 2", f"{d} + 0.6", f"{h} + {w} * 0.6"))
    keep = doc.addObject("Part::MultiFuse", name + "_k"); keep.Shapes = [cyl(name + "_c", "y", ("0", "0", "0"), f"{W} / 2", out), box(name + "_l", ("0", "0", f"-{h} / 2"), (W, f"{out} + 1", h))]
    b = doc.addObject("Part::MultiCommon", name + "_o"); b.Shapes = [body, keep]; b = boolean("Cut", name + "_u", b, slot)
    holes = doc.addObject("Part::MultiFuse", name + "_h"); holes.Shapes = [cyl(name + "_h0", "y", ("0", "0", "0"), f"{w} * 0.09", f"{out} + 2"), cyl(name + "_h1", "z", ("0", "0", f"-{h}"), f"{w} * 0.07", f"4 * {tb}")]
    return boolean("Cut", name, b, holes)
for sd in "lr": PRINT[f"{sd}_knee_bracket"] = (f"{sd}_shin", bracket(f"{sd}_knee_bracket").Name)

# ------------------------------------------------------------------ exterior: full-size solids and scaled clones
LINKS, SKIN, ENV = skin.build()
def clone(name, shape):
    f = doc.addObject("Part::Feature", "full_" + name); f.Shape = shape; f.Visibility = False; c = Draft.make_clone(f); c.Label = name
    for a in "xyz": c.setExpression(f".Scale.{a}", P("s"))
    return c
for part, (link, s) in SKIN.items(): clone(part, s)
for link, cs in LINKS.items():
    for col, ss in cs.items():
        rest = [s for s in ss if not any(s.isSame(q) for _, q in SKIN.values())]
        if rest: clone(f"{link}_{col}_details", Part.makeCompound(rest))
doc.recompute()
bad = [o.Name for o in doc.Objects if o.isDerivedFrom("Part::Feature") and (not o.isValid() or o.Shape.isNull())]
if bad: print("INVALID", bad[:20])

# ------------------------------------------------------------------ export every size
def mesh(shapes, tol):
    m = Mesh.Mesh()
    for s in shapes:
        if not s.isNull() and s.Faces: m.addMesh(MeshPart.meshFromShape(Shape=s, LinearDeflection=tol, AngularDeflection=.3, Relative=False))
    return m
def scaled(m, k): q = m.copy(); t = App.Matrix(); t.scale(k, k, k); q.transform(t); return q
FULL = {f"{link}_{col}": mesh(ss, .35) for link, cs in LINKS.items() for col, ss in cs.items()}      # one mesh, scaled three times
for idx, size in enumerate(SIZES, start=1):
    sh.set("E2", str(idx)); doc.recompute(); s = JOB["params"]["s"][idx - 1]
    md = f"{OUT}/generated/meshes/{size}"; shutil.rmtree(md, ignore_errors=True); os.makedirs(md)
    for k, m in FULL.items(): scaled(m, s).write(f"{md}/{k}.stl")
    shapes = {k: (l, q.scaled(s)) for k, (l, q) in SKIN.items()} | {k: (l, doc.getObject(o).Shape) for k, (l, o) in PRINT.items()}
    parts, acts = {}, {}
    for part, (link, q) in shapes.items():
        c, b = q.CenterOfGravity, q.BoundBox; parts[part] = dict(link=link, volume_m3=q.Volume * 1e-9, com_mm=[c.x, c.y, c.z], bbox_mm=[b.XLength, b.YLength, b.ZLength], valid=q.isValid(), solids=len(q.Solids))
    for k, (link, o) in ACTS.items():
        q = doc.getObject(o).Shape; b = q.BoundBox; left = q.scaled(1 / s); v = left.Volume
        for e in ENV[link]:
            left = left.cut(e)
            if left.Volume < v * 1e-4: break
        out = max(left.Volume, 0) / v
        if out > .005: lb = left.tessellate(.5)[0]; print("OUTSIDE", size, k, f"{out:.1%}", [(round(min(q[i] for q in lb)), round(max(q[i] for q in lb))) for i in range(3)])
        acts[k] = dict(link=link, axis=JOB["axes"].get(KEY[k]) if k in KEY and size != "mini" else None, lo=[b.XMin, b.YMin, b.ZMin], hi=[b.XMax, b.YMax, b.ZMax], inside=round(1 - out, 4))
    json.dump(dict(size=size, scale=s, parts=parts, actuators=acts), open(f"{OUT}/generated/cad_{size}.json", "w"), indent=1)
    step = f"{OUT}/generated/step"; os.makedirs(step, exist_ok=True)
    if idx == 1:
        for f in os.listdir(step): os.remove(f"{step}/{f}")
    for part, (link, q) in shapes.items():
        if not part.startswith("r_"): q.exportStep(f"{step}/{size}_{part.removeprefix('l_')}.step")
    if size == "mini":
        f = f"{OUT}/print/mini"; shutil.rmtree(f, ignore_errors=True); os.makedirs(f)
        for part, (link, q) in shapes.items():
            b = q.BoundBox
            if part.endswith("bracket") or part.endswith("hand") or part in ("waist", "neck_ring"): mesh([q], .05).write(f"{f}/{part}.stl"); continue
            cx, B = (b.XMin + b.XMax) / 2, 400      # two-part shells: split on the coronal plane through the part centre
            mesh([q.common(Part.makeBox(B, B*2, B*2, App.Vector(cx, -B, -B)))], .05).write(f"{f}/{part}_front.stl"); mesh([q.common(Part.makeBox(B, B*2, B*2, App.Vector(cx - B, -B, -B)))], .05).write(f"{f}/{part}_back.stl")
    print("SIZE", size, "facets", sum(m.CountFacets for m in FULL.values()), "invalid", [k for k, v in parts.items() if not v["valid"]])
sh.set("E2", "1"); doc.recompute()
doc.saveAs(f"{OUT}/XIVIX_master.FCStd")
json.dump({l: sorted(c) for l, c in LINKS.items()}, open(f"{OUT}/generated/links.json", "w"), indent=1)
print("DONE", len(doc.Objects), "objects")
