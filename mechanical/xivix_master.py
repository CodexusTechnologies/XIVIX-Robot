"""FreeCAD master model of XIVIX. Run through build.py (freecadcmd).

Creates XIVIX_master.FCStd. Every dimension is an expression on the `Params` spreadsheet, so
changing Params.size (1 = Mini, 2 = Junior, 3 = Human) and recomputing regenerates every part.
Drawing units below are millimetres of the 1.70 m robot; each part is modelled in its link frame
(x forward, y left, z up, origin on the joint axis).
"""
import json, os, shutil, sys
import FreeCAD as App
import Part, Draft, Mesh, MeshPart

JOB = json.load(open(os.environ["XIVIX_JOB"]))
OUT = JOB["out"]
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
def e(v): return f"({P('s')} * {v})" if isinstance(v, (int, float)) else f"({v})"
def mm(v): return f"{e(v)} * 1 mm"
def mx(a, b): return f"max({e(a)}; {e(b)})"
def plus(a, b): return f"({e(a)} + {e(b)})"
T = P("t")

def place(o, x=0, y=0, z=0):
    for ax, v in zip("xyz", (x, y, z)):
        if v != 0: o.setExpression(f".Placement.Base.{ax}", mm(v))
    return o

def rect(name, z, w, d, cx, cy, f):
    r = Draft.make_rectangle(10, 10, face=False); r.Label = name
    W, D = e(w), e(d)
    r.setExpression("Length", f"{D} * 1 mm"); r.setExpression("Height", f"{W} * 1 mm")
    r.setExpression("FilletRadius", f"min({W}; {D}) * {f} * 1 mm")
    return place(r, f"{e(cx)} - {D} / 2", f"{e(cy)} - {W} / 2", z)

def norm(s): return tuple(s) + (0, 0, 0.36)[len(s) - 3:]

def loft(name, secs, ruled=False):
    l = doc.addObject("Part::Loft", name)
    l.Sections = [rect(f"{name}_{i}", *norm(s)) for i, s in enumerate(secs)]
    l.Solid, l.Ruled = True, ruled
    return l

def cut(name, a, b):
    o = doc.addObject("Part::Cut", name); o.Base, o.Tool = a, b; return o
def fuse(name, *xs):
    if len(xs) == 1: return xs[0]
    o = doc.addObject("Part::MultiFuse", name); o.Shapes = list(xs); return o
def common(name, a, b):
    o = doc.addObject("Part::MultiCommon", name); o.Shapes = [a, b]; return o

def shell(name, secs, bottom="closed", top="closed"):
    """Hollow loft with the wall thickness of the active size."""
    secs = [norm(s) for s in secs]
    inner = []
    for i, (z, w, d, cx, cy, f) in enumerate(secs):
        zz = e(z)
        if i == 0: zz = f"({zz} + {T})" if bottom == "closed" else f"({zz} - 0.5)"
        if i == len(secs) - 1: zz = f"({zz} - {T})" if top == "closed" else f"({zz} + 0.5)"
        inner.append((zz, f"({e(w)} - 2 * {T})", f"({e(d)} - 2 * {T})", cx, cy, f))
    return cut(name, loft(name + "_outer", secs), loft(name + "_inner", inner))

def box(name, cx, cy, cz, dx, dy, dz, rot=None):
    b = doc.addObject("Part::Box", name)
    for k, v in zip(("Length", "Width", "Height"), (dx, dy, dz)): b.setExpression(k, mm(v))
    if rot is None: return place(b, f"{e(cx)} - {e(dx)} / 2", f"{e(cy)} - {e(dy)} / 2", f"{e(cz)} - {e(dz)} / 2")
    # rotated box: turn about its own centre through a link to a centred copy
    place(b, f"-{e(dx)} / 2", f"-{e(dy)} / 2", f"-{e(dz)} / 2")
    c = doc.addObject("Part::Compound", name + "_r"); c.Links = [b]
    c.Placement.Rotation = App.Rotation(App.Vector(*rot[0]), rot[1])
    return place(c, cx, cy, cz)

def cyl(name, axis, cx, cy, cz, r, h):
    c = doc.addObject("Part::Cylinder", name)
    c.setExpression("Radius", mm(r)); c.setExpression("Height", mm(h))
    H = f"{e(h)} / 2"
    if axis == "z": return place(c, cx, cy, f"{e(cz)} - {H}")
    if axis == "x": c.Placement.Rotation = App.Rotation(App.Vector(0, 1, 0), 90); return place(c, f"{e(cx)} - {H}", cy, cz)
    c.Placement.Rotation = App.Rotation(App.Vector(1, 0, 0), -90); return place(c, cx, f"{e(cy)} - {H}", cz)

def ell(name, cx, cy, cz, rx, ry, rz):
    """Ellipsoid from three stacked radii."""
    s = doc.addObject("Part::Ellipsoid", name)
    for k, v in zip(("Radius1", "Radius2", "Radius3"), (rz, rx, ry)): s.setExpression(k, mm(v))
    return place(s, cx, cy, cz)

def act(name, key, axis, pos, sg=1, y=None):
    """Actuator envelope at its placement-table position; round for joint modules, square for servos."""
    w, h, d, r = (P(f"{key}_{k}") for k in "whdr")
    x, yy, z = (P(f"{pos}_{c}") for c in "xyz")
    yy = f"({yy} * {sg})"
    b = box(name + "_e", x, yy, z, *{"y": (w, d, h), "x": (d, w, h), "z": (h, w, d)}[axis])
    c = cyl(name + "_f", axis, x, yy, z, r, f"({d} + 2)")
    return common(name, b, c)

LINKS, PRINT, ACTS = {}, {}, {}
def add(link, colour, *objs): LINKS.setdefault(link, {}).setdefault(colour, []).extend(o.Name for o in objs)
def printed(link, part, o): PRINT[part] = (link, o.Name); return o
def actuator(link, name, o): ACTS[name] = (link, o.Name); return o

def bracket(name, key, h, wide=None):
    """U bracket between an actuator horn and its idler: axis at the origin, web below at -h."""
    tb, d, w = P("tb"), P(f"{key}_d"), P(f"{key}_w")
    out = f"({d} + 2 * {tb} + 0.6)"
    W = wide or f"({w} * 0.8)"
    body = box(name + "_b", 0, 0, f"({e(h)} - {w} * 0.4) / -2", W, out, f"({e(h)} + {w} * 0.4)")
    slot = box(name + "_s", 0, 0, f"{tb} / 2 - ({e(h)} - {w} * 0.6) / 2", f"({W} + 2)", f"({d} + 0.6)", f"({e(h)} + {w} * 0.6)")
    round_ = cyl(name + "_c", "y", 0, 0, 0, f"({W} / 2)", out)
    keep = box(name + "_k", 0, 0, f"-{e(h)} / 2", f"({W})", f"({out} + 1)", e(h))
    b = common(name + "_o", body, fuse(name + "_rk", round_, keep))
    b = cut(name + "_u", b, slot)
    holes = [cyl(name + "_h0", "y", 0, 0, 0, f"({w} * 0.09)", f"({out} + 2)"), cyl(name + "_h1", "z", 0, 0, f"-{e(h)}", f"({w} * 0.07)", f"(4 * {tb})")]
    return cut(name, b, fuse(name + "_hh", *holes))

def both(fn):
    for side, sg in (("l", 1), ("r", -1)): fn(side, sg)

# ------------------------------------------------------------------ trunk
tw = P("tw")            # torso girth factor
def W(v): return f"({P('s')} * {v} * {tw})"
PW, PD = f"(2 * {P('hip_y')} + {P('hyaw_w')} + 2 * {T} + 3)", f"({P('hyaw_h')} + 2 * {T} + 3)"
PX = f"({P('hyaw_x')} * 0.9)"
SV = P("servo"); YT = f"({P('hyaw_z')} + {P('hyaw_d')} / 2)"      # top of the yaw actuators
PEL = [(-84, 52, 84, -4, 0, .3), (-56, 92, 122, -2, 0, .3), (-10, mx(168, f"({PW} * 0.9)"), mx(172, f"({PD} * 0.9)"), PX, 0, .28), (34, mx(W(272), PW), mx(200, PD), PX, 0, .16), (f"max({P('s')} * 94; {YT} - 2)", mx(W(262), PW), mx(190, PD), PX, 0, .16), (f"max({P('s')} * 152; {YT} + 1.2)", mx(W(196), f"({PW} * 0.98 * {SV})"), mx(158, f"({PD} * 0.98 * {SV})"), PX, 0, .2)]
pel = shell("pelvis", PEL, top="open")
legs = [ell(f"pelvis_leg_{i}", 6, f"{sg} * {P('hip_y')}", -40, 92, mx(70, f"({P('thigh_w')} / 2 + 1)"), 70) for i, sg in enumerate((1, -1))]
pel = printed("trunk", "pelvis", cut("pelvis_shell", pel, fuse("pelvis_legs", *legs)))
belt = loft("belt_l", [(z, f"({e(w)} + {P('s')} * 10)", f"({e(d)} + {P('s')} * 12)", cx, cy, f) for z, w, d, cx, cy, f in PEL[1:]])
belt = cut("belt_a", belt, loft("belt_core", [(z, f"({e(w)} - {T})", f"({e(d)} - {T})", cx, cy, f) for z, w, d, cx, cy, f in PEL[1:]]))
chev = fuse("belt_v", *[box(f"belt_v{i}", 110, f"{sg} * {P('s')} * 74", 46, 180, 176, 44, rot=((1, 0, 0), 30 * sg)) for i, sg in enumerate((1, -1))])
belt = common("belt", belt, chev)
belt = cut("pelvis_belt", belt, fuse("belt_legs", *[ell(f"belt_leg_{i}", 6, f"{sg} * {P('hip_y')}", -40, 92, mx(70, f"({P('thigh_w')} / 2 + 1)"), 70) for i, sg in enumerate((1, -1))]))
wai = printed("trunk", "waist", fuse("waist", *[cyl(f"waist_{i}", "z", 0, 0, 160 + 12*i, W(78 - (i % 2)*5), 12) for i in range(4)]))
BW, BD = f"({P('batt_w')} + 2 * {T} + 1)", f"({P('batt_d')} + 2 * {T} + 12 * {P('s')} * 5)"
TOR = [(196, mx(W(248), f"({BW} * 0.97)"), 184, 0, 0, .22), (216, mx(W(262), BW), 196, 0, 0, .22), (300, mx(W(306), BW), 216, 2, 0, .22), (390, W(350), 238, 6, 0, .20), (460, W(362), 240, 6, 0, .20), (520, W(352), 220, 2, 0, .20), (572, W(300), 184, -4, 0, .24), (602, W(210), 150, -8, 0, .34), (616, W(150), 132, -8, 0, .42)]
tor = shell("torso_raw", TOR, bottom="closed", top="closed")
bore = cyl("torso_neck", "z", -4, 0, 600, 40, 80)
wbore = cyl("torso_waist", "z", 0, 0, 196, 50, 60)
arms = [cyl(f"torso_arm_{i}", "y", 0, f"{sg} * {P('sh_y')} * 0.8", P("sh_z"), mx(34, f"({P('arm_w')} * 0.42)"), 120) for i, sg in enumerate((1, -1))]
tor = printed("trunk", "torso", cut("torso_shell", tor, fuse("torso_cuts", bore, wbore, *arms)))
# chest armour: a raised plate that ends in a shallow V above the abdomen
plate_l = loft("plate_l", [tuple([s[0], f"({e(s[1])} + {P('s')} * 9)", s[2] + 12, s[3], 0, s[5]]) for s in TOR[2:8]])
front = box("plate_front", 90, 0, 460, 130, W(380), 330)
wedges = [box(f"plate_v{i}", 90, f"{sg} * {W(102)}", 296, 260, W(173), 90, rot=((1, 0, 0), -27.7 * sg)) for i, sg in enumerate((1, -1))]
mid = box("plate_mid", 90, 0, 334, 260, W(122), 84)
plate = common("plate_a", plate_l, front)
plate = cut("plate_b", plate, fuse("plate_vv", *wedges, mid))
plate = cut("plate_c", plate, loft("plate_core", [(s[0], f"({e(s[1])} - {T})", f"({P('s')} * {s[2]} - {T})", s[3], 0, s[5]) for s in TOR[2:8]]))
seams = fuse("plate_seams", *[box(f"seam_{i}", 122, f"{sg} * {W(47)}", 420, 22, 3, 220) for i, sg in enumerate((1, -1))])
plate = cut("chest_plate", plate, fuse("plate_cuts", seams, bore, *arms))
def letter(ch, y, i):
    # reads left to right from the front, so the first letter sits at +y
    b, x, z, h, th = [], 110, 494, 30, 6.4
    if ch == "I": b = [box(f"L{i}a", x, y, z, 70, th, h)]
    if ch == "X": b = [box(f"L{i}{k}", x, y, z, 70, th, h * 1.16, rot=((1, 0, 0), a)) for k, a in (("a", 31), ("b", -31))]
    if ch == "V": b = [box(f"L{i}a", x, y + 5, z, 70, th, h * 1.02, rot=((1, 0, 0), -19)), box(f"L{i}b", x, y - 5, z, 70, th, h * 1.02, rot=((1, 0, 0), 19))]
    return b
logo = sum((letter(c, y, i) for i, (c, y) in enumerate(zip("XIVIX", (37, 20, 0, -20, -37)))), [])
logo_skin = loft("logo_skin", [tuple([z, f"({e(w)} + {P('s')} * 9 + 0.9)", f"({P('s')} * {d + 12} + 0.9)", cx, 0, f]) for z, w, d, cx, _, f in TOR[2:7]])
logo = [common("logo", fuse("logo_bars", *logo), logo_skin)]      # letters follow the curved chest
slits = [box(f"slit_{i}", 112, f"{sg} * {W(92)}", 374, 90, 4.5, 40, rot=((1, 0, 0), -38 * sg)) for i, sg in enumerate((1, -1))]
slit_skin = loft("slit_skin", [tuple([s[0], f"({e(s[1])} + {P('s')} * 13)", s[2] + 16, s[3], 0, s[5]]) for s in TOR[2:6]])
slits = common("slits", fuse("slit_bars", *slits), slit_skin)
collar = fuse("collar", *[cyl(f"collar_{i}", "z", -4, 0, 612 + 9*i, 50 - 4*(i % 2), 9) for i in range(3)])
add("trunk", "white", pel, belt, tor, plate); add("trunk", "black", wai, collar, *logo); add("trunk", "cyan", slits)
def trunk_acts(side, sg):
    a = actuator("trunk", f"{side}_hip_yaw", act(f"{side}_hip_yaw_act", "hyaw", "z", "hyaw", sg))
    b = actuator("trunk", f"{side}_shoulder_pitch", act(f"{side}_shoulder_pitch_act", "arm", "y", "spitch", sg))
    add("trunk", "black", a, b)
    st = cyl(f"{side}_shoulder_shaft", "y", 0, f"{sg} * ({P('s')} * 132.5 * {tw} + {P('sh_y')}) / 2", P("sh_z"), 17, f"({P('sh_y')} - {P('s')} * 132.5 * {tw})")
    add("trunk", "black", st)
both(trunk_acts)
hy = actuator("trunk", "head_yaw", act("head_yaw_act", "head", "z", "hdyaw")); add("trunk", "black", hy, loft("neck_shroud", [(f"({P('neck_z')} - 1 - {P('head_d')})", f"({P('head_w')} + 8 * {SV})", f"({P('head_h')} + 6 * {SV})", 0, 0, .34), (f"({P('neck_z')} - 0.6)", f"({P('head_w')} + 6 * {SV})", f"({P('head_h')} + 4 * {SV})", 0, 0, .34)]))
board = box("brain_board", 70, 0, P("board_z"), f"({P('board_t')})", P("board_w"), P("board_h")); ACTS["brain_board"] = ("trunk", board.Name)
batt = box("battery", P("batt_x"), 0, P("batt_z"), P("batt_d"), P("batt_w"), P("batt_h")); ACTS["battery"] = ("trunk", batt.Name)

# ------------------------------------------------------------------ legs
def leg(side, sg):
    # hip yoke A carries the roll actuator behind the joint, yoke B joins roll to pitch
    ra = actuator(f"{side}_hip_a", f"{side}_hip_roll", act(f"{side}_hip_roll_act", "hroll", "x", "hroll"))
    ya = fuse(f"{side}_hip_yoke_a", box(f"{side}_ya0", f"-({P('s')} * 25)", 0, 46, 100, 84, 13), box(f"{side}_ya1", -44, 0, 18, 12, 84, 70), cyl(f"{side}_ya2", "z", 0, 0, 56, 26, 14))
    add(f"{side}_hip_a", "black", ra, ya)
    def cover(tag, key, f, lo=0.0):
        w, h, d = (P(f"{key}_{k}") for k in "whd"); x, z = P(f"{key}_x"), P(f"{key}_z")
        W_, D_ = f"({w} + 2 * {T} + 0.8)", f"({d} + {T} + 0.4)"; H_ = f"({h} / 2 + {T} + 0.4)"
        X_ = f"({x} - {T} / 2 - 0.2)"
        sec = [(f"({z} - {H_} * {1 - lo})", f"({W_} * 0.86)", f"({D_} * 0.94)", X_, 0, f), (f"({z} - {H_} * 0.75)", W_, D_, X_, 0, f), (f"({z} + {H_} * 0.75)", W_, D_, X_, 0, f), (f"({z} + {H_})", f"({W_} * 0.86)", f"({D_} * 0.94)", X_, 0, f)]
        body = loft(f"{side}_{tag}_l", sec)
        room = box(f"{side}_{tag}_room", f"({x} + 1)", 0, z, f"({d} + 2.4)", f"({w} + 0.8)", f"({h} + 0.8)")
        ring = cyl(f"{side}_{tag}_ring", "x", x, 0, z, f"({P(f'{key}_r')} + 0.4)", f"({d} + 0.4)")
        return cut(f"{side}_{tag}", body, common(f"{side}_{tag}_pocket", room, fuse(f"{side}_{tag}_pr", ring, box(f"{side}_{tag}_front", f"({x} + {d} / 2 + 1)", 0, z, 2.4, f"({w} + 0.8)", f"({h} + 0.8)"))))
    hc = printed(f"{side}_hip_a", f"{side}_hip_cover", cover("hip_cover", "hroll", .16)); add(f"{side}_hip_a", "black", hc)
    yb = fuse(f"{side}_hip_yoke_b", cyl(f"{side}_yb0", "x", -10, 0, 0, 30, 62), cyl(f"{side}_yb1", "y", 0, 0, 0, 28, mx(96, f"({P('thigh_w')} * 0.8)")))
    add(f"{side}_hip_b", "black", yb)
    tw_, td = P("thigh_w"), P("thigh_d")
    fl = lambda v, k=1.0: f"({v} + {P('flare')} * {k})"
    th = [(30, mx(104, tw_), mx(118, td), 2, 0, P('limb_f')), (-14, mx(148, fl(tw_)), mx(164, td), 5, 0, P('limb_f')), (-90, mx(160, fl(tw_, 1.3)), mx(178, td), 9, 0, P('limb_f')), (-190, mx(150, fl(tw_)), mx(168, td), 9, 0, P('limb_f')), (-280, mx(132, fl(tw_, .4)), mx(146, td), 6, 0, P('limb_f')), (-340, mx(122, tw_), mx(130, td), 4, 0, P('limb_f'))]
    s = shell(f"{side}_thigh_raw", th, bottom="open", top="open")
    notch = box(f"{side}_thigh_notch", 0, 0, -338, 30, mx(60, f"({P('s')} * 46)"), 74)
    back = box(f"{side}_thigh_back", f"-({P('hpitch_w')} / 2 + 0.6) - {e(100)}", 0, f"{e(100)} - {P('hroll_a')} - 2", 200, 300, 200)
    s = printed(f"{side}_thigh", f"{side}_thigh", cut(f"{side}_thigh_shell", s, fuse(f"{side}_thigh_cuts", notch, back, box(f"{side}_thigh_slant", 0, f"-{sg} * {P('s')} * 96", 44, 400, 190, 80, rot=((1, 0, 0), 24 * sg)))))
    rec = box(f"{side}_thigh_recess", 92, 0, -322, 40, 40, 60)
    rec = common(f"{side}_thigh_groove", cut(f"{side}_tr0", rec, box(f"{side}_tr1", 92, 0, -324, 60, 33, 58)), loft(f"{side}_tr2", [(z, f"({e(w)} + {P('s')} * 3)", f"({e(d)} + {P('s')} * 3)", cx, 0, f) for z, w, d, cx, cy, f in th]))
    cap = common(f"{side}_thigh_cap", loft(f"{side}_thigh_plug", [(z, f"({e(w)} - 1.9 * {T})", f"({e(d)} - 1.9 * {T})", cx, 0, f) for z, w, d, cx, cy, f in th]), box(f"{side}_thigh_lid", 0, 0, -30, 300, 300, 10))
    ha = actuator(f"{side}_thigh", f"{side}_hip_pitch", act(f"{side}_hip_pitch_act", "hpitch", "y", "hpitch"))
    ka = actuator(f"{side}_thigh", f"{side}_knee", act(f"{side}_knee_act", "knee", "y", "knee"))
    kd = cyl(f"{side}_knee_disc", "y", 0, 0, f"-{P('thigh_l')}", mx(39, f"({P('knee_a')} * 1.02)"), f"({mx(122, tw_)} + {P('s')} * 8)")
    kr = cyl(f"{side}_knee_ring", "y", 0, 0, f"-{P('thigh_l')}", f"({mx(39, 'Params.p_knee_a * 1.02')} * 0.6)", f"({mx(122, tw_)} + {P('s')} * 13)")
    add(f"{side}_thigh", "white", s); add(f"{side}_thigh", "black", rec, cap, ha, ka, kd, kr)
    sw, sd = P("shin_w"), P("shin_d")
    sc = [(-40, mx(104, sw), mx(112, sd), 4, 0, P('limb_f')), (-100, mx(120, fl(sw)), mx(138, fl(sd)), -5, 0, P('limb_f')), (-175, mx(112, fl(sw, .8)), mx(130, fl(sd, .8)), -7, 0, P('limb_f')), (-255, mx(88, sw), mx(104, sd), -3, 0, P('limb_f')), (-316, mx(76, sw), mx(90, sd), 0, 0, P('limb_f'))]
    sh_ = shell(f"{side}_shin_raw", sc, bottom="open", top="open")
    sweep = cyl(f"{side}_shin_sweep", "y", 0, 0, 0, f"({mx(39, 'Params.p_knee_a * 1.02')} + 0.8)", 300)
    sh_ = printed(f"{side}_shin", f"{side}_shin", cut(f"{side}_shin_shell", sh_, sweep))
    kc = cut(f"{side}_kneecap", loft(f"{side}_kneecap_l", [(-44, mx(70, f"({sw} * 0.8)"), 42, f"({mx(39, 'Params.p_knee_a * 1.02')})", 0, .3), (0, mx(74, f"({sw} * 0.84)"), 44, f"({mx(39, 'Params.p_knee_a * 1.02')} + {P('s')} * 4)", 0, .3), (34, mx(62, f"({sw} * 0.7)"), 34, f"({mx(39, 'Params.p_knee_a * 1.02')} - {P('s')} * 2)", 0, .3)]), sweep)
    aa = actuator(f"{side}_shin", f"{side}_ankle_pitch", act(f"{side}_ankle_pitch_act", "apitch", "y", "apitch"))
    ad = cyl(f"{side}_ankle_disc", "y", 0, 0, f"-{P('shin_l')}", mx(28, f"({P('apitch_a')} * 1.01)"), f"({mx(76, sw)} + {P('s')} * 5)")
    kb = printed(f"{side}_shin", f"{side}_knee_bracket", bracket(f"{side}_knee_bracket", "knee", f"({P('knee_a')} + {P('tb')} + {P('s')} * 8)"))
    add(f"{side}_shin", "white", sh_, kc); add(f"{side}_shin", "black", aa, ad, kb)
    ac = fuse(f"{side}_ankle_cross", cyl(f"{side}_ac0", "x", -6, 0, 0, 24, 60), cyl(f"{side}_ac1", "y", 0, 0, 0, 20, 70), cyl(f"{side}_ac2", "z", 0, 0, 14, 30, 24))
    add(f"{side}_ankle", "black", ac)
    zf = P("ankle_h"); fc = P("foot_cx"); fl, fw = P("foot_l"), P("foot_w")
    fs = [(f"-{zf}", f"({fw} * 0.97)", f"({fl} * 0.97)", fc, 0, .48), (f"(-{zf} + {P('s')} * 14)", fw, fl, fc, 0, .48), (f"(-{zf} + {P('s')} * 42)", f"({fw} * 0.97)", f"({fl} * 0.93)", f"({fc} - {fl} * 0.025)", 0, .48), (f"(-{zf} + {P('s')} * 74)", f"({fw} * 0.82)", f"({fl} * 0.62)", f"({fc} - {fl} * 0.15)", 0, .48), (f"(-{zf} + {P('s')} * 92)", f"({fw} * 0.74)", f"({fl} * 0.46)", f"({fc} - {fl} * 0.20)", 0, .48)]
    ft = shell(f"{side}_foot_raw", fs, bottom="closed", top="open")
    heel = actuator(f"{side}_foot", f"{side}_ankle_roll", act(f"{side}_ankle_roll_act", "aroll", "x", "aroll"))
    hcv = printed(f"{side}_foot", f"{side}_heel_cover", cover("heel_cover", "aroll", .16, .3)); add(f"{side}_foot", "black", hcv)
    ft = printed(f"{side}_foot", f"{side}_foot", cut(f"{side}_foot_shell", ft, box(f"{side}_foot_slot", P("aroll_x"), 0, P("aroll_z"), f"({P('aroll_d')} + 0.8)", f"({P('aroll_w')} + 0.8)", f"({P('aroll_h')} + 0.8)")))
    sole = box(f"{side}_sole_line", 0, 0, f"-{zf} + {P('s')} * 16", 400, 400, 3)
    add(f"{side}_foot", "white", cut(f"{side}_foot_v", ft, sole)); add(f"{side}_foot", "black", heel)
both(leg)

# ------------------------------------------------------------------ arms
def arm(side, sg):
    ya = cyl(f"{side}_shoulder_hub", "y", 0, 0, 0, 26, 60)
    rr = actuator(f"{side}_shoulder", f"{side}_shoulder_roll", act(f"{side}_shoulder_roll_act", "arm", "x", "sroll"))
    add(f"{side}_shoulder", "black", ya, rr)
    pw, pd = mx(140, f"({P('uarm_w')} + 2 * {T} + 1.4)"), mx(166, f"({P('uarm_d')} + 2 * {T} + 1.4)")
    lip = lambda v, k: f"({v} * {k})"
    ps = [(-86, lip(pw, .97), lip(pd, .97), 0, sg*8, .24), (-70, pw, pd, 0, sg*8, .24), (10, pw, pd, 0, sg*8, .26), (60, lip(pw, .93), lip(pd, .94), 0, sg*5, .30), (88, lip(pw, .74), lip(pd, .78), 0, sg*2, .36)]
    p = shell(f"{side}_pauldron_raw", ps, bottom="open")
    hole = cyl(f"{side}_pauldron_bore", "y", 0, f"-{sg} * {P('s')} * 70", 0, 40, 100)
    p = printed(f"{side}_arm_a", f"{side}_pauldron", cut(f"{side}_pauldron_shell", p, hole))
    dot = common(f"{side}_pauldron_dot", cyl(f"{side}_pd0", "x", 70, f"{sg} * {P('s')} * 30", -58, 10, 80), loft(f"{side}_pd1", [(z, f"({w} + {P('s')} * 3)", f"({d} + {P('s')} * 3)", cx, cy, f) for z, w, d, cx, cy, f in ps[:3]]))
    dot = cut(f"{side}_pauldron_btn", dot, loft(f"{side}_pd2", [(z, f"({w} - 0.4)", f"({d} - 0.4)", cx, cy, f) for z, w, d, cx, cy, f in ps[:3]]))
    add(f"{side}_arm_a", "white", p); add(f"{side}_arm_a", "black", dot)
    uw, ud = P("uarm_w"), P("uarm_d")
    us = [(-52, mx(88, uw), mx(96, ud), 0, 0, P('limb_f')), (f"(-{P('uarm_l')} * 0.5)", mx(94, uw), mx(102, ud), 0, 0, P('limb_f')), (f"(-{P('uarm_l')} * 0.72)", mx(88, uw), mx(96, ud), 0, 0, P('limb_f')), (f"(-{P('uarm_l')} + {P('arm_a')} + 1)", mx(80, f"({uw} * 0.96)"), mx(88, f"({P('farm_d')} * 1.15)"), 0, 0, P('limb_f'))]
    u = printed(f"{side}_upper_arm", f"{side}_upper_arm", shell(f"{side}_upper_arm_shell", us, bottom="open", top="open"))
    yw = actuator(f"{side}_upper_arm", f"{side}_shoulder_yaw", act(f"{side}_shoulder_yaw_act", "arm", "z", "syaw"))
    el = actuator(f"{side}_forearm", f"{side}_elbow", act(f"{side}_elbow_act", "arm", "y", "elbow")); add(f"{side}_forearm", "black", el)
    ed = cyl(f"{side}_elbow_disc", "y", 0, 0, f"-{P('uarm_l')}", mx(28, f"({P('arm_a')} * 1.02)"), f"({mx(80, uw)} + {P('s')} * 5)")
    add(f"{side}_upper_arm", "white", u); add(f"{side}_upper_arm", "black", yw, ed)
    gw, gd = P("farm_w"), P("farm_d")
    fsx = [(-20, mx(78, gw), mx(86, gd), 0, 0, P('limb_f')), (-74, mx(88, f"({gw} + {P('flare')} * 0.5)"), mx(94, gd), 0, 0, P('limb_f')), (-140, mx(74, f"({gw} * 0.94)"), mx(82, f"({gd} * 0.96)"), 0, 0, P('limb_f')), (-198, mx(62, f"({gw} * 0.72)"), mx(68, f"({gd} * 0.80)"), 0, 0, P('limb_f'))]
    f = shell(f"{side}_forearm_raw", fsx, bottom="closed", top="open")
    f = printed(f"{side}_forearm", f"{side}_forearm", cut(f"{side}_forearm_shell", f, cyl(f"{side}_forearm_sweep", "y", 0, 0, 0, f"({mx(28, 'Params.p_arm_a * 1.02')} + 0.8)", 300)))
    led = common(f"{side}_forearm_led", box(f"{side}_led0", 60, 0, -62, 80, 9, 13), loft(f"{side}_led1", [(z, f"({w} + {P('s')} * 3)", f"({d} + {P('s')} * 3)", cx, cy, g) for z, w, d, cx, cy, g in fsx]))
    led = cut(f"{side}_forearm_glow", led, loft(f"{side}_led2", [(z, f"({w} - 0.4)", f"({d} - 0.4)", cx, cy, g) for z, w, d, cx, cy, g in fsx]))
    wrist = cyl(f"{side}_wrist", "z", 0, 0, -217, 22, 26)
    # hand: x is across the knuckles when the arm hangs down, palm faces the thigh
    palm = loft(f"{side}_palm", [(-304, 26, 66, 0, 0, .35), (-270, 34, 76, 0, 0, .35), (-228, 32, 56, 0, 0, .35)])
    back = loft(f"{side}_handback", [(-296, 12, 60, 0, sg*15, .35), (-240, 12, 54, 0, sg*15, .35)])
    dark, light = [wrist, palm], [back]
    for i, (fx, ln) in enumerate(((27, 1.0), (9, 1.08), (-9, 1.0), (-27, 0.84))):
        dark.append(cyl(f"{side}_f{i}j", "z", fx, 0, -330, 5.5, 78 * ln))
        light.append(loft(f"{side}_f{i}a", [(-334, 15, 14, fx, 0, .4), (-309, 17, 15.5, fx, 0, .4)]))
        light.append(loft(f"{side}_f{i}b", [(-334 - 30*ln, 11, 11, fx, 0, .45), (-338, 14, 13.5, fx, 0, .4)]))
    dark.append(box(f"{side}_thumb_j", 45, -sg*4, -276, 12, 14, 34, rot=((0, 1, 0), -28)))
    light.append(box(f"{side}_thumb", 56, -sg*4, -300, 14, 15, 34, rot=((0, 1, 0), -14)))
    add(f"{side}_forearm", "white", f, *light); add(f"{side}_forearm", "black", *dark); add(f"{side}_forearm", "cyan", led)
both(arm)

# ------------------------------------------------------------------ head
add("neck", "black", printed("neck", "neck_ring", fuse("neck_ring", *[cyl(f"neck_{i}", "z", 0, 0, 4 + 9*i, 38 - 3*(i % 2), 9) for i in range(5)])))
hw = P("head_k")
def H(v): return f"({P('s')} * {v} * {hw})"
HZ = f"max({P('s')} * 14; ({P('head_a')} + 0.8) * {SV})"
HB = f"(({P('head_d')} + 2 * {T} + 1.6) * {SV})"
HS = [(f"-{HZ}", mx(f"{H(112)}", HB), H(140), 7, 0, .40), (f"({P('s')} * 10 - {HZ} * 0.3)", mx(f"{H(128)}", HB), H(160), 7, 0, .42), (56, H(148), H(182), 4, 0, .44), (100, H(154), H(190), 0, 0, .46), (142, H(146), H(180), -2, 0, .48), (170, H(118), H(146), -4, 0, .48), (184, H(72), H(92), -4, 0, .48), (190, H(34), H(44), -4, 0, .48)]
hd = shell("head_raw", HS, bottom="open")
# visor: a wide brow that tapers to the chin
brow = box("visor_brow", 90, 0, 92, 110, H(118), 26)
vee = doc.addObject("Part::Wedge", "visor_vee")
for k, v in dict(Xmin=0, Xmax=110, X2min=0, X2max=110).items(): vee.setExpression(k, mm(v)) if v else setattr(vee, k, 0)
vee.Ymin = 0; vee.setExpression("Ymax", mm(100))
vee.setExpression("Zmin", f"-{H(24)} * 1 mm"); vee.setExpression("Zmax", f"{H(24)} * 1 mm"); vee.setExpression("Z2min", f"-{H(59)} * 1 mm"); vee.setExpression("Z2max", f"{H(59)} * 1 mm")
vee.Placement.Rotation = App.Rotation(App.Vector(1, 0, 0), 90); place(vee, 35, 0, -20)
vis = fuse("visor_cut", brow, vee)
hd = cut("head_shell", hd, vis)
hd = printed("head", "head", cut("head_helmet", hd, cyl("head_bore", "z", 0, 0, -30, 46, 60)))
seam = box("head_seam", 0, 0, 108, 400, 400, 2.5)
visor = common("visor", loft("visor_l", [(z, f"({w} - {P('s')} * 7)", f"({d} - {P('s')} * 7)", cx, cy, f) for z, w, d, cx, cy, f in HS]), box("visor_zone", 60, 0, 45, 120, 400, 130))
ears = [cyl(f"ear_{i}", "y", -6, f"{sg} * {H(79)}", 62, 27, 12) for i, sg in enumerate((1, -1))]
earr = [cyl(f"earring_{i}", "y", -6, f"{sg} * {H(80)}", 62, 17, 14) for i, sg in enumerate((1, -1))]
eari = [cyl(f"earin_{i}", "y", -6, f"{sg} * {H(81)}", 62, 12, 15) for i, sg in enumerate((1, -1))]
hp = actuator("head", "head_pitch", act("head_pitch_act", "head", "y", "hdpitch"))
add("head", "white", cut("head_v", hd, common("head_seam_c", seam, box("head_seam_b", -60, 0, 108, 150, 400, 6))), *ears, *eari); add("head", "black", visor, hp, *earr)

# ------------------------------------------------------------------ regenerate and export every size
doc.recompute()
bad = [o.Name for o in doc.Objects if o.isDerivedFrom("Part::Feature") and (not o.isValid() or o.Shape.isNull())]
if bad: print("INVALID", bad[:20])
import Import
def shape(n): return doc.getObject(n).Shape
def stl(shapes, path, tol):
    m = Mesh.Mesh()
    for s in shapes:
        if s.isNull() or not s.Faces: continue
        m.addMesh(MeshPart.meshFromShape(Shape=s, LinearDeflection=tol, AngularDeflection=0.35, Relative=False))
    if m.CountFacets: m.write(path)
    return m.CountFacets

for idx, size in enumerate(("mini", "junior", "human"), start=1):
    sh.set("E2", str(idx)); doc.recompute()
    s = JOB["params"]["s"][idx - 1]
    md = f"{OUT}/generated/meshes/{size}"; shutil.rmtree(md, ignore_errors=True); os.makedirs(md)
    tol = 0.35 * s
    n = sum(stl([shape(o) for o in objs], f"{md}/{link}_{col}.stl", tol) for link, cs in LINKS.items() for col, objs in cs.items())
    parts = {}
    for part, (link, o) in PRINT.items():
        sp = shape(o); c = sp.CenterOfMass if hasattr(sp, "CenterOfMass") else sp.CenterOfGravity
        parts[part] = dict(link=link, volume_m3=sp.Volume * 1e-9, com_mm=[c.x, c.y, c.z], bbox_mm=[sp.BoundBox.XLength, sp.BoundBox.YLength, sp.BoundBox.ZLength], valid=sp.isValid(), solids=len(sp.Solids))
    white = {f"{l}": [shape(o).BoundBox for o in cs.get("white", [])] for l, cs in LINKS.items()}
    acts = {}
    for k, (link, o) in ACTS.items():
        b = shape(o).BoundBox
        acts[k] = dict(link=link, lo=[b.XMin, b.YMin, b.ZMin], hi=[b.XMax, b.YMax, b.ZMax])
    json.dump(dict(size=size, parts=parts, actuators=acts), open(f"{OUT}/generated/cad_{size}.json", "w"), indent=1)
    step = f"{OUT}/generated/step"; os.makedirs(step, exist_ok=True)
    for part, (link, o) in PRINT.items():
        if part.startswith("r_"): continue
        shape(o).exportStep(f"{step}/{size}_{part.removeprefix('l_')}.step")
    if size == "mini":
        os.makedirs(f"{OUT}/print/mini", exist_ok=True)
        for part, (link, o) in PRINT.items():
            sp = shape(o); b = sp.BoundBox; f = f"{OUT}/print/mini"
            if part.endswith("bracket") or part in ("waist", "neck_ring"): stl([sp], f"{f}/{part}.stl", 0.05); continue
            # two-part shells: split on the coronal plane through the part centre
            cx = {"head": -1}.get(part, (b.XMin + b.XMax) / 2)
            big = 400
            fr = Part.makeBox(big, big*2, big*2, App.Vector(cx, -big, -big)); bk = Part.makeBox(big, big*2, big*2, App.Vector(cx - big, -big, -big))
            stl([sp.common(fr)], f"{f}/{part}_front.stl", 0.05); stl([sp.common(bk)], f"{f}/{part}_back.stl", 0.05)
    print("SIZE", size, "facets", n, "invalid", [k for k, v in parts.items() if not v["valid"]])
sh.set("E2", "1"); doc.recompute()
doc.saveAs(f"{OUT}/XIVIX_master.FCStd")
json.dump(LINKS, open(f"{OUT}/generated/links.json", "w"), indent=1)
print("DONE", len(doc.Objects), "objects")
