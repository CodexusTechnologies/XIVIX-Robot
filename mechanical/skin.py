"""The XIVIX exterior: ONE body, shared by every size.

Everything here is in millimetres of the 1.70 m robot, in the frame of the link it belongs to (x forward, y left,
z up). Mini, Junior and Human use these same solids multiplied by their scale and nothing else, so the three
robots look identical. `build()` returns {link: {colour: [solids]}}, the hollow parts that get printed,
and the solid space inside each link.
"""
import math
import FreeCAD as App
import Part
V = App.Vector
WALL = 5.2                       # shell wall at full scale: 1.3 mm Mini, 2.6 mm Junior, 5.2 mm Human
HIP_Y, THIGH, SHIN, ANKLE_H = 100, 380, 360, 100
SH_Y, SH_Z, UARM, YAW_X, ARM_Y, FARM = 200, 538, 318, 30, 40, 222
NECK_Z, N2H = 612, 58
R_HIP, R_KNEE, R_ANKLE, R_ELBOW = 50, 55, 31, 33     # black joint drums


# ------------------------------------------------------------------ sections: rounded polygons with matching topology
def poly(z, pts):
    """Closed wire at height z through (x, y, radius) corners, each rounded by an arc."""
    n = len(pts); P = [V(p[0], p[1], 0) for p in pts]; tan = []
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]; u, w = (a - b), (c - b); lu, lw = u.Length, w.Length
        ang = max(u.getAngle(w), 1e-3); t = min(pts[i][2] / math.tan(ang / 2), .47 * lu, .47 * lw); u.normalize(); w.normalize()
        r = t * math.tan(ang / 2); h = r / math.sin(ang / 2); bis = u + w; bis.normalize(); m = b + bis * (h - r)
        tan.append((b + u * t, m, b + w * t))
    e, up = [], V(0, 0, z)
    for i in range(n):
        s, m, f = (q + up for q in tan[i]); e.append(Part.Arc(s, m, f).toShape()); e.append(Part.makeLine(f, tan[(i + 1) % n][0] + up))
    return Part.Wire(e)


def octo(w, xf, xb, ff=.55, fb=.5, kf=.34, kb=.34, r=18, cy=0.0, rf=None):
    """Eight-sided section: flat front (ff of the width), bevelled to the sides, flat back. Gives planes that catch light."""
    d, h, rf = xf - xb, w / 2, rf or r
    q = [(xf, ff*h, rf), (xf - kf*d, h, r), (xb + kb*d, h, r), (xb, fb*h, r)]
    return [(x, y + cy, a) for x, y, a in q] + [(x, -y + cy, a) for x, y, a in reversed(q)]


def inset(pts, t):
    """Move every edge of the polygon inwards by t (negative t grows it)."""
    n, out = len(pts), []
    for i in range(n):
        a, b, c = (V(*pts[k % n][:2], 0) for k in (i - 1, i, i + 1)); u, w = b - a, c - b; u.normalize(); w.normalize()
        n1, n2 = V(-u.y, u.x, 0), V(-w.y, w.x, 0); k = 1 + n1.dot(n2); m = (n1 + n2) * (t / k); out.append((b.x + m.x, b.y + m.y, max(pts[i][2] - t * .6, 1.5)))
    return out


def loft(secs, t=0.0, lo=0.0, hi=0.0):
    """Smooth solid through [(z, polygon)]; t insets it, lo / hi move the end caps."""
    s = [(z, inset(p, t) if t else p) for z, p in secs]; s[0] = (s[0][0] + lo, s[0][1]); s[-1] = (s[-1][0] + hi, s[-1][1])
    f = Part.makeLoft([poly(z, p) for z, p in s], True, False, False)
    return f if f.Volume > 0 else f.reversed()


def soften(s, r, zs, tol=.6):
    """Fillet the edges that lie in the planes z = zs."""
    e = [x for x in s.Edges if any(abs(x.BoundBox.ZMin - z) < tol and abs(x.BoundBox.ZMax - z) < tol for z in zs)]
    for k in (r, r * .7, r * .4):
        try:
            f = s.makeFillet(k, e)
            if f.isValid() and f.Volume > 0: return f
        except Exception: pass
    print("SOFTEN failed", r, zs); return s


# ------------------------------------------------------------------ solids
def box(cx, cy, cz, dx, dy, dz, rot=None):
    b = Part.makeBox(dx, dy, dz, V(-dx/2, -dy/2, -dz/2))
    if rot: b.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
    b.translate(V(cx, cy, cz)); return b
def cyl(ax, cx, cy, cz, r, h, ch=0.0):
    d = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}[ax]; c = Part.makeCylinder(r, h, V(cx, cy, cz) - d * (h/2), d)
    return c.makeChamfer(ch, [e for e in c.Edges if e.isClosed() and len(e.Vertexes) == 1 and e.Curve.TypeId.endswith("Circle")]) if ch else c
def prism(pts, ax, lo, hi):
    """Extrude a polygon: ax 'x' takes (y, z) points, 'y' takes (x, z) points."""
    q = [V(lo, a, b) if ax == "x" else V(a, lo, b) for a, b in pts]; return Part.Face(Part.makePolygon(q + [q[0]])).extrude(V(hi - lo, 0, 0) if ax == "x" else V(0, hi - lo, 0))
def slot(y, dy, grow=0.0):
    """Rounded opening for the shoulder joint, along y."""
    b = Part.makeBox(118 + 2*grow, dy, 92 + 2*grow, V(-59 - grow, y - dy/2, -46 - grow)); return b.makeFillet(24, [e for e in b.Edges if e.BoundBox.YLength > dy - 1 and e.BoundBox.XLength < 1])
def fuse(*s): return s[0].multiFuse(list(s[1:])) if len(s) > 1 else s[0]
def cut(a, *b): return a.cut(b[0] if len(b) == 1 else Part.makeCompound(list(b)))
def both(p): return [p, p.mirror(V(0, 0, 0), V(0, 1, 0))]
def groove(body, core, *lines): return cut(body, *[l.cut(core) for l in lines])      # panel line down to the inset core


def build():
    L, PRINT, ENV = {}, {}, {}      # ENV: solid space inside each link, for the packaging check
    def add(link, col, *s): L.setdefault(link, {}).setdefault(col, []).extend(s)
    def part(link, name, s, col="white"): PRINT[name] = (link, s); add(link, col, s); return s

    # ================================================================ torso
    A = [(192, octo(236, 88, -84, .56, .6, .36, .3, 20)), (204, octo(254, 95, -90, .56, .6, .36, .3, 20)), (260, octo(282, 101, -95, .56, .6, .36, .3, 20)), (330, octo(312, 105, -100, .56, .6, .36, .3, 20)), (400, octo(330, 104, -102, .56, .6, .38, .3, 20)), (470, octo(330, 98, -100, .55, .6, .40, .3, 22))]
    ab = loft(A); ab_in = loft(A, WALL, WALL, 1)
    # chest armour stands proud of the abdomen, widest at the pectorals, sloping to the collar like a trapezius
    C = [(250, octo(306, 118, -104, .40, .56, .40, .28, 14)), (320, octo(336, 130, -110, .40, .56, .42, .28, 14)), (400, octo(350, 139, -114, .40, .56, .43, .28, 14)), (470, octo(350, 137, -114, .40, .56, .43, .28, 16)), (530, octo(340, 119, -108, .40, .54, .43, .30, 20)), (568, octo(300, 96, -96, .42, .52, .42, .32, 24)), (598, octo(238, 68, -76, .46, .5, .38, .34, 26))]
    ch = soften(loft(C), 9, [598]); ch_in = loft(C, WALL, -2, -WALL); ch_core = loft(C, 4.2, -4, 4)
    # lower border: flat under the centre panel, then falling away to the flanks
    below = prism([(-400, 0), (400, 0), (400, 236), (190, 292), (64, 352), (-64, 352), (-190, 292), (-400, 236)], "x", -40, 300)
    back = prism([(-400, 0), (400, 0), (400, 262), (190, 292), (90, 268), (-90, 268), (-190, 292), (-400, 262)], "x", -300, -39.9)
    ch = cut(ch, below, back)
    seams = []
    for sg in (1, -1):
        seams += [prism([(sg*62, 340), (sg*65.4, 340), (sg*65.4, 470), (sg*62, 470)], "x", 40, 300), prism([(sg*62, 468), (sg*65.4, 468), (sg*122, 566), (sg*118, 568)], "x", 30, 300)]
    ch = groove(ch, ch_core, *seams)
    centre = common_ = loft([(z, [(x + 5 if x > 0 else x, y, r) for x, y, r in p]) for z, p in C]).common(prism([(-60, 354), (60, 354), (60, 470), (92, 526), (-92, 526), (-60, 470)], "x", 60, 300))
    neck_hole = cyl("z", -8, 0, 600, 58, 60); arms = [cyl("y", 0, sg*196, SH_Z, 60, 100) for sg in (1, -1)]
    shell = cut(fuse(cut(ch, ch_in), cut(ab, ab_in), loft(C, WALL - .5).common(box(0, 0, 458, 600, 600, 22)).cut(ab_in), centre.cut(ch_in)), neck_hole, *arms, cyl("z", 0, 0, 190, 62, 40))
    part("trunk", "torso", shell)
    ENV["trunk"] = [ab_in, ch_in, cyl("z", -6, 0, 600, 58, 24)]
    logo = []
    for i, (c, y) in enumerate(zip("XIVIX", (42, 22, 0, -22, -42))):
        X, z, h, th = 126, 486, 30, 7
        if c == "I": logo.append(box(X, y, z, 90, th, h))
        if c == "X": logo += [box(X, y, z, 90, th, h*1.22, ((1, 0, 0), a)).common(box(X, y, z, 90, 60, h)) for a in (33, -33)]
        if c == "V": logo += [box(X, y + k*5.5, z, 90, th, h*1.06, ((1, 0, 0), -20*k)).common(box(X, y, z, 90, 60, h)) for k in (1, -1)]
    lz = loft([(z, [(x + 6.2 if x > 0 else x, y, r) for x, y, r in p]) for z, p in C]); add("trunk", "black", fuse(*logo).common(lz).cut(ch_core))
    strip = lambda g: loft([(z, inset(p, -g)) for z, p in C])
    for sg in (1, -1): add("trunk", "cyan", box(110, sg*101, 356, 120, 5, 46, ((1, 0, 0), 38*sg)).common(strip(1.4)).cut(ch_core))
    add("trunk", "black", cyl("z", -6, 0, 594, 60, 18, 3), *[cyl("z", -6, 0, 606 + 4*i, 54 - 4*i, 5) for i in range(1)])
    for sg in (1, -1): add("trunk", "black", cyl("y", 0, sg*147, SH_Z, 40, 5))
    # back: spine recess, vents
    add("trunk", "black", *[box(-112, 0, z, 12, 66, 7) for z in (420, 438, 456, 474)])

    # ================================================================ waist and pelvis
    part("trunk", "waist", fuse(cyl("z", 0, 0, 180, 80, 34), cyl("z", 0, 0, 176, 84, 7, 2), cyl("z", 0, 0, 188, 84, 7, 2)), "black")
    P = [(-76, octo(84, 53, -50, .6, .6, .3, .3, 12)), (-50, octo(140, 72, -72, .5, .6, .34, .3, 16)), (0, octo(238, 90, -94, .44, .56, .38, .32, 18)), (46, octo(286, 97, -106, .44, .54, .38, .34, 18)), (90, octo(270, 95, -104, .46, .56, .34, .33, 18)), (130, octo(248, 92, -97, .5, .6, .32, .3, 18)), (166, octo(224, 86, -90, .52, .6, .32, .3, 18))]
    pel = soften(loft(P), 5, [-76, 166]); pel_in = loft(P, WALL, WALL, 2)
    # leg openings: straight high-cut lines from the hip to the crotch
    legs = [prism([(sg*7, -140), (sg*8, -86), (sg*12, -64), (sg*42, -44), (sg*112, 24), (sg*168, 48), (sg*260, 50), (sg*260, -140)], "x", -300, 300) for sg in (1, -1)]
    pel = cut(pel, pel_in, *legs)
    B = [(z, inset(p, -7)) for z, p in P[1:]]
    belt = loft(B, 0, 0, -3).cut(loft([(z, inset(p, 1)) for z, p in P[1:]], 0, -1, 3))
    vee = prism([(-300, 190), (300, 190), (300, 60), (150, 46), (52, -2), (34, -10), (-34, -10), (-52, -2), (-150, 46), (-300, 60)], "x", 0, 300)
    vee = cut(vee, prism([(-300, 60), (300, 60), (300, 190), (-300, 190)], "x", 0, 300).cut(prism([(-300, 60), (300, 60), (300, 76), (150, 76), (92, 112), (-92, 112), (-150, 76), (-300, 76)], "x", 0, 300)))
    belt = cut(belt.common(vee), *legs)
    # the front corners of the hip armour are loose plates, hinged along their top edge with a light spring: the thigh
    # pushes them open when the leg comes up past 45 degrees, as in a deep squat, and they fall shut again
    whole = fuse(pel, belt); wing = lambda sg, g: prism([(sg*(18 + g), -140), (sg*(18 + g), -20), (sg*(42 + g), 118 - g), (sg*200, 118 - g), (sg*200, -140)], "x", 14 + g, 300)
    part("trunk", "pelvis", cut(whole, wing(1, 0), wing(-1, 0)))
    for side, sg in (("l", 1), ("r", -1)): part("trunk", f"{side}_hip_plate", whole.common(wing(sg, 2.2)))
    ENV["trunk"] += [pel_in, cyl("z", 0, 0, 180, 84, 34)]

    # ================================================================ legs
    def leg(side, sg):
        o = lambda pts: pts if sg > 0 else [(x, -y, r) for x, y, r in reversed(pts)]
        # hip: drum of the pitch joint. The roll motor sits in the thigh, so nothing shows behind the pelvis
        add(f"{side}_hip_b", "black", cyl("y", 0, 0, 0, R_HIP - 1, 84, 4), cyl("z", 0, 0, 52, 34, 26))
        # thigh: full quadriceps in front, hamstring behind, narrowing to the knee
        T = [(-345, octo(123, 64, -61, .64, .76, .30, .28, 14)), (-318, octo(130, 70, -66, .64, .76, .30, .28, 14)), (-250, octo(141, 82, -79, .56, .70, .34, .32, 26, 2)), (-165, octo(153, 94, -88, .50, .56, .35, .35, 34, 4)), (-80, octo(158, 96, -92, .50, .56, .35, .35, 36, 5)), (-10, octo(154, 88, -88, .50, .56, .35, .35, 34, 6)), (44, octo(138, 70, -76, .46, .52, .38, .36, 20, 6))]
        T = [(z, o(p)) for z, p in T]; th = soften(loft(T), 5, [-345]); th_in = loft(T, WALL, -2, 2); core = loft(T, 3.6, -4, 4)
        top = prism([(sg*-300, -76), (sg*-52, -72), (sg*-32, -62), (sg*22, -3), (sg*84, 20), (sg*300, 30), (sg*300, 300), (sg*-300, 300)], "x", -300, 300)
        knee_rear = prism([(-400, -400), (-24, -400), (-24, -345), (-64, -286), (-400, -270)], "y", -300, 300)
        hip_rear = prism([(-400, 100), (-10, 100), (-46, 4), (-70, -20), (-400, -34)], "y", -300, 300)
        notch = prism([(sg*4, -400), (sg*4, -276), (sg*10, -270), (sg*44, -270), (sg*44, -400)], "x", 20, 300)
        frame = lambda a, b: a.cut(b)
        n_in = prism([(sg*7.4, -400), (sg*7.4, -277), (sg*11.4, -273.4), (sg*40.6, -273.4), (sg*40.6, -400)], "x", 19, 301)
        th = groove(cut(th, th_in, top, knee_rear, hip_rear), core, frame(notch, n_in), prism([(-24, -60), (-20.6, -60), (-8, -290), (-11.4, -290)], "y", sg*40 if sg > 0 else -300, 300 if sg > 0 else -40))
        part(f"{side}_thigh", f"{side}_thigh", th)
        boot = loft(T, WALL - .6).common(prism([(-300, -57), (300, -57), (300, -54), (-300, -54)], "y", -300, 300)); add(f"{side}_thigh", "black", boot)      # flexible dust boot
        ENV[f"{side}_thigh"] = [th_in, cyl("y", 0, 0, 0, 58, 120), cyl("y", 0, 0, -THIGH, R_KNEE, 128)]
        # knee: drum with bolted discs, and a white patella that belongs to the thigh side
        for k in (1, -1):
            add(f"{side}_thigh", "black", cut(cyl("y", 0, k*66, -THIGH, 46, 8, 3), cyl("y", 0, k*71, -THIGH, 34, 6)), cyl("y", 0, k*66, -THIGH, 25, 9, 2))
        add(f"{side}_shin", "black", cyl("y", 0, 0, 0, R_KNEE - 1, 111, 2))
        cap = [(-42, octo(76, 74, 40, .74, .9, .5, .1, 7)), (-26, octo(86, 79, 40, .74, .9, .5, .1, 8)), (10, octo(90, 80, 40, .74, .9, .5, .1, 8)), (30, octo(84, 75, 40, .74, .9, .5, .1, 7))]
        add(f"{side}_shin", "white", soften(loft(cap), 3, [-42, 30]).cut(cyl("y", 0, 0, 0, R_KNEE + .5, 300)))
        # shin: strong calf high up, long taper to the ankle
        S = [(-326, octo(76, 40, -42, .58, .66, .32, .32, 16)), (-286, octo(95, 56, -60, .68, .76, .28, .28, 16)), (-225, octo(105, 63, -78, .64, .78, .28, .28, 18, 1)), (-150, octo(122, 71, -98, .66, .80, .27, .27, 18, 2)), (-95, octo(126, 73, -101, .66, .80, .27, .27, 18, 2)), (-52, octo(124, 71, -94, .64, .80, .28, .27, 18, 1)), (-20, octo(120, 67, -72, .56, .64, .30, .32, 18, 0))]
        S = [(z, o(p)) for z, p in S]; sh = soften(loft(S), 5, [-326]); s_core = loft(S, 3.6, -4, 4)
        stop = prism([(400, -50), (56, -50), (40, -52), (-20, -58), (-62, -70), (-84, -92), (-400, -150), (-400, 100), (400, 100)], "y", -300, 300)
        sh = groove(cut(sh, loft(S, WALL, -2, 2), stop, cyl("y", 0, 0, 0, R_KNEE + 2.5, 300)), s_core, *[prism([(-30, -96), (-26.8, -96), (-12, -300), (-15.2, -300)], "y", a, b) for a, b in ((30, 200), (-200, -30))])
        part(f"{side}_shin", f"{side}_shin", sh)
        ENV[f"{side}_shin"] = [loft(S, WALL, -2, 2)]
        for k in (1, -1): add(f"{side}_shin", "black", cut(cyl("y", 0, k*37, -SHIN, R_ANKLE, 13, 2.5), cyl("y", 0, k*44, -SHIN, 21, 5)), cyl("y", 0, k*38, -SHIN, 14, 13, 2))
        add(f"{side}_shin", "black", cyl("z", 0, 0, -330, 30, 26))
        add(f"{side}_ankle", "black", cyl("y", 0, 0, 0, 24, 60), cyl("x", 0, 0, 0, 20, 78, 3), cyl("z", 0, 0, -10, 27, 34))
        # boot
        z0 = -ANKLE_H
        def last(z, w, xf, xb, toe, r=20): return z0 + z, octo(w, xf, xb, toe, .62, .22, .2, r)
        F = [last(0, 136, 170, -112, .5, 22), last(8, 144, 178, -118, .5, 24), last(28, 146, 178, -119, .5, 24), last(44, 138, 150, -117, .5, 24), last(62, 120, 100, -110, .52, 24), last(82, 102, 62, -100, .55, 22), last(100, 96, 50, -90, .58, 20)]
        bt = soften(loft(F), 3, [z0]); f_core = loft(F, 3.4, -4, 4)
        well = fuse(cyl("z", -2, 0, -10, 41, 60), box(-2, 0, 0, 74, 66, 40))
        sole = box(0, 0, z0 + 17, 500, 300, 3.2); heel = prism([(-72, z0 + 17), (-68.6, z0 + 17), (-52, 60), (-55.4, 60)], "y", -300, 300)
        bt = groove(cut(bt, loft(F, WALL, WALL, 2), well), f_core, sole, heel)
        collar_cut = prism([(-400, 60), (-400, -8), (-70, -8), (-30, -14), (30, -14), (62, 4), (400, 4), (400, 60)], "y", -300, 300)
        part(f"{side}_foot", f"{side}_foot", cut(bt, collar_cut)); add(f"{side}_foot", "black", loft(F, WALL - .5).common(box(0, 0, z0 + 46, 500, 300, 8)))
    leg("l", 1); leg("r", -1)

    # ================================================================ arms
    def arm(side, sg):
        o = lambda pts: pts if sg > 0 else [(x, -y, r) for x, y, r in reversed(pts)]
        add(f"{side}_shoulder", "black", cyl("y", 0, -sg*30, 0, 37, 25, 3))
        # pauldron: rounded armour bell around the roll and yaw motors; the arm hangs from its middle, ARM_Y out
        D = [(-138, octo(130, 80, -80, .56, .56, .28, .28, 26, 46)), (-124, octo(135, 82, -82, .56, .56, .28, .28, 27, 48)), (-50, octo(130, 81, -81, .56, .56, .28, .28, 28, 49)), (4, octo(122, 78, -78, .56, .56, .28, .28, 30, 48)), (40, octo(110, 70, -70, .60, .60, .28, .28, 30, 46)), (60, octo(86, 55, -55, .58, .58, .28, .28, 30, 43)), (71, octo(60, 39, -39, .58, .58, .28, .28, 22, 40))]
        D = [(z, o(p)) for z, p in D]; pa = soften(soften(loft(D), 8, [71]), 5, [-138]); d_core = loft(D, 3.6, -4, 4)
        pa = groove(cut(pa, loft(D, WALL, -2, -WALL), slot(-sg*20, 60, 0)), d_core, box(0, 0, -120, 400, 400, 3))
        part(f"{side}_arm_a", f"{side}_pauldron", pa)
        add(f"{side}_arm_a", "black", cut(slot(-sg*10.5, 5, -1.2), cyl("y", 0, -sg*10, 0, 30, 20)), cyl("y", 0, -sg*12, 0, 29, 12, 2))
        cuff = [(-150, inset(D[0][1], 8)), (-132, inset(D[1][1], 8))]; add(f"{side}_arm_a", "black", loft(cuff))
        ENV[f"{side}_arm_a"] = [loft(D, WALL, -2, -WALL), loft(cuff), box(0, -sg*20, -4, 110, 60, 92)]
        grow = loft([(z, inset(p, -2.2)) for z, p in D]); add(f"{side}_arm_a", "black", cyl("x", 80, sg*6, -92, 9, 60).common(grow).cut(d_core))
        # upper arm: slim and hollow. The link frame sits on the yaw axis, YAW_X ahead of the arm centre line
        U = [(-310, octo(80, 40, -52, .56, .60, .30, .30, 20)), (-285, octo(94, 51, -72, .75, .78, .20, .20, 14)), (-250, octo(99, 53, -75, .75, .78, .20, .20, 15)), (-200, octo(100, 54, -76, .75, .78, .20, .20, 15)), (-151, octo(99, 53, -74, .75, .78, .20, .20, 15))]
        ua = soften(loft(U), 3, [-310]); u_core = loft(U, 3.6, -4, 4)
        flex = prism([(400, -400), (400, -281), (54, -284), (20, -296), (-30, -307), (-400, -307), (-400, -400)], "y", -300, 300)
        ua = groove(cut(ua, loft(U, WALL, -2, 2), flex, cyl("y", 0, 0, -UARM, R_ELBOW + 2, 300)), u_core, box(-11, 0, -222, 3.2, 300, 90))
        e = loft(U, WALL, -2, 2); e.translate(V(-YAW_X, 0, 0)); ENV[f"{side}_upper_arm"] = [e]; ua.translate(V(-YAW_X, 0, 0)); part(f"{side}_upper_arm", f"{side}_upper_arm", ua); add(f"{side}_upper_arm", "black", cyl("z", -YAW_X - 6, 0, -151, 42, 6))
        for k in (1, -1):
            for q in (cut(cyl("y", -YAW_X, k*43, -UARM, 25, 8, 2), cyl("y", -YAW_X, k*47, -UARM, 17, 5)), cyl("y", -YAW_X, k*43, -UARM, 11, 9, 1.5)): add(f"{side}_upper_arm", "black", q)
        # forearm: fullest just below the elbow, tapering to the wrist
        G = [(-198, octo(78, 40, -56, .56, .60, .30, .30, 20)), (-186, octo(91, 50, -70, .75, .78, .20, .20, 14)), (-150, octo(95, 52, -73, .75, .78, .20, .20, 15)), (-100, octo(100, 54, -76, .75, .78, .20, .20, 15)), (-55, octo(98, 53, -75, .75, .78, .20, .20, 15)), (-14, octo(88, 46, -62, .60, .64, .28, .28, 18))]
        fa = soften(loft(G), 3, [-198]); g_core = loft(G, 3.6, -4, 4)
        fl = prism([(400, 60), (400, -56), (54, -50), (20, -36), (-30, -22), (-400, -17), (-400, 60)], "y", -300, 300)
        fa = groove(cut(fa, loft(G, WALL, WALL, 2), fl, cyl("y", 0, 0, 0, R_ELBOW + 2, 300)), g_core, box(0, 0, -178, 300, 300, 3), box(70, sg*20, -118, 100, 2.6, 118))
        part(f"{side}_forearm", f"{side}_forearm", fa)
        add(f"{side}_forearm", "black", cyl("y", 0, 0, 0, R_ELBOW - 1, 77, 3), loft(G, WALL - .6).common(box(0, 0, -46, 300, 300, 5)))
        gl = loft([(z, inset(p, -1.4)) for z, p in G]); add(f"{side}_forearm", "cyan", box(70, sg*2, -78, 100, 9, 17).common(gl).cut(g_core), box(60, sg*8, -168, 100, 16, 4).common(gl).cut(g_core))
        ENV[f"{side}_forearm"] = [loft(G, WALL, WALL, 2)]
        # hand: own link, frame on the wrist axis. Fingers hang down, palm towards the thigh
        add(f"{side}_forearm", "black", cyl("z", -4, 0, -198, 27, 8, 1.5), *[box(-4 + k*24, 0, -212, 7, 26, 34) for k in (1, -1)])
        blk = [cyl("x", -4, 0, 0, 14, 40, 2), box(-4, 0, -12, 34, 22, 20), loft([(-88, octo(28, 38, -40, .6, .6, .2, .2, 6)), (-45, octo(33, 41, -43, .6, .6, .2, .2, 8)), (-17, octo(31, 32, -36, .6, .6, .2, .2, 8))])]
        plate = [(-86, octo(12, 39, -41, .6, .6, .12, .12, 4, sg*19)), (-46, octo(15, 43, -45, .6, .6, .12, .12, 4, sg*21)), (-17, octo(14, 34, -38, .6, .6, .12, .12, 4, sg*20))]; wht = [soften(loft(plate), 2, [-86, -17])]
        for fx, ln in ((29, .96), (9.5, 1.06), (-10, 1.0), (-29.5, .84)):
            z = -87; blk.append(cyl("z", fx, 0, z - 39*ln, 6.2, 80*ln))
            for a, b, w0, w1 in ((-1, -34*ln, 18.4, 17), (-37*ln, -60*ln, 17, 15.4), (-63*ln, -88*ln, 15.4, 10)):
                wht.append(soften(loft([(z + b, octo(w1, w1/2, -w1/2, .6, .6, .25, .25, 4)), (z + a, octo(w0, w0/2, -w0/2, .6, .6, .25, .25, 4))]), 2, [z + a, z + b])); wht[-1].translate(V(fx, 0, 0))
        for cx, cz, ln, w in ((49, -50, 34, 19.5), (63, -81, 28, 17)):
            q = loft([(-ln/2, octo(w*.84, w*.42, -w*.42, .6, .6, .25, .25, 4)), (ln/2, octo(w, w/2, -w/2, .6, .6, .25, .25, 4))]); q.rotate(V(0, 0, 0), V(0, 1, 0), -24); q.translate(V(cx, -sg*5, cz)); wht.append(q)
        t = cyl("z", 0, 0, 0, 6.5, 62); t.rotate(V(0, 0, 0), V(0, 1, 0), -24); t.translate(V(52, -sg*5, -58)); blk.append(t)
        part(f"{side}_hand", f"{side}_hand", fuse(*blk), "black"); add(f"{side}_hand", "white", *wht)
    arm("l", 1); arm("r", -1)

    # ================================================================ neck and head
    part("neck", "neck_ring", fuse(*[cyl("z", 0, 0, 5 + 8*i, 47 - 3*(i % 2), 8.2, 1) for i in range(8)]), "black")
    for sg in (1, -1): add("neck", "black", cyl("z", 18, sg*44, 18, 5, 50), cyl("z", -10, sg*50, 18, 5, 50))
    E = [(-42, octo(104, 78, -62, .42, .6, .46, .3, 16)), (-20, octo(126, 92, -80, .42, .6, .46, .3, 20)), (30, octo(150, 100, -94, .44, .6, .44, .32, 28)), (80, octo(158, 102, -100, .46, .6, .42, .34, 34)), (125, octo(154, 96, -98, .48, .6, .40, .36, 38)), (160, octo(130, 74, -82, .5, .6, .38, .36, 38)), (182, octo(84, 42, -54, .52, .6, .36, .36, 28)), (190, octo(44, 18, -30, .54, .6, .34, .34, 14))]
    raw = loft(E); hd = soften(raw, 6, [190]); hin = loft(E, WALL, -2, -WALL); h_core = loft(E, 3.8, -4, 0)
    jaw = prism([(400, -60), (52, -60), (34, -26), (-10, -20), (-46, -34), (-400, -44), (-400, -200), (400, -200)], "y", -300, 300)      # chin low, open at the throat
    # visor: broad brow that narrows between two armoured cheeks and drops to the chin
    vis = [(-70, 104), (70, 104), (66, 84), (42, 40), (27, -4), (24, -60), (-24, -60), (-27, -4), (-42, 40), (-66, 84)]
    vcut = prism(vis, "x", 26, 300); grow = lambda k: prism([(y + (k if y > 0 else -k), z + (k if z > 100 else 0)) for y, z in vis], "x", 26, 300)
    helm = cut(hd, hin, vcut, jaw, cyl("z", -8, 0, -40, 52, 60))
    cheek = [prism([(sg*76, 82), (sg*52, 38), (sg*37, -4), (sg*34, -60), (sg*37.2, -60), (sg*40.2, -5), (sg*55, 36), (sg*79, 80)], "x", 40, 300) for sg in (1, -1)]
    helm = groove(helm, h_core, *cheek, prism([(-300, 108), (30, 108), (30, 111), (-300, 111)], "y", -300, 300))
    part("head", "head", helm)
    add("head", "black", cut(loft(E, 7).common(prism([(-84, 114), (84, 114), (56, 40), (38, -4), (34, -52), (-34, -52), (-38, -4), (-56, 40)], "x", 20, 300)), loft(E, 11)))
    ENV["head"] = [hin, cyl("z", 0, 0, -30, 52, 60)]
    for sg in (1, -1):
        add("head", "white", cut(cyl("y", -10, sg*78, 46, 29, 14, 3), cyl("y", -10, sg*85, 46, 21, 8)), cyl("y", -10, sg*79, 46, 13, 13, 2)); add("head", "black", cyl("y", -10, sg*77, 46, 21.5, 12))
    return L, PRINT, ENV

