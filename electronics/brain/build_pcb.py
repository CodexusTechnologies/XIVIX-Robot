"""Place, pour and export the Brain PCB from design.py. Usage: /usr/bin/python3 build_pcb.py place|finish"""
import math, re, sys, json, os
import pcbnew
from pcbnew import VECTOR2I, FromMM as mm, ToMM
from design import PARTS
FPDIR = "/usr/share/kicad/footprints/"
W, H = 52.0, 58.0
OUT = os.environ.get("BOARD", "xivix_brain.kicad_pcb")
ED = 3.1
# ref: (x, y, rotation) in top view; side comes from design.py
FIX = {
 "U13": (26, 7, 0), "J13": (3.5, 10.35, 270), "J12": (ED, 19.7, 270), "J10": (ED, 28.6, 270), "J3": (ED, 38.5, 270),
 "J14": (47.5, 14, 90), "J11": (W-ED, 28.2, 90), "J9": (W-ED, 37.2, 90),
 "U8": (26, 33.4, 0), "Y1": (13.6, 27.6, 90), "U9": (26, 45.2, 0), "U12": (39.6, 38, 90), "J2": (41.3, 47.4, 0),
 "J4": (2.9, 53.9, 0), "J5": (13.2, 53.9, 0), "J6": (23.5, 53.9, 0), "J7": (33.8, 53.9, 0), "J8": (44.1, 53.9, 0),
 "H1": (2.5, 2.5, 0), "H2": (49.5, 2.5, 0), "H3": (2.5, 45.9, 0), "H4": (49.5, 45.9, 0),
 "U14": (11.2, 10.9, 0), "R50": (9.8, 7.8, 0), "R51": (9.8, 13.3, 0), "SW1": (10.5, 21.6, 0), "SW2": (39.2, 23.4, 0), "U17": (39.2, 3.6, 0), "U15": (39, 9, 0), "U16": (39, 14.6, 0), "MK1": (10.2, 2.5, 0),
 # bottom: two mirrored 5 V / 8 A converters, then the battery path left to right
 "J1": (8.9, 46.9, 180), "F1": (20.7, 46.9, 180), "Q1": (26.6, 46.9, 0), "RS1": (32.6, 46.9, 180), "Q2": (34.0, 41.3, 0), "D1": (28.8, 50.6, 0),
 "U3": (8.5, 37.6, 0), "L3": (13.0, 37.6, 0), "U4": (17.6, 37.6, 0), "L4": (22.2, 37.6, 0), "D2": (19.9, 41.8, 0), "D3": (11.7, 41.8, 0),
 "J16": (W-ED, 38.6, 90), "J17": (ED, 38.2, 270), "J15": (W-ED, 29.5, 90), "U5": (39.6, 42.2, 90), "U6": (7.0, 29.4, 90), "U7": (32.0, 29.4, 90)}
VIN_CAPS, OUT_CAPS = {}, {}
def nth(net, side, val): return [r for r, p in PARTS.items() if r[0] == "C" and p["val"].startswith(val) and net in p["pins"].values()]
for k, u, l, rs, x0 in (("A", "U1", "L1", "RS2", 14.0), ("B", "U2", "L2", "RS3", 38.0)):
    FIX[u] = (x0, 12, 0); FIX[l] = (x0, 19.7, 90); FIX[rs] = (x0, 28.2, 90)
    a, b = [r for r in nth("VMOT", "B", "22u") if PARTS[r]["near"].startswith(u)]
    FIX[a] = (x0 + 4.4, 12.6, 90); FIX[b] = (x0 - 4.4, 12.6, 90)
    c = nth(f"RAIL_{k}", "B", "47u")
    FIX[c[0]] = (x0 - 6.4, 21.6, 270); FIX[c[1]] = (x0 + 6.4, 21.6, 270); FIX[c[2]] = (x0 + 4.0, 26.9, 90)
    FIX[nth(f"SERVO_{k}", "B", "100u")[0]] = (x0 + 4.0, 32.0, 270)

def courtyard(fp):
    lib, n = fp.split(":"); t = open(f"{FPDIR}{lib}.pretty/{n}.kicad_mod").read()
    xs, ys = [], []
    if lib == "RF_Module": return (-9.8, -6.9, 9.8, 13.4)
    if lib == "MountingHole": return (-2.15, -2.15, 2.15, 2.15)
    for body in t.split("(fp_")[1:]:
        if "F.CrtYd" not in body.split("(pad ")[0]: continue
        body = body.split("(pad ")[0]
        c = re.match(r"circle\s+\(center ([-\d.]+) ([-\d.]+)\)\s*\(end ([-\d.]+) ([-\d.]+)\)", body)
        if c: r = math.hypot(float(c[3])-float(c[1]), float(c[4])-float(c[2])); xs += [float(c[1])-r, float(c[1])+r]; ys += [float(c[2])-r, float(c[2])+r]; continue
        for x, y in re.findall(r"\((?:start|end|mid|xy) ([-\d.]+) ([-\d.]+)\)", body): xs.append(float(x)); ys.append(float(y))
    return min(xs), min(ys), max(xs), max(ys)

def rect(fp, x, y, rot, side):
    x0, y0, x1, y1 = courtyard(fp)
    if side == "B": x0, x1 = -x1, -x0
    a = math.radians(rot); c, s = round(math.cos(a)), round(math.sin(a))
    P = [(px*c + py*s, -px*s + py*c) for px in (x0, x1) for py in (y0, y1)]
    return x + min(p[0] for p in P), y + min(p[1] for p in P), x + max(p[0] for p in P), y + max(p[1] for p in P)
hit = lambda a, b, m=0.0: a[0] < b[2] - m and b[0] < a[2] - m and a[1] < b[3] - m and b[1] < a[3] - m

def add(board, ref, x, y, rot):
    p = PARTS[ref]; lib, n = p["fp"].split(":")
    f = pcbnew.FootprintLoad(f"{FPDIR}{lib}.pretty", n)
    f.SetFPID(pcbnew.LIB_ID(lib, n)); f.SetReference(ref); f.SetValue(p["val"]); board.Add(f)
    f.SetPosition(VECTOR2I(mm(x), mm(y)))
    if p["side"] == "B": f.Flip(f.GetPosition(), True)      # mirrored left-right as seen from the top
    f.SetOrientationDegrees(rot + (180 if p["side"] == "B" else 0))      # KiCad stores bottom parts mirrored in y
    for pad in f.Pads():
        net = p["pins"].get(pad.GetNumber())
        if pad.GetNumber() == "MP" or (ref == "U8" and False): net = "GND"
        if ref in ("Q1", "Q2") and pad.GetNumber() == "": pass
        if ref == "J13" and pad.GetNumber() == "S1": net = "GND"
        if net: pad.SetNet(board.FindNet(net))
    f.Reference().SetTextSize(VECTOR2I(mm(.6), mm(.6))); f.Reference().SetTextThickness(mm(.1))
    f.Value().SetVisible(False)
    if ref[0] in "RC" and not ref.startswith("RS"): f.Reference().SetVisible(False)
    if ref == "U13":                                         # the antenna overhangs the board edge, no copper there anyway
        for z in list(f.Zones()): f.Remove(z)
    return f

def zone(board, net, layers, pts, prio, clr=0.2, solid=True):
    z = pcbnew.ZONE(board); ls = pcbnew.LSET()
    for l in layers: ls.AddLayer(getattr(pcbnew, l))
    z.SetLayerSet(ls); z.SetNet(board.FindNet(net)); z.SetAssignedPriority(prio); z.SetLocalClearance(mm(clr)); z.SetMinThickness(mm(.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if solid else pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(mm(.2)); z.SetThermalReliefSpokeWidth(mm(.25)); z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    o = z.Outline(); o.NewOutline()
    for x, y in pts: o.Append(mm(x), mm(y))
    board.Add(z); return z
box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

def netclass():
    """Clearance and widths for a standard 6-layer process (0.13 mm track and gap, 0.2 mm drill)."""
    f = OUT.replace("_pcb", "_pro"); j = json.load(open(f)); c = j.setdefault("net_settings", {}).setdefault("classes", [{}])[0]
    c.update(name="Default", clearance=.13, track_width=.15, via_diameter=.45, via_drill=.2, diff_pair_gap=.15, diff_pair_width=.15, microvia_diameter=.3, microvia_drill=.1); json.dump(j, open(f, "w"), indent=2)

def place():
    b = pcbnew.NewBoard(OUT); b.SetCopperLayerCount(6)
    ds = b.GetDesignSettings(); ds.SetBoardThickness(mm(1.6))
    ds.m_TrackMinWidth = mm(.13); ds.m_ViasMinSize = mm(.45); ds.m_MinThroughDrill = mm(.2); ds.m_ViasMinAnnularWidth = mm(.1); ds.m_CopperEdgeClearance = mm(.25); ds.m_MinClearance = mm(.13); ds.m_HoleToHoleMin = mm(.2); ds.m_HoleClearance = mm(.2)
    ds.m_SolderMaskMinWidth = 0; ds.m_MinResolvedSpokes = 1; ds.m_MinSilkTextHeight = mm(.6); ds.m_MinSilkTextThickness = mm(.08); ds.m_SilkClearance = 0; ds.m_SolderMaskExpansion = mm(.04)
    for n in sorted({n for p in PARTS.values() for n in p["pins"].values()}): b.Add(pcbnew.NETINFO_ITEM(b, n))
    for a, c in zip(box(0, 0, W, H), box(0, 0, W, H)[1:] + [(0, 0)]):
        s = pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(VECTOR2I(mm(a[0]), mm(a[1]))); s.SetEnd(VECTOR2I(mm(c[0]), mm(c[1]))); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(mm(.1)); b.Add(s)
    occ = {"F": [], "B": []}; pads = {}
    def commit(ref, x, y, rot):
        p = PARTS[ref]; f = add(b, ref, x, y, rot); occ[p["side"]].append(rect(p["fp"], x, y, rot, p["side"]) + (ref,))
        for pad in f.Pads():
            q = pad.GetPosition(); pads.setdefault(f"{ref}.{pad.GetNumber()}", (ToMM(q.x), ToMM(q.y)))
            if pad.GetDrillSizeX() > 0:                       # through-hole pads block the other side too
                r = max(ToMM(pad.GetSizeX()), ToMM(pad.GetSizeY())) / 2 + .25
                occ["B" if p["side"] == "F" else "F"].append((ToMM(q.x)-r, ToMM(q.y)-r, ToMM(q.x)+r, ToMM(q.y)+r, ref))
    for r, v in FIX.items(): commit(r, *v)
    for s in "FB":                                            # report clashes between the hand-placed parts
        for i, a in enumerate(occ[s]):
            for c in occ[s][:i]:
                if a[4] != c[4] and "via" not in (a[4], c[4]) and hit(a, c, .05): print("CLASH", s, a[4], c[4])
    for x0 in (14.0, 38.0): occ["B"] += [(x0-5.9, 8.2, x0-2.7, 10.4, "via"), (x0+2.7, 8.2, x0+5.9, 10.4, "via"), (x0-3.2, 32.2, x0+2.2, 34.6, "via"), (x0-2.4, 8.7, x0+2.4, 9.8, "via")]
    for x0 in (14.0, 38.0): occ["F"] += [(x0-5.9, 8.3, x0-2.7, 10.3, "via"), (x0+2.7, 8.3, x0+5.9, 10.3, "via")]
    occ["B"] += [(25, 38.4, 31, 43, "via"), (36.2, 39.6, 37.4, 48.9, "via"), (34.2, 43.3, 36.3, 44.9, "via")]
    rest = [r for r in PARTS if r not in FIX]
    def prio(r):
        n = PARTS[r].get("near") or ""
        return (0 if r[0] == "C" and PARTS[r]["fp"].endswith("0402_1005Metric") and n[:2] in ("U1", "U2", "U8", "U9") else 1, n == "", r)
    for r in sorted(rest, key=prio):
        p = PARTS[r]; near = p.get("near"); tgt = pads.get(near) if near else None
        if not tgt:
            c = [pads[k] for k, in []] or [q for k, q in pads.items() if PARTS[k.split(".")[0]]["pins"].get(k.split(".")[1]) in set(p["pins"].values()) - {"GND", "+3V3"}]
            tgt = (sum(q[0] for q in c)/len(c), sum(q[1] for q in c)/len(c)) if c else (26, 40)
        best = None; hot = "1" if p["pins"].get("1") not in ("GND", "+3V3") else "2"
        for k in range(0, 4000):
            rad = .22 * math.sqrt(k); th = k * 2.39996
            x, y = round(tgt[0] + rad*math.cos(th), 1), round(tgt[1] + rad*math.sin(th), 1)
            for rot in (0, 90, 180, 270):
                rc = rect(p["fp"], x, y, rot, p["side"])
                if rc[0] < .4 or rc[1] < .4 or rc[2] > W-.4 or rc[3] > H-.4 or any(hit(rc, o) for o in occ[p["side"]]): continue
                # prefer the live pad toward the target
                sg = -1 if (p["side"] == "B") else 1; dx = {0: -1, 90: 0, 180: 1, 270: 0}[rot] * sg; dy = {0: 0, 90: 1, 180: 0, 270: -1}[rot]
                if hot == "2": dx, dy = -dx, -dy
                sc = math.hypot(x + dx*.5 - tgt[0], y + dy*.5 - tgt[1])
                if best is None or sc < best[0]: best = (sc, x, y, rot)
            if best and rad > best[0] + 1.2: break
        if not best: print("NO ROOM", r, near); continue
        if best[0] > 6: print("far", r, p["val"], near, round(best[0], 1))
        commit(r, *best[1:])
    # ---- power planes
    G = [(0.3, 0.3), (W-.3, 0.3), (W-.3, H-.3), (0.3, H-.3)]
    zone(b, "GND", ["In1_Cu", "In4_Cu"], G, 0)
    zone(b, "VMOT", ["In3_Cu"], [(0.5, 7), (51.5, 7), (51.5, 17), (31, 17), (31, 46.5), (24.4, 46.5), (24.4, 17), (0.5, 17)], 3)
    zone(b, "SERVO_A", ["In3_Cu"], [(0.5, 17.4), (24.0, 17.4), (24.0, 57.5), (0.5, 57.5)], 3)
    zone(b, "SERVO_B", ["In3_Cu"], [(31.4, 17.4), (51.5, 17.4), (51.5, 57.5), (24.4, 57.5), (24.4, 46.9), (31.4, 46.9)], 3)
    for k, x0, s in (("A", 14.0, 1), ("B", 38.0, 1)):
        zone(b, "VMOT", ["B_Cu"], [(x0-6.0, 8.2), (x0-2.6, 8.2), (x0-2.6, 11.35), (x0-.72, 11.35), (x0-.72, 11.98), (x0-2.6, 11.98), (x0-2.6, 12.3), (x0-6.0, 12.3)], 5)
        zone(b, "VMOT", ["B_Cu"], [(x0+6.0, 8.2), (x0+2.6, 8.2), (x0+2.6, 11.35), (x0+.72, 11.35), (x0+.72, 11.98), (x0+2.6, 11.98), (x0+2.6, 12.3), (x0+6.0, 12.3)], 5)
        zone(b, f"SW_{k}", ["B_Cu"], [(x0-.45, 11.6), (x0+.45, 11.6), (x0+.45, 14.4), (x0+2.2, 15.2), (x0+2.2, 18.6), (x0-2.2, 18.6), (x0-2.2, 15.2), (x0-.45, 14.4)], 6)
        zone(b, f"RAIL_{k}", ["B_Cu"], [(x0-8, 21.2), (x0+8, 21.2), (x0+8, 26.2), (x0-8, 26.2)], 4)
        zone(b, f"SERVO_{k}", ["B_Cu"], box(x0-3.2, 29.9, x0+6.2, 34.6), 4)
        zone(b, "GND", ["B_Cu"], box(x0-6.9, 12.7, x0-.75, 15.2), 5); zone(b, "GND", ["B_Cu"], box(x0+.75, 12.7, x0+6.9, 15.2), 5)
    zone(b, "VBAT_IN", ["B_Cu"], box(12.0, 44.9, 19.4, 48.9), 5); zone(b, "VBAT_F", ["B_Cu"], box(21.9, 45.0, 27.3, 48.8), 5)
    zone(b, "VBATP", ["B_Cu"], [(27.5, 44.9), (30.6, 44.9), (30.6, 52), (25.4, 52), (25.4, 49.2), (27.5, 49.2)], 4); zone(b, "VSENSE", ["B_Cu"], [(34.3, 43.6), (34.9, 43.4), (34.9, 39.8), (37.4, 39.8), (37.4, 48.9), (34.3, 48.9)], 5)
    zone(b, "VMOT", ["B_Cu"], [(24.8, 38.2), (34.7, 38.2), (34.7, 43.2), (24.8, 43.2)], 4)
    zone(b, "GND", ["F_Cu", "B_Cu"], G, 0, solid=False)
    def vias(net, x0, y0, x1, y1, step=.8):
        n = 0; y = y0
        while y <= y1 + 1e-6:
            x = x0
            while x <= x1 + 1e-6:
                ok = all(not (o[0]-.35 < x < o[2]+.35 and o[1]-.35 < y < o[3]+.35) for o in occ["F"] if PARTS[o[4]]["side"] == "F" or True) if False else True
                # clear of any pad of another net on either side
                for f in b.GetFootprints():
                    for pd in f.Pads():
                        if pd.GetNetname() == net and pd.GetDrillSizeX() == 0: continue
                        bb = pd.GetBoundingBox(); m = .25 + .2
                        if ToMM(bb.GetLeft())-m < x < ToMM(bb.GetRight())+m and ToMM(bb.GetTop())-m < y < ToMM(bb.GetBottom())+m: ok = False
                if ok:
                    v = pcbnew.PCB_VIA(b); v.SetPosition(VECTOR2I(mm(x), mm(y))); v.SetDrill(mm(.25)); v.SetWidth(mm(.5)); v.SetNet(b.FindNet(net)); v.SetLocked(True); b.Add(v); n += 1
                x += step
            y += step
        print("vias", net, n)
    for k, x0 in (("A", 14.0), ("B", 38.0)):
        vias("VMOT", x0-5.7, 8.5, x0-2.9, 10.1, .7); vias("VMOT", x0+2.9, 8.5, x0+5.7, 10.1, .7)
        vias(f"SERVO_{k}", x0-2.9, 30.2, x0+5.9, 34.4); vias("GND", x0-6.6, 13, x0-1.0, 15.0); vias("GND", x0+1.0, 13, x0+6.6, 15.0)
    vias("VMOT", 25.2, 38.6, 30.8, 42.8)
    pcbnew.SaveBoard(OUT, b); netclass()
    print("placed", len(b.GetFootprints()), "of", len(PARTS))

HOT = {"VMOT", "RAIL_A", "RAIL_B", "SERVO_A", "SERVO_B", "SW_A", "SW_B", "VBAT_IN", "VBAT_F", "VBATP", "VSENSE", "+3V3", "+5V", "VLOG", "VBUS", "SW_5", "SW_3", "GND", "SPK_P", "SPK_N", "DIS_A", "DIS_B"}
LAY = {"F.Cu": 0, "In2.Cu": 1, "B.Cu": 2}

def route():
    """Hand the board to router.cpp and bring the tracks back."""
    import subprocess
    b = pcbnew.LoadBoard(OUT)
    names = sorted({n for p in PARTS.values() for n in p["pins"].values()}); nid = {n: i for i, n in enumerate(names)}; rc, holes, zn = [], [], []
    for f in b.GetFootprints():
        for p in f.Pads():
            bb = p.GetBoundingBox(); drill = p.GetDrillSizeX() > 0; n = nid.get(p.GetNetname(), -3); m = 7 if drill else sum(1 << v for k, v in LAY.items() if p.IsOnLayer(b.GetLayerID(k)))
            if not m: continue                                       # paste-only apertures
            if n == -3 and drill: bb.Inflate(mm(.08))                    # bare holes need 0.2 mm
            rc.append((ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom()), n, m, 0 if drill else 1))
            if drill: q = p.GetPosition(); holes.append((ToMM(q.x), ToMM(q.y), max(ToMM(p.GetDrillSizeX()), ToMM(p.GetDrillSizeY())) / 2))
    for t in b.GetTracks():
        if t.GetClass() == "PCB_VIA": q = t.GetPosition(); x, y = ToMM(q.x), ToMM(q.y); r = ToMM(t.GetWidth()) / 2; rc.append((x-r, y-r, x+r, y+r, nid[t.GetNetname()], 7, 0)); holes.append((x, y, ToMM(t.GetDrillValue()) / 2))
    for z in b.Zones():
        for ln in ("B.Cu", "In1.Cu", "In3.Cu"):
            if z.IsOnLayer(b.GetLayerID(ln)) and not (ln == "B.Cu" and z.GetAssignedPriority() == 0):
                o = z.Outline().Outline(0); zn.append((nid[z.GetNetname()], 2 if ln == "B.Cu" else 3, [(ToMM(o.CPoint(i).x), ToMM(o.CPoint(i).y)) for i in range(o.PointCount())]))
    L = [f"{W} {H} {len(names)}"] + [f"{n} {1 if n in HOT else 0}" for n in names] + [str(len(rc))] + [" ".join(map(str, r)) for r in rc] + [str(len(zn))] + [f"{n} {l} {len(p)} " + " ".join(f"{x} {y}" for x, y in p) for n, l, p in zn] + [str(len(holes))] + [" ".join(map(str, h)) for h in holes]
    subprocess.run(["g++", "-O2", "-std=c++17", "-o", f"/tmp/xvrouter{os.getpid()}", "router.cpp"], check=True)
    r = subprocess.run([f"/tmp/xvrouter{os.getpid()}"], input="\n".join(L), capture_output=True, text=True, env={"SEED": "1", "ZW": "35", **os.environ}); print("\n".join(r.stderr.splitlines()[-(40 if os.environ.get('DBG') else 12):])); lay = {v: b.GetLayerID(k) for k, v in LAY.items()}
    for l in r.stdout.splitlines():
        k, n, *v = l.split(); v = list(map(float, v))
        if k == "V": t = pcbnew.PCB_VIA(b); t.SetPosition(VECTOR2I(mm(v[0]), mm(v[1]))); t.SetDrill(mm(.2)); t.SetWidth(mm(.45))
        else: t = pcbnew.PCB_TRACK(b); t.SetLayer(lay[int(v[0])]); t.SetWidth(mm(v[1])); t.SetStart(VECTOR2I(mm(v[2]), mm(v[3]))); t.SetEnd(VECTOR2I(mm(v[4]), mm(v[5])))
        t.SetNet(b.FindNet(n)); b.Add(t)
    pcbnew.SaveBoard(OUT, b); return r.returncode

def finish():
    b = pcbnew.LoadBoard(OUT)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(OUT, b)
    b.BuildConnectivity(); print("unrouted", b.GetConnectivity().GetUnconnectedCount(False))
    pcbnew.WriteDRCReport(b, OUT.replace("xivix_brain", "drc").replace(".kicad_pcb", ".rpt"), pcbnew.EDA_UNITS_MILLIMETRES, True)

if __name__ == "__main__": {"place": place, "route": route, "finish": finish}[sys.argv[1]]()
