"""Generate the KiCad schematic from design.py. Every pin carries its net as a global label, grouped by function."""
import re, uuid, subprocess, sys, json
import xml.etree.ElementTree as ET
from design import PARTS
SYM = "/usr/share/kicad/symbols/"; NS = uuid.UUID("5c1f0a52-0d53-4a7e-8f1c-000000000001"); uid = lambda *a: str(uuid.uuid5(NS, "/".join(map(str, a))))


def parse(t):
    st, i = [[]], 0
    for m in re.finditer(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', t):
        k = m[0]
        if k == "(": st.append([])
        elif k == ")": x = st.pop(); st[-1].append(x)
        else: st[-1].append(k)
    return st[0][0]


def dump(x, d=0): return x if isinstance(x, str) else "(" + " ".join(dump(y) for y in x) + ")"
LIBS = {}
def lib(n):
    if n not in LIBS: LIBS[n] = {x[1].strip('"'): x for x in parse(open(f"{SYM}{n}.kicad_sym").read()) if isinstance(x, list) and x[0] == "symbol"}
    return LIBS[n]


def symbol(full):
    l, n = full.split(":"); s = lib(l)[n]; ext = [x for x in s if isinstance(x, list) and x[0] == "extends"]
    if ext:
        base = lib(l)[ext[0][1].strip('"')]; props = {x[1]: x for x in s if isinstance(x, list) and x[0] == "property"}; pn = ext[0][1].strip('"'); out = ["symbol", f'"{n}"']
        for x in base[2:]:
            if x[0] == "property": out.append(props.pop(x[1], x))
            elif x[0] == "symbol": out.append(["symbol", '"' + n + x[1].strip('"')[len(pn):] + '"'] + x[2:])
            else: out.append(x)
        s = out
    units = {}
    for x in s:
        if isinstance(x, list) and x[0] == "symbol":
            u, style = map(int, x[1].strip('"').split("_")[-2:])
            if style > 1: continue
            for p in x:
                if isinstance(p, list) and p[0] == "pin":
                    g = {q[0]: q[1:] for q in p if isinstance(q, list)}; units.setdefault(u, []).append((g["number"][0].strip('"'), float(g["at"][0]), float(g["at"][1]), int(float(g["at"][2]))))
            if u and u not in units: units[u] = []
    com = units.pop(0, []); units = {u: v + (com if u == min(units) else []) for u, v in units.items()} or {1: com}
    return ["symbol", f'"{full}"'] + s[2:], units


def main():
    W, H, M = 1189, 841, 20; root = uid("root"); out = [f'(kicad_sch (version 20230121) (generator xivix_build_sch)\n(uuid {root})\n(paper "A0")\n(title_block (title "XIVIX Brain") (rev "A") (company "Codexus Technologies - XIVIX R&D") (comment 1 "Generated from electronics/brain/design.py"))']
    syms, body = {}, []; x, y, col = M + 30, M + 14, 0; blk = None; slot = 0; colw = 150
    for ref, p in PARTS.items():
        d, units = symbol(p["sym"]); syms[p["sym"]] = d
        if p["block"] != blk:
            blk = p["block"]; y += 10; slot = 0
            if y > H - 130: y = M + 14; x += colw
            body.append(f'(text "{blk}" (at {x-28:.2f} {y:.2f} 0) (effects (font (size 3.2 3.2) bold) (justify left bottom)) (uuid {uid("t", blk)}))'); y += 6
        for u, pins in sorted(units.items()):
            ys = [q[2] for q in pins] or [0]; top, bot = max(ys), min(ys); small = len(pins) == 2 and all(q[3] in (90, 270) for q in pins)
            if small:                                       # resistors, capacitors, inductors: five in a row, text beside the body
                if slot % 5 == 0:
                    if y + 34 > H - M: y = M + 14; x += colw
                    y += 34
                X, Y = round((x - 20 + 28 * (slot % 5)) / 1.27) * 1.27, round((y - 17) / 1.27) * 1.27; slot += 1; at = [(3.2, -1.2), (3.2, 1.6)]
            else:
                slot = 0; h = top - bot + 22
                if y + h > H - M: y = M + 14; x += colw
                X, Y = round((x + 40) / 1.27) * 1.27, round((y + top + 10) / 1.27) * 1.27; y += h; at = [(9, -top - 3), (9, -bot + 3)]
            pr = lambda k, v, dx, dy, hide="": f'(property "{k}" "{v}" (at {X+dx:.2f} {Y+dy:.2f} 0) (effects (font (size 1.27 1.27)) (justify left){hide}))'
            pinids = " ".join(f'(pin "{q[0]}" (uuid {uid(ref, u, q[0])}))' for q in pins)
            fp = p["fp"]; body.append(f'(symbol (lib_id "{p["sym"]}") (at {X:.2f} {Y:.2f} 0) (unit {u}) (in_bom yes) (on_board yes) (dnp no) (uuid {uid(ref, u)}) {pr("Reference", ref, *at[0])} {pr("Value", p["val"], *at[1])} {pr("Footprint", fp, 0, 0, " hide")} {pr("Datasheet", "~", 0, 0, " hide")} {pr("MPN", p["mpn"], 0, 0, " hide")} {pinids} (instances (project "xivix_brain" (path "/{root}" (reference "{ref}") (unit {u})))))')
            for n, px, py, rot in pins:
                cx, cy = X + px, Y - py; net = p["pins"].get(n)
                if net is None: body.append(f'(no_connect (at {cx:.2f} {cy:.2f}) (uuid {uid("nc", ref, u, n)}))'); continue
                a, j = {0: (180, "right"), 180: (0, "left"), 90: (270, "right"), 270: (90, "left")}[rot]
                body.append(f'(global_label "{net}" (shape passive) (at {cx:.2f} {cy:.2f} {a}) (effects (font (size 1.1 1.1)) (justify {j})) (uuid {uid("l", ref, u, n)}))')
    out.append("(lib_symbols " + "\n".join(dump(s) for s in syms.values()) + ")"); out += body; out.append(f'(sheet_instances (path "/" (page "1"))))')
    open("xivix_brain.kicad_sch", "w").write("\n".join(out)); print("sheet columns used", int((x - M) / colw) + 1, "of", int(W / colw))


def verify():
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml", "-o", "/tmp/n.xml", "xivix_brain.kicad_sch"], check=True, capture_output=True)
    got = {}
    for n in ET.parse("/tmp/n.xml").getroot().iter("net"):
        nm = n.get("name").lstrip("/")
        if nm.startswith("unconnected"): continue
        got[nm] = {f"{q.get('ref')}.{q.get('pin')}" for q in n.iter("node")}
    want = {}
    for r, p in PARTS.items():
        for k, n in p["pins"].items(): want.setdefault(n, set()).add(f"{r}.{k}")
    bad = {n: (sorted(want.get(n, set()) ^ got.get(n, set()))) for n in want.keys() | got.keys() if want.get(n) != got.get(n)}
    print("nets", len(got), "pins", sum(map(len, got.values())), "mismatch", bad); return not bad


if __name__ == "__main__":
    main(); ok = verify(); subprocess.run(["kicad-cli", "sch", "export", "pdf", "-o", "xivix_brain_schematic.pdf", "xivix_brain.kicad_sch"], capture_output=True); sys.exit(not ok)
