"""Parametric rigid-body model of XIVIX for any size.

Builds links, masses, inertias and actuator placement from config/xivix.yaml. If the CAD has
been exported, shell masses come from the CAD volume report instead of the analytic estimate.
"""
from __future__ import annotations
import json, math
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np, yaml

ROOT = Path(__file__).resolve().parents[2]
CFG = ROOT / "config" / "xivix.yaml"
ACT = ROOT / "config" / "actuators.yaml"
SIZES = ("mini", "junior", "human")
AXES = {"x": np.array([1., 0, 0]), "y": np.array([0, 1., 0]), "z": np.array([0, 0, 1.])}
G = 9.81


@dataclass
class Body:
    """Lumped mass element inside a link: a solid box of inertia at `pos`."""
    name: str
    mass: float
    pos: np.ndarray
    size: np.ndarray


@dataclass
class Link:
    name: str
    parts: list = field(default_factory=list)

    @property
    def mass(self): return sum(p.mass for p in self.parts)

    @property
    def com(self):
        return sum((p.mass * p.pos for p in self.parts), np.zeros(3)) / self.mass

    @property
    def inertia(self):
        """Inertia tensor about the link centre of mass, link axes."""
        c, I = self.com, np.zeros((3, 3))
        for p in self.parts:
            w, d, h = p.size
            I += p.mass / 12 * np.diag([d*d + h*h, w*w + h*h, w*w + d*d])
            r = p.pos - c
            I += p.mass * (r @ r * np.eye(3) - np.outer(r, r))
        return I


@dataclass
class Joint:
    name: str; parent: str; child: str; axis: str
    lo: float; hi: float; group: str; id: int
    origin: np.ndarray; act: dict; act_name: str


class Robot:
    def __init__(self, size="mini", overrides=None, use_cad=True):
        self.cfg = yaml.safe_load(CFG.read_text())
        self.catalogue = yaml.safe_load(ACT.read_text())
        self.size, self.sz = size, self.cfg["sizes"][size]
        self.sz.update(overrides or {})
        self.s = s = float(self.sz["scale"])
        self.g = {k: v * s for k, v in self.cfg["geometry"].items()}
        self.g.update({k: v * s for k, v in self.sz["fit"]["geometry"].items()})
        self.g["height"] = self.g["hip_height"] + self.g["neck_height"] + self.g["neck_to_head"] + self.g["head_height"]
        self.pl = self._placement()
        self.gait = self._gait()
        self.cad = None
        f = ROOT / "mechanical" / "generated" / f"mass_{size}.json"
        if use_cad and f.exists():
            self.cad = json.loads(f.read_text())
        self._build()

    # ---------------------------------------------------------------- scaling
    def _gait(self):
        s, g = self.s, {**self.cfg["gait"], **self.sz.get("gait", {})}
        t = math.sqrt(s)
        return dict(step_time=g["step_time"]*t, double_support=self.sz["balance"]["double_support"], step_height=g["step_height"]*s,
                    crouch=g["crouch"]*s, foot_sep=g["foot_sep"]*s,
                    max_step=[g["max_step"][0]*s, g["max_step"][1]*s, math.radians(g["max_step"][2])],
                    preview_n=g["preview_n"], preview_time=g["preview_time"]*t)

    def act(self, group): return self.catalogue[self.sz["actuators"][group]]

    @property
    def clr(self): return 0.0004 + 0.0002 * self.s

    def limb_need(self, name):
        """Smallest outer width (y) and depth (x) that encloses the limb's actuators."""
        a = self.act({"thigh": "knee", "shin": "ankle_pitch", "upper_arm": "arm", "forearm": "arm"}[name])["size"]
        pad = 2 * (self.sz["shell"]["thickness"] + self.clr)
        return a[2] + pad, (a[1] if name == "upper_arm" else a[0]) + pad

    def limb_box(self, name):
        """Outer width and depth: the concept proportion, but never too small for the actuator."""
        c = {"thigh": (0.150, 0.165), "shin": (0.110, 0.125), "upper_arm": (0.092, 0.100), "forearm": (0.080, 0.090)}[name]
        w, d = self.limb_need(name)
        return max(c[0] * self.s, w), max(c[1] * self.s, d)

    def _placement(self):
        """Actuator positions in their link frames. CAD and simulation both read this table."""
        s, g, A = self.s, self.g, self.act
        w, h, d = 0, 1, 2
        ya, ro, hp, an, ap, ar, hd = (A(k) for k in ("hip_yaw", "hip_roll", "hip_pitch", "ankle_roll", "ankle_pitch", "arm", "head"))
        off = lambda a: a["size"][h] / 2 - a["axis_from_end"]      # axis to body centre
        pl = {}
        pl["hyaw"] = (off(ya), g["hip_offset_y"], hp["axis_from_end"] + 0.001 + ya["size"][d]/2)
        pl["hroll"] = (-(hp["size"][w]/2 + 0.001 + ro["size"][d]/2), 0, off(ro))
        pl["hpitch"] = (0, 0, -off(hp)); pl["knee"] = (0, 0, -g["thigh"] + off(A("knee"))); pl["apitch"] = (0, 0, -g["shin"] + off(ap))
        pl["aroll"] = (-(max(0.040*s, self.limb_need("shin")[1]/2 + 0.0005) + an["size"][d]/2), 0, off(an))
        pl["spitch"] = (0, .1325*s*self.sz["fit"]["torso"] - ar["size"][d]/2, g["shoulder_height"] - off(ar))
        pl["sroll"] = (0, 0, -off(ar)); pl["syaw"] = (off(ar) * 0, 0, -(ar["size"][h] - ar["axis_from_end"]) - .0005 - ar["size"][d]/2)
        pl["elbow"] = (0, 0, -off(ar))
        pl["hdyaw"] = (0, 0, g["neck_height"] - .001 - hd["size"][d]/2); pl["hdpitch"] = (0, 0, off(hd))
        return pl

    # ------------------------------------------------------------------ build
    def _shell(self, name, w, d, h, link):
        """Mass of a printed or composite shell around a w x d x h envelope, with internal frame."""
        sh = self.sz["shell"]
        if self.cad and name in self.cad["parts"]:
            return self.cad["parts"][name]["volume_m3"] * sh["density"] * sh["frame_factor"]
        area = 2 * (w*h + d*h) + 2 * w*d * 0.6
        return 0.85 * area * sh["thickness"] * sh["density"] * sh["frame_factor"]

    def _build(self):
        g, s, pl = self.g, self.s, self.pl
        L = {n: Link(n) for n in ["trunk"] + [j["child"] for j in self.cfg["joints"]]}
        def shell(link, part, pos, w, d, h):
            L[link].parts.append(Body(part, self._shell(part, w, d, h, link), np.array(pos, float), np.array([d, w, h], float)))
        def lump(link, name, m, pos, size):
            L[link].parts.append(Body(name, m, np.array(pos, float), np.array(size, float)))
        def act(link, name, group, pos, axis):
            a = self.act(group); w, h, d = a["size"]
            box = {"y": (w, d, h), "x": (d, w, h), "z": (h, w, d)}[axis]
            lump(link, name, a["mass"], pos, box)

        A = self.act
        # trunk frame origin: midpoint between the hip centres
        shell("trunk", "pelvis", (0, 0, 0.035*s), .27*s, .20*s, .20*s)
        shell("trunk", "waist", (0, 0, 0.165*s), .17*s, .15*s, .06*s)
        shell("trunk", "torso", (0.005*s, 0, 0.385*s), .34*s, .22*s, .40*s)
        lump("trunk", "battery", self.sz["battery"]["mass"], (-0.025*s, 0, 0.28*s), (.10*s, .22*s, .12*s))
        lump("trunk", "electronics", self.sz["electronics"]["mass"], (0.03*s, 0, 0.42*s), (.03*s, .26*s, .26*s))
        off = {}
        for side, sg in (("l", 1), ("r", -1)):
            hy = sg * g["hip_offset_y"]
            act("trunk", f"{side}_hip_yaw_act", "hip_yaw", (pl["hyaw"][0], sg*pl["hyaw"][1], pl["hyaw"][2]), "z")
            act(f"{side}_hip_a", f"{side}_hip_roll_act", "hip_roll", pl["hroll"], "x")
            shell(f"{side}_hip_a", "hip_yoke_a", (-.03*s, 0, .02*s), .09*s, .12*s, .07*s)
            shell(f"{side}_hip_a", "hip_cover", pl["hroll"], .12*s, .08*s, .13*s)
            shell(f"{side}_hip_b", "hip_yoke_b", (0, 0, 0), .10*s, .07*s, .07*s)
            tw, td = self.limb_box("thigh")
            shell(f"{side}_thigh", "thigh", (0.008*s, 0, -g["thigh"]*.5), tw, td, g["thigh"]*.9)
            act(f"{side}_thigh", f"{side}_hip_pitch_act", "hip_pitch", pl["hpitch"], "y")
            act(f"{side}_thigh", f"{side}_knee_act", "knee", pl["knee"], "y")
            sw, sd = self.limb_box("shin")
            shell(f"{side}_shin", "shin", (0, 0, -g["shin"]*.48), sw, sd, g["shin"]*.86)
            act(f"{side}_shin", f"{side}_ankle_pitch_act", "ankle_pitch", pl["apitch"], "y")
            shell(f"{side}_ankle", "ankle_cross", (0, 0, 0), .07*s, .06*s, .06*s)
            shell(f"{side}_foot", "foot", (g["foot_center_x"], 0, -g["ankle_height"]*.72), g["foot_width"], g["foot_length"], .055*s)
            act(f"{side}_foot", f"{side}_ankle_roll_act", "ankle_roll", pl["aroll"], "x")
            shell(f"{side}_foot", "heel_cover", pl["aroll"], .10*s, .06*s, .12*s)
            # arms
            act("trunk", f"{side}_shoulder_pitch_act", "arm", (0, sg*pl["spitch"][1], pl["spitch"][2]), "y")
            shell(f"{side}_shoulder", "shoulder_yoke", (0, 0, 0), .06*s, .08*s, .08*s)
            act(f"{side}_shoulder", f"{side}_shoulder_roll_act", "arm", pl["sroll"], "x")
            shell(f"{side}_arm_a", "pauldron", (0, sg*.012*s, 0.01*s), .13*s, .16*s, .15*s)
            uw, ud = self.limb_box("upper_arm")
            shell(f"{side}_upper_arm", "upper_arm", (0, 0, -g["upper_arm"]*.55), uw, ud, g["upper_arm"]*.8)
            act(f"{side}_upper_arm", f"{side}_shoulder_yaw_act", "arm", pl["syaw"], "z")
            fw, fd = self.limb_box("forearm")
            shell(f"{side}_forearm", "forearm", (0, 0, -g["forearm"]*.5), fw, fd, g["forearm"]*.85)
            act(f"{side}_forearm", f"{side}_elbow_act", "arm", pl["elbow"], "y")
            shell(f"{side}_forearm", "hand", (0, 0, -g["forearm"] - g["hand"]*.45), .035*s, .09*s, g["hand"]*.8)
        act("trunk", "head_yaw_act", "head", pl["hdyaw"], "z")
        shell("neck", "neck_ring", (0, 0, .02*s), .07*s, .07*s, .05*s)
        shell("head", "head", (.01*s, 0, .085*s), .150*s, .185*s, .215*s)
        act("head", "head_pitch_act", "head", pl["hdpitch"], "y")
        self.links = L

        def org(n):
            side = 1 if n.startswith("l_") else -1
            return {"hip_yaw": (0, side*g["hip_offset_y"], 0), "hip_roll": (0,)*3, "hip_pitch": (0,)*3,
                    "knee": (0, 0, -g["thigh"]), "ankle_pitch": (0, 0, -g["shin"]), "ankle_roll": (0,)*3,
                    "shoulder_pitch": (0, side*g["shoulder_offset_y"], g["shoulder_height"]), "shoulder_roll": (0,)*3,
                    "shoulder_yaw": (0,)*3, "elbow": (0, 0, -g["upper_arm"]),
                    "head_yaw": (0, 0, g["neck_height"]), "head_pitch": (0, 0, g["neck_to_head"])}[n[2:] if n[1] == "_" else n]
        self.joints = [Joint(j["name"], j["parent"], j["child"], j["axis"], *np.radians(self._lim(j)), j["group"], j["id"],
                             np.array(org(j["name"]), float), A(j["group"]), self.sz["actuators"][j["group"]]) for j in self.cfg["joints"]]

    def _lim(self, j):
        lo, hi = j["lim"]
        return (lo, min(hi, self.sz["fit"]["ankle_pitch_max"])) if j["group"] == "ankle_pitch" else (lo, hi)

    # ------------------------------------------------------------- kinematics
    @property
    def mass(self): return sum(l.mass for l in self.links.values())

    @property
    def hip_z(self): return self.g["hip_height"]

    def fk(self, q=None):
        """Trunk-frame transform of every link for joint vector q (dict or None)."""
        q = q or {}
        T = {"trunk": np.eye(4)}
        for j in self.joints:
            a, th = AXES[j.axis], q.get(j.name, 0.0)
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            M = np.eye(4)
            M[:3, :3] = np.eye(3) + math.sin(th)*K + (1 - math.cos(th))*K@K
            M[:3, 3] = j.origin
            T[j.child] = T[j.parent] @ M
        return T

    def com(self, q=None):
        T = self.fk(q)
        return sum(l.mass * (T[n] @ np.r_[l.com, 1])[:3] for n, l in self.links.items()) / self.mass

    def crouch_pose(self, drop=None):
        """Symmetric standing pose with the hips lowered by `drop`."""
        drop = self.gait["crouch"] if drop is None else drop
        a, b = self.g["thigh"], self.g["shin"]
        c = a + b - drop
        knee = math.pi - math.acos((a*a + b*b - c*c) / (2*a*b))
        alpha = math.asin(a * math.sin(math.pi - knee) / c)
        q = {}
        for s, k in (("l", 1), ("r", -1)):
            q.update({f"{s}_hip_pitch": -(knee - alpha), f"{s}_knee": knee, f"{s}_ankle_pitch": -alpha,
                      f"{s}_shoulder_roll": k*0.12, f"{s}_elbow": -0.35, f"{s}_shoulder_pitch": 0.1})
        return q

    def com_nominal(self):
        """CoM height above the sole and x offset from the trunk origin in the walking pose."""
        c = self.com(self.crouch_pose())
        return c[2] + self.hip_z - self.gait["crouch"], c[0]


if __name__ == "__main__":
    for n in SIZES:
        r = Robot(n); z, x = r.com_nominal()
        print(f"{n:7s} height {r.g['height']:.3f} m  mass {r.mass:7.3f} kg  shells {sum(p.mass for l in r.links.values() for p in l.parts if not p.name.endswith('_act') and p.name not in ('battery','electronics')):.3f}  CoM z {z:.3f} x {x:+.4f}")
