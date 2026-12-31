"""Parametric rigid-body model of XIVIX for any size.

Builds links, masses, inertias and actuator placement from config/xivix.yaml. If the CAD has
been exported, shell masses come from the CAD volume report instead of the analytic estimate.
"""
from __future__ import annotations
import copy, json, math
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

    def act(self, group):
        """Actuator seen from the joint: catalogue values, after the belt ratio if there is one."""
        name, _, ratio = self.sz["actuators"][group].partition(" "); a = copy.deepcopy(self.catalogue[name]); a["belt"] = 1.0
        if ratio:
            k = a["belt"] = float(ratio.split(":")[0])
            for q in ("stall", "rated"): a[q] = round(a[q] * k, 4)
            a["speed"] = round(a["speed"] / k, 4); a["armature"] *= k * k
        return a

    @property
    def knee_yoke(self):
        """Width across and thickness along the axis of the part the knee bracket straddles: servo, or belt pulley."""
        a = self.act("knee")["size"]
        return (a[0], a[2]) if self.sz["bus"] == "servo" else (0.080 * self.s, 0.096 * self.s)

    def _placement(self):
        """Where every motor sits in its link frame: {key: (xyz, envelope xyz, round axis or None)}.

        CAD, packaging check and simulation all read this table. Joints are driven directly where the motor fits on
        the axis. Elsewhere rods (hip yaw, hip roll, ankle) or a toothed belt (Junior and Human knee) carry the motion,
        which is what lets all three sizes share the same slim limbs. The elbow motor lies in the upper arm and the wrist motor in the forearm; both drive by rod. The hip-roll motor sits in the thigh: its rod ends on
        the hip-pitch axis, so swinging the leg does not disturb it."""
        s, g, A, servo = self.s, self.g, self.act, self.sz["bus"] == "servo"
        ya, ro, hp, kn, an, ap, ar, hd = (A(k) for k in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_roll", "ankle_pitch", "arm", "head")); wr = A("wrist")
        off = lambda a: a["size"][1] / 2 - a["axis_from_end"]      # axis to body centre
        def env(a, ax, flat=False):
            w, h, d = a["size"]
            return {"y": (h, d, w) if flat else (w, d, h), "x": (d, w, h), "z": (h, w, d)}[ax], None if servo else ax
        R = lambda a: a["size"][0] / 2; drum = .058*s; pl = {}
        # pelvis: both yaw motors side by side on the centre line
        pl["hyaw"] = ((0, ya["size"][0]/2 + .001*s, (drum if servo else max(drum, math.hypot(R(hp), hp["size"][2]/2) + .0006)) + ya["size"][2]/2), *env(ya, "z"))
        if servo:
            pl["hpitch"] = ((0, 0, -off(hp)), *env(hp, "y")); pl["knee"] = ((0, 0, -g["thigh"] + off(kn)), *env(kn, "y"))
            pl["hroll"] = ((.002*s, 0, -.103*s - ro["size"][1]/2), *env(ro, "x"))
            z = -.060*s; pl["apitch"] = ((-.014*s, 0, z - ap["size"][0]/2), *env(ap, "y", True)); z -= ap["size"][0] + .003*s
            pl["aroll"] = ((-.004*s, 0, z - an["size"][1]/2), *env(an, "x"))
            aw, ah, ad = ar["size"]; pl["spitch"] = ((0, .1445*s - ad/2, g["shoulder_height"] - off(ar)), *env(ar, "y"))
            pl["sroll"] = ((0, off(ar), 0), (ad, ah, aw), None); pl["syaw"] = ((0, g["shoulder_drop_y"], -aw/2 - .0005 - ad/2), *env(ar, "z")); pl["elbow"] = ((-g["shoulder_yaw_x"] - .012*s, 0, -.147*s - ah/2), *env(ar, "x")); pl["wrist"] = ((-.012*s, 0, -.050*s - wr["size"][1]/2), *env(wr, "x"))
            pl["hdyaw"] = ((-off(hd), 0, g["neck_height"] - .066*s - hd["size"][2]/2), *env(hd, "z")); pl["hdpitch"] = ((0, 0, off(hd)), *env(hd, "y"))
        else:
            pl["hpitch"] = ((0, 0, 0), *env(hp, "y")); z = -max(.058*s, R(hp) + .001*s); pl["hroll"] = ((.004*s, 0, z - R(ro)), *env(ro, "y")); z -= 2*R(ro) + .001*s; pl["knee"] = ((.004*s, 0, z - R(kn)), *env(kn, "y"))
            z = -.058*s; pl["apitch"] = ((-.012*s, 0, z - R(ap)), *env(ap, "y")); z -= 2*R(ap) + .001*s; pl["aroll"] = ((-.005*s, 0, z - R(an)), *env(an, "y"))
            pl["spitch"] = ((0, .1445*s - ar["size"][2]/2, g["shoulder_height"] - max(0, R(ar) - .040*s)), *env(ar, "y"))
            pl["sroll"] = ((0, g["shoulder_drop_y"] if R(ar) > .038*s else 0, 0), *env(ar, "x")); pl["syaw"] = ((0, g["shoulder_drop_y"], -R(ar) - .001*s - ar["size"][2]/2), *env(ar, "z")); pl["elbow"] = ((-g["shoulder_yaw_x"] - .008*s, 0, -max(2*R(ar) + ar["size"][2] + .003*s, .205*s)), *env(ar, "y")); pl["wrist"] = ((-.008*s, 0, -.050*s - R(wr)), *env(wr, "y"))
            pl["hdyaw"] = ((0, 0, g["neck_height"] - .001 - hd["size"][2]/2), *env(hd, "z")); pl["hdpitch"] = ((0, 0, .020*s), *env(hd, "y"))
        return pl

    # ------------------------------------------------------------------ build
    def _shell(self, name, w, d, h, link):
        """Mass of a printed or composite shell around a w x d x h envelope, with internal frame."""
        sh = self.sz["shell"]
        if self.cad and name in self.cad["parts"]:
            return self.cad["parts"][name]["volume_m3"] * sh["density"] * sh["frame_factor"]
        area = 2 * (w*h + d*h) + 2 * w*d * 0.6
        return 0.85 * area * self.cfg["wall"] * self.s * sh["density"] * sh["frame_factor"]

    def _build(self):
        g, s, pl = self.g, self.s, self.pl
        L = {n: Link(n) for n in ["trunk"] + [j["child"] for j in self.cfg["joints"]]}
        def shell(link, part, pos, w, d, h):
            L[link].parts.append(Body(part, self._shell(part, w, d, h, link), np.array(pos, float), np.array([d, w, h], float)))
        def lump(link, name, m, pos, size):
            L[link].parts.append(Body(name, m, np.array(pos, float), np.array(size, float)))
        def act(link, name, group, key, sg=1):
            p, e, _ = pl[key]; lump(link, name, self.act(group)["mass"], (p[0], sg*p[1], p[2]), e)

        A = self.act
        # trunk frame origin: midpoint between the hip centres
        shell("trunk", "pelvis", (0, 0, 0.060*s), .26*s, .18*s, .22*s)
        shell("trunk", "waist", (0, 0, 0.180*s), .16*s, .16*s, .03*s)
        shell("trunk", "torso", (0.008*s, 0, 0.400*s), .35*s, .23*s, .40*s)
        lump("trunk", "battery", self.sz["battery"]["mass"], (-0.020*s, 0, 0.265*s), (.09*s, .22*s, .12*s))
        lump("trunk", "electronics", self.sz["electronics"]["mass"], (0.070*s, 0, 0.42*s), (.03*s, .20*s, .22*s))
        for side, sg in (("l", 1), ("r", -1)):
            act("trunk", f"{side}_hip_yaw_act", "hip_yaw", "hyaw", sg)
            shell("trunk", f"{side}_hip_plate", (.075*s, sg*.085*s, .040*s), .08*s, .02*s, .14*s)
            act(f"{side}_thigh", f"{side}_hip_roll_act", "hip_roll", "hroll")
            shell(f"{side}_hip_a", "hip_yoke_a", (-.03*s, 0, .02*s), .09*s, .12*s, .07*s)
            shell(f"{side}_hip_b", "hip_yoke_b", (0, 0, 0), .10*s, .07*s, .07*s)
            shell(f"{side}_thigh", "thigh", (0.004*s, sg*.004*s, -.165*s), .150*s, .165*s, .34*s)
            act(f"{side}_thigh", f"{side}_hip_pitch_act", "hip_pitch", "hpitch")
            act(f"{side}_thigh", f"{side}_knee_act", "knee", "knee")
            shell(f"{side}_shin", "shin", (-.008*s, 0, -.185*s), .115*s, .135*s, .28*s)
            act(f"{side}_shin", f"{side}_ankle_pitch_act", "ankle_pitch", "apitch")
            act(f"{side}_shin", f"{side}_ankle_roll_act", "ankle_roll", "aroll")
            shell(f"{side}_ankle", "ankle_cross", (0, 0, 0), .07*s, .06*s, .06*s)
            shell(f"{side}_foot", "foot", (g["foot_center_x"], 0, -g["ankle_height"]*.66), g["foot_width"], g["foot_length"], .07*s)
            # arms
            act("trunk", f"{side}_shoulder_pitch_act", "shoulder", "spitch", sg)
            shell(f"{side}_shoulder", "shoulder_yoke", (0, 0, 0), .06*s, .08*s, .08*s)
            act(f"{side}_arm_a", f"{side}_shoulder_roll_act", "shoulder", "sroll", sg)
            shell(f"{side}_arm_a", "pauldron", (0, sg*.042*s, -0.030*s), .124*s, .155*s, .20*s)
            shell(f"{side}_upper_arm", "upper_arm", (-g["shoulder_yaw_x"], 0, -.225*s), .096*s, .118*s, .15*s)
            act(f"{side}_arm_a", f"{side}_shoulder_yaw_act", "arm", "syaw", sg)
            shell(f"{side}_forearm", "forearm", (0, 0, -.115*s), .096*s, .118*s, .17*s)
            act(f"{side}_upper_arm", f"{side}_elbow_act", "elbow", "elbow"); act(f"{side}_forearm", f"{side}_wrist_act", "wrist", "wrist")
            shell(f"{side}_hand", "hand", (0, 0, -g["hand"]*.45), .035*s, .09*s, g["hand"]*.8)
        act("trunk", "head_yaw_act", "head", "hdyaw")
        shell("neck", "neck_ring", (0, 0, .034*s), .09*s, .09*s, .07*s)
        shell("head", "head", (0, 0, .080*s), .155*s, .200*s, .225*s)
        act("head", "head_pitch_act", "head", "hdpitch")
        self.links = L

        def org(n):
            side = 1 if n.startswith("l_") else -1
            return {"hip_yaw": (0, side*g["hip_offset_y"], 0), "hip_roll": (0,)*3, "hip_pitch": (0,)*3,
                    "knee": (0, 0, -g["thigh"]), "ankle_pitch": (0, 0, -g["shin"]), "ankle_roll": (0,)*3,
                    "shoulder_pitch": (0, side*g["shoulder_offset_y"], g["shoulder_height"]), "shoulder_roll": (0,)*3,
                    "shoulder_yaw": (g["shoulder_yaw_x"], side*g["shoulder_drop_y"], 0), "elbow": (-g["shoulder_yaw_x"], 0, -g["upper_arm"]),
                    "wrist": (0, 0, -g["forearm"]), "head_yaw": (0, 0, g["neck_height"]), "head_pitch": (0, 0, g["neck_to_head"])}[n[2:] if n[1] == "_" else n]
        self.joints = [Joint(j["name"], j["parent"], j["child"], j["axis"], *np.radians(j["lim"]), j["group"], j["id"],
                             np.array(org(j["name"]), float), A(j["group"]), self.sz["actuators"][j["group"]]) for j in self.cfg["joints"]]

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
