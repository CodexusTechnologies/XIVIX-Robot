"""MuJoCo simulation of any XIVIX size, driven by the firmware control core.

The actuator model includes stall torque, a linear torque-speed curve, reflected inertia, friction,
encoder quantisation, sensor noise, a one-cycle bus delay, a battery and a motor thermal model.
"""
from __future__ import annotations
import math, os
import numpy as np
from .model import Robot, G, ROOT
from .core import Controller, NJ

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco


def g_crouch(r): return r.gait['crouch']


def _f(v): return " ".join(f"{x:.7g}" for x in np.atleast_1d(v))


def mjcf(r: Robot, meshes=False, floor=True, extra=""):
    s, g = r.s, r.g
    kids = {}
    for j in r.joints: kids.setdefault(j.parent, []).append(j)
    mesh_dir = ROOT / "mechanical" / "generated" / "meshes" / r.size
    meshes = meshes and mesh_dir.exists()
    assets, out = [], []

    def inertial(l):
        I = l.inertia
        return f'<inertial pos="{_f(l.com)}" mass="{l.mass:.7g}" fullinertia="{_f([I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]])}"/>'

    def geoms(n):
        o = []
        hull = lambda t, size, pos, extra="": o.append(f'<geom class="{"hull" if not meshes else "hull_hidden"}" type="{t}" size="{_f(size)}" pos="{_f(pos)}" {extra}/>')
        if n == "trunk":
            hull("box", (.10*s, .165*s, .19*s), (0, 0, .385*s)); hull("box", (.09*s, .13*s, .08*s), (0, 0, .035*s))
        elif n.endswith("thigh"):
            hull("capsule", (.07*s, g["thigh"]*.5 - .09*s), (0, 0, -g["thigh"]*.5))
        elif n.endswith("shin"):
            hull("capsule", (.055*s, g["shin"]*.5 - .09*s), (0, 0, -g["shin"]*.45))
        elif n.endswith("upper_arm"):
            hull("capsule", (.045*s, g["upper_arm"]*.5 - .05*s), (-g["shoulder_yaw_x"], 0, -g["upper_arm"]*.5))
        elif n.endswith("forearm"):
            hull("capsule", (.04*s, g["forearm"]*.5 - .04*s), (-.01*s, 0, -g["forearm"]*.5))
        elif n.endswith("hand"):
            hull("box", (.04*s, .015*s, .07*s), (0, 0, -.09*s))
        elif n == "head":
            hull("sphere", (.095*s,), (0, 0, .09*s))
        elif n.endswith("foot"):
            sd, cx, z = n[0], g["foot_center_x"], -g["ankle_height"]
            hx, hy, t = g["foot_length"]/2, g["foot_width"]/2, .006*s
            hull("box", (hx, hy, .02*s), (cx, 0, z + .028*s), 'contype="0" conaffinity="0"')
            for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
                p = (cx + sx*.42*g["foot_length"], sy*.40*g["foot_width"], z + t)
                pad = (.08*g["foot_length"], .10*g["foot_width"], t)
                o.append(f'<geom class="pad" name="{sd}_pad{i}" type="box" size="{_f(pad)}" pos="{_f(p)}"/>')
                o.append(f'<site name="{sd}_fsr{i}" type="box" size="{_f((pad[0]*1.1, pad[1]*1.1, t*3))}" pos="{_f(p)}" rgba="0 0 0 0"/>')
        if meshes:
            for col in ("white", "black", "cyan"):
                f = mesh_dir / f"{n}_{col}.stl"
                if f.exists():
                    assets.append(f'<mesh name="{n}_{col}" file="{f}" scale="0.001 0.001 0.001"/>')
                    o.append(f'<geom class="visual" type="mesh" mesh="{n}_{col}" material="{col}"/>')
        return "".join(o)

    def body(n, j=None):
        l = r.links[n]
        if j is None:
            out.append(f'<body name="trunk" pos="0 0 {r.hip_z:.6g}"><freejoint name="root"/><site name="imu" pos="0 0 {.36*s:.6g}"/>')
        else:
            a = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}[j.axis]; A = j.act
            out.append(f'<body name="{n}" pos="{_f(j.origin)}"><joint name="{j.name}" axis="{a}" range="{j.lo:.6g} {j.hi:.6g}" armature="{A["armature"]}" frictionloss="{A["stall"]*0.03:.6g}" damping="{A["stall"]/A["speed"]*0.05:.6g}"/>')
        out.append(inertial(l) + geoms(n))
        for k in kids.get(n, []): body(k.child, k)
        out.append("</body>")
    body("trunk")
    scr = mesh_dir
    mots = "".join(f'<motor name="{j.name}" joint="{j.name}" ctrlrange="{-j.act["stall"]:.6g} {j.act["stall"]:.6g}" ctrllimited="true"/>' for j in r.joints)
    sens = '<accelerometer name="acc" site="imu"/><gyro name="gyro" site="imu"/>' + "".join(f'<touch name="{sd}_f{i}" site="{sd}_fsr{i}"/>' for sd in "lr" for i in range(4))
    return f"""<mujoco model="xivix_{r.size}"><compiler angle="radian" autolimits="true"/>
<option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/><size memory="20M"/>
<visual><global offwidth="1600" offheight="1200"/><headlight ambient=".16 .16 .18" diffuse=".16 .16 .17" specular=".3 .3 .3"/><quality shadowsize="4096"/><map znear="0.01"/></visual>
<statistic extent="{1.4*g['height']:.4g}" center="0 0 {g['height']*.5:.4g}"/>
<default><default class="hull"><geom group="3" contype="2" conaffinity="1" friction=".6 .005 .0001" rgba=".9 .92 .95 1"/><default class="hull_hidden"><geom rgba="0 0 0 0"/></default></default>
<default class="pad"><geom group="3" contype="2" conaffinity="1" condim="4" friction="0.9 0.01 0.0001" solref="0.006 1" rgba=".1 .1 .1 1"/></default>
<default class="visual"><geom group="1" contype="0" conaffinity="0" mass="0"/></default></default>
<asset><texture name="sky" type="skybox" builtin="gradient" rgb1=".10 .12 .16" rgb2=".02 .02 .03" width="256" height="1536"/>
<texture name="grid" type="2d" builtin="checker" rgb1=".16 .18 .22" rgb2=".20 .23 .28" width="512" height="512"/>
<material name="grid" texture="grid" texrepeat="{12/s*.2:.3g} {12/s*.2:.3g}" reflectance=".12"/>
<material name="white" rgba=".93 .94 .96 1" specular=".8" shininess=".7" reflectance=".05"/><material name="black" rgba=".05 .05 .06 1" specular=".5" shininess=".5"/>
<material name="cyan" rgba=".1 .85 1 1" emission=".9"/>{''.join(assets)}</asset>
<worldbody><light pos="{_f((1.5*g['height'], -1.2*g['height'], 3*g['height']))}" dir="-.45 .35 -1" diffuse=".62 .62 .64" specular=".6 .6 .6" castshadow="true"/>
<light pos="{_f((1.5*g['height'], 2*g['height'], 2*g['height']))}" dir="-.5 -.7 -.7" diffuse=".25 .28 .35" castshadow="false"/>
{'<geom name="floor" type="plane" size="0 0 1" material="grid" contype="1" conaffinity="2" friction="0.9 0.01 0.0001"/>' if floor else ''}
{''.join(out)}{extra}</worldbody><equality><weld name="stand" body1="trunk" relpose="0 0 {-(r.hip_z - g_crouch(r) + .0005):.7g} 1 0 0 0" solref="0.004 1"/></equality><actuator>{mots}</actuator><sensor>{sens}</sensor></mujoco>"""


class Sim:
    CTRL_DT = 0.002          # 500 Hz control loop, as on the STM32

    def __init__(self, size="mini", seed=0, noise=True, meshes=False, overrides=None, friction=None, mass_error=0.0, stiffness_error=0.0, tune=None, extra=""):
        self.r = Robot(size, overrides)
        self.m = mujoco.MjModel.from_xml_string(mjcf(self.r, meshes, extra=extra))
        self.d = mujoco.MjData(self.m)
        self.qi, self.vi = (np.array([getattr(self.m.joint(j.name), k)[0] for j in self.r.joints]) for k in ("qposadr", "dofadr"))      # MuJoCo sorts joints by tree, the firmware by id
        self.rng = np.random.default_rng(seed); self.noise = noise
        self.ctl = Controller(size, tune)
        J, A = self.r.joints, lambda k: np.array([j.act[k] for j in self.r.joints], float)
        self.stall, self.speed, self.stall_a, self.idle_a, self.volt, self.loss = (A(k) for k in ("stall", "speed", "stall_a", "idle_a", "voltage", "loss_peak_w"))
        servo = self.r.sz["bus"] == "servo"
        self.kp = self.stall / (0.07 if servo else 0.05)      # position gain: full torque at this error [rad]
        self.kd = self.kp * 0.018 * math.sqrt(self.r.s / 0.2) ** 0.5
        if stiffness_error: self.kp *= 1 + self.rng.uniform(-stiffness_error, stiffness_error, NJ)
        self.extra_friction = np.zeros(NJ)          # used to emulate worn joints
        if mass_error: self.m.body_mass[1:] *= 1 + self.rng.uniform(-mass_error, mass_error, self.m.nbody - 1)
        if friction is not None: self.m.geom_friction[:, 0] = friction
        b = self.r.sz["battery"]
        self.cells, self.cap = b["cells"], b["capacity_ah"] * 3600.
        self.q_used = 0.; self.temp = np.full(NJ, 30.); self.tau = np.zeros(NJ); self.i_bat = 0.
        self.gyro_bias = self.rng.normal(0, 0.01, 3) if noise else np.zeros(3)
        self.q_cmd = np.zeros(NJ); self.lim = np.zeros(NJ); self.power = False
        self.n = 0; self.push = None; self.estop = False; self.energy = 0.; self.peak = np.zeros(NJ); self.sq = np.zeros(NJ); self.nstat = 0; self.hist = np.zeros((NJ, 101), int)
        self.drop_imu = False; self.dead = 0
        self.held = True                            # held upright by the stand until the legs carry it
        for k, v in self.r.crouch_pose().items(): self.d.joint(k).qpos[0] = v
        self.d.qpos[2] = self.r.hip_z - self.r.gait["crouch"] + 0.0005
        mujoco.mj_forward(self.m, self.d)

    # ---- battery
    def ocv(self):
        soc = 1 - self.q_used / self.cap
        return float(np.interp(soc, [0, .05, .1, .2, .5, .8, 1], [3.0, 3.3, 3.45, 3.55, 3.7, 3.95, 4.15])) * self.cells

    @property
    def soc(self): return max(0., 1 - self.q_used / self.cap)

    def _sense(self):
        s, d, n = self.ctl.s, self.d, self.noise
        a = d.sensor("acc").data.copy(); w = d.sensor("gyro").data.copy()
        if n: a += self.rng.normal(0, 0.06, 3); w += self.gyro_bias + self.rng.normal(0, 0.006, 3)
        q, qd = d.qpos[self.qi].copy(), d.qvel[self.vi].copy()
        if n: q = np.round(q * 4096 / (2*np.pi)) * (2*np.pi) / 4096
        f = d.sensordata[6:14].copy()
        if n: f = np.maximum(0, f * (1 + self.rng.normal(0, .03, 8)))
        s.acc[:] = a; s.gyro[:] = w; s.q[:] = q; s.qd[:] = qd; s.torque[:] = self.tau; s.temp[:] = self.temp; s.force[:] = f
        s.vbat = self.vbat = self.ocv() - self.i_bat * 0.035 * self.cells * (0.2 / self.r.s); s.ibat = self.i_bat; s.tof_mm = 2000
        s.imu_ok = 0 if self.drop_imu else 1; s.estop = int(self.estop); s.joints_ok = ((1 << NJ) - 1) & ~self.dead

    def step(self):
        """One 2 ms control cycle."""
        self._sense()
        q_prev, lim_prev, pw_prev = self.q_cmd, self.lim, self.power     # commands reach the joints one cycle later
        o = self.ctl.step(self.CTRL_DT)
        self.q_cmd = np.array(o.q_ref[:]); self.lim = np.array(o.torque_limit[:]); self.power = bool(o.actuator_power)
        d, m = self.d, self.m
        if self.held and self.ctl.state in ("stand", "walk", "gesture"):
            self.held = False; self.d.eq_active[0] = 0      # the assembly stand lets go
        for _ in range(int(round(self.CTRL_DT / m.opt.timestep))):
            q, qd = d.qpos[self.qi], d.qvel[self.vi]
            if pw_prev and not self.estop:
                t = self.kp * (q_prev - q) - self.kd * qd
                room = np.clip(1 - np.sign(t) * qd / self.speed, 0, 1)
                t = np.clip(t, -self.stall * lim_prev * room, self.stall * lim_prev * room)
            else: t = np.zeros(NJ)
            self.tau = t
            fr = self.extra_friction
            d.ctrl[:] = t - np.sign(qd) * np.minimum(np.abs(qd) * 20, 1) * fr
            d.xfrc_applied[:] = 0
            if self.push and self.push[0] <= d.time < self.push[1]: d.xfrc_applied[1, :3] = self.push[2]
            mujoco.mj_step(m, d)
        # electrical and thermal bookkeeping
        mech = np.maximum(self.tau * d.qvel[self.vi], 0)
        loss = self.loss * (self.tau / self.stall) ** 2
        p = np.sum(loss + mech + (self.idle_a * self.volt if self.power else 0)) / 0.9
        p += self.r.sz["electronics"]["idle_w"]
        self.p_bat = p; self.i_bat = p / self.ocv(); dt = self.CTRL_DT
        self.q_used += self.i_bat * dt; self.energy += p * dt
        heat = (np.abs(self.tau) / self.stall) ** 2
        # steady 55 K rise at rated torque, about 240 s time constant (scaled with size)
        rated = np.array([j.act["rated"] / j.act["stall"] for j in self.r.joints]) ** 2
        self.temp += dt / (240 * (self.r.s / 0.2) ** 0.5) * (30 + 35 * heat / rated - self.temp)
        if not self.held:
            self.peak = np.maximum(self.peak, np.abs(self.tau)); self.sq += self.tau**2; self.nstat += 1
            self.hist[np.arange(NJ), np.minimum(100, (np.abs(self.tau) / self.stall * 100).astype(int))] += 1
        self.n += 1
        return o

    # ---- conveniences
    def torque_percentile(self, p=99):
        """Joint torque [N*m] not exceeded for p % of the time."""
        c = np.cumsum(self.hist, 1) / max(1, self.nstat)
        return (np.argmax(c >= p/100, 1) + 1) / 100 * self.stall

    @property
    def rms(self): return np.sqrt(self.sq / max(1, self.nstat))

    @property
    def t(self): return self.d.time
    @property
    def pos(self): return self.d.qpos[:3].copy()
    @property
    def rpy(self):
        w, x, y, z = self.d.qpos[3:7]
        return np.array([math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)), math.asin(np.clip(2*(w*y-z*x), -1, 1)), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))])
    @property
    def upright(self): return self.pos[2] > 0.72 * self.r.hip_z and max(abs(self.rpy[:2])) < 0.6

    def run(self, seconds, cb=None):
        for _ in range(int(round(seconds / self.CTRL_DT))):
            self.step()
            if cb: cb(self)

    def stand_up(self):
        self.run(1.2); assert self.ctl.state == "ready", self.ctl.state
        self.ctl.command("stand"); self.run(2.5)
        return self.ctl.state

    def put_on_stand(self):
        """What a person does after a fall: pick the robot up and hang it on the assembly stand."""
        self.d.qvel[:] = 0; self.d.qpos[:] = 0; self.d.qpos[2:4] = self.r.hip_z - self.r.gait["crouch"] + 0.0005, 1; self.d.eq_active[0] = 1; self.held = True
        for k, v in self.r.crouch_pose().items(): self.d.joint(k).qpos[0] = v
        mujoco.mj_forward(self.m, self.d)

    def walk(self, vx, vy, wz, seconds, cb=None):
        n = int(round(seconds / self.CTRL_DT))
        for i in range(n):
            if i % 100 == 0: self.ctl.command("walk", vx, vy, wz)
            self.step()
            if cb: cb(self)

    def push_trunk(self, impulse, duration=0.05, delay=0.0):
        """Horizontal impulse [N*s] on the trunk."""
        f = np.array([impulse[0], impulse[1], 0]) / duration
        self.push = (self.t + delay, self.t + delay + duration, f)
