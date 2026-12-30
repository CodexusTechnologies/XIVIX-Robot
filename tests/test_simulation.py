"""Closed-loop checks in MuJoCo: physics, noise, delay and motor limits around the firmware core."""
import json, re
import numpy as np, pytest
from xivix.model import Robot, ROOT, SIZES
from xivix.sim import Sim
from xivix.study import unit


@pytest.mark.parametrize("size", SIZES)
def test_walks_and_stops(size):
    s = Sim(size, seed=11, mass_error=.03, stiffness_error=.1); assert s.stand_up() == "stand"; k, T = unit(s.r), s.r.gait["step_time"]; s.walk(.14*k, 0, 0, 25*T); d = s.pos; s.ctl.command("stop"); s.run(8*T); assert s.upright and s.ctl.state == "stand"
    assert d[0] > .75*.14*k*25*T and abs(d[1]) < .15*d[0]


def test_turns_left_and_right():
    for w in (1, -1): s = Sim("mini", seed=2); s.stand_up(); s.walk(.05*unit(s.r), 0, w*.1/s.r.gait["step_time"], 6); assert s.upright and w*s.rpy[2] > .4


def test_gestures_are_stable():
    from xivix.core import GESTURES
    s = Sim("mini", seed=4); s.stand_up()
    for g in GESTURES: assert s.ctl.command("gesture", g); s.run(8.2); assert s.ctl.state == "stand" and s.upright, g


def test_push_recovery(): s = Sim("mini", seed=5); s.stand_up(); s.push_trunk((.04, .05), .08); s.run(3); assert s.upright and s.ctl.state == "stand"


def test_hard_shove_triggers_safe_fall(): s = Sim("mini", seed=6); s.stand_up(); s.push_trunk((.9, 0), .08); s.run(4); assert s.ctl.state == "fallen" and max(s.ctl.o.torque_limit[:]) == 0


def test_estop_and_joint_loss_in_motion():
    s = Sim("mini", seed=7); s.stand_up(); s.walk(.06, 0, 0, 2); s.dead = 1 << 3; s.walk(.06, 0, 0, .3); assert s.ctl.state == "fault" and not s.power
    s = Sim("mini", seed=8); s.stand_up(); s.estop = True; s.step(); assert not s.power


def test_one_body_three_scales():
    """The three sizes are the same robot times a scale: every joint position, link and wall."""
    ref = Robot("human")
    for n, k in (("mini", .25), ("junior", .5)):
        r = Robot(n); assert r.s == k and abs(r.g["height"] - 1.70*k) < 1e-6 and len(r.joints) == 24 and r.mass > 0
        assert all(abs(r.g[q] - ref.g[q]*k) < 1e-9 for q in ref.g)
        assert all(np.allclose(a.origin, b.origin*k) and (a.lo, a.hi) == (b.lo, b.hi) for a, b in zip(r.joints, ref.joints))
        assert abs(r.gait["step_time"]/ref.gait["step_time"] - k**.5) < 1e-6


def test_exterior_matches_the_geometry_and_fits():
    src = (ROOT / "mechanical/skin.py").read_text(); G = Robot("human").cfg["geometry"]; c = {}
    for names, vals in re.findall(r"^([A-Z_0-9, ]+?) = ([-\d., ]+?)(?: *#.*)?$", src, re.M): c.update(zip(names.split(", "), map(float, vals.split(", "))))
    for a, b in dict(HIP_Y="hip_offset_y", THIGH="thigh", SHIN="shin", ANKLE_H="ankle_height", SH_Y="shoulder_offset_y", SH_Z="shoulder_height", ARM_Y="shoulder_drop_y", UARM="upper_arm", YAW_X="shoulder_yaw_x", FARM="forearm", NECK_Z="neck_height", N2H="neck_to_head").items(): assert abs(c[a] - G[b]*1000) < 1e-6, a
    fit = json.loads((ROOT / "mechanical/generated/fit.json").read_text()); assert fit["same_shape_error_mm"] < .01
    for s in SIZES: assert not fit[s]["clashes"] and not fit[s]["clashes_moving"] and min(fit[s]["inside_shell"].values()) > .97


def test_ayubowan_palms_meet_in_front_of_the_chest():
    s = Sim("mini", seed=4); s.stand_up(); s.ctl.command("gesture", "ayubowan"); s.run(2.2); r = s.r; k = r.s
    T = r.fk({j.name: float(s.d.joint(j.name).qpos[0]) for j in r.joints}); L, R = T["l_hand"], T["r_hand"]
    assert -L[:3, 1] @ -R[:3, 1] > .93                                      # palms parallel, within 20 degrees
    for z in (-.05, -.16): a, b = ((M @ [0, 0, z*k, 1])[:3] / k for M in (L, R)); assert np.linalg.norm(a - b) < .075 and .42 < a[2] < .65 and a[0] > .28
    assert -L[2, 2] > .75                                                   # fingers up
