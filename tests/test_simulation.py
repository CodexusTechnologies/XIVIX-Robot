"""Closed-loop checks in MuJoCo: physics, noise, delay and motor limits around the firmware core."""
import pytest
from xivix.model import Robot, SIZES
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
    for g in GESTURES: assert s.ctl.command("gesture", g); s.run(6.2); assert s.ctl.state == "stand" and s.upright, g


def test_push_recovery(): s = Sim("mini", seed=5); s.stand_up(); s.push_trunk((.04, .05), .08); s.run(3); assert s.upright and s.ctl.state == "stand"


def test_hard_shove_triggers_safe_fall(): s = Sim("mini", seed=6); s.stand_up(); s.push_trunk((.9, 0), .08); s.run(4); assert s.ctl.state == "fallen" and max(s.ctl.o.torque_limit[:]) == 0


def test_estop_and_joint_loss_in_motion():
    s = Sim("mini", seed=7); s.stand_up(); s.walk(.06, 0, 0, 2); s.dead = 1 << 3; s.walk(.06, 0, 0, .3); assert s.ctl.state == "fault" and not s.power
    s = Sim("mini", seed=8); s.stand_up(); s.estop = True; s.step(); assert not s.power


def test_scaling_laws():
    m, h = Robot("mini"), Robot("human"); assert .19 < m.g["height"]/h.g["height"] < .215; assert abs(m.gait["step_time"]/h.gait["step_time"] - .2**.5) < 1e-6
    for s in SIZES: r = Robot(s); assert len(r.joints) == 22 and r.mass > 0
