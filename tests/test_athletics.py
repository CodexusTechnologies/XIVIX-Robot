"""The dynamic skills, box handling and getting up, run with the parameters that ship in the firmware."""
import json, math
import numpy as np, pytest
from xivix import athletics as A
from xivix.sim import Sim
from xivix.core import SKILLS
OK = [(s, k) for s, d in A.load().items() for k in d.get("approved", []) if k != "carry"]


@pytest.mark.parametrize("size,skill", OK)
def test_approved_skill(size, skill):
    r = [A.accept((size, skill, i)) for i in (0, 1, 2)]; assert sum(x["ok"] for x in r) >= 2, r


def test_only_approved_skills_are_accepted():
    for size, d in A.load().items():
        s = Sim(size); s.stand_up()
        for k in SKILLS[:4]:
            if k not in d.get("approved", []): assert not s.ctl.command("jump", k), (size, k)
        if "run" not in d.get("approved", []): assert not s.ctl.command("run", .3)
        assert not s.ctl.command("getup"), "a standing robot has nothing to get up from"
        assert not s.ctl.command("place", .2 * s.r.s, .86 * s.r.s), "nothing in the hands"
        assert not s.ctl.command("pick", .4 * s.r.s, .86 * s.r.s), "box wider than the arms"
        assert not s.ctl.command("pick", .2 * s.r.s, .1 * s.r.s), "too low to reach"


@pytest.mark.parametrize("size", ["mini", "junior", "human"])
def test_hands_close_open_and_keep_balance(size):
    s = Sim(size); s.stand_up(); k = s.r.s; q = math.sqrt(k); w, z = .2 * k, .86 * k
    assert s.ctl.command("pick", w, z); s.run(5 * q); assert s.ctl.extra[2] == 4 and s.upright          # carrying
    assert not s.ctl.command("jump", "jump") and not s.ctl.command("gesture", "wave"), "hands are busy"
    s.walk(.05 * q, 0, 0, 3 * q); s.ctl.command("stop"); s.run(4 * q); assert s.ctl.state == "stand"
    assert s.ctl.command("place", w, z); s.run(5 * q); assert s.ctl.extra[2] == 0 and s.upright


def test_a_jump_is_refused_on_a_weak_battery_and_estop_wins():
    size = next((s for s, d in A.load().items() if "jump" in d.get("approved", [])), None)
    if not size: pytest.skip("no size may jump")
    s = Sim(size); s.stand_up(); s.q_used = s.cap * .97; s.run(3); assert not s.ctl.command("jump", "jump")
    s = Sim(size); s.stand_up(); assert s.ctl.command("jump", "jump"); s.run(.2); s.estop = True; s.run(.01); assert s.ctl.state == "estop" and not s.power
