"""Host tests of the firmware control core, compiled from the same C sources that are flashed."""
import ctypes as C, math, random, struct
import numpy as np, pytest
from xivix import gen_config
from xivix.core import CMD, Config, Controller, NJ, Outputs, Sensors, build
from xivix.model import ROOT, Robot, SIZES
L = build(); f3, m3 = C.c_float*3, C.c_float*9
L.xv_leg_ik.restype = C.c_bool; L.xv_dxl_build.restype = L.xv_link_encode.restype = C.c_size_t; L.xv_dxl_feed.restype = L.xv_link_feed.restype = C.c_bool; L.xv_crc16_dxl.restype = L.xv_crc16_ccitt.restype = C.c_uint16
class V3(C.Structure): _fields_ = [("v", C.c_float*3)]
L.xv_leg_ik.argtypes = [C.c_void_p, C.c_int, V3, C.c_void_p, C.c_void_p]
cfg = lambda s: Config.in_dll(L, f"xv_config_{s}")


@pytest.mark.parametrize("size", SIZES)
def test_generated_config_is_current(size):
    assert (ROOT / f"firmware/core/src/generated/xv_config_{size}.c").read_text() == gen_config.render(size), "run python -m xivix.gen_config"


@pytest.mark.parametrize("size", SIZES)
def test_leg_ik_inverts_fk(size):
    c, rng = cfg(size), random.Random(1); worst = 0
    for _ in range(4000):
        side = rng.choice((1, -1)); q = (C.c_float*6)(rng.uniform(-.6, .6), rng.uniform(-.35, .35), rng.uniform(-1.2, .5), rng.uniform(.10, 1.9), rng.uniform(-.8, .5), rng.uniform(-.4, .4)); p, R, o, p2, R2 = V3(), m3(), (C.c_float*6)(), V3(), m3()
        L.xv_leg_fk(C.byref(c), side, q, C.byref(p), R); assert L.xv_leg_ik(C.byref(c), side, p, R, o)
        L.xv_leg_fk(C.byref(c), side, o, C.byref(p2), R2); worst = max(worst, max(abs(a-b) for a, b in zip(p.v, p2.v))/c.scale, max(abs(a-b) for a, b in zip(R, R2)))
    assert worst < 2e-3


@pytest.mark.parametrize("size", SIZES)
def test_c_kinematics_match_the_cad_model(size):
    r, c = Robot(size), cfg(size); names = [j.name for j in r.joints]; rng = random.Random(2)
    for _ in range(200):
        q = [rng.uniform(j.lo, j.hi) for j in r.joints[:6]]; p, R = V3(), m3(); L.xv_leg_fk(C.byref(c), 1, (C.c_float*6)(*q), C.byref(p), R); T = r.fk(dict(zip(names, q)))["l_foot"]
        assert np.allclose(T[:3, 3], p.v, atol=1e-4*r.s*10) and np.allclose(T[:3, :3], np.array(R).reshape(3, 3), atol=1e-4)


def test_unreachable_target_is_reported_and_finite():
    c = cfg("mini"); o = (C.c_float*6)(); I = m3(1, 0, 0, 0, 1, 0, 0, 0, 1)
    for z in (-1.0, 0.0, -0.01): assert not L.xv_leg_ik(C.byref(c), 1, V3((C.c_float*3)(0, .02, z)), I, o); assert all(math.isfinite(v) for v in o)


# ---- wire formats
def test_dynamixel_crc_against_published_packet():
    ping = bytes.fromhex("FFFFFD000103000119 4E".replace(" ", ""))            # ROBOTIS e-Manual, ping ID 1
    out = (C.c_uint8*32)(); n = L.xv_dxl_build(out, 32, 1, 1, None, 0); assert bytes(out[:n]) == ping
    pos = bytes.fromhex("FFFFFD00010900037400 00020000CA89".replace(" ", "")); par = (C.c_uint8*6)(0x74, 0, 0, 2, 0, 0); n = L.xv_dxl_build(out, 32, 1, 3, par, 6); assert bytes(out[:n]) == pos     # write goal position 512


class St(C.Structure): _fields_ = [("id", C.c_uint8), ("error", C.c_uint8), ("data", C.POINTER(C.c_uint8)), ("len", C.c_uint16)]


def test_dynamixel_receiver_survives_noise_and_stuffing():
    rng = random.Random(3); rx = (C.c_uint8*512)(); st = St(); got = 0
    for k in range(400):
        pay = bytes(rng.choice((0xFF, 0xFD, 0, rng.randrange(256))) for _ in range(rng.randrange(1, 20))); buf = (C.c_uint8*96)(); par = (C.c_uint8*(len(pay)+1))(0, *pay)
        n = L.xv_dxl_build(buf, 96, 7, 0x55, par, len(pay)+1); s = bytes(rng.randrange(256) for _ in range(rng.randrange(6))) + bytes(buf[:n])
        for b in s:
            if L.xv_dxl_feed(rx, b, C.byref(st)): got += bytes(st.data[:st.len]) == pay and st.id == 7
    assert got >= 392                                                              # noise may swallow a frame, never corrupt one


class Msg(C.Structure): _fields_ = [("type", C.c_uint8), ("seq", C.c_uint8), ("data", C.POINTER(C.c_uint8)), ("len", C.c_uint16)]


def test_board_link_round_trip_and_corruption():
    rng = random.Random(4); rx = (C.c_uint8*300)(); m = Msg(); ok = bad = 0
    for k in range(3000):
        p = bytes(rng.choice((0, rng.randrange(256))) for _ in range(rng.randrange(0, 237))); out = (C.c_uint8*260)(); n = L.xv_link_encode(out, 260, 1, k & 255, p, len(p)); s = bytearray(out[:n]); assert n and 0 not in s[:-1]
        hurt = k % 3 == 0
        if hurt: s[rng.randrange(n-1)] ^= 1 << rng.randrange(8)
        r = [L.xv_link_feed(rx, b, C.byref(m)) for b in s]
        if hurt: bad += any(r) and bytes(m.data[:m.len]) != p
        else: ok += r[-1] and bytes(m.data[:m.len]) == p and m.seq == k & 255
    assert ok >= 1990 and bad == 0


def test_can_joint_node_precision():
    R = (C.c_float*3)(6.2832, 20.9, 120); d = (C.c_uint8*8)(); a, b = (C.c_float*5)(1.234, -7.5, 33.3, 2400, 60), (C.c_float*5)()
    L.xv_can_pack_cmd(d, a, R); L.xv_can_unpack_cmd(d, b, R); assert all(abs(x-y) < t for x, y, t in zip(a, b, (2e-4, .02, .06, 1.3, .03)))


# ---- state machine and safety
class Bench:
    """Controller on an ideal test bench: joints follow perfectly and the body stays upright."""
    def __init__(s, size="mini"): s.c = Controller(size); s.s = s.c.s; s.s.imu_ok = 1; s.s.joints_ok = (1 << NJ)-1; s.s.vbat = 3.9*s.c.cfg.cells; s.s.temp[:] = [30]*NJ; s.s.acc[2] = 9.81; s.s.force[:] = [1.1]*8
    def run(s, t):
        for _ in range(int(t/.002)): s.c.step(.002); s.s.q[:] = s.c.o.q_ref[:]
        return s.c.state
    def up(s): s.run(1.2); assert s.c.command("stand"); assert s.run(2.5) == "stand"; return s


def test_normal_sequence():
    b = Bench(); assert not b.c.command("walk", .05); b.up(); assert b.c.command("gesture", "ayubowan"); assert b.run(1) == "gesture"; assert not b.c.command("walk", .05); assert b.run(5) == "stand"
    b.c.command("walk", .05); assert b.run(1) == "walk"; b.c.command("stop"); assert b.run(3) == "stand"; assert b.c.command("rest"); assert b.run(3) == "ready" and max(b.c.o.torque_limit[:]) == 0


def test_estop_cuts_power_in_the_same_cycle():
    b = Bench().up(); b.s.estop = 1; b.c.step(.002); assert b.c.o.actuator_power == 0 and b.c.state == "estop"; b.s.estop = 0; assert b.run(1) == "estop", "releasing the button must not restart the robot"
    assert not b.c.command("stand"); assert b.c.command("clear"); assert b.run(1.2) == "ready"


@pytest.mark.parametrize("what", ["imu", "joint", "current", "temp", "battery", "pack_current"])
def test_faults_remove_power(what):
    b = Bench().up(); s = b.s
    if what == "imu": s.imu_ok = 0
    if what == "joint": s.joints_ok &= ~(1 << 9)
    if what == "current": s.torque[3] = b.c.cfg.tau_stall[3]
    if what == "temp": s.temp[8] = 75
    if what == "battery": s.vbat = 3.0*b.c.cfg.cells
    if what == "pack_current": s.ibat = b.c.cfg.i_batt_max*1.5
    assert b.run(3) == "fault" and b.c.o.actuator_power == 0


def test_brief_glitches_do_not_trip():
    b = Bench().up(); b.s.imu_ok = 0; b.run(.02); b.s.imu_ok = 1; b.s.joints_ok = 0; b.run(.05); b.s.joints_ok = (1 << NJ)-1; b.s.torque[3] = b.c.cfg.tau_stall[3]; b.run(.2); b.s.torque[3] = 0; assert b.run(1) == "stand"


def test_walk_stops_when_the_operator_goes_silent():
    b = Bench().up(); b.c.command("walk", .05); assert b.run(1.4) == "walk"; assert b.run(4) == "stand" and b.c.o.faults & (1 << 8)


def test_low_battery_refuses_walking_and_heat_derates():
    b = Bench().up(); b.s.vbat = 3.3*b.c.cfg.cells; b.run(4); assert b.c.state == "stand" and not b.c.command("walk", .05); b.s.temp[3] = 66; b.run(.1); assert .5 < b.c.o.torque_limit[3] < 1


def test_fall_reflex():
    b = Bench().up(); a = 1.0; b.s.acc[0], b.s.acc[2] = -9.81*math.sin(a), 9.81*math.cos(a); b.s.gyro[1] = 4
    for _ in range(300): b.c.step(.002); b.s.q[:] = b.c.o.q_ref[:]; (b.s.gyro.__setitem__(1, 0) if b.c.state != "stand" else None)
    assert b.c.state in ("falling", "fallen") and max(b.c.o.torque_limit[:]) <= .31


def test_refuses_to_stand_while_lying_down():
    b = Bench(); b.s.acc[0], b.s.acc[2] = 9.81, 0.; assert b.run(1.5) == "ready" and not b.c.command("stand"); b.run(1); assert b.c.state == "ready" and max(b.c.o.torque_limit[:]) == 0
    b.s.acc[0], b.s.acc[2] = 0., 9.81; b.run(60); assert b.c.command("stand"), "upright again"


def test_nan_inputs_never_reach_the_joints():
    b = Bench().up(); assert not b.c.command("walk", float("nan")); b.s.gyro[0] = float("nan"); b.run(.5); assert all(math.isfinite(v) for v in b.c.o.q_ref)


@pytest.mark.parametrize("size", SIZES)
def test_references_respect_limits_under_random_commands(size):
    b, rng = Bench(size).up(), random.Random(5); c = b.c.cfg
    for _ in range(60):
        b.c.command(rng.choice(["walk", "stop", "gesture", "head", "stand"]), rng.choice((rng.uniform(-2, 2), rng.randrange(8))), rng.uniform(-1, 1), rng.uniform(-3, 3)); b.run(.4)
        assert all(c.q_min[i]-1e-5 <= b.c.o.q_ref[i] <= c.q_max[i]+1e-5 for i in range(NJ))


def test_same_firmware_for_every_size():
    """KPI: over 90 % of the code is shared. Only the generated constants and the bus driver differ."""
    n = lambda p: sum(1 for l in p.read_text().splitlines() if l.strip()); core = sum(n(p) for p in (ROOT/"firmware/core/src").glob("*.[ch]")); stm = {p.name: n(p) for p in (ROOT/"firmware/stm32/src").glob("*.c")}; esp = sum(n(p) for p in (ROOT/"firmware/esp32/xivix_esp32").glob("*.cpp"))
    shared = core + stm["board.c"] + stm["main.c"] + esp; only = max(stm["servo.c"], stm["can.c"]) + 30; assert shared/(shared+only) > .9
