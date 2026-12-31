"""ctypes binding to the firmware control core, so simulators run the exact C code that is flashed."""
import ctypes as C, subprocess, tempfile, os
from pathlib import Path
from .model import ROOT
NJ = 24
CORE = ROOT / "firmware" / "core"
CMD = dict(stand=1, rest=2, walk=3, stop=4, gesture=5, head=6, clear=7, estop=8, jump=9, run=10, getup=11, pick=12, place=13, auto_up=14)
SKILLS = ["jump", "leap", "turn180", "turn360", "backflip", "run"]
GESTURES = ["wave", "ayubowan", "nod", "shake", "point", "celebrate", "squat", "dance"]
STATES = ["boot", "calibrating", "ready", "rising", "stand", "walk", "gesture", "lowering", "falling", "fallen", "fault", "estop", "jump", "run", "getup"]


class Sensors(C.Structure):
    _fields_ = [("acc", C.c_float*3), ("gyro", C.c_float*3), ("q", C.c_float*NJ), ("qd", C.c_float*NJ), ("torque", C.c_float*NJ),
                ("temp", C.c_float*NJ), ("force", C.c_float*8), ("vbat", C.c_float), ("ibat", C.c_float), ("tof_mm", C.c_float),
                ("joints_ok", C.c_uint32), ("imu_ok", C.c_int32), ("estop", C.c_int32)]


class Config(C.Structure):
    """Mirror of xv_config_t, used to try tuning values without recompiling."""
    _fields_ = [("name", C.c_char_p), ("scale", C.c_float), ("mass", C.c_float)] + [(n, C.c_float) for n in
                "hip_y hip_z thigh shin ankle_h foot_l foot_w foot_cx upper_arm forearm hand sh_y sh_z com_z com_x step_time ds_ratio step_height crouch foot_sep max_dx max_dy max_dyaw".split()] + [
                ("n_preview", C.c_int), ("dt_gait", C.c_float), ("ki", C.c_float), ("kx", C.c_float*3), ("kp", C.c_float*96),
                ("k_tilt", C.c_float), ("k_rate", C.c_float), ("k_step", C.c_float), ("q_min", C.c_float*NJ), ("q_max", C.c_float*NJ),
                ("tau_stall", C.c_float*NJ), ("tau_rated", C.c_float*NJ), ("qd_max", C.c_float*NJ), ("v_cell_warn", C.c_float), ("v_cell_cut", C.c_float),
                ("cells", C.c_int), ("i_batt_max", C.c_float), ("t_warn", C.c_float), ("t_trip", C.c_float), ("bus", C.c_int), ("belt", C.c_float*NJ),
                ("skills", C.c_uint32), ("run_vmax", C.c_float), ("dyn", (C.c_float*26)*6), ("flip", (C.c_float*6)*72), ("t_flip", C.c_float), ("t_touch", C.c_float), ("getup", (C.c_float*15)*7), ("roll", (C.c_float*15)*4), ("t_getup", C.c_float), ("up_strength", C.c_float)]


class Outputs(C.Structure):
    _fields_ = [("q_ref", C.c_float*NJ), ("torque_limit", C.c_float*NJ), ("actuator_power", C.c_int32), ("state", C.c_int32), ("faults", C.c_uint32)]


def build():
    out = ROOT / "build" / "libxvcore.so"
    src = sorted(p for p in CORE.glob("src/*.c") if p.name != "xv_app.c")      # the app layer needs a HAL
    src += sorted(CORE.glob("src/generated/*.c"))
    dep = src + list(CORE.glob("src/*.h"))
    if not out.exists() or any(p.stat().st_mtime > out.stat().st_mtime for p in dep):
        out.parent.mkdir(exist_ok=True)
        tmp = out.with_suffix(f".{os.getpid()}.tmp")
        subprocess.run(["gcc", "-std=c99", "-O2", "-shared", "-fPIC", "-I" + str(CORE / "src"), "-o", str(tmp), *map(str, src), "-lm"], check=True)
        os.replace(tmp, out)
    return C.CDLL(str(out))


class Controller:
    def __init__(self, size, tune=None):
        self.lib = L = build()
        L.xv_robot_sizeof.restype = C.c_uint
        L.xv_robot_command.argtypes = [C.c_void_p, C.c_int, C.c_float, C.c_float, C.c_float]; L.xv_robot_command.restype = C.c_bool
        L.xv_robot_step.argtypes = [C.c_void_p, C.POINTER(Sensors), C.POINTER(Outputs), C.c_float]
        self.mem = C.create_string_buffer(L.xv_robot_sizeof())
        self.cfg = Config.from_buffer_copy(Config.in_dll(L, f"xv_config_{size}"))
        for k, v in (tune or {}).items():
            if k == "dyn":
                for i, p in v.items(): self.cfg.dyn[SKILLS.index(i)][:len(p)] = list(map(float, p)); self.cfg.skills |= 1 << SKILLS.index(i)
            elif k in ("getup", "roll", "flip"):
                for i, row in enumerate(v): getattr(self.cfg, k)[i][:] = list(map(float, row))
            else: setattr(self.cfg, k, v)
        L.xv_robot_init(self.mem, C.byref(self.cfg))
        self.s, self.o = Sensors(), Outputs()

    def command(self, name, a=0., b=0., c=0.):
        if name == "gesture" and isinstance(a, str): a = GESTURES.index(a)
        if name == "jump" and isinstance(a, str): a = SKILLS.index(a)
        return bool(self.lib.xv_robot_command(self.mem, CMD[name], a, b, c))

    def step(self, dt):
        self.lib.xv_robot_step(self.mem, self.s, self.o, dt); return self.o

    @property
    def drag(self): b = (C.c_float*NJ)(); self.lib.xv_robot_get_drag(self.mem, b); return list(b)

    @property
    def extra(self): b = (C.c_float*4)(); self.lib.xv_robot_get_extra(self.mem, b); return list(b)      # foot height in flight, speed, box phase, felt load

    @property
    def state(self): return STATES[self.o.state]
