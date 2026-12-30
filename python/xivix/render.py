"""Render a robot size with its CAD meshes to PNG."""
import sys
import numpy as np
from .model import Robot
from .sim import Sim, mujoco


def shot(sim, w=900, h=1200, az=155, el=-6, dist=1.62, look=0.5, target=None, floor=True):
    rn = mujoco.Renderer(sim.m, h, w)
    cam = mujoco.MjvCamera(); H = sim.r.g["height"]
    cam.lookat[:] = target if target is not None else (sim.pos[0], sim.pos[1], H*look); cam.distance = dist*H; cam.azimuth = az; cam.elevation = el
    opt = mujoco.MjvOption(); opt.geomgroup[:] = [1, 1, 0, 0, 0, 0]; opt.sitegroup[:] = 0
    if not floor: opt.geomgroup[0] = 0
    rn.update_scene(sim.d, cam, opt); im = rn.render().copy(); rn.close()
    return im


def pose(sim, q=None, drop=0.004):
    sim.d.qpos[:] = 0; sim.d.qpos[3] = 1
    pose_ = sim.r.crouch_pose(drop*sim.r.s/0.2*0.2) if q is None else q
    for k, v in pose_.items(): sim.d.joint(k).qpos[0] = v
    sim.d.qpos[2] = sim.r.hip_z; mujoco.mj_forward(sim.m, sim.d)


if __name__ == "__main__":
    from PIL import Image
    for n in sys.argv[1:] or ["mini"]:
        s = Sim(n, meshes=True)
        pose(s, {"l_shoulder_roll": .06, "r_shoulder_roll": -.06, "l_elbow": -.12, "r_elbow": -.12, "head_yaw": 0.0})
        a = np.hstack([shot(s, 700, 1200, az=160), shot(s, 700, 1200, az=90+180), shot(s, 700, 1200, az=20)])
        Image.fromarray(a).save(f"/tmp/r_{n}.png")
