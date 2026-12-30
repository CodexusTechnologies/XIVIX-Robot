#!/usr/bin/env python3
"""Studio pictures of the robot: glossy white armour on black, ray-traced with Blender (pip install bpy).

   python3 tools/studio.py            writes docs/images/xivix_{mini,junior,human,views,family,lineup}.png
"""
import json, math, sys
from pathlib import Path
import bpy
from mathutils import Matrix, Vector
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "python"))
R = math.radians
POSE = {"l_shoulder_roll": .10, "r_shoulder_roll": -.10, "l_elbow": -.13, "r_elbow": -.13, "l_shoulder_yaw": .18, "r_shoulder_yaw": -.18, "head_yaw": .06,
        "l_hip_roll": .045, "r_hip_roll": -.045, "l_ankle_roll": -.045, "r_ankle_roll": .045, "l_hip_yaw": .13, "r_hip_yaw": -.13}


def material(name, rgb, rough, coat=0., emit=0.):
    m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"].inputs
    b["Base Color"].default_value = (*rgb, 1); b["Roughness"].default_value = rough; b["Coat Weight"].default_value = coat; b["Coat Roughness"].default_value = .06
    if emit: b["Emission Color"].default_value = (*rgb, 1); b["Emission Strength"].default_value = emit
    return m


def studio(samples=48):
    bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; sc.render.engine = "CYCLES"; sc.cycles.samples = samples; sc.cycles.use_denoising = True; sc.cycles.max_bounces = 5
    sc.world = bpy.data.worlds.new("w"); sc.world.use_nodes = True; sc.world.node_tree.nodes["Background"].inputs[0].default_value = (0, 0, 0, 1)
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - Punchy"
    sc.view_settings.exposure = .1
    return sc, dict(white=material("white", (.86, .87, .88), .22, .8), black=material("black", (.012, .012, .014), .34, .25), cyan=material("cyan", (.02, .62, 1.), .3, emit=5.))


def light(loc, target, size, power, k=1.0, rgb=(1, 1, 1)):
    l = bpy.data.lights.new("a", "AREA"); l.shape = "RECTANGLE"; l.size, l.size_y = size[0]*k, size[1]*k; l.energy = power*k*k; l.color = rgb
    o = bpy.data.objects.new("a", l); o.location = Vector(loc)*k; o.rotation_euler = (Vector(target)*k - o.location).to_track_quat("-Z", "Y").to_euler(); o.visible_camera = False; bpy.context.collection.objects.link(o)


def lights(k=1.0):
    light((2.2, 2.4, 2.5), (0, 0, 1.0), (.8, 2.4), 330, k)                    # key, robot's left
    light((1.2, -2.8, 1.5), (0, 0, .9), (.35, 2.6), 26, k, (.86, .93, 1))     # strip on the other side
    light((-2.2, 1.6, 2.4), (0, 0, 1.1), (.5, 2.0), 80, k)                    # rims from behind
    light((-2.2, -1.8, 2.2), (0, 0, 1.0), (.5, 2.0), 70, k, (.86, .93, 1))
    light((3.6, .3, 1.2), (0, 0, .85), (1.4, 2.2), 6, k)                     # soft fill


def robot(mats, meshes, fk, scale=1e-3, at=(0, 0, 0), turn=0.0):
    base = Matrix.Translation(at) @ Matrix.Rotation(turn, 4, "Z")
    for link, T in fk.items():
        for col, mat in mats.items():
            f = Path(meshes) / f"{link}_{col}.stl"
            if not f.exists(): continue
            bpy.ops.wm.stl_import(filepath=str(f)); o = bpy.context.object; o.data.materials.append(mat)
            bpy.ops.object.shade_smooth_by_angle(angle=R(24)); o.matrix_world = base @ Matrix(T.tolist()) @ Matrix.Scale(scale, 4)


def camera(target, dist, az, el, fov=22.0):
    c = bpy.data.cameras.new("c"); c.angle = R(fov); o = bpy.data.objects.new("c", c); bpy.context.collection.objects.link(o)
    o.location = Vector(target) + dist * Vector((math.cos(R(el))*math.cos(R(az)), math.cos(R(el))*math.sin(R(az)), math.sin(R(el)))); o.rotation_euler = (Vector(target) - o.location).to_track_quat("-Z", "Y").to_euler(); bpy.context.scene.camera = o


def snap(path, w, h):
    r = bpy.context.scene.render; r.resolution_x, r.resolution_y, r.resolution_percentage = w, h, 100; r.image_settings.file_format = "PNG"; r.filepath = str(path); bpy.ops.render.render(write_still=True)


def main():
    from xivix.model import Robot, SIZES
    from PIL import Image
    out, gen = ROOT / "docs/images", ROOT / "mechanical/generated/meshes"; bots = {n: Robot(n) for n in SIZES}
    def one(n, path, az=-24, el=-1, w=760, h=1200):
        r = bots[n]; k = r.g["height"]/1.7; _, m = studio(); lights(k); robot(m, gen / n, r.fk(POSE), at=(0, 0, r.hip_z)); camera((0, 0, .86*k), 5.0*k, az, el); snap(path, w, h)
    for n in SIZES: one(n, out / f"xivix_{n}.png")
    ims = [Image.open(out / f"xivix_{n}.png").convert("RGB") for n in SIZES]; fam = Image.new("RGB", (760*3, 1200)); [fam.paste(i, (760*k, 0)) for k, i in enumerate(ims)]; fam.save(out / "xivix_family.png", optimize=True)
    v = []
    for a in (0, 90, 180): one("human", "/tmp/v.png", a, 0, 640, 1100); v.append(Image.open("/tmp/v.png").convert("RGB"))
    vi = Image.new("RGB", (1920, 1100)); [vi.paste(i, (640*k, 0)) for k, i in enumerate(v)]; vi.save(out / "xivix_views.png", optimize=True)
    # true relative size, side by side
    _, m = studio(); lights(1.25)
    for n, y in zip(("human", "junior", "mini"), (.42, -.33, -.78)): r = bots[n]; robot(m, gen / n, r.fk(POSE), at=(0, y, r.hip_z), turn=R(-12))
    camera((0, -.12, .84), 5.6, 0, 1.5); snap(out / "xivix_lineup.png", 1300, 1200)


if __name__ == "__main__": main()
