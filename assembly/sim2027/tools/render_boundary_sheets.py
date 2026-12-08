"""Contact sheets of 科技核心 boundary poses per difficulty (rules table 5-10).

Renders the station subtree only (robot arm hidden) from a fixed camera that
looks at the centre of the legal position box, so poses are directly comparable.
"""
from __future__ import annotations

import itertools
import math

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
OUT = "/workspace/RM/sim2027/core_poses"
FONT = "/tmp/NotoSansCJK-Regular.ttc"
JOINTS = ("level_x", "level_y", "level_z", "level_theta", "level_phi", "level_alpha")
TW, TH = 640, 480
CENTER = (-0.05, 0.20, 0.60)

model = mujoco.MjModel.from_xml_path(SCENE)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

ADDR = {}
for j in JOINTS:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)
    ADDR[j] = int(model.jnt_qposadr[jid])
EID = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "E")

# hide every body outside the station subtree (the arm / chassis), keep world geoms
station = int(model.body_parentid[EID])
sub = set()
for b in range(model.nbody):
    bb = b
    while bb > 0:
        if bb == station:
            sub.add(b)
            break
        bb = int(model.body_parentid[bb])
for g in range(model.ngeom):
    b = int(model.geom_bodyid[g])
    if b > 0 and b not in sub:
        model.geom_rgba[g] = [0, 0, 0, 0]
    elif (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("ex_col"):
        model.geom_rgba[g] = [0, 0, 0, 0]  # assembly column: hide for pose clarity

renderer = mujoco.Renderer(model, TH, TW)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.azimuth = 128.0
cam.elevation = -8.0
fovy = float(model.vis.global_.fovy)
cam.distance = 1.12
print("fovy", fovy, "distance", cam.distance)
cam.lookat[:] = (CENTER[0], CENTER[1], 0.72)


def render(x, y, z, theta, phi_sim, alpha):
    vals = (x, y, z, math.radians(theta), math.radians(phi_sim), math.radians(alpha))
    for j, v in zip(JOINTS, vals):
        data.qpos[ADDR[j]] = v
    mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera=cam)
    return renderer.render().copy()


def font(size):
    return ImageFont.truetype(FONT, size, index=2)


def sheet(tiles, title, subtitle, cols, path):
    rows = (len(tiles) + cols - 1) // cols
    head, lab = 62, 24
    W = cols * TW
    H = head + rows * (TH + lab) + 6
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    d.text((16, 8), title, fill="black", font=font(25))
    d.text((16, 38), subtitle, fill=(90, 90, 90), font=font(16))
    for i, (img, label) in enumerate(tiles):
        r, c = divmod(i, cols)
        x0, y0 = c * TW, head + r * (TH + lab)
        im.paste(Image.fromarray(img), (x0, y0))
        d.text((x0 + 8, y0 + TH + 2), label, fill="black", font=font(17))
    im.save(path)
    print("wrote", path, im.size)


corners = [(x, y, z) for x in (-0.1, 0.0) for y in (0.1, 0.3) for z in (0.5, 0.7)]

tiles = []
for (x, y, z) in corners:
    img = render(x, y, z, 0, 0, 0)
    tiles.append((img, f"x={x*1000:.0f} y={y*1000:.0f} z={z*1000:.0f}   θ=0 φ=90 α=0"))
sheet(tiles,
      "一级难度：位置 8 角（姿态固定 θ=0° φ=90° α=0°）",
      "位置 x[-100,0] y[100,300] z[500,700] mm；无平移、无旋转要求",
      4, f"{OUT}/L1_corners.png")

tiles = []
for th, ph, al in itertools.product((-90, 90), (0, 90), (-45, 45)):
    img = render(*CENTER, th, 90 - ph, al)
    tiles.append((img, f"θ={th:+d} φ={ph} α={al:+d}"))
sheet(tiles,
      "二/三/四级难度：姿态极值 8 组（位置取中点 x=-50 y=200 z=600 mm）",
      "θ∈[-90,90]°  φ∈[0,90]°  α∈[-45,45]°；φ=0° 为核心放平（MARK 朝上），φ=90° 为竖直",
      4, f"{OUT}/L234_orient.png")

tiles = []
for (x, y, z) in corners:
    img = render(x, y, z, 90, 90, 45)
    tiles.append((img, f"x={x*1000:.0f} y={y*1000:.0f} z={z*1000:.0f}   θ=90 φ=0 α=45"))
sheet(tiles,
      "二~四级难度：位置 8 角 × 姿态极值 θ=90° φ=0° α=45°",
      "位置范围与一级相同，但二~四级姿态可同时取极值；此组合最偏",
      4, f"{OUT}/L234_corners.png")

renderer.close()
