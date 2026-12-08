"""Render a clean, deterministic replay of a task_drive CSV (run inside container).

Usage: python3 replay_video.py <csv> <out_prefix>
"""
import csv
import sys

import mujoco
import numpy as np
import cv2
from PIL import Image, ImageDraw

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
LEVEL = dict(level_x=0.05, level_y=0.11, level_z=0.625, level_theta=0.0, level_phi=0.0, level_alpha=0.0)
CSV = sys.argv[1]
OUT = sys.argv[2]
FPS = 10.0

m = mujoco.MjModel.from_xml_path(SCENE)
d = mujoco.MjData(m)
for k, v in LEVEL.items():
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, k)
    d.qpos[m.jnt_qposadr[jid]] = v


def jadr(n):
    return int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)])


rows = list(csv.DictReader(open(CSV)))
rows = [r for r in rows if r["q1"] not in ("", "nan")]
t0, t1 = float(rows[0]["t_s"]), float(rows[-1]["t_s"])
print("rows", len(rows), "t", t0, t1)

renderer = mujoco.Renderer(m, 540, 960)
cam = mujoco.MjvCamera()
mujoco.mjv_defaultCamera(cam)
cam.lookat[:] = (0.02, 0.10, 0.46)
cam.distance = 2.0
cam.azimuth = 135.0
cam.elevation = -40.0

LABEL = {
    "IDLE": "", "PLANNING_APPROACH": "planning approach", "EXECUTING_APPROACH": "approach",
    "READY_TO_EXCHANGE": "READY (insert)", "PLANNING_TYPE3": "planning assembly",
    "SLIDE_EXECUTING": "slide +100 mm", "SLIDE_ADJUST": "slide adjust",
    "P_EXECUTING": "P axis 90 deg", "P_ADJUST": "P adjust",
    "Q_MANUAL_ADJUST": "Q manual -> 30 deg",
}

n = int((t1 - t0) * FPS) + 1
frames = []
k = 0
for i in range(n):
    t = t0 + i / FPS
    while k + 1 < len(rows) and float(rows[k + 1]["t_s"]) <= t:
        k += 1
    r = rows[k]
    for j in range(1, 7):
        d.qpos[jadr(f"joint{j}")] = float(r[f"q{j}"])
    mujoco.mj_forward(m, d)
    renderer.update_scene(d, camera=cam)
    img = Image.fromarray(renderer.render())
    dr = ImageDraw.Draw(img)
    label = LABEL.get(r["state"], r["state"])
    if label:
        dr.rectangle([0, 0, 430, 42], fill=(0, 0, 0))
        dr.text((12, 12), f"{t - t0:5.1f}s  {label}", fill=(255, 255, 255))
    frames.append(np.asarray(img))

vw = cv2.VideoWriter(f"{OUT}_replay.mp4", cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 540))
for f in frames:
    vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release()

gif = [Image.fromarray(cv2.resize(f, (480, 270), interpolation=cv2.INTER_AREA)) for f in frames[::2]]
gif[0].save(f"{OUT}_replay.gif", save_all=True, append_images=gif[1:], duration=200,
            loop=0, optimize=True)
Image.fromarray(frames[-1]).save(f"{OUT}_replay_last.png")
print("done", len(frames))
