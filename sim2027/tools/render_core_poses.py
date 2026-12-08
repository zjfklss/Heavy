"""Render 科技核心 boundary poses per difficulty (RMUC2027 rules table 5-10).

Loads the sim scene directly (no ROS), drives the station pose joints
(level_x/y/z/theta/phi/alpha) and renders each pose from a fixed free camera.
"""
from __future__ import annotations

import argparse
import math
import os

import mujoco
import numpy as np
from PIL import Image, ImageDraw

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
OUT = "/workspace/RM/sim2027/core_poses"
JOINTS = ("level_x", "level_y", "level_z", "level_theta", "level_phi", "level_alpha")


def qadr(model, joint):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
    return int(model.jnt_qposadr[jid])


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--dist", type=float, default=1.35)
    ap.add_argument("--azim", type=float, default=135.0)
    ap.add_argument("--elev", type=float, default=-8.0)
    ap.add_argument("--pose", default="")  # x,y,z,theta_deg,phi_deg,alpha_deg
    ap.add_argument("--name", default="test")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(SCENE)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    addr = {j: qadr(model, j) for j in JOINTS}

    def set_pose(x, y, z, theta_deg, phi_deg, alpha_deg):
        vals = (x, y, z, math.radians(theta_deg), math.radians(phi_deg), math.radians(alpha_deg))
        for j, v in zip(JOINTS, vals):
            data.qpos[addr[j]] = v
        mujoco.mj_forward(model, data)

    if args.pose:
        vals = [float(v) for v in args.pose.split(",")]
    else:
        vals = [-0.05, 0.20, 0.60, 0.0, 0.0, 0.0]
    set_pose(*vals)

    eid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "E")
    lookat = data.xpos[eid].copy()
    print("E world", lookat, "M", data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "M")])

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.azimuth = args.azim
    cam.elevation = args.elev
    cam.distance = args.dist
    renderer = mujoco.Renderer(model, args.height, args.width)
    renderer.update_scene(data, camera=cam)
    img = renderer.render()
    renderer.close()
    os.makedirs(OUT, exist_ok=True)
    path = f"{OUT}/{args.name}.png"
    Image.fromarray(img).save(path)
    print("wrote", path, img.shape)


if __name__ == "__main__":
    main()
