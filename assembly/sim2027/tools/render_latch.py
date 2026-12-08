"""Render the scene at a given CSV row (arm joints + station level state)."""
import argparse
import csv
import os

import mujoco
import numpy as np
from PIL import Image

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
OUT = "/workspace/RM/sim2027/latch_shots"

# station state actually used in the run (from TF: world (-0.1, 0.11, 0.624))
LEVEL = dict(level_x=0.05, level_y=0.11, level_z=0.625, level_theta=0.0, level_phi=0.0, level_alpha=0.0)


def set_joint(m, d, name, value):
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        raise KeyError(name)
    d.qpos[m.jnt_qposadr[jid]] = value


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="/workspace/RM/sim2027/logs/task_A_L3_123300.csv")
    ap.add_argument("--row", type=int, default=197)
    ap.add_argument("--tag", default="")
    ap.add_argument("--hide-arm", action="store_true")
    ap.add_argument("--only-station", action="store_true", help="hide chassis/arm, keep module+column")
    ap.add_argument("--views", default="iso,side,top")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)
    for k, v in LEVEL.items():
        set_joint(m, d, k, v)

    with open(args.csv) as f:
        rows = list(csv.reader(f))
    head = rows[0]
    row = rows[args.row - 1]
    for name in ("q1", "q2", "q3", "q4", "q5", "q6"):
        set_joint(m, d, "joint" + name[1:], float(row[head.index(name)]))
    # the column is a free body now: park it on the station face until the seat latches
    mujoco.mj_forward(m, d)
    eid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "E")
    mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "assembly_free")
    if mid >= 0:
        qa = int(m.jnt_qposadr[mid])
        rot = d.xmat[eid].reshape(3, 3)
        pos = d.xpos[eid] + rot @ np.array([-0.169, 0.0, 0.0])
        d.qpos[qa : qa + 3] = pos
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, rot.ravel())
        d.qpos[qa + 3 : qa + 7] = q

    if args.only_station:
        for g in range(m.ngeom):
            bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
            if bname.startswith("link") or bname in ("chassis", "gripper", "gripper_left_body"):
                m.geom_rgba[g] = [0, 0, 0, 0]
    if args.hide_arm:
        for g in range(m.ngeom):
            bid = m.geom_bodyid[g]
            bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
            if bname.startswith("link") or bname in ("energy_unit", "gripper", "gripper_left_body"):
                m.geom_rgba[g] = [0, 0, 0, 0]

    mujoco.mj_forward(m, d)
    for bname in ("E", "M", "pillar_bottom", "energy_unit", "link6"):
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, bname)
        print(bname, "world", d.xpos[bid].round(4), "E-rel", (d.xpos[bid] - d.xpos[0]).round(4))
    # energy_unit pose in E frame
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "energy_unit")
    Re = d.xmat[0].reshape(3, 3)
    print("eu_in_E pos", (Re.T @ (d.xpos[bid] - d.xpos[0])).round(4))
    print("eu_in_E R", (Re.T @ d.xmat[bid].reshape(3, 3)).round(3).tolist())

    os.makedirs(OUT, exist_ok=True)
    renderer = mujoco.Renderer(m, 900, 1200)
    center = d.xpos[0]
    eu = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "energy_unit")]
    near = np.array(eu, dtype=float)
    views = {
        "iso": dict(azim=135, elev=-20, dist=1.6, lookat=center + np.array([0.05, 0, 0.05])),
        "side": dict(azim=180, elev=-8, dist=1.5, lookat=center + np.array([0, 0, 0.05])),
        "top": dict(azim=180, elev=-70, dist=1.4, lookat=center),
        "front": dict(azim=90, elev=-10, dist=1.3, lookat=center),
        "near": dict(azim=120, elev=-15, dist=0.55, lookat=near),
        "near_side": dict(azim=200, elev=-10, dist=0.5, lookat=near),
        "near_front": dict(azim=90, elev=-10, dist=0.5, lookat=near),
    }
    for name in args.views.split(","):
        cam = mujoco.MjvCamera()
        v = views[name]
        cam.lookat[:] = v["lookat"]
        cam.azimuth = v["azim"]
        cam.elevation = v["elev"]
        cam.distance = v["dist"]
        renderer.update_scene(d, camera=cam)
        img = renderer.render()
        path = f"{OUT}/{args.tag or args.row}_{name}.png"
        Image.fromarray(img).save(path)
        print("wrote", path)


if __name__ == "__main__":
    main()
