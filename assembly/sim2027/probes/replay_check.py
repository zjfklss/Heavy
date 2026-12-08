"""Replay a task CSV through MuJoCo FK and compare module pose vs planner manifold.

Usage (inside container):
  python3 replay_check.py /workspace/RM/sim2027/logs/task_A_L3_123300.csv
"""
import csv
import sys

import numpy as np
import mujoco

MODEL = ("/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/"
         "share/arm_exchange_sim/model/arm_exchange_scene.xml")
sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/core")
from arm_exchange_core.planning.type3 import Type3Planner

CSV = sys.argv[1] if len(sys.argv) > 1 else "/workspace/RM/sim2027/logs/task_A_L3_123300.csv"


class Shim:
    p_radius = 0.170
    q_radius = 0.130
    p_offset = 0.5686


m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)


def jadr(n):
    return int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)])


BID = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
       for n in ("E", "M", "pillar_bottom", "energy_unit", "link6", "link3", "link4")}

rows = list(csv.DictReader(open(CSV)))
# actual runtime station state seen in TF
for k, v in dict(level_x=-0.1, level_y=0.11, level_z=0.624, level_theta=0.0,
                 level_phi=0.0, level_alpha=0.0).items():
    d.qpos[jadr(k)] = v
mujoco.mj_kinematics(m, d)
print("E world", d.xpos[BID["E"]].round(4), "M world", d.xpos[BID["M"]].round(4),
      "pillar world", d.xpos[BID["pillar_bottom"]].round(4))

f = lambda r, k: float(r[k]) if r[k] not in ("", "nan") else float("nan")

coupled = [r for r in rows if f(r, "asm_coupled") == 1.0]
lat = coupled[0]
print("latch row t=", lat["t_s"], lat["state"])


def fk(r):
    for i in range(6):
        d.qpos[jadr(f"joint{i+1}")] = f(r, f"q{i+1}")
    mujoco.mj_kinematics(m, d)
    R = d.xmat[BID["E"]].reshape(3, 3)
    return (R.T @ d.xmat[BID["energy_unit"]].reshape(3, 3),
            R.T @ (d.xpos[BID["energy_unit"]] - d.xpos[BID["E"]]))


def manifold(slide, p, q):
    poses = Type3Planner._poses(Shim(), np.array([[slide, p, q, 0.0, 0.0]]),
                                np.zeros(1), np.eye(4))
    T = poses[0]
    return T[:3, :3], T[:3, 3]


print("\n t     state          slide   p_deg   q_deg | exec_R(E) drift | exec_p(E) mm   | plan_p(E) mm  | perr mm")
for r in rows:
    if f(r, "asm_coupled") != 1.0:
        continue
    s = f(r, "slide_m")
    p = f(r, "p_rad")
    q = f(r, "q_rad")
    if not np.isfinite([s, p, q]).all():
        continue
    Re, pe = fk(r)
    Rp, pp = manifold(s, p, q)
    # rotation mismatch
    dR = Rp.T @ Re
    ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
    err = pe - pp
    if (round(f(r, "t_s"), 2) * 100) % 50 < 0.2 or r["state"] != "P_EXECUTING":
        print(f"{f(r,'t_s'):5.2f} {r['state']:14s} {s:.4f} {np.degrees(p):6.2f} {np.degrees(q):7.2f}"
              f" | {ang:6.1f} deg | {np.round(pe*1000,1)} | {np.round(pp*1000,1)} | {np.round(np.linalg.norm(err)*1000,1)}")

# arm joint world positions along the P stage
print("\narm joints world (latch / P end):")
for lbl, r in (("latch", lat), ("P_end", next(r for r in rows if r["state"] == "P_ADJUST"))):
    for i in range(6):
        d.qpos[jadr(f"joint{i+1}")] = f(r, f"q{i+1}")
    mujoco.mj_kinematics(m, d)
    out = []
    for name in ("link1", "link2", "link3", "link4", "link5", "link6"):
        if BID.get(name) is not None:
            out.append(f"{name}={np.round(d.xpos[BID[name]]*1000).astype(int)}")
    print(" ", lbl, " ".join(out), " tcp=", np.round(d.xpos[BID["energy_unit"]] * 1000).astype(int))
print("\nq at latch:", [round(f(lat, f'q{i+1}'), 3) for i in range(6)])
pend = next(r for r in rows if r["state"] == "P_ADJUST")
print("q at P end:", [round(f(pend, f'q{i+1}'), 3) for i in range(6)])
