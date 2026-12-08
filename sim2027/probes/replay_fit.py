"""Replay a task CSV offline: set arm+level joints, read the module pose, refit the chain."""
import csv
import sys

import numpy as np
import mujoco

MODEL = "/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/share/arm_exchange_sim/model/arm_exchange_scene.xml"
sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim")
from arm_exchange_sim.station import assembly_module_delta, _rotvec

m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)
QADR = {
    n: int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)])
    for n in ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"] + [
        "level_x", "level_y", "level_z", "level_theta", "level_phi", "level_alpha"
    ]
}
EID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "E")
MID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "M")
UID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "energy_unit")
OFFSET = np.asarray(m.body_pos[MID], dtype=float).copy()

rows = list(csv.DictReader(open("/workspace/RM/sim2027/logs/task_A_L3_coupling.csv")))
LEVEL = dict(zip(["level_x", "level_y", "level_z"], [-0.05, 0.20, 0.60]))
LEVEL.update(level_theta=0.0, level_phi=0.0, level_alpha=0.0)
for k, v in LEVEL.items():
    d.qpos[QADR[k]] = v


def set_row(r):
    for i in range(6):
        d.qpos[QADR[f"joint{i + 1}"]] = float(r[f"q{i + 1}"])
    mujoco.mj_kinematics(m, d)


def module_in_e():
    R = d.xmat[EID].reshape(3, 3)
    return R.T @ d.xmat[UID].reshape(3, 3), R.T @ (d.xpos[UID] - d.xpos[EID])


def chain_delta(chain):
    return assembly_module_delta(*chain, OFFSET)


def residual(chain, rel_p, rel_r):
    T = chain_delta(chain)
    return np.concatenate([T[:3, 3] - rel_p, _rotvec(T[:3, :3].T @ rel_r) * 0.1])


def fit(rel_p, rel_r, seeds):
    lo = np.array([0.0, 0.0, -1.5708])
    hi = np.array([0.1, 1.5708, 1.5708])
    best = None
    for seed in seeds:
        x = np.clip(np.array(seed, float), lo, hi)
        for _ in range(200):
            r0 = residual(x, rel_p, rel_r)
            J = np.empty((6, 3))
            for k in range(3):
                s = np.zeros(3)
                s[k] = 1e-6
                J[:, k] = (residual(x + s, rel_p, rel_r) - r0) / 1e-6
            step = np.linalg.lstsq(J, -r0, rcond=None)[0]
            x = np.clip(x + step, lo, hi)
            if np.linalg.norm(step) < 1e-9:
                break
        cost = np.linalg.norm(residual(x, rel_p, rel_r))
        if best is None or cost < best[0]:
            best = (cost, x)
    return best[1], residual(best[1], rel_p, rel_r)


def report(label, r, rel0, fit_now=True):
    set_row(r)
    rel_r, rel_p = module_in_e()
    dr = rel_r @ rel0[0].T
    dp = rel_p - dr @ rel0[1]
    ang = np.rad2deg(np.arccos(np.clip((np.trace(dr) - 1) / 2, -1, 1)))
    axis = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]])
    n = np.linalg.norm(axis)
    axis = axis / n if n > 1e-9 else axis
    out = (f"{label:14s} dR={ang:6.2f} deg axis={np.round(axis, 3)} "
           f"dp(E)={np.round(dp * 1000, 1)} mm")
    if fit_now:
        chain, res = fit(dp, dr, [(0.0, 0.0, 0.0), (0.1, 1.57, 0.0), (0.05, 0.8, 0.0), (0.1, 0.0, 0.0)])
        out += (f" | fit=[{chain[0]:.4f},{np.rad2deg(chain[1]):6.2f}deg,{np.rad2deg(chain[2]):7.2f}deg]"
                f" resid={np.linalg.norm(res[:3]) * 1000:.2f}mm/"
                f"{np.rad2deg(np.linalg.norm(res[3:]) / 0.1):.2f}deg")
        out += f" | csv_chain=[{float(r['slide_m']):.4f},{np.rad2deg(float(r['p_rad'])):.2f},{np.rad2deg(float(r['q_rad'])):.2f}]"
    print(out)


first = next(r for r in rows if r["asm_coupled"] == "1.000000")
set_row(first)
rel0 = module_in_e()
print("latch:", first["state"], first["t_s"])
print("module in E at latch: R=", np.round(rel0[0], 3).tolist(), "p=", np.round(rel0[1], 4).tolist())
for label, sel in [
    ("slide exec end", lambda r: r["state"] == "SLIDE_ADJUST"),
    ("P exec end", lambda r: r["state"] == "P_EXECUTING"),
    ("P_ADJUST", lambda r: r["state"] == "P_ADJUST"),
    ("Q end", lambda r: r["state"] == "Q_MANUAL_ADJUST"),
]:
    report(label, next(r for r in rows if sel(r)), rel0)
