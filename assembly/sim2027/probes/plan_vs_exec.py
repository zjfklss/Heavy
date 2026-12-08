"""Compare the planner's assembly manifold with the executed module motion."""
import csv
import sys

import numpy as np
import mujoco

sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/core")
from arm_exchange_core.planning.type3 import Type3Planner

MODEL = "/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/share/arm_exchange_sim/model/arm_exchange_scene.xml"


class Shim:
    p_radius = 0.170
    q_radius = 0.130
    p_offset = 0.5686


def planned(start, goal, station=np.eye(4)):
    poses = Type3Planner._poses(Shim(), np.array([start, goal], float),
                                np.zeros(2), station)
    return poses[0], poses[1]


m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)
QADR = {
    n: int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)])
    for n in ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
}
EID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "E")
UID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "energy_unit")
for k, v in dict(level_x=-0.05, level_y=0.2, level_z=0.6, level_theta=0.0,
                 level_phi=0.0, level_alpha=0.0).items():
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, k)
    d.qpos[int(m.jnt_qposadr[jid])] = v

rows = list(csv.DictReader(open("/workspace/RM/sim2027/logs/task_A_L3_coupling.csv")))


def exec_pose(r):
    for i in range(6):
        d.qpos[QADR[f"joint{i + 1}"]] = float(r[f"q{i + 1}"])
    mujoco.mj_kinematics(m, d)
    R = d.xmat[EID].reshape(3, 3)
    return R.T @ d.xmat[UID].reshape(3, 3), R.T @ (d.xpos[UID] - d.xpos[EID])


def delta(pose_a, pose_b):
    (Ra, pa), (Rb, pb) = pose_a, pose_b
    dR = Rb @ Ra.T
    return dR, pb - dR @ pa


def axis_angle(M):
    ang = np.rad2deg(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1)))
    v = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    n = np.linalg.norm(v)
    return ang, (v / n if n > 1e-9 else v)


first = next(r for r in rows if r["asm_coupled"] == "1.000000")
exec_start = exec_pose(first)
for label, state in [("slide end", (0.0, 0.1024, 0.0, 0.0, 0.0)),
                     ("P end", (0.0, 0.1024, 1.5708, 0.0, 0.0))]:
    row = next(r for r in rows if r["state"] == ("SLIDE_ADJUST" if label == "slide end" else "P_ADJUST"))
    exec_end = exec_pose(row)
    dR_e, dp_e = delta(exec_start, exec_end)
    ang_e, ax_e = axis_angle(dR_e)
    p0, p1 = planned((0.0, 0.0, 0.0, 0.0, 0.0), state)
    dRp, dpp = delta((p0[:3, :3], p0[:3, 3]), (p1[:3, :3], p1[:3, 3]))
    ang_p, ax_p = axis_angle(dRp)
    print(f"{label}:")
    print(f"  exec  dR={ang_e:6.2f} deg axis={np.round(ax_e, 3)} dt(E)={np.round(dp_e * 1000, 1)} mm")
    print(f"  plan  dR={ang_p:6.2f} deg axis={np.round(ax_p, 3)} dt={np.round(dpp * 1000, 1)} mm")
    print(f"  plan-end module origin (station frame) = {np.round(p1[:3, 3], 4)}")
    print(f"  exec-end module origin (E frame)       = {np.round(exec_end[1], 4)}")
