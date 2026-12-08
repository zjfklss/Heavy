"""Where is the station frame E in the world, for the final pose of the last run?"""
import csv
import glob
import numpy as np
import mujoco

scene = glob.glob("/workspace/ore_sim/ore_sim/hkust_runtime/**/arm_exchange_scene.xml", recursive=True)[0]
m = mujoco.MjModel.from_xml_path(scene)
d = mujoco.MjData(m)
rows = list(csv.DictReader(open("/workspace/RM/sim2027/logs/task_A_L3_123300.csv")))
last = rows[-1]
for i in range(6):
    name = f"joint{i + 1}"
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
    print(name, "joint id", j)
    if j >= 0:
        d.qpos[m.jnt_qposadr[j]] = float(last[f"q{i + 1}"])
mujoco.mj_kinematics(m, d)
for body in ("E", "M", "energy_unit"):
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body)
    print(body, "world pos", np.round(d.xpos[b], 4))
print("tcp from csv", [round(float(last[k]), 4) for k in ("tcp_x", "tcp_y", "tcp_z")])
print("perceived station", [round(float(last[k]), 4) for k in ("station_x", "station_y", "station_z")])
