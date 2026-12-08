import glob
import numpy as np
import mujoco
scene = glob.glob("/workspace/ore_sim/ore_sim/hkust_runtime/**/arm_exchange_scene.xml", recursive=True)[0]
m = mujoco.MjModel.from_xml_path(scene)
d = mujoco.MjData(m)
mujoco.mj_kinematics(m, d)
def nm(i): return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
for i in range(m.nbody):
    n = nm(i) or ""
    if any(k in n.lower() for k in ("base", "chassis", "level", "plate", "mark")):
        print(f"{n:16s} world={np.round(d.xpos[i],3)} quat={np.round(d.xquat[i],3)}")
