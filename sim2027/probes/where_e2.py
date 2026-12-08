import glob
import numpy as np
import mujoco
scene = glob.glob("/workspace/ore_sim/ore_sim/hkust_runtime/**/arm_exchange_scene.xml", recursive=True)[0]
m = mujoco.MjModel.from_xml_path(scene)
d = mujoco.MjData(m)
mujoco.mj_kinematics(m, d)
def nm(i): return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
for b in ("E", "M", "pillar_bottom", "energy_unit", "base"):
    i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
    if i >= 0:
        chain, p = [], i
        while p > 0:
            chain.append(nm(p)); p = m.body_parentid[p]
        print(f"{b:14s} world={np.round(d.xpos[i],3)} parentchain={'<'.join(chain)}")
print("\nlevel joints:", [(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j), np.round(m.jnt_axis[j],2), np.round(m.jnt_pos[j],3)) for j in range(m.njnt) if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j).startswith('level')])
print("M body_pos", np.round(m.body_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'M')],3))
print("E body_pos", np.round(m.body_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'E')],3))
