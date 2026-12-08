import mujoco
p="/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/share/arm_exchange_sim/model/arm_exchange_scene.xml"
import glob
cands=glob.glob("/workspace/ore_sim/ore_sim/hkust_runtime/**/arm_exchange_scene.xml", recursive=True)
p=cands[0]
m=mujoco.MjModel.from_xml_path(p)
print("scene", p)
for i in range(m.njnt):
    n=mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
    if n and ('step3' in n or 'axis' in n or 'level' in n or 'theta' in n or 'phi' in n):
        print("jnt", i, n, "qposadr", m.jnt_qposadr[i], "range", m.jnt_range[i])
for i in range(m.nu):
    n=mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    print("act", i, n, "ctrlrange", m.actuator_ctrlrange[i])
