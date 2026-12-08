"""Check assembly_chain_transform against MuJoCo's own FK for body M."""
import sys
import numpy as np
import mujoco

sys.path.insert(0, "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim")
from arm_exchange_sim.station import assembly_module_delta

path = "/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/share/arm_exchange_sim/model/arm_exchange_scene.xml"
m = mujoco.MjModel.from_xml_path(path)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

eid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "E")
mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "M")
jr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): int(m.jnt_qposadr[j]) for j in range(m.njnt)}
OFFSET = np.asarray(m.body_pos[mid], dtype=float)
REF = {}
print("M offset in E:", OFFSET)
ref = None
print("joint test cases")
for case in [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.0, 1.57, 0.0), (0.0, 0.0, 1.57),
             (0.1, 1.57, 0.52), (0.05, 0.8, -0.6)]:
    for name, val in zip(("step3_slide", "p_axis", "q_axis"), case):
        d.qpos[jr[name]] = val
    mujoco.mj_kinematics(m, d)
    re = d.xmat[eid].reshape(3, 3)
    rm = re.T @ d.xmat[mid].reshape(3, 3)
    pm = re.T @ (d.xpos[mid] - d.xpos[eid])
    if case == (0.0, 0.0, 0.0):
        REF["r"], REF["p"] = rm.copy(), pm.copy()
    r0, p0 = REF["r"], REF["p"]
    rel_r = rm @ r0.T
    rel_p = pm - rel_r @ p0
    exp = assembly_module_delta(*case, offset=OFFSET)
    dr = np.rad2deg(np.arccos(np.clip((np.trace(rel_r @ exp[:3, :3].T) - 1) / 2, -1, 1)))
    dp = (rel_p - exp[:3, 3]) * 1000
    print(f"  q={case}  dR={dr:.6f} deg  dp={np.round(dp, 6).tolist()} mm")
