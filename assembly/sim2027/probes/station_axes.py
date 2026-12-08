"""Dump world-frame assembly hinge axes + energy_unit bodies from the compiled scene."""
import sys
import numpy as np
import mujoco

path = sys.argv[1] if len(sys.argv) > 1 else "/workspace/ore_sim/ore_sim/hkust_runtime/install_all/arm_exchange_sim/share/arm_exchange_sim/model/arm_exchange_scene.xml"
m = mujoco.MjModel.from_xml_path(path)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

print("== assembly joints")
for jn in ("step3_slide", "p_axis", "q_axis"):
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)
    if jid < 0:
        print(f"  {jn}: MISSING")
        continue
    j = m.joint(jid)
    body = int(j.bodyid)
    bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body)
    pos = d.xpos[body] + d.xmat[body].reshape(3, 3) @ j.pos
    axis = d.xmat[body].reshape(3, 3) @ j.axis
    print(f"  {jn}: type={j.type} body={bname} range={np.round(j.range,4).tolist()}")
    print(f"     world point={np.round(pos,4).tolist()} axis={np.round(axis,4).tolist()}")

print("== bodies with 'energy' in the name")
for bid in range(m.nbody):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bid)
    if name and "energy" in name.lower():
        parent = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.body_parentid[bid]))
        print(f"  {name}: parent={parent} world_pos={np.round(d.xpos[bid],4).tolist()}")

print("== station body chain (M and below)")
mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "M")
if mid >= 0:
    stack = [int(mid)]
    while stack:
        b = stack.pop(0)
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
        joints = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt) if m.jnt_bodyid[j] == b]
        print(f"  {name}: pos={np.round(d.xpos[b],4).tolist()} joints={joints}")
        stack.extend(int(c) for c in range(m.nbody) if m.body_parentid[c] == b)

print("== actuators touching assembly joints")
for aid in range(m.nu):
    jid = int(m.actuator_trnid[aid, 0])
    jn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid) if jid >= 0 else None
    if jn in ("step3_slide", "p_axis", "q_axis"):
        print(f"  {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, aid)} -> {jn} gain={m.actuator_gainprm[aid,0]:.1f} kp={m.actuator_gainprm[aid,0]*m.actuator_gear[aid,0]:.1f}")

print("== equality constraints")
for eid in range(m.neq):
    n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_EQUALITY, eid)
    b1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.eq_obj1id[eid]))
    b2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.eq_obj2id[eid]))
    print(f"  {n}: type={m.eq_type[eid]} {b1} <-> {b2}")
