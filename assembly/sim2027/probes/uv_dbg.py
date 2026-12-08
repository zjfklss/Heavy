import mujoco, numpy as np
spec = mujoco.MjSpec()
spec.add_mesh(name="q", file="/workspace/RM/sim2027/mark2027_plate.obj")
m = spec.compile()
mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MESH, "q")
print("mesh id", mid)
for attr in ["mesh_vert","mesh_face","mesh_texcoord","mesh_texcoordnum","mesh_faceadr","mesh_facenum"]:
    v = getattr(m, attr, None)
    print(attr, None if v is None else (np.shape(v), np.min(v) if len(np.ravel(v)) else None, np.max(v) if len(np.ravel(v)) else None))
