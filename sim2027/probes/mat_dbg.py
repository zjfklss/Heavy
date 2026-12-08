import mujoco, numpy as np
spec = mujoco.MjSpec()
spec.add_texture(name="t", type=mujoco.mjtTexture.mjTEXTURE_2D, file="/workspace/RM/sim2027/mark2027_texture.png")
spec.add_material(name="m", textures=["t"], texrepeat=[12.5,12.5])
spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.002,0.04,0.04], pos=[0,0,0.5], material="m")
m=spec.compile()
print("geom_matid", m.geom_matid, "nmat", m.nmat, "mat_texid", m.mat_texid, "mat_rgba", m.mat_rgba)
print("geom_rgba", m.geom_rgba)
