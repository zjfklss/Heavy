import mujoco, numpy as np, cv2
spec = mujoco.MjSpec()
spec.add_texture(name="t", type=mujoco.mjtTexture.mjTEXTURE_2D, file="/workspace/RM/sim2027/mark2027_texture.png")
spec.add_material(name="m", textures=["t"])
spec.worldbody.add_light(pos=[0,0,1], dir=[0,0,-1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
spec.add_mesh(name="q", file="/workspace/RM/sim2027/uv.obj", inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="q", material="m")
m=spec.compile(); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
r=mujoco.Renderer(m,300,300)
cam=mujoco.MjvCamera(); cam.lookat=[0,0,0]; cam.distance=0.2; cam.azimuth=90; cam.elevation=-89
r.update_scene(d,camera=cam); img=r.render()
cv2.imwrite("/workspace/RM/sim2027/tex_test3.png", cv2.cvtColor(img,cv2.COLOR_RGB2BGR)); print("mean",img.mean(),"max",img.max())
