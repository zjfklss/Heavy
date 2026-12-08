import mujoco, numpy as np
spec = mujoco.MjSpec()
spec.add_texture(name="t", type=mujoco.mjtTexture.mjTEXTURE_2D, file="/workspace/RM/sim2027/mark2027_texture.png")
print("texture in spec:", spec.textures)
m = spec.compile()
print("ntex", m.ntex, "adr", m.tex_adr, "width", m.tex_width, "height", m.tex_height)
d = m.tex_data
print("data len", None if d is None else len(d), "min", None if d is None else d.min(), "max", None if d is None else d.max())
