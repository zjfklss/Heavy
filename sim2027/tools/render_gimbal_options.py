"""Sweep gimbal mount placement and render the camera view for each option."""
import mujoco
import numpy as np
import PIL.Image as Image
import PIL.ImageDraw as ImageDraw

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
OUT = "/workspace/RM/sim2027"

model = mujoco.MjModel.from_xml_path(SCENE)
data = mujoco.MjData(model)
mount_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "parallel_camera_mount")

def qadr(joint):
    return int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)])

# home pose (matches the running sim right now)
data.qpos[qadr("second_camera_left_pitch")] = 0.0

options = [
    ("A y+150 z600 pitch0", 0.25, 0.15, 0.60, 0),
    ("B y+180 z650 pitch0", 0.25, 0.18, 0.65, 0),
    ("C y+200 z700 pitch0", 0.25, 0.20, 0.70, 0),
    ("D y+200 z650 pitch-5", 0.25, 0.20, 0.65, -5),
    ("E y+250 z700 pitch-5", 0.25, 0.25, 0.70, -5),
    ("F y+180 z700 pitch-8", 0.25, 0.18, 0.70, -8),
]

renderer = mujoco.Renderer(model, 480, 480)
tiles = []
for label, x, y, z, pitch_deg in options:
    model.body_pos[mount_id] = [x, y, z - 0.3]
    data.qpos[qadr("second_camera_left_pitch")] = np.deg2rad(pitch_deg)
    mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera="second_camera")
    img = Image.fromarray(renderer.render()).copy()
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, 480, 22], fill=(0, 0, 0))
    draw.text((6, 5), label, fill=(255, 255, 255))
    tiles.append(img)
renderer.close()

cols = 3
rows = (len(tiles) + cols - 1) // cols
sheet = Image.new("RGB", (cols * 480, rows * 480), (30, 30, 30))
for i, tile in enumerate(tiles):
    sheet.paste(tile, ((i % cols) * 480, (i // cols) * 480))
sheet.save(f"{OUT}/gimbal_options4.png")
print("wrote", f"{OUT}/gimbal_options4.png")
