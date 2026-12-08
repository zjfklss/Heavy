"""Render the chassis-mounted camera gimbal for visual check (no ROS needed)."""
import sys

import mujoco
import numpy as np

SCENE = "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
OUT = "/workspace/RM/sim2027"

model = mujoco.MjModel.from_xml_path(SCENE)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)


def qadr(joint: str) -> int:
    return int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)])


def set_pose(**kwargs):
    for joint, value in kwargs.items():
        data.qpos[qadr(joint)] = value
    mujoco.mj_forward(model, data)


def render_free(name, lookat, azimuth, elevation, distance, width=1100, height=800):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.azimuth = azimuth
    cam.elevation = elevation
    cam.distance = distance
    renderer = mujoco.Renderer(model, height, width)
    renderer.update_scene(data, camera=cam)
    img = renderer.render()
    renderer.close()
    path = f"{OUT}/{name}.png"
    import PIL.Image as Image

    Image.fromarray(img).save(path)
    print("wrote", path)


def render_camera(name, camera, width=800, height=800):
    renderer = mujoco.Renderer(model, height, width)
    renderer.update_scene(data, camera=camera)
    img = renderer.render()
    renderer.close()
    path = f"{OUT}/{name}.png"
    import PIL.Image as Image

    Image.fromarray(img).save(path)
    print("wrote", path)


# Demo arm pose so the arm is visible above the chassis.
set_pose(joint1=0.0, joint2=0.9, joint3=0.8, joint4=0.0, joint5=0.0, joint6=0.0)

render_free("gimbal_overview", [0.15, 0.0, 0.35], 130.0, -18.0, 2.0)
render_free("gimbal_side", [0.25, 0.0, 0.4], 180.0, -5.0, 1.4)

for yaw_deg in (0.0, 30.0, -30.0):
    set_pose(second_camera_left_yaw=np.deg2rad(yaw_deg), second_camera_left_pitch=np.deg2rad(-10.0))
    render_camera(f"gimbal_view_yaw{int(yaw_deg):+d}", "second_camera")

print("cam pos", data.cam_xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "second_camera")])
