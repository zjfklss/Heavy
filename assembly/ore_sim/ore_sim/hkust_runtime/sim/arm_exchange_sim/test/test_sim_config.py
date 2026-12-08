from pathlib import Path

import mujoco
import numpy as np
import yaml
from mujoco_engine.factory import make_object_from_config


CONFIG_DIR = Path(__file__).parents[1] / "config"
SCENE = Path(__file__).parents[1] / "model" / "arm_exchange_scene.xml"


def _load_config(filename: str):
    with (CONFIG_DIR / filename).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _load_plugins(filename: str):
    config = _load_config(filename)
    plugin_configs = config["plugins"]
    assert all("ros_subscriptions" not in item for item in plugin_configs)
    return [make_object_from_config(item) for item in plugin_configs]


def test_camera_config_contains_only_consumed_fields() -> None:
    allowed = {
        "name",
        "topic",
        "info_topic",
        "frame_id",
        "width",
        "height",
        "render_scale",
        "fps",
        "enabled",
    }
    assert all(
        set(camera) <= allowed
        for camera in _load_config("simulation_config.yaml")["cameras"]
    )


def test_simulation_plugins_can_be_constructed() -> None:
    plugins = _load_plugins("simulation_config.yaml")
    names = {type(plugin).__name__ for plugin in plugins}
    assert names == {
        "ArmExchangeTfPlugin",
        "ArmPlugin",
        "OperatorLogicPlugin",
        "StationPlugin",
    }
    arm = next(plugin for plugin in plugins if type(plugin).__name__ == "ArmPlugin")
    assert set(arm.ros_subscriptions) == {
        "/host/arm/host_output",
        "/host/arm/feedforward_wrench",
        "/sim/mcu/arm_enabled",
    }
    assert arm.ros_events == {"joint_states": 100}


def _body_chain(model, name: str) -> list[str]:
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    chain = []
    while body > 0:
        chain.append(str(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body)))
        body = int(model.body_parentid[body])
    return chain


def test_camera_gimbal_is_chassis_mounted() -> None:
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    for mount in ("second_camera_left_mount", "second_camera_right_mount"):
        chain = _body_chain(model, mount)
        assert "chassis" in chain
        assert "link1" not in chain

    camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "second_camera")
    joint1_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint1")
    q1_adr = int(model.jnt_qposadr[joint1_id])

    pos0 = data.cam_xpos[camera_id].copy()
    rot0 = data.cam_xmat[camera_id].reshape(3, 3).copy()
    data.qpos[q1_adr] = 1.0
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.cam_xpos[camera_id], pos0, atol=1e-12)
    np.testing.assert_allclose(data.cam_xmat[camera_id].reshape(3, 3), rot0, atol=1e-12)

    # 底盘后方 250mm、离地 350mm；光轴指向车头（-x）
    np.testing.assert_allclose(pos0, [0.4, 0.2, 0.65], atol=1e-6)
    np.testing.assert_allclose(-rot0[:, 2], [-1.0, 0.0, 0.0], atol=1e-6)
