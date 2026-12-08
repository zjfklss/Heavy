"""Aim the sim camera gimbal and report where the MARK ring lands.

Publishes /mcu/gimbal/control (ArmCtrlGimbalControlMsg) and prints the ground
truth projection of the MARK ring so the yaw needed to centre the station can
be found by bisection.

    python3 gimbal_aim.py --yaw 0.4 --pitch 0.0 --xyz -0.1,0.11,0.625 --state 0,0,0
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import CameraInfo
from rclpy.qos import qos_profile_sensor_data
from arm_exchange_interfaces.msg import ArmCtrlGimbalControlMsg, ExchangeStationState

BASE_FRAME = "arm_base"
CAMERA_FRAME = "second_camera_left_optical"
CAMERA_K = np.array([[554.2562584220409, 0.0, 320.0], [0.0, 554.2562584220409, 320.0], [0.0, 0.0, 1.0]])
MARK5 = np.array(
    [[-0.098, -0.04, 0.04], [-0.098, 0.04, 0.04], [-0.098, -0.04, -0.04], [-0.098, 0.04, -0.04], [0.0, 0.0, 0.0]]
)


def to_matrix(tf_msg):
    tr = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rot = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = [tr.x, tr.y, tr.z]
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yaw", type=float, default=0.0)
    ap.add_argument("--pitch", type=float, default=0.0)
    ap.add_argument("--xyz", default="-0.1,0.11,0.625")
    ap.add_argument("--state", default="0,0,0")
    args = ap.parse_args()
    x, y, z = (float(v) for v in args.xyz.split(","))
    th, ph, al = (np.radians(float(v)) for v in args.state.split(","))

    rclpy.init()
    node = Node("gimbal_aim")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    state_pub = node.create_publisher(ExchangeStationState, "/debug/scene/exchange_station/set_state", 10)
    gimbal_pub = node.create_publisher(ArmCtrlGimbalControlMsg, "/mcu/gimbal/control", 10)
    k_holder = {"K": CAMERA_K}

    def on_info(msg):
        k_holder["K"] = np.array(msg.k, dtype=float).reshape(3, 3)

    node.create_subscription(CameraInfo, "/second_camera_left/camera_info", on_info, qos_profile_sensor_data)

    st = ExchangeStationState()
    st.x, st.y, st.z, st.theta, st.phi, st.alpha = x, y, z, th, ph, al
    state_pub.publish(st)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.02)

    g = ArmCtrlGimbalControlMsg()
    g.camera = 0
    g.yaw = args.yaw
    g.pitch = args.pitch
    gimbal_pub.publish(g)
    t0 = time.time()
    while time.time() - t0 < 1.5:
        gimbal_pub.publish(g)
        rclpy.spin_once(node, timeout_sec=0.02)

    ok = False
    t0 = time.time()
    while time.time() - t0 < 5.0:
        if tf_buffer.can_transform(BASE_FRAME, "exchange_station", Time()) and tf_buffer.can_transform(BASE_FRAME, CAMERA_FRAME, Time()):
            ok = True
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    if not ok:
        print("TF unavailable")
        return
    t_base_station = to_matrix(tf_buffer.lookup_transform(BASE_FRAME, "exchange_station", Time()))
    t_base_cam = to_matrix(tf_buffer.lookup_transform(BASE_FRAME, CAMERA_FRAME, Time()))
    t_cam_station = np.linalg.inv(t_base_cam) @ t_base_station
    pts = (t_cam_station[:3, :3] @ MARK5.T + t_cam_station[:3, 3:4]).T
    uv = (k_holder["K"] @ pts.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    K = k_holder["K"]
    print(f"yaw={args.yaw:+.3f} pitch={args.pitch:+.3f} f={K[0,0]:.1f} cx={K[0,2]:.1f} cy={K[1,2]:.1f} ring=({uv[4,0]:.1f},{uv[4,1]:.1f}) corners x[{uv[:4,0].min():.0f},{uv[:4,0].max():.0f}] y[{uv[:4,1].min():.0f},{uv[:4,1].max():.0f}]")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
