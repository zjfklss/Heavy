#!/usr/bin/env python3
"""Manual aim + height control for the sim's left camera gimbal.

The sim model now has a vertical lift slider (second_camera_left_lift) that only
exists in simulation -- the real robot's gimbal is fixed at 650mm.  This tool
puts yaw / pitch / lift on three OpenCV trackbars and publishes them to the sim:

  /mcu/gimbal/control  ArmCtrlGimbalControlMsg  (camera=LEFT)
  /mcu/gimbal/lift     std_msgs/Float32         (metres, -0.15..0.30)

Run inside the sim container on DISPLAY=:1:

  docker exec -it rm_hkust_sim bash -lc \
    'source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
     python3 /workspace/RM/sim2027/camera_view_control.py'

Watch the perception window ("second_camera_perception") for the per-keypoint
OK/LOW panel while dragging the sliders.
"""
from __future__ import annotations

import math

import cv2
import numpy as np
import rclpy
from arm_exchange_interfaces.msg import ArmCtrlGimbalControlMsg
from rclpy.node import Node
from std_msgs.msg import Float32

YAW = (-90, 90)      # degrees, absolute yaw command
PITCH = (-60, 30)    # degrees, operator clamps to +/-1.2 rad anyway
LIFT = (-15, 30)     # centimetres relative to the 0.65m mount


class CameraViewControl(Node):
    def __init__(self) -> None:
        super().__init__("camera_view_control")
        self.gimbal_pub = self.create_publisher(
            ArmCtrlGimbalControlMsg, "/mcu/gimbal/control", 10
        )
        self.lift_pub = self.create_publisher(Float32, "/mcu/gimbal/lift", 10)
        self.window = "camera_view_control"
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window, 480, 200)
        self._make_trackbar("yaw_deg", YAW, 0)
        self._make_trackbar("pitch_deg", PITCH, 0)
        self._make_trackbar("lift_cm", LIFT, 0)
        self.timer = self.create_timer(0.05, self._publish)
        self.get_logger().info("camera view control ready: drag yaw/pitch/lift")

    def _make_trackbar(self, label: str, bounds: tuple[int, int], initial: int) -> None:
        lo, hi = bounds
        cv2.createTrackbar(label, self.window, initial - lo, hi - lo, lambda _value: None)

    def _value(self, label: str, bounds: tuple[int, int]) -> int:
        return bounds[0] + cv2.getTrackbarPos(label, self.window)

    def _publish(self) -> None:
        yaw_deg = self._value("yaw_deg", YAW)
        pitch_deg = self._value("pitch_deg", PITCH)
        lift_cm = self._value("lift_cm", LIFT)

        msg = ArmCtrlGimbalControlMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.camera = ArmCtrlGimbalControlMsg.CAMERA_LEFT
        msg.yaw = math.radians(yaw_deg)
        msg.pitch = math.radians(pitch_deg)
        self.gimbal_pub.publish(msg)
        self.lift_pub.publish(Float32(data=lift_cm / 100.0))

        canvas = np.zeros((200, 480, 3), dtype=np.uint8)
        cv2.putText(
            canvas,
            f"yaw {yaw_deg:+4d} deg   pitch {pitch_deg:+4d} deg   lift {lift_cm:+4d} cm",
            (10, 185),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (220, 220, 220),
            1,
        )
        cv2.putText(
            canvas,
            "keys h/j/k/l still work for yaw/pitch (sliders win next tick)",
            (10, 165),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (140, 140, 140),
            1,
        )
        cv2.imshow(self.window, canvas)


def main() -> None:
    rclpy.init()
    node = CameraViewControl()
    try:
        rclpy.spin(node)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
