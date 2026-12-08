#!/usr/bin/env python3
"""Grab one frame from the ore-sim camera and save it as PNG.

Usage: python3 grab_ore.py <out.png> [topic]
"""
import sys
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Grab(Node):
    def __init__(self, topic, out):
        super().__init__("grab_ore")
        self.out = out
        self.done = False
        self.sub = self.create_subscription(Image, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        if self.done:
            return
        self.done = True
        h, w = msg.height, msg.width
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        enc = msg.encoding.lower()
        print(f"encoding={msg.encoding} {w}x{h} step={msg.step} bytes={buf.size}")
        if enc.startswith("bayer"):
            raw = buf.reshape(h, msg.step)[:, :w]
            code = {
                "bayer_rggb8": cv2.COLOR_BayerBG2BGR,
                "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
                "bayer_gbrg8": cv2.COLOR_BayerGR2BGR,
                "bayer_grbg8": cv2.COLOR_BayerGB2BGR,
            }[enc]
            img = cv2.cvtColor(raw, code)
        elif enc in ("rgb8", "bgr8"):
            img = buf.reshape(h, msg.step)[:, :w]
            img = img.reshape(h, w, 3)
            if enc == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            raise SystemExit(f"unsupported encoding {msg.encoding}")
        cv2.imwrite(self.out, img)
        print(f"saved {self.out}")


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/workspace/RM/sim2027/ore_frame.png"
    topic = sys.argv[2] if len(sys.argv) > 2 else "/second_camera_left/image_raw"
    rclpy.init()
    node = Grab(topic, out)
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
