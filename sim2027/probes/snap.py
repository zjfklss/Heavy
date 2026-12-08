import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
import numpy as np

class S(Node):
    def __init__(self):
        super().__init__("snap")
        self.done = False
        self.create_subscription(Image, "/second_camera_left/image_raw", self.cb, 10)

    def cb(self, msg):
        if self.done:
            return
        buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == "bayer_rggb8":
            img = cv2.cvtColor(buf, cv2.COLOR_BayerRG2BGR)
        else:
            img = buf
        cv2.imwrite("/workspace/RM/sim2027/snap_left.png", img)
        self.done = True
        print("saved", img.shape)

rclpy.init()
n = S()
while rclpy.ok() and not n.done:
    rclpy.spin_once(n, timeout_sec=0.2)
