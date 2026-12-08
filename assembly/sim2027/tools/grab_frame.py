import rclpy, cv2, numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import Image

class G(Node):
    def __init__(self):
        super().__init__('grab_frame')
        self.create_subscription(Image, '/second_camera_left/image_raw', self.cb, qos_profile_sensor_data)
        self.done = False
    def cb(self, m):
        if self.done: return
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width)
        for name, code in [('RG', cv2.COLOR_BayerRG2BGR), ('BG', cv2.COLOR_BayerBG2BGR),
                           ('GR', cv2.COLOR_BayerGR2BGR), ('GB', cv2.COLOR_BayerGB2BGR)]:
            cv2.imwrite(f'/workspace/RM/sim2027/frame_left_{name}.png', cv2.cvtColor(a, code))
        print('saved', m.width, m.height, m.encoding)
        self.done = True

rclpy.init(); n = G()
while rclpy.ok() and not n.done:
    rclpy.spin_once(n, timeout_sec=1.0)
n.destroy_node(); rclpy.shutdown()
