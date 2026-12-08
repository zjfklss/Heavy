import rclpy, time
from rclpy.node import Node
from std_msgs.msg import Bool, String
rclpy.init(); n=Node('reset_task')
pub=n.create_publisher(Bool,'/sim/mcu/arm_enabled',10)
state={'s':''}
n.create_subscription(String,'/host/task_state',lambda m: state.__setitem__('s',m.data),10)
t=time.time()
while time.time()-t<1.0:
    pub.publish(Bool(data=False)); rclpy.spin_once(n,timeout_sec=0.05)
t=time.time()
while time.time()-t<10:
    rclpy.spin_once(n,timeout_sec=0.05)
    if state['s'].startswith('IDLE'): break
print("state:",state['s'])
