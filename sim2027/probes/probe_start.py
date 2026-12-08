import rclpy, time
from rclpy.node import Node
from std_msgs.msg import String, Bool
from arm_exchange_interfaces.msg import ArmCtrlStartMsg, ArmMCU2HostMsg, ArmHost2MCUMsg

class P(Node):
    def __init__(self):
        super().__init__('probe_start')
        self.n={'state':0,'mcu':0,'out':0}
        self.state=''
        self.out=None
        self.create_subscription(String,'/host/task_state',self.s,10)
        self.create_subscription(ArmMCU2HostMsg,'/mcu/arm/state',self.m,10)
        self.create_subscription(ArmHost2MCUMsg,'/host/arm/host_output',self.o,10)
        self.pub=self.create_publisher(ArmCtrlStartMsg,'/mcu/arm/ctrl_start',10)
        self.pe=self.create_publisher(Bool,'/sim/mcu/arm_enabled',10)
    def s(self,m): self.n['state']+=1; self.state=m.data
    def m(self,m): self.n['mcu']+=1; self.en=m.enabled
    def o(self,m): self.n['out']+=1; self.out=int(m.host_state)

rclpy.init(); p=P()
t=time.time()
while time.time()-t<3: rclpy.spin_once(p,timeout_sec=0.05)
print("counts before:",p.n,"state=",p.state,"out=",p.out)
msg=ArmCtrlStartMsg(); msg.header.stamp=p.get_clock().now().to_msg(); msg.level=3
for i in range(5):
    p.pe.publish(Bool(data=True)); p.pub.publish(msg)
    rclpy.spin_once(p,timeout_sec=0.1); time.sleep(0.3)
t=time.time()
while time.time()-t<6: rclpy.spin_once(p,timeout_sec=0.05)
print("counts after:",p.n,"state=",p.state,"out=",p.out)
