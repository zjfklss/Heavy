import csv, sys, glob, os
import numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from arm_exchange_core import load_config
from arm_exchange_core.arm_model import ArmModel

csv_path = sorted(glob.glob('/workspace/RM/sim2027/logs/task_A_L3_*.csv'), key=os.path.getmtime)[-1]
rows = list(csv.DictReader(open(csv_path)))
Q = np.array([[float(r[f'q{i+1}']) for i in range(6)] for r in rows])
T = np.array([float(r['t_s']) for r in rows])
S = [r['state'] for r in rows]
tcp = np.array([[float(r['tcp_x']), float(r['tcp_y']), float(r['tcp_z'])] for r in rows])
arm = ArmModel.from_config(load_config()['arm'])
fk = arm.forward_kinematics(Q)

rclpy.init(); n = Node('analyze'); got = {}
n.create_subscription(PoseStamped, '/host/perception/exchange_station_pose', lambda m: got.setdefault('m', m), 10)
import time
t0=time.time()
while 'm' not in got and time.time()-t0<8: rclpy.spin_once(n, timeout_sec=0.05)
m = got['m']; q = m.pose.orientation
x,y,z,w = q.x,q.y,q.z,q.w
R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
              [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
              [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
print("station pos", np.round(p,5), "R cols", np.round(R,3).tolist())

def at(state, after=0.5):
    idx = [i for i,s in enumerate(S) if s == state]
    i = idx[0]
    j = min(len(S)-1, i + int(after/0.02))
    return j

def ang(Ra, Rb):
    c = (np.trace(Ra.T@Rb)-1)/2
    return np.degrees(np.arccos(max(-1,min(1,c))))

def axis(Ra,Rb):
    R = Ra.T@Rb
    w = np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]])/2
    s = np.linalg.norm(w)
    if s < 1e-9: return np.zeros(3), 0.0
    return w/s, np.degrees(np.arctan2(s, (np.trace(R)-1)/2))

pts = {}
for st in ("READY_TO_EXCHANGE","SLIDE_ADJUST","P_ADJUST","Q_MANUAL_ADJUST"):
    i = at(st)
    pts[st] = (T[i], tcp[i], fk.tcp_transforms[i][:3,:3], Q[i])
    print(f"{st:20s} t={T[i]:7.2f} tcp={np.round(tcp[i],4).tolist()}")

print("\n-- translations in station frame (columns = station x,y,z) --")
for a,b in (("READY_TO_EXCHANGE","SLIDE_ADJUST"),("SLIDE_ADJUST","P_ADJUST"),("READY_TO_EXCHANGE","P_ADJUST")):
    d = pts[b][1]-pts[a][1]
    print(f"{a}->{b}: world {np.round(d,4).tolist()} local {np.round(R.T@d,4).tolist()} |d|={np.linalg.norm(d)*1000:.1f}mm")

print("\n-- rotations --")
for a,b in (("READY_TO_EXCHANGE","SLIDE_ADJUST"),("SLIDE_ADJUST","P_ADJUST"),("P_ADJUST","Q_MANUAL_ADJUST")):
    ax, an = axis(pts[a][2], pts[b][2])
    axl = R.T@ax
    print(f"{a}->{b}: {ang(pts[a][2],pts[b][2]):7.2f} deg about world {np.round(ax,3).tolist()} local {np.round(axl,3).tolist()}")

# A5 drift: last 2 s segments where advance==0 within Q_MANUAL
adv = np.array([int(r['advance']) for r in rows])
idxq = [i for i,s in enumerate(S) if s=="Q_MANUAL_ADJUST"]
if idxq:
    i0 = idxq[0]
    z = [i for i in range(i0,len(S)) if adv[i]==0]
    if len(z)>100:
        a,b = z[0], z[-1]
        print(f"\nA5 hold: t {T[a]:.2f}->{T[b]:.2f} drift={np.linalg.norm(tcp[b]-tcp[a])*1000:.2f} mm q_delta={np.abs(Q[b]-Q[a]).max():.4f} rad")
        # settle: last 1s
        a2 = z[-50]
        print(f"   last 1 s drift={np.linalg.norm(tcp[b]-tcp[a2])*1000:.2f} mm")
