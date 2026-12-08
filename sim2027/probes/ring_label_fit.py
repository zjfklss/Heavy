"""标定 ring 的 3D 标签：在真值位姿下，扫 ring 的 x 坐标，找让重投影残差最小的位置。

ring 在 exchange_12pt 里标的是 (0,0,0)。2027 MARK 的中心特征（hub）在 x=-0.0955。
如果标签位置错了，用真值投影就能看出来：扫 x，残差应该有一个明确的极小值。
"""
import math, sys
sys.path.insert(0, "/workspace/RM/sim2027/tools")
import sweep_view as sv
import mujoco, numpy as np

POSES = ((0.15,-45),(0.25,-30),(0.05,-30),(0.30,-45),(-0.05,-30))
sw = sv.Sweep()
obs = []
for lift,pitch in POSES:
    sw.place(0.6, lift, 0.0, float(pitch))
    sw.data.qpos[sw.joint_addr["level_phi"]] = math.pi/2
    mujoco.mj_forward(sw.model, sw.data)
    T = sw.ground_truth()
    img = sw.render()
    r = sw.detector._pipeline.predict_numpy(img, image_id="label")
    if not r.instances: continue
    inst = max(r.instances, key=lambda i: float(i.yolo_score))
    names = list(r.keypoint_names)
    if "ring" not in names: continue
    uv = np.asarray(inst.keypoints_xy[names.index("ring")], float)
    obs.append((T, uv))
print("poses:", len(obs))

def proj(T, p3):
    x = T[:3,:3]@p3 + T[:3,3]
    return x[:2]/x[2]*[sw.K[0,0],sw.K[1,1]]+[sw.K[0,2],sw.K[1,2]]

best = None
for x in np.arange(-0.14, 0.03, 0.001):
    p3 = np.array([x, 0.0, 0.0])
    err = np.mean([np.linalg.norm(uv - proj(T,p3))**2 for T,uv in obs])
    if best is None or err < best[0]: best = (err, x)
print(f"best ring x = {best[1]*1000:.1f} mm, rms resid = {math.sqrt(best[0]):.2f} px")
for x in (0.0, -0.0955, -0.098, best[1]):
    p3 = np.array([x,0.0,0.0])
    errs = [np.linalg.norm(uv-proj(T,p3)) for T,uv in obs]
    print(f"  x={x*1000:8.1f}mm  resid per pose = {[round(e,2) for e in errs]}")
