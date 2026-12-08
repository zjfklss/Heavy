import math, sys
sys.path.insert(0, "/workspace/RM/sim2027/tools")
import sweep_view as sv
import mujoco, numpy as np
sw = sv.Sweep()
CORNERS=("TL","TR","BL","BR"); AUX=("light_BR","light_TR","shell_R","shell_M","shell_L","light_TL","light_BL")
from arm_exchange_core import load_config
from arm_exchange_core.perception.detector import KeypointObservation
from arm_exchange_core.perception.pose import PnPEstimator
cfg = load_config()["perception"]
scfg = dict(cfg["pipeline"]["pose_solver"]); scfg.pop("output_frame"); sch = scfg.pop("schema")
pts = {n: np.asarray(p,float) for n,p in cfg["keypoint_schemas"][sch]["points"].items()}
scfg["object_points"]=pts; scfg["use_ransac"]=False
solver = PnPEstimator(**scfg)
for lift,pitch in ((0.15,-45),(0.25,-30),(0.05,-30)):
    sw.place(0.6, lift, 0.0, float(pitch))
    sw.data.qpos[sw.joint_addr["level_phi"]] = math.pi/2
    mujoco.mj_forward(sw.model, sw.data)
    img = sw.render(); T = sw.ground_truth()
    r = sw.detector._pipeline.predict_numpy(img, image_id="d")
    inst = max(r.instances, key=lambda i: float(i.yolo_score))
    names=list(r.keypoint_names)
    P={n:np.asarray(xy,float) for n,xy in zip(names, inst.keypoints_xy)}
    S={n:float(s) for n,s in zip(names, inst.keypoint_scores)}
    keep=[n for n in CORNERS+AUX if S[n]>=0.60]
    obs=KeypointObservation(keypoints_2d=np.array([P[n] for n in keep]), keypoint_names=tuple(keep),
                            confidences=np.array([S[n] for n in keep]))
    est,rep = solver.estimate(obs, sw.K, np.zeros(5))
    def proj(name, M):
        x = M[:3,:3]@pts[name]+M[:3,3]
        uv = x[:2]/x[2]*[sw.K[0,0],sw.K[1,1]]+[sw.K[0,2],sw.K[1,2]]
        return uv
    print(f"--- lift={lift:+.2f} pitch={pitch:+d}  n_keep={len(keep)}  err={np.linalg.norm(est[:3,3]-T[:3,3])*1000:.1f}mm")
    for n in names:
        if S[n] < 0.60:
            print(f"   {n:9s} score={S[n]:.2f} (below gate)"); continue
        d_est = np.linalg.norm(P[n]-proj(n,est)); d_gt = np.linalg.norm(P[n]-proj(n,T))
        print(f"   {n:9s} score={S[n]:.2f}  resid_est={d_est:5.2f}px  resid_gt={d_gt:5.2f}px")
