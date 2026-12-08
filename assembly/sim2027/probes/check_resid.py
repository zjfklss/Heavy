import csv, math, sys
import numpy as np, cv2
from arm_exchange_core import load_config
cfg = load_config()["perception"]
pts = cfg["keypoint_schemas"]["exchange_12pt"]["points"]
K = np.array([[554.2562584220409,0,320],[0,554.2562584220409,320],[0,0,1]])
names = list(pts)
rows = list(csv.DictReader(open("/workspace/RM/sim2027/sweep_pose.csv")))
for want in [("0","0","0"), ("60","0","0"), ("30","30","0"), ("90","90","0")]:
    r = next(x for x in rows if (x["theta_deg"],x["phi_deg"],x["alpha_deg"])==want)
    keep = [n for n in names if n+"_u" in r]
    det = [(float(r[n+"_u"]), float(r[n+"_v"])) for n in keep]
    names5 = keep
    obj = np.array([pts[n] for n in keep], float)
    ok, rv, tv, inl = cv2.solvePnPRansac(obj, np.array(det), K, None, iterationsCount=100,
                                         reprojectionError=3.0, confidence=0.99, flags=cv2.SOLVEPNP_SQPNP)
    print(f"theta={want[0]} 12pt inliers={0 if inl is None else len(inl)} t_err_csv={r['t_err_mm']}")
    proj = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1,2)
    print("   (only mark points present in csv: %d)" % len(keep))
    for n, p, q in zip(keep, det, proj):
        print(f"   {n:8s} det=({p[0]:6.1f},{p[1]:6.1f}) res={np.linalg.norm(p-q):5.2f}px")
