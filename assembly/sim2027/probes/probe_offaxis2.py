"""Follow-up probe: (1) 5 core points vs 4 plate corners, (2) branch ambiguity,
(3) distance budget. Same conventions as probe_offaxis.py."""
import numpy as np
import cv2

W = H = 640
F = 320.0 / np.tan(np.radians(30.0))
K = np.array([[F, 0, 320.0], [0, F, 320.0], [0, 0, 1.0]])

PTS = {
    "TL": (-0.100, -0.040, 0.040), "TR": (-0.100, 0.040, 0.040),
    "BL": (-0.100, -0.040, -0.040), "BR": (-0.100, 0.040, -0.040),
    "ring": (0.0, 0.0, 0.0),
}
KEYS = list(PTS)
OBJ = np.array([PTS[k] for k in KEYS], float)


def cam_from_pos(C, look_at=np.zeros(3), up=np.array([0.0, 0.0, 1.0])):
    C = np.asarray(C, float)
    fwd = look_at - C
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    return np.vstack([right, down, fwd]), -np.vstack([right, down, fwd]) @ C


def proj(pts, R, t):
    pc = (R @ np.asarray(pts).T).T + t
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


def candidates(obj, img):
    ok, rvs, tvs, *_ = cv2.solvePnPGeneric(obj, img, K, None, flags=cv2.SOLVEPNP_SQPNP)
    out = []
    if not ok:
        return out
    for rv, tv in zip(rvs, tvs):
        rv = rv.reshape(3, 1); tv = tv.reshape(3, 1)
        R = cv2.Rodrigues(rv)[0]
        if (obj @ R.T + tv.reshape(1, 3))[:, 2].min() <= 0:
            continue
        uv = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
        out.append((float(np.mean(np.linalg.norm(uv - img, axis=1))), R, tv.reshape(3)))
    return out


def rot_err(Rg, Re):
    return np.degrees(np.arccos(np.clip((np.trace(Rg.T @ Re) - 1) / 2, -1, 1)))


def run(beta_deg, d, keys, sigma=1.0, n=200, seed=1):
    b = np.radians(beta_deg)
    C = np.array([d * np.cos(b), d * np.sin(b), 0.0])
    R, t = cam_from_pos(C)
    obj = np.array([PTS[k] for k in keys], float)
    idx = [KEYS.index(k) for k in keys]
    uv0 = proj(obj, R, t)
    rng = np.random.default_rng(seed)
    err_pick, err_best2, sep, bad = [], [], [], 0
    for _ in range(n):
        uv = uv0 + rng.normal(0, sigma, uv0.shape)
        cs = candidates(obj, uv)
        if not cs:
            bad += 1
            continue
        es = [rot_err(R, c[1]) for c in cs]
        err_pick.append(es[0])          # solvePnPGeneric returns best-first
        err_best2.append(min(es))       # oracle: choose the branch nearest GT
        if len(es) >= 2:
            e1, e2 = cs[0][1], cs[1][1]
            sep.append(np.degrees(np.arccos(np.clip((np.trace(e1.T @ e2) - 1) / 2, -1, 1))))
    if not err_pick:
        return None
    return (np.median(err_pick), np.percentile(err_pick, 95),
            np.median(err_best2), np.median(sep) if sep else 0.0,
            100.0 * bad / n, len(keys), len(sep) / n * 100)


print(f"f={F:.1f}px\n")
print("== 4 plate corners vs 5 (+ring), beta sweep, d=1.0, sigma=1px ==")
print("beta  n  picked rot med/p95   oracle-best rot med   branch-sep med   fail%  multi%")
for keys, label in ((KEYS[:4], "4corners"), (KEYS, "4corners+ring")):
    for beta in (0, 30, 45, 60, 70, 80):
        r = run(beta, 1.0, keys)
        if r is None:
            print(f"{beta:4d} {label:14s} all-fail")
            continue
        print(f"{beta:4d} {r[5]:2d} {label:14s} {r[0]:6.2f}/{r[1]:6.2f}   "
              f"{r[2]:6.2f}            {r[3]:6.2f}       {r[4]:5.1f}  {r[6]:5.1f}")

print("\n== distance budget, beta=0, 4 corners + ring, sigma=1px ==")
for d in (0.4, 0.6, 0.8, 1.0, 1.5, 2.0, 3.0):
    r = run(0, d, KEYS)
    plate_px = 0.080 * F / (d - PTS["TL"][0])
    print(f"d={d:4.1f}m plate~{plate_px:5.1f}px  n={r[5]}  rot {r[0]:5.2f}/{r[1]:6.2f} deg"
          f"  fail {r[4]:4.1f}%  branch-sep {r[3]:5.2f} deg")

print("\n== off-centre with 5 core points, d=1.0, sigma=1px ==")
for dy in (0.0, 0.15, 0.30, 0.45, 0.60):
    b = 0.0
    C = np.array([1.0, dy, 0.0])
    R, t = cam_from_pos(C)
    uv0 = proj(OBJ, R, t)
    rng = np.random.default_rng(2)
    errs = []
    for _ in range(200):
        cs = candidates(OBJ, uv0 + rng.normal(0, 1.0, uv0.shape))
        if cs:
            errs.append(rot_err(R, cs[0][1]))
    off = np.degrees(np.arctan2(dy, 1.0))
    print(f"dy={dy:.2f} ({off:4.1f} deg)  rot med/p95={np.median(errs):5.2f}/{np.percentile(errs,95):5.2f} deg")
