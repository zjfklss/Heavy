"""Probe 3: decompose the pose error into tilt (e direction) and roll about e,
which is the component the 5-degree Q-rotation requirement actually cares about."""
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
    R = np.vstack([right, down, fwd])
    return R, -R @ C


def proj(pts, R, t):
    pc = (R @ np.asarray(pts).T).T + t
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


def solve0(obj, img):
    ok, rvs, tvs, *_ = cv2.solvePnPGeneric(obj, img, K, None, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    best = None
    for rv, tv in zip(rvs, tvs):
        rv = rv.reshape(3, 1); tv = tv.reshape(3, 1)
        R = cv2.Rodrigues(rv)[0]
        if (obj @ R.T + tv.reshape(1, 3))[:, 2].min() <= 0:
            continue
        uv = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
        e = float(np.mean(np.linalg.norm(uv - img, axis=1)))
        if best is None or e < best[0]:
            best = (e, R)
    return None if best is None else best[1]


def split_err(Rg, Re):
    rv = cv2.Rodrigues(Rg.T @ Re)[0].reshape(3)
    return abs(np.degrees(rv[0])), np.degrees(np.hypot(rv[1], rv[2]))


def run(beta, d, sigma, n=300, seed=3):
    b = np.radians(beta)
    C = np.array([d * np.cos(b), d * np.sin(b), 0.0])
    R, t = cam_from_pos(C)
    uv0 = proj(OBJ, R, t)
    rng = np.random.default_rng(seed)
    roll, tilt = [], []
    for _ in range(n):
        Re = solve0(OBJ, uv0 + rng.normal(0, sigma, uv0.shape))
        if Re is None:
            continue
        r, tt = split_err(R, Re)
        roll.append(r); tilt.append(tt)
    return (np.median(roll), np.percentile(roll, 95),
            np.median(tilt), np.percentile(tilt, 95),
            100.0 * np.mean(np.array(roll) > 5.0))


print(f"f={F:.1f}px  d=1.0m  5 core points  300 trials")
print("beta  sigma   roll(about e) med/p95    tilt(e dir) med/p95    roll>5deg%")
for sigma in (1.0, 2.0):
    for beta in (0, 30, 45, 60, 70, 75, 80, 85):
        r = run(beta, 1.0, sigma)
        print(f"{beta:4d}  {sigma:.0f}px   {r[0]:6.2f}/{r[1]:6.2f} deg          "
              f"{r[2]:6.2f}/{r[3]:6.2f} deg        {r[4]:5.1f}")
