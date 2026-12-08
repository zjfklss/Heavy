"""Off-axis / oblique PnP sanity probe for the exchange-station 12-point schema.

Question: does SQPnP still solve when (a) the MARK normal e is parallel to the
camera axis but the core is off-centre, and (b) e is at a large angle to the
camera axis (core not facing the camera)?

Object frame: +x = e, +y = right, +z = up (same as perception/pose.py).
Camera: pinhole, 640x640, fovy 60 deg -> f = 320/tan(30).
"""
import numpy as np
import cv2

W = H = 640
F = 320.0 / np.tan(np.radians(30.0))
K = np.array([[F, 0, 320.0], [0, F, 320.0], [0, 0, 1.0]])

PTS = {
    "TL": (-0.100, -0.040, 0.040), "TR": (-0.100, 0.040, 0.040),
    "BL": (-0.100, -0.040, -0.040), "BR": (-0.100, 0.040, -0.040),
    "ring": (0.0, 0.0, 0.0),
    "light_BR": (-0.112, 0.11487, 0.035953), "light_TR": (-0.112, 0.11487, 0.167312),
    "shell_R": (-0.112, 0.084871, 0.276449), "shell_M": (-0.112, 0.0, 0.325449),
    "shell_L": (-0.112, -0.084871, 0.276449), "light_TL": (-0.112, -0.11487, 0.167312),
    "light_BL": (-0.112, -0.11487, 0.035953),
}
ORDER = list(PTS)
OBJ = np.array([PTS[k] for k in ORDER], float)
CORNERS4 = ["TL", "TR", "BL", "BR"]


def cam_from_pos(C, look_at=np.zeros(3), up=np.array([0.0, 0.0, 1.0])):
    C = np.asarray(C, float)
    fwd = look_at - C
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    R = np.vstack([right, down, fwd])          # rows: cam axes in object frame
    t = -R @ C
    return R, t


def project(pts, R, t):
    pc = (R @ np.asarray(pts).T).T + t
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3], pc[:, 2]


def visible(pts, R, t):
    uv, z = project(pts, R, t)
    ok = (z > 0.05) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
    return ok


def solve(obj, img):
    ok, rvecs, tvecs, *_ = cv2.solvePnPGeneric(
        obj.astype(np.float64), img.astype(np.float64), K, None, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    best = None
    for rv, tv in zip(rvecs, tvecs):
        rv = rv.reshape(3, 1); tv = tv.reshape(3, 1)
        R = cv2.Rodrigues(rv)[0]
        d = (obj @ R.T + tv.reshape(1, 3))[:, 2]
        if d.min() <= 0:
            continue
        uv = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
        e = float(np.mean(np.linalg.norm(uv - img, axis=1)))
        if best is None or e < best[0]:
            best = (e, R, tv.reshape(3), len(rvecs))
    return best


def rot_err(Rg, Re):
    c = (np.trace(Rg.T @ Re) - 1) / 2
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def trial(R, t, idx, sigma, n=300, seed=0):
    rng = np.random.default_rng(seed)
    Rg = R
    errs, terr, nbad, amb = [], [], 0, 0
    obj = OBJ[idx]
    uv0, _ = project(obj, R, t)
    for _ in range(n):
        uv = uv0 + rng.normal(0, sigma, uv0.shape)
        res = solve(obj, uv)
        if res is None:
            nbad += 1
            continue
        _, Re, te, ncan = res
        re = rot_err(Rg, Re)
        errs.append(re); terr.append(np.linalg.norm(te - t) * 1000)
        if re > 5.0:
            nbad += 1
        if ncan > 1:
            amb += 1
    if not errs:
        return None
    return (np.median(errs), np.percentile(errs, 95), np.median(terr),
            np.percentile(terr, 95), 100.0 * nbad / n, 100.0 * amb / n, len(idx))


def fmt(tag, r):
    if r is None:
        print(f"{tag:38s}  all-fail")
        return
    med_r, p95_r, med_t, p95_t, bad, amb, npnt = r
    print(f"{tag:38s}  n={npnt:2d}  rot med/p95={med_r:6.2f}/{p95_r:6.2f} deg"
          f"  t med/p95={med_t:6.1f}/{p95_t:6.1f} mm  >5deg={bad:5.1f}%  multi={amb:5.1f}%")


def main():
    print(f"f={F:.1f}px  image {W}x{H}, half-FOV 30 deg\n")
    print("== case 1: e parallel to camera axis, core off-centre ==")
    d = 1.0
    for dy, sigma in [(0.0, 1.0), (0.15, 1.0), (0.30, 1.0), (0.45, 1.0),
                      (0.30, 2.0), (0.45, 2.0)]:
        R, t = cam_from_pos(np.array([d, dy, 0.0]))
        ok = visible(OBJ, R, t)
        off = np.degrees(np.arctan2(dy, d))
        fmt(f"dy={dy:.2f} ({off:4.1f} deg off-axis) sig={sigma:.0f}px", trial(R, t, np.where(ok)[0], sigma))
    print("\n  -- only the 4 plate corners visible (degenerate) --")
    for dy in (0.0, 0.30):
        R, t = cam_from_pos(np.array([d, dy, 0.0]))
        idx = [ORDER.index(k) for k in CORNERS4]
        fmt(f"4 corners, dy={dy:.2f}", trial(R, t, idx, 1.0))
        idx5 = idx + [ORDER.index("ring")]
        fmt(f"4 corners + ring, dy={dy:.2f}", trial(R, t, idx5, 1.0))

    print("\n== case 2: e at angle beta to camera axis (core not facing camera) ==")
    for beta in (30, 45, 60, 70, 80):
        b = np.radians(beta)
        C = np.array([d * np.cos(b), d * np.sin(b), 0.0])
        R, t = cam_from_pos(C)
        ok = visible(OBJ, R, t)
        # front-facing test: plate normal e=+x must point to the camera side
        fmt(f"beta={beta:2d} deg  (visible {ok.sum():2d}/12) sig=1px",
            trial(R, t, np.where(ok)[0], 1.0))
    print("\n== case 2b: same, but only the 4 plate corners ==")
    for beta in (30, 45, 60, 70):
        b = np.radians(beta)
        C = np.array([d * np.cos(b), d * np.sin(b), 0.0])
        R, t = cam_from_pos(C)
        idx = np.array([ORDER.index(k) for k in CORNERS4])
        fmt(f"4 corners, beta={beta:2d} deg", trial(R, t, idx, 1.0))


if __name__ == "__main__":
    main()
