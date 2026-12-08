"""2027 MARK: synthetic projection, pixel budget and PnP sanity check.

Object frame (our convention): +x = e (outward from station), +y = right, +z = up.
MARK plate: 80x80 mm centred at x=-0.100 m (pillar root), E=(0,0,0) at pillar tip.
Only numpy + opencv are needed; no MuJoCo/ROS.
"""
import numpy as np
import cv2

W, H = 1440, 1080
K = np.array([[3546.58523, 0, 730.97855],
              [0, 3545.36711, 572.93391],
              [0, 0, 1.0]])

# 12 keypoints, metres. 4 corners on the MARK plate, ring at E.
MARK_X = -0.100
CORNERS = {
    "TL": (MARK_X, -0.040, +0.040),
    "TR": (MARK_X, +0.040, +0.040),
    "BL": (MARK_X, -0.040, -0.040),
    "BR": (MARK_X, +0.040, -0.040),
}
RING = (0.0, 0.0, 0.0)


def R_cam_obj(yaw=0.0, pitch=0.0, roll=0.0):
    """Camera optical axes in object coords: right=+y, down=-z, forward=-x."""
    R0 = np.array([[0, 1, 0],
                   [0, 0, -1],
                   [-1, 0, 0]], float)
    # small view perturbation in camera frame
    Rx = cv2.Rodrigues(np.array([roll, pitch, yaw], float))[0]
    return Rx @ R0


def look_at(d, dy=0.0, dz=0.0, yaw=0.0, pitch=0.0):
    """Camera at (d, dy, dz) looking down -x, with small angular error."""
    C = np.array([d, dy, dz], float)
    R = R_cam_obj(yaw, pitch)
    t = -R @ C
    return R, t


def project(pts, R, t, K=K):
    P = (R @ np.asarray(pts).T).T + t
    uvw = (K @ P.T).T
    return uvw[:, :2] / uvw[:, 2:3], P[:, 2]


def plate_polygons():
    """Approximate 2027 MARK pattern in plate coords (mm, y right, z up)."""
    def rect(x0, x1, y0, y1):
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32)
    polys = []
    # four corner L brackets, arm width 8, arm length 22, inset 4
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, x1 = sorted((sx * 36, sx * 14))
            y0, y1 = sorted((sy * 36, sy * 14))
            polys.append(rect(x0, x1, y0, y1))          # outer block
            # carve would need holes; keep blocks, they read as L when overlapped
    # asymmetric 12x12 square near top-right (breaks 180 deg symmetry)
    polys.append(rect(8, 20, 20, 32))
    # central 20x20 frame
    polys.append(rect(-10, 10, 10, 12))
    polys.append(rect(-10, 10, -12, -10))
    polys.append(rect(-12, -10, -10, 10))
    polys.append(rect(10, 12, -10, 10))
    return polys


def synth_image(R, t, scale=1.0):
    img = np.full((H, W, 3), 30, np.uint8)
    # plate outline
    pts = [(MARK_X, y / 1000.0, z / 1000.0) for y, z in [(-40, -40), (40, -40), (40, 40), (-40, 40)]]
    uv, depth = project(pts, R, t)
    if (depth <= 0).any():
        return img
    cv2.fillPoly(img, [uv.astype(np.int32)], (55, 55, 55))
    for poly in plate_polygons():
        pts3 = [(MARK_X, x / 1000.0, y / 1000.0) for x, y in poly]
        uv, depth = project(pts3, R, t)
        if (depth <= 0).any():
            continue
        cv2.fillPoly(img, [uv.astype(np.int32)], (245, 245, 245))
    # pillar tip marker at E
    u, d = project([RING], R, t)
    if d[0] > 0:
        cv2.circle(img, tuple(np.round(u[0]).astype(int)), 4, (0, 0, 255), -1)
    return img


def pnp(points_img, points_obj, flag, use_ransac=False):
    obj = np.asarray(points_obj, np.float32)
    img = np.asarray(points_img, np.float32)
    if use_ransac:
        ok, rvec, tvec, _ = cv2.solvePnPRansac(
            obj, img, K, None, flags=flag, iterationsCount=300,
            reprojectionError=3.0, confidence=0.99)
        if not ok:
            return None, None
    else:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, None, flags=flag)
        if not ok:
            return None, None
    return rvec.reshape(3), tvec.reshape(3)


def rot_err_deg(r1, r2):
    R1 = cv2.Rodrigues(np.asarray(r1))[0]
    R2 = cv2.Rodrigues(np.asarray(r2))[0]
    c = (np.trace(R1.T @ R2) - 1) / 2
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def main():
    print("distance  depth  MARK_width_px  L_arm_px(22mm)  1px_in_mm")
    for d in (0.5, 1.0, 1.5, 2.0, 2.5):
        depth = d - MARK_X
        width_px = 0.080 * K[0, 0] / depth
        arm_px = 0.022 * K[0, 0] / depth
        mm_per_px = 1000 * depth / K[0, 0]
        print(f"{d:4.1f} m  {depth:4.2f}  {width_px:10.1f}  {arm_px:12.1f}  {mm_per_px:9.2f}")

    rng = np.random.default_rng(0)
    for d in (1.0, 1.5, 2.0):
        R, t = look_at(d, dy=0.02, dz=-0.01, yaw=0.05, pitch=-0.03)
        lights = [(-0.112, -0.11487, 0.035953), (-0.112, -0.11487, 0.167312),
                  (-0.112, 0.11487, 0.035953), (-0.112, 0.11487, 0.167312)]
        obj4 = [CORNERS[k] for k in CORNERS]
        obj5 = obj4 + [RING]
        obj9 = obj5 + lights
        uv4, _ = project(obj4, R, t)
        uv5, _ = project(obj5, R, t)
        uv9, _ = project(obj9, R, t)
        for sigma in (0.5, 1.0, 2.0):
            e5, e9 = [], []
            for _ in range(100):
                rv, tv = pnp(uv5 + rng.normal(0, sigma, uv5.shape), obj5, cv2.SOLVEPNP_SQPNP)
                if rv is not None:
                    e5.append((np.linalg.norm(tv - t) * 1000,
                               rot_err_deg(rv, cv2.Rodrigues(R)[0])))
                rv, tv = pnp(uv9 + rng.normal(0, sigma, uv9.shape), obj9, cv2.SOLVEPNP_SQPNP)
                if rv is not None:
                    e9.append((np.linalg.norm(tv - t) * 1000,
                               rot_err_deg(rv, cv2.Rodrigues(R)[0])))
            f = lambda a: f"{np.median(a):5.2f}/{np.percentile(a,95):6.2f}"
            print(f"d={d:.1f} sigma={sigma:.1f}px  "
                  f"5pt t={f([x[0] for x in e5])}mm r={f([x[1] for x in e5])}deg  "
                  f"9pt t={f([x[0] for x in e9])}mm r={f([x[1] for x in e9])}deg")

    img = synth_image(*look_at(1.0, dy=0.02, dz=-0.01, yaw=0.06, pitch=-0.04))
    cv2.imwrite("/home/ank/RM/装配/sim2027/mark_1m.png", img)
    img = synth_image(*look_at(2.0))
    cv2.imwrite("/home/ank/RM/装配/sim2027/mark_2m.png", img)
    print("wrote mark_1m.png, mark_2m.png")


if __name__ == "__main__":
    main()
