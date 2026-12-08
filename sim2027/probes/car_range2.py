import numpy as np
from PIL import Image, ImageDraw, ImageFont

CAM_OFF = np.array([0.25, 0.20]); CAM_Z0 = 0.65; MARK_BACK = 0.098
E_NOM = np.array([0.0, 0.2, 0.6])
R_MIN, R_MAX = 0.35, 0.80

def Rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s], [s, c]])

def cam3(xc, yc, yaw, L):
    p = np.array([xc, yc]) + Rz(yaw) @ CAM_OFF
    return np.array([p[0], p[1], CAM_Z0 + L])

def beta_r(C, E, e):
    M = E - MARK_BACK * e
    d = C - M; r = np.linalg.norm(d)
    return np.degrees(np.arccos(np.clip(d @ e / r, -1, 1))), r

def yaw_sol(xc, yc, E, e, bloom=55.0, L=0.0):
    ok = []
    for y in np.arange(-180, 180, 0.5):
        b, r = beta_r(cam3(xc, yc, np.radians(y), L), E, e)
        if b <= bloom and R_MIN <= r <= R_MAX:
            ok.append((abs(y), y, b, r))
    return min(ok) if ok else None

# chassis clearance: boxes in chassis frame, all z<0.15
BOXES = [(np.array([0.146, 0.0, -0.16]), np.array([0.296, 0.09, 0.062]))]
for wx in (-0.068, 0.360):
    for wy in (-0.2175, 0.2175):
        BOXES.append((np.array([wx, wy, -0.233]), np.array([0.067, 0.021, 0.067])))
for wy in (-0.2175, 0.2175):
    BOXES.append((np.array([0.146, wy, -0.20]), np.array([0.067, 0.021, 0.067])))

def min_world_x(xc, yaw):
    m = 1e9
    for c, h in BOXES:
        for sx in (-1, 1):
            for sy in (-1, 1):
                p = c[:2] + np.array([sx * h[0], sy * h[1]])
                m = min(m, (Rz(yaw) @ p + np.array([xc, 0.0]))[0])
    return m

print("CLEARANCE: min x_c for each yaw so nothing touches the step")
for yaw in (0, 15, 30, 45, 60, 75, 90):
    lo, hi = 0.0, 0.8
    for _ in range(40):
        mid = (lo + hi) / 2
        (lo, hi) = (lo, mid) if min_world_x(mid, np.radians(yaw)) < 0.0 else (mid, hi)
    print(f"  yaw={yaw:3d}  x_c>= {hi:.3f}")

print("\nTHETA=+90, E=(0,0.2,0.6), pass: beta<=55, r in [0.35,0.8], L=0")
for xc in (0.15, 0.25, 0.35):
    for yc in (0.2, 0.3, 0.4, 0.6):
        s = yaw_sol(xc, yc, E_NOM, np.array([0, 1.0, 0]))
        print(f"  x={xc:.2f} y={yc:.2f}  min|yaw|=" + (f"{s[0]:5.1f} (yaw={s[1]:+.0f}, beta={s[2]:.1f}, r={s[3]:.2f})" if s else "none"))

print("\nTHETA=+90, min |yaw| vs y at x=0.25/0.35 (for the plot)")
for xc in (0.15, 0.25, 0.35):
    for yc in np.arange(0.2, 0.91, 0.1):
        s = yaw_sol(xc, yc, E_NOM, np.array([0, 1.0, 0]))
        print(f"  x={xc:.2f} y={yc:.2f} -> {s[0] if s else np.nan}")

print("\nPHI=0: lift for beta<=55 (distance kept by y-alignment)")
def beta_phi0(xc, E, cz):
    e = np.array([0, 0, 1.0]); M = E - MARK_BACK * e
    yc = M[1] - CAM_OFF[1]
    C = np.array([xc + CAM_OFF[0], yc + CAM_OFF[1], cz])
    d = C - M; return np.degrees(np.arccos(d[2] / np.linalg.norm(d))), np.linalg.norm(d)
for xc in (0.15, 0.25, 0.35):
    for Ez in (0.5, 0.6, 0.7):
        E = np.array([0.0, 0.2, Ez])
        b0 = beta_phi0(xc, E, 0.65)[0]
        Ls = np.linspace(0, 0.30, 601)
        need = next((l for l in Ls if beta_phi0(xc, E, 0.65 + l)[0] <= 55), None)
        print(f"  x={xc:.2f} Ez={Ez:.1f}  beta(L=0)={b0:5.1f}  beta(L=.30)={beta_phi0(xc,E,0.95)[0]:5.1f}  lift55={need}")

# ---------------- figure ----------------
W, H = 1280, 520
img = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(img)
try:
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    fs = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
except Exception:
    f = fs = ImageFont.load_default()

ax0, ax1, ay0, ay1 = 70, 600, 460, 70
d.line([(ax0, ay0), (ax1, ay0)], fill="black", width=2)
d.line([(ax0, ay0), (ax0, ay1)], fill="black", width=2)
for t in (0, 30, 60, 90):
    yy = ay0 + (t / 90) * (ay1 - ay0)
    d.line([(ax0, yy), (ax0 + 5, yy)], fill="black")
    d.text((ax0 - 30, yy - 8), str(t), fill="black", font=fs)
for yv in (0.2, 0.4, 0.6, 0.8):
    xx = ax0 + (yv - 0.2) / 0.7 * (ax1 - ax0)
    d.text((xx - 10, ay0 + 8), f"{yv:.1f}", fill="black", font=fs)
d.text((ax0, 8), "theta=90: minimum chassis |yaw| for beta<=55, r in [0.35,0.8]", fill="black", font=f)
d.text((ax0 + 180, ay0 + 30), "chassis y (m) ->", fill="black", font=fs)
d.text((ax0 - 52, ay1 - 30), "yaw (deg)", fill="black", font=fs)
for xc, c in ((0.15, (200, 0, 0)), (0.25, (0, 100, 200)), (0.35, (0, 130, 0))):
    pts = []
    for yv in np.arange(0.2, 0.81, 0.05):
        s = yaw_sol(xc, yv, E_NOM, np.array([0, 1.0, 0]))
        if s is not None:
            pts.append((ax0 + (yv - 0.2) / 0.7 * (ax1 - ax0), ay0 + (s[0] / 90) * (ay1 - ay0)))
    if len(pts) > 1:
        d.line(pts, fill=c, width=3)
    if pts:
        d.text((pts[0][0] + 4, pts[0][1] - 16), f"x={xc:.2f}", fill=c, font=fs)

bx0, bx1, by0, by1 = 720, 1250, 460, 70
d.line([(bx0, by0), (bx1, by0)], fill="black", width=2)
d.line([(bx0, by0), (bx0, by1)], fill="black", width=2)
def pl(l): return int(bx0 + (l + 0.15) / 0.45 * (bx1 - bx0))
def pb(b): return int(by0 + (b / 90) * (by1 - by0))
d.line([(bx0, pb(55)), (bx1, pb(55))], fill="black", width=2)
d.text((bx0 + 4, pb(55) - 18), "beta=55 gate", fill="black", font=fs)
d.line([(pl(0), by0), (pl(0), by1)], fill="gray", width=2)
d.text((pl(0) + 4, by0 + 8), "real fixed 0.65 m", fill="dimgray", font=fs)
for xc, Ez, c in ((0.15, 0.5, (0, 150, 0)), (0.15, 0.6, (0, 100, 200)), (0.15, 0.7, (200, 0, 0))):
    E = np.array([0.0, 0.2, Ez]); pts = []
    for L in np.linspace(-0.15, 0.30, 100):
        b = beta_phi0(xc, E, 0.65 + L)[0]
        pts.append((pl(L), pb(b)))
    d.line(pts, fill=c, width=3)
    d.text((pl(0.02), pb(beta_phi0(xc, E, 0.65)[0]) + 6), f"Ez={Ez}", fill=c, font=fs)
d.text((bx0, 8), "phi=0 (MARK up): incidence beta vs camera lift", fill="black", font=f)
d.text((bx0 + 150, by0 + 30), "camera lift L (m) ->  z=0.65+L", fill="black", font=fs)
d.text((bx0 - 46, by1 - 20), "beta", fill="black", font=fs)
img.save("car_range2.png"); print("figure -> car_range2.png")
