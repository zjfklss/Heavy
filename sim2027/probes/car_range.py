"""Car-pose envelope for the two extreme station poses (no matplotlib; tables + PIL figure).
Geometry: RM2026Arm.xml (chassis home 0.15,0,0.3; camera mount chassis+(0.25,0.20,0.35),
lift -0.15..+0.30; chassis mesh front 0.150 ahead of chassis centre, bottom z=0.14),
exchange_station.xml (MARK at E-0.098e, 80x80, normal e), scene platform 15 cm step,
x<=0, y in [-0.75,0.75]."""
import numpy as np

CAM_OFF = np.array([0.25, 0.20])
CAM_Z0 = 0.65
MARK_BACK = 0.098
E_NOM = np.array([0.0, 0.2, 0.6])
E_LO = np.array([-0.1, 0.3, 0.5])
E_HI = np.array([0.0, 0.2, 0.7])

def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])

def mark(E, e):
    return E - MARK_BACK * e

def cam_xy(xc, yc, yaw):
    return np.array([xc, yc]) + Rz(yaw) @ CAM_OFF

def beta_at(xc, yc, yaw, E, e, camz):
    C = np.array([*cam_xy(xc, yc, yaw), camz])
    M = mark(E, e)
    d = C - M
    return float(np.degrees(np.arccos(np.clip(d @ e / np.linalg.norm(d), -1, 1))))

def best_beta(xc, yc, E, e, camz=0.65):
    return min(beta_at(xc, yc, np.radians(y), E, e, camz) for y in np.arange(-180, 180, 2))

def yaw_span(xc, yc, E, e, bloom, camz=0.65):
    ok = [y for y in np.arange(-180, 180, 1.0)
          if beta_at(xc, yc, np.radians(y), E, e, camz) <= bloom]
    if not ok:
        return None
    ok = np.array(ok)
    # keep the contiguous run containing the best yaw
    i = int(np.argmin([abs(y) for y in ok]))
    return float(ok.min()), float(ok.max())

def beta_phi0(xc, E, camz, yc=None):
    e = np.array([0, 0, 1.0])
    M = mark(E, e)
    if yc is None:
        yc = M[1] - CAM_OFF[1]
    C = np.array([*cam_xy(xc, yc, 0.0), camz])
    d = C - M
    return float(np.degrees(np.arccos(d[2] / np.linalg.norm(d))))

e90 = np.array([0, 1.0, 0])
print("== theta=+90, E=(0,0.2,0.6), camera 0.65 m ==")
for xc in (0.15, 0.22, 0.30, 0.40, 0.50):
    for yc in (0.20, 0.30, 0.45, 0.60, 0.75):
        print(f"x={xc:.2f} y={yc:.2f}  best_beta={best_beta(xc,yc,E_NOM,e90):5.1f}"
              f"  yaw@55={yaw_span(xc,yc,E_NOM,e90,55.0)}")

print("\n== phi=0 (MARK up), beta and lift needed for beta<=55 ==")
for xc in (0.15, 0.25, 0.35, 0.50):
    for Ez in (0.5, 0.6, 0.7):
        E = np.array([E_NOM[0], E_NOM[1], Ez])
        Ls = np.linspace(-0.15, 0.30, 901)
        need = next((l for l in Ls if beta_phi0(xc, E, 0.65 + l) <= 55), None)
        print(f"x={xc:.2f} E_z={Ez:.1f}  beta@L=0:{beta_phi0(xc,E,0.65):5.1f}"
              f"  beta@L=.30:{beta_phi0(xc,E,0.95):5.1f}  lift55={need}")

print("\n== arm base -> E distance (reach 0.915) ==")
for xc, yc in ((0.15,0.2),(0.3,0.2),(0.3,0.3),(0.5,0.2),(0.6,0.3)):
    for E in (E_LO, E_HI):
        print(f"car=({xc:.2f},{yc:.2f}) E={tuple(E)} dist={np.linalg.norm(E-np.array([xc,yc,0.3])):.3f}")

# ---- PIL figure -----------------------------------------------------------
from PIL import Image, ImageDraw, ImageFont
W, H = 1400, 560
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
try:
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 15)
    fs = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 12)
except Exception:
    f = fs = ImageFont.load_default()

def col(b):
    b = np.clip(b, 0, 90)
    stops = [(0,(0,128,0)),(35,(120,190,60)),(55,(240,220,60)),(70,(240,140,40)),(90,(200,30,30))]
    for (b0,c0),(b1,c1) in zip(stops, stops[1:]):
        if b <= b1:
            t = (b-b0)/(b1-b0)
            return tuple(int(c0[k]+t*(c1[k]-c0[k])) for k in range(3))
    return (200,30,30)

# left panel: heat map x in [0.08,0.8] -> 20..640 px, y in [-0.2,0.95] -> 520..60
x0,x1,y0,y1 = 40, 640, 500, 60
def px(x): return int(x0 + (x-0.08)/(0.8-0.08)*(x1-x0))
def py(y): return int(y0 + (y-(-0.2))/(0.95-(-0.2))*(y1-y0))
for xc in np.arange(0.10, 0.801, 0.02):
    for yc in np.arange(-0.20, 0.951, 0.025):
        c = col(best_beta(xc, yc, E_NOM, e90))
        d.rectangle([px(xc)-4, py(yc)-4, px(xc)+4, py(yc)+4], fill=c)
d.line([(px(0.15),y1),(px(0.15),y0)], fill="black", width=3)
d.line([(px(0.08),py(0.75)),(px(0.8),py(0.75))], fill="gray", width=2)
d.ellipse([px(0.15)-6,py(0.2)-6,px(0.15)+6,py(0.2)+6], outline="black", width=3)
d.text((x0+6, y1+8), "car x (m) ->", fill="black", font=fs)
d.text((x0+6, 8), "theta=+90: best incidence beta (green<45, red>70)", fill="black", font=f)
d.text((px(0.16), py(0.9)), "step wall x=0.15", fill="black", font=fs)
d.text((px(0.52), py(0.78)), "platform edge y=0.75", fill="dimgray", font=fs)
d.text((px(0.08), 520), "star = nominal park", fill="black", font=fs)
for t in (0.2,0.4,0.6,0.8):
    d.text((px(t)-8, y0+4), f"{t:.1f}", fill="black", font=fs)

# right panel: lines beta vs lift, x from 760..1350, L -0.15..0.30, beta 0..90
ax0,ax1,ay0,ay1 = 780, 1350, 500, 60
def pl(l): return int(ax0 + (l+0.15)/(0.45)*(ax1-ax0))
def pb(b): return int(ay0 + (b-0)/(90)*(ay1-ay0))
d.line([(ax0,ay0),(ax1,ay0)], fill="black"); d.line([(ax0,ay0),(ax0,ay1)], fill="black")
d.line([(ax0,pb(55)),(ax1,pb(55))], fill="black", width=2)
d.text((ax0+6, pb(55)-18), "beta=55 gate", fill="black", font=fs)
d.line([(pl(0),ay0),(pl(0),ay1)], fill="gray", width=2)
d.text((pl(0)+4, ay0-18), "real fixed 0.65", fill="dimgray", font=fs)
cols = {(0.15,0.5):(0,90,200),(0.15,0.7):(0,90,200),(0.35,0.5):(200,60,0),(0.35,0.7):(200,60,0)}
Ls = np.linspace(-0.15, 0.30, 200)
for (xc,Ez),c in cols.items():
    E = np.array([0.0,0.2,Ez])
    pts = [(pl(l), pb(beta_phi0(xc,E,0.65+l))) for l in Ls]
    d.line(pts, fill=c, width=3, joint="curve")
    x,y = pl(-0.15), pb(beta_phi0(xc,E,0.65-0.15))
    d.text((x+4, y-16), f"x={xc:.2f} Ez={Ez:.1f}", fill=c, font=fs)
d.text((ax0, 8), "phi=0 (MARK up): incidence vs camera lift", fill="black", font=f)
d.text((ax0, ay0+8), "lift L (m) ->  camera z = 0.65+L", fill="black", font=fs)
d.text((ax0-30, 200), "beta", fill="black", font=fs)
img.save("car_range.png")
print("figure -> car_range.png")
