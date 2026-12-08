# φ=0 相机几何：向量图 + 高度-距离带。运行：PYTHONPATH=/tmp/mpl MPLCONFIGDIR=/tmp/mplcache python3 camera_height_fig.py
# 依赖 matplotlib（见 README 环境说明）；输出 docs/camera_height_phi0.png
"""Vector diagram + height-range chart for the phi=0 case (core face up)."""
import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/mplcache")
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Arc, FancyArrow
from matplotlib.lines import Line2D

plt.rcParams.update({
    "font.family": "Noto Serif CJK SC",
    "font.size": 11,
    "axes.unicode_minus": False,
    "mathtext.fontset": "dejavusans",
    "figure.dpi": 160,
})

Z_M = 0.502          # MARK height, E_z = 0.602? no: E_z=0.6 -> M = E_z - 0.098
Z_M = 0.6 - 0.098

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.2, 6.4), gridspec_kw={"width_ratios": [1.05, 1.25]})

# ---------------- Panel A: vector diagram ----------------
ax1.set_aspect("equal")
ax1.set_xlim(-0.36, 1.08)
ax1.set_ylim(-0.12, 1.24)
ax1.axis("off")

ax1.plot([0.0, 1.08], [0, 0], color="0.35", lw=2)
ax1.text(1.05, -0.03, "装配区地面", ha="right", va="top", fontsize=9.5, color="0.35")

core = Polygon([[0.0, 0.0], [0.18, 0.0], [0.18, Z_M], [0.0, Z_M]], closed=True,
               facecolor="#e3dccf", edgecolor="#6b6355", lw=1.2, zorder=2)
ax1.add_patch(core)
ax1.plot([0.0, 0.18], [Z_M, Z_M], color="#c03030", lw=6, solid_capstyle="butt", zorder=3)
ax1.annotate("MARK（朝上）", xy=(0.13, Z_M - 0.005), xytext=(0.30, Z_M - 0.10),
             fontsize=9.5, color="#c03030",
             arrowprops=dict(arrowstyle="->", color="#c03030", lw=1.0,
                             connectionstyle="arc3,rad=-0.2"))

M = np.array([0.09, Z_M])

ax1.annotate("", xy=(0.02, Z_M + 0.40), xytext=(0.02, Z_M),
             arrowprops=dict(arrowstyle="-|>", color="#1f4e9c", lw=2.0, shrinkA=0, shrinkB=0))
ax1.text(-0.02, Z_M + 0.42, r"$\vec{e}$ 法线（朝上）", color="#1f4e9c", fontsize=10, va="bottom", ha="left")

# feasible wedge: between +z and the beta_max ray, on the camera side
ray_len = 1.25
for b in (45, 55):
    d = np.array([np.sin(np.deg2rad(b)), np.cos(np.deg2rad(b))])
    t = min((1.06 - M[0]) / d[0], (1.22 - M[1]) / d[1])
    ax1.plot([M[0], M[0] + t * d[0]], [M[1], M[1] + t * d[1]],
             "--", color="#2f7d32" if b == 55 else "#1f4e9c", lw=1.3, zorder=1)
    ax1.text(M[0] + t * d[0] * 0.82 - 0.03, M[1] + t * d[1] * 0.82 + 0.01, f"β={b}°",
             color="#2f7d32" if b == 55 else "#1f4e9c", fontsize=9, ha="right", va="bottom",
             rotation=np.degrees(np.arctan2(1, np.tan(np.deg2rad(b)))) - 90 + 0)

# shade the beta<=55 wedge
d = np.array([np.sin(np.deg2rad(55)), np.cos(np.deg2rad(55))])
t = (1.06 - M[0]) / d[0]
ax1.add_patch(Polygon([M, [1.06, M[1]], [1.06, M[1] + t * d[1]], M], closed=True,
                      facecolor="#dff0d8", edgecolor="none", alpha=0.6, zorder=0))

# camera at beta = 50 deg
b = 50.0
Lh = 0.50
C = np.array([M[0] + Lh, Z_M + Lh / np.tan(np.deg2rad(b))])
ax1.plot([C[0], M[0]], [C[1], M[1]], color="#b8860b", lw=1.8, zorder=4)
ax1.add_patch(plt.Rectangle((C[0] - 0.045, C[1] - 0.032), 0.09, 0.064, fc="0.12", ec="0.12", zorder=5))
ax1.plot([C[0], C[0] + 0.06], [C[1] + 0.02, C[1] + 0.045], color="0.12", lw=1.4, zorder=5)
ax1.text(C[0] + 0.07, C[1] + 0.03, "相机", fontsize=9.5, va="bottom")
ax1.add_patch(Arc(M, 0.34, 0.34, theta1=90 - 50, theta2=90, color="#b8860b", lw=1.4))
ax1.text(M[0] + 0.10, M[1] + 0.13, "β", color="#b8860b", fontsize=12)

# dimensions
ax1.annotate("", xy=(C[0], 0.0), xytext=(C[0], C[1] - 0.04),
             arrowprops=dict(arrowstyle="<->", color="0.5", lw=1.0, ls=":"))
ax1.text(C[0] + 0.02, C[1] * 0.55, "$z_{cam}$", color="0.45", fontsize=11)
ax1.annotate("", xy=(M[0], -0.04), xytext=(C[0], -0.04),
             arrowprops=dict(arrowstyle="<->", color="0.5", lw=1.0, ls=":"))
ax1.text((M[0] + C[0]) / 2, -0.055, "$L$", color="0.45", fontsize=11, ha="center", va="top")

ax1.text(0.60, 0.34, r"$z_{cam} = z_M + L/\tan\beta$", fontsize=13,
         bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="0.7"))
ax1.text(0.60, 0.20, "$z_M$=MARK 高度（面朝上时 ≈ E_z−0.10）\nL=车心距 + 0.25 m 相机前伸", fontsize=9, color="0.3")

ax1.set_title("A  核心朝上（φ=0）的相机向量图", fontsize=12, loc="left")

# ---------------- Panel B: height band vs distance ----------------
L = np.linspace(0.20, 1.00, 200)
colors = {40: "#2f7d32", 45: "#1f4e9c", 50: "#b8860b", 55: "#c03030", 60: "#8e3b8e", 65: "#666666"}
for b in (40, 45, 50, 55, 60, 65):
    z = Z_M + L / np.tan(np.deg2rad(b))
    ax2.plot(L, z, lw=2.0 if b in (45, 55) else 1.3, color=colors[b],
             label=rf"β={b}°" + (" ★推荐" if b == 45 else " ★上限" if b == 55 else ""), alpha=1.00)
ax2.fill_between([0.20, 1.00], 0.50, 1.00, color="#1f4e9c", alpha=0.08)

ax2.axhline(0.50, color="0.4", ls="--", lw=1.1)
ax2.axhline(1.00, color="0.4", ls="--", lw=1.1)
ax2.text(0.93, 1.005, "云台升到顶 1.00 m", fontsize=9, color="0.4", va="bottom", ha="right")
ax2.text(0.93, 0.495, "云台收到底 0.50 m", fontsize=9, color="0.4", va="top", ha="right")

for e, zm, lab in ((0.5, 0.402, "E_z=0.5"), (0.6, 0.502, "E_z=0.6"), (0.7, 0.602, "E_z=0.7")):
    ax2.axhline(zm, color="0.55", ls=":", lw=1.2)
    ax2.text(0.93, zm + 0.012, lab + f"（MARK {zm:.2f} m）", fontsize=9, color="0.35", ha="right")

ax2.set_xlim(0.20, 1.00)
ax2.set_ylim(0.37, 1.13)
ax2.set_xlabel("L：相机到 MARK 的水平距离 (m)")
ax2.set_ylabel("相机高度 $z_{cam}$ (m)")
ax2.grid(alpha=0.25)
ax2.legend(fontsize=8.5, loc="upper left", ncol=2, framealpha=0.9)
ax2.set_title("B  要多高才看得到：高度 = MARK 高度 + L·cotβ", fontsize=12.5, loc="left")
ax2.text(0.215, 0.425, "阴影 = 仿真云台可达 0.50–1.00 m", fontsize=9.5, color="#1f4e9c")

fig.tight_layout()
import pathlib
out = str(pathlib.Path(__file__).resolve().parent.parent / "docs" / "camera_height_phi0.png")
fig.savefig(out, bbox_inches="tight")
print("saved", out)

print("\n== 数值表 (E_z=0.6, MARK z=0.502) ==")
for b in (40, 45, 50, 55, 60, 65):
    row = []
    for Lh in (0.40, 0.50, 0.60, 0.70):
        row.append(f"L={Lh:.2f}→{Z_M + Lh/np.tan(np.deg2rad(b)):.2f}")
    print(f"β={b:>2}°: " + "  ".join(row))
print("\n== 反推：给定相机高度上限 1.00 / 0.90，最大可用 β（L=0.40/0.55/0.70）==")
for Lh in (0.40, 0.55, 0.70):
    out = []
    for zc in (1.00, 0.90, 0.85):
        if zc <= Z_M:
            out.append("无解")
            continue
        b = np.degrees(np.arctan(Lh / (zc - Z_M)))
        out.append(f"z={zc:.2f}m→β≤{b:.0f}°")
    print(f"L={Lh:.2f}: " + ", ".join(out))
