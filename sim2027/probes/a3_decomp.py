#!/usr/bin/env python3
"""Decompose the A3 (P-axis) module rotation from a task_A CSV.

Uses only logged module pose (eu_*), so it works offline (no live ROS needed).
"""
import csv
import sys

import numpy as np


def load(path):
    rows = list(csv.DictReader(open(path)))
    R = np.array(
        [[[float(r[f"eu_r{i}{j}"]) for j in range(3)] for i in range(3)] for r in rows]
    )
    T = np.array([float(r["t_s"]) for r in rows])
    S = [r["state"] for r in rows]
    sl = np.array([float(r["slide_m"]) for r in rows])
    p = np.array([float(r["p_rad"]) for r in rows])
    q = np.array([float(r["q_rad"]) for r in rows])
    return rows, T, S, R, sl, p, q


def axis_angle(Ra, Rb):
    R = Ra.T @ Rb
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    ang = np.degrees(np.arccos(c))
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    s = np.linalg.norm(w)
    ax = w / s if s > 1e-9 else np.zeros(3)
    return ang, ax, R


def euler_zyx_deg(R):
    # R = Rz(yaw) Ry(pitch) Rx(roll)
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    pitch = np.degrees(np.arctan2(-R[2, 0], np.hypot(R[2, 1], R[2, 2])))
    roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
    return roll, pitch, yaw


def swing_twist_z(R):
    """R = Rz(twist) * swing; return (twist_deg, swing_deg)."""
    tw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    Rz = np.array(
        [[np.cos(np.radians(tw)), -np.sin(np.radians(tw)), 0],
         [np.sin(np.radians(tw)), np.cos(np.radians(tw)), 0],
         [0, 0, 1]]
    )
    S = Rz.T @ R
    sw = np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(S) - 1) / 2))))
    return tw, sw


path = sys.argv[1] if len(sys.argv) > 1 else sorted(
    __import__("glob").glob("/workspace/RM/sim2027/logs/task_A_L3_*.csv"),
    key=__import__("os").path.getmtime,
)[-1]
rows, T, S, R, sl, p, q = load(path)
print("csv", path)

i_slide = S.index("SLIDE_ADJUST")
i_p = S.index("P_ADJUST")
i_q = S.index("Q_MANUAL_ADJUST")
print(f"states: slide@{T[i_slide]:.2f} p@{T[i_p]:.2f} q@{T[i_q]:.2f}")
for name, i in (("slide", i_slide), ("p", i_p), ("q", i_q)):
    print(name, "R=")
    print(np.round(R[i], 4))

for a, b, na, nb in ((i_slide, i_p, "SLIDE", "P"), (i_p, i_q, "P", "Q"), (i_slide, i_q, "SLIDE", "Q")):
    ang, ax, Rrel = axis_angle(R[a], R[b])
    tw, sw = swing_twist_z(Rrel)
    rpy = euler_zyx_deg(Rrel)
    print(f"\n{na}->{nb}: angle={ang:.2f} deg axis(world)={np.round(ax,3).tolist()}")
    print(f"   rel R rel:\n{np.round(Rrel, 4)}")
    print(f"   ZYX rpy={np.round(rpy,2).tolist()}  twistZ={tw:.2f} swing={sw:.2f}")

# trace during P phase: rotation of module about world axes vs time
print("\n-- P phase trace (world angular delta from slide) --")
R0 = R[i_slide]
for i in range(i_slide, min(i_q + 1, len(T)), max(1, (i_q - i_slide) // 12)):
    ang, ax, Rrel = axis_angle(R0, R[i])
    rpy = euler_zyx_deg(Rrel)
    print(f"t={T[i]:7.2f} {S[i]:14s} ang={ang:7.2f} axis={np.round(ax,2).tolist()} rpy={np.round(rpy,2).tolist()}")
