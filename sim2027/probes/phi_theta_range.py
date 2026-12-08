#!/usr/bin/env python3
"""phi/theta recognition range under "camera <= 1.0 m, beta <= 60 deg".

Geometry-only (no MuJoCo): station MARK, car footprint, camera mount offset and
the assembly-area half-zone, copied from the sim model. For every rule pose
(theta, phi, E) it checks whether one single park (x, y, yaw, z) keeps the
whole 80 mm MARK inside a beta-cone around the MARK normal.

beta = angle between the line of sight (MARK -> camera) and the outward MARK
normal e.  "tan(beta) <= 0.5"  <=>  beta <= 26.565 deg  <=>  L/h <= 0.5.
(The task text said cot(beta) <= 0.5; with beta measured from the normal that
would be beta >= 63.4 deg, i.e. a grazing view, which is the opposite of the
intended stability margin.)

Usage:  python3 probes/phi_theta_range.py --bmax 60 --depmax 180 --csv data/phi_theta_beta60.csv
"""
from __future__ import annotations

import argparse
import csv
import math

import numpy as np

D2R = math.pi / 180.0
R2D = 180.0 / math.pi

# --- car / camera (RM2026Arm.xml, chassis frame) ---------------------------
CAR_HALF_X, CAR_HALF_Y = 0.30, 0.22          # 0.60 x 0.44 m
CAM_OFF = np.array([0.25, 0.20])             # parallel_camera_mount pos
Z_CAM = (0.50, 1.00)                         # 0.65 +/- lift (mech. cap 1.0)

# --- assembly half zone (rule 4.3.2.1, fig 4-29) ---------------------------
HALF_X = (0.0, 1.25)
HALF_Y = (-0.70, 0.70)
CORE_BOX = (np.array([-0.10, 0.00]), np.array([0.10, 0.30]))  # E box x/y
CORE_MARGIN = 0.03

# --- MARK / E --------------------------------------------------------------
E_OFF = 0.098                                # M = E - 0.098 * e


def mark(phi_deg: float, theta_deg: float, E: np.ndarray):
    """MARK centre and outward normal e for a rule pose (phi from +Z)."""
    p, t = phi_deg * D2R, theta_deg * D2R
    e = np.array([math.sin(p) * math.cos(t), math.sin(p) * math.sin(t), math.cos(p)])
    return E - E_OFF * e, e


def car_ok(x: float, y: float, yaw_deg: float) -> bool:
    """Car OBB inside the half zone and clear of the core pedestal box."""
    r = yaw_deg * D2R
    c, s = abs(math.cos(r)), abs(math.sin(r))
    hx = CAR_HALF_X * c + CAR_HALF_Y * s
    hy = CAR_HALF_X * s + CAR_HALF_Y * c
    if x - hx < HALF_X[0] or x + hx > HALF_X[1]:
        return False
    if y - hy < HALF_Y[0] or y + hy > HALF_Y[1]:
        return False
    # OBB vs axis-aligned core box (separating axis, OBB axes are car axes)
    cx = 0.5 * (CORE_BOX[0][0] + CORE_BOX[0][1])
    cy = 0.5 * (CORE_BOX[1][0] + CORE_BOX[1][1])
    ex = 0.5 * (CORE_BOX[0][1] - CORE_BOX[0][0]) + CORE_MARGIN
    ey = 0.5 * (CORE_BOX[1][1] - CORE_BOX[1][0]) + CORE_MARGIN
    dx, dy = cx - x, cy - y
    # project onto car axes
    if abs(dx * c + dy * s) > ex + CAR_HALF_X:
        return True
    if abs(-dx * s + dy * c) > ey + CAR_HALF_Y:
        return True
    # project onto box axes
    if abs(dx) > ex + hx or abs(dy) > ey + hy:
        return True
    return False                                  # overlapping


def poses():
    out = []
    for yaw in np.arange(-90.0, 90.0 + 1e-9, 10.0):
        r = yaw * D2R
        c, s = math.cos(r), math.sin(r)
        for x in np.arange(0.10, 1.05 + 1e-9, 0.025):
            for y in np.arange(-0.70, 0.70 + 1e-9, 0.04):
                if car_ok(x, y, yaw):
                    out.append((x + CAM_OFF[0] * c - CAM_OFF[1] * s,
                                y + CAM_OFF[0] * s + CAM_OFF[1] * c))
    return np.array(out)


def beta_best(cam_xy: np.ndarray, phi: float, theta: float, E: np.ndarray,
              bmax: float = 26.565, depmax: float = 68.75,
              zmax: float = 1.0) -> float:
    """Best beta for one E corner over all parks/z; inf if none."""
    M, e = mark(phi, theta, E)
    dxy = cam_xy - M[:2]
    dxy2 = (dxy ** 2).sum(1)
    best = float("inf")
    for z in np.arange(Z_CAM[0], min(zmax, Z_CAM[1]) + 1e-9, 0.02):
        dz = z - M[2]
        d = np.column_stack([dxy, np.full(len(dxy), dz)])
        rr = np.linalg.norm(d, axis=1)
        dot = d @ e
        beta = np.arccos(np.clip(dot / rr, -1.0, 1.0)) * R2D
        dep = np.arctan2(dz, np.sqrt(dxy2)) * R2D
        ok = (rr >= 0.35) & (rr <= 0.80) & (dot > 0) & (beta <= bmax) & (dep <= depmax)
        if ok.any():
            best = min(best, float(beta[ok].min()))
    return best


def fixed_park_worst(cam_xy: np.ndarray, phi: float, theta: float,
                     corners, bmax: float = 26.565, depmax: float = 68.75) -> float:
    """min over parks/z of max over E corners beta (inf if no single park)."""
    best = float("inf")
    for z in np.arange(Z_CAM[0], min(1.0, Z_CAM[1]) + 1e-9, 0.02):
        worst = np.zeros(len(cam_xy))
        all_ok = np.ones(len(cam_xy), bool)
        for E in corners:
            M, e = mark(phi, theta, E)
            dxy = cam_xy - M[:2]
            dxy2 = (dxy ** 2).sum(1)
            dz = z - M[2]
            d = np.column_stack([dxy, np.full(len(dxy), dz)])
            rr = np.linalg.norm(d, axis=1)
            dot = d @ e
            beta = np.arccos(np.clip(dot / rr, -1.0, 1.0)) * R2D
            dep = np.arctan2(dz, np.sqrt(dxy2)) * R2D
            all_ok &= (rr >= 0.35) & (rr <= 0.80) & (dot > 0) & (beta <= bmax) & (dep <= depmax)
            worst = np.maximum(worst, beta)
        if all_ok.any():
            best = min(best, float(worst[all_ok].min()))
    return best


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="")
    ap.add_argument("--bmax", type=float, default=26.565)
    ap.add_argument("--depmax", type=float, default=68.75)
    ap.add_argument("--npy", default="")
    args = ap.parse_args()

    P = poses()
    corners = [np.array([x, y, z]) for x in (-0.10, 0.0)
               for y in (0.10, 0.30) for z in (0.50, 0.70)]
    phis = range(0, 91, 10)
    thetas = range(-90, 91, 15)
    rows = []
    for phi in phis:
        row = [fixed_park_worst(P, phi, th, corners, args.bmax, args.depmax)
               for th in thetas]
        rows.append(row)
        print(f"phi={phi:2d} " + " ".join("  inf" if v > 1e8 else f"{v:5.1f}" for v in row))
    if args.npy:
        np.save(args.npy, np.array(rows))
        print(f"wrote {args.npy}")
    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["phi"] + list(thetas))
            for phi, row in zip(phis, rows):
                w.writerow([phi] + ["" if v > 1e8 else round(v, 1) for v in row])
        print(f"wrote {args.csv}")


if __name__ == "__main__":
    main()
