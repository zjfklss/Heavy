#!/usr/bin/env python3
"""实测 β：用仿真里真实的车载相机（second_camera）看"核心朝上"的核心，
扫升 / 俯仰，记录 β = 视线与 e 的夹角、检测到的关键点数、PnP 误差。

容器内跑：
  docker exec -it rm_hkust_sim bash -lc \
    'source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
     cd /workspace/ore_sim/ore_sim/hkust_runtime; \
     MUJOCO_GL=glfw python3 /workspace/RM/sim2027/probes/probe_beta_simcam.py'
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, "/workspace/RM/sim2027/tools")
import sweep_view as sv  # noqa: E402

OUT = Path("/workspace/RM/sim2027/data")


def main():
    sw = sv.Sweep()
    rows = []
    station_z = 0.6
    for lift in (-0.15, -0.05, 0.05, 0.15, 0.25, 0.30):
        for pitch in (-60, -45, -30, -15, 0, 15, 30, 45, 60):
            sw.place(station_z, lift, 0.0, float(pitch))
            # 覆盖成"核心朝上"：sim phi=90° → rule phi=0°
            sw.data.qpos[sw.joint_addr["level_phi"]] = math.pi / 2
            import mujoco
            mujoco.mj_forward(sw.model, sw.data)
            E = sw.data.xpos[sw.station_id]
            Rst = sw.data.xmat[sw.station_id].reshape(3, 3)
            e = Rst[:, 0]
            M = E - 0.098 * e
            C = sw.data.cam_xpos[sw.cam_id]
            v = C - M
            beta = math.degrees(math.acos(np.clip(np.dot(v / np.linalg.norm(v), e), -1, 1)))
            dist = float(np.linalg.norm(v))
            img = sw.render()
            t_gt = sw.ground_truth()
            obs, status, scores, yolo = sw.detect(img)
            n_kp = sum(1 for n in sw.names if scores.get(n, 0) >= sw.threshold)
            rot = tmm = float("nan")
            if obs is not None:
                try:
                    est, reproj = sw.solver.estimate(obs, sw.K, np.zeros(5))
                    rot = sv.rot_error_deg(t_gt[:3, :3], est[:3, :3])
                    tmm = float(np.linalg.norm(est[:3, 3] - t_gt[:3, 3]) * 1000)
                except Exception:  # noqa: BLE001
                    pass
            rows.append(dict(beta=round(beta, 1), lift=lift, pitch=pitch, dist=round(dist, 3),
                             n_kp=n_kp, rot_err_deg=rot, t_err_mm=tmm,
                             yolo_score=round(float(yolo), 3), status=status[:50]))
            print(f"β={beta:5.1f}° lift={lift:+.2f} pitch={pitch:+3d} d={dist:.2f} "
                  f"n_kp={n_kp:2d} rot={rot:6.2f} t={tmm:7.2f} {status[:30]}")
    with open(OUT / "beta_simcam.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("saved", OUT / "beta_simcam.csv")


if __name__ == "__main__":
    main()
