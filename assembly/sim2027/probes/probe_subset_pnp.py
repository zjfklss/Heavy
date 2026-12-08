#!/usr/bin/env python3
"""对照实验：同一次检测下，不同关键点子集的 PnP 误差。

问题：12 点全检是否必要？哪些点是真的不可缺、哪些只是冗余？

做法：每个位姿渲染一次、检测一次，然后把同一批检测结果按预设子集
喂给 SQPnP（关掉 RANSAC，避免 4–5 点时 RANSAC 本身失效污染结论），
对模型真值量 t_err / rot_err，并按 x/y/z 分解看误差落在哪个轴。

容器内跑：
  docker exec rm_hkust_sim bash -lc \
    'source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
     cd /workspace/ore_sim/ore_sim/hkust_runtime; \
     MUJOCO_GL=glfw python3 /workspace/RM/sim2027/probes/probe_subset_pnp.py'
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, "/workspace/RM/sim2027/tools")
import sweep_view as sv  # noqa: E402

from arm_exchange_core import load_config  # noqa: E402
from arm_exchange_core.perception.detector import KeypointObservation  # noqa: E402
from arm_exchange_core.perception.pose import PnPEstimator  # noqa: E402

OUT = Path("/workspace/RM/sim2027/data")
CORNERS = ("TL", "TR", "BL", "BR")
AUX = ("light_BR", "light_TR", "shell_R", "shell_M", "shell_L", "light_TL", "light_BL")

VARIANTS: dict[str, tuple[str, ...]] = {
    "all12": CORNERS + ("ring",) + AUX,
    "c4_ring": CORNERS + ("ring",),
    "c4_aux": CORNERS + AUX,  # 无 ring，只有 12 mm 面外基线
    "c4": CORNERS,  # 纯共面，测镜像歧义
    "ring_c3": ("TL", "TR", "BL", "ring"),
    "no_ring": CORNERS + AUX,
    "no_TL": ("TR", "BL", "BR", "ring") + AUX,
    "c4_ring_aux2": CORNERS + ("ring", "shell_M", "shell_L"),
}
# 四角 + 前 k 个 aux（按纵向铺开顺序取），用来找"最少要几个面外点"
AUX_ORDER = ("shell_M", "shell_L", "light_BL", "light_TL", "shell_R", "light_BR", "light_TR")
VARIANTS.update({f"c4a{k}": CORNERS + AUX_ORDER[:k] for k in range(1, 8)})

POSES = [
    (-0.05, -30),
    (0.05, -45),
    (0.05, -30),
    (0.15, -45),
    (0.15, -30),
    (0.15, -15),
    (0.25, -60),
    (0.25, -45),
    (0.25, -30),
    (0.25, -15),
    (0.30, -60),
    (0.30, -45),
    (0.30, -30),
    (0.30, -15),
    (0.30, 0),
]
STATION_Z = 0.6


def build_solver() -> PnPEstimator:
    cfg = load_config()["perception"]
    solver_cfg = dict(cfg["pipeline"]["pose_solver"])
    solver_cfg.pop("output_frame", None)
    schema = str(solver_cfg.pop("schema"))
    solver_cfg["object_points"] = {
        name: np.asarray(point, dtype=float)
        for name, point in cfg["keypoint_schemas"][schema]["points"].items()
    }
    solver_cfg["use_ransac"] = False  # 纯几何：4–5 点时 RANSAC 本身不可靠
    return PnPEstimator(**solver_cfg)


def main() -> None:
    sw = sv.Sweep()
    solver = build_solver()
    threshold = sw.threshold
    rows: list[dict] = []
    score_rows: list[dict] = []

    for lift, pitch in POSES:
        sw.place(STATION_Z, lift, 0.0, float(pitch))
        sw.data.qpos[sw.joint_addr["level_phi"]] = math.pi / 2  # 核心朝上
        mujoco.mj_forward(sw.model, sw.data)
        E = sw.data.xpos[sw.station_id]
        Rst = sw.data.xmat[sw.station_id].reshape(3, 3)
        e = Rst[:, 0]
        M = E - 0.098 * e
        C = sw.data.cam_xpos[sw.cam_id]
        v = C - M
        beta = math.degrees(math.acos(np.clip(np.dot(v / np.linalg.norm(v), e), -1, 1)))
        dist = float(np.linalg.norm(v))

        image = sw.render()
        transform_gt = sw.ground_truth()
        result = sw.detector._pipeline.predict_numpy(image, image_id="subset_pnp")
        if not result.instances:
            print(f"lift={lift:+.2f} pitch={pitch:+d}: no instance, skipped")
            continue
        instance = max(result.instances, key=lambda item: float(item.yolo_score))
        names = list(result.keypoint_names)
        scores = {
            name: float(score)
            for name, score in zip(names, instance.keypoint_scores, strict=True)
        }
        points = {
            name: np.asarray(xy, dtype=float)
            for name, xy in zip(names, instance.keypoints_xy, strict=True)
        }
        visible = [name for name in sw.names if scores.get(name, 0.0) >= threshold]
        score_rows.append(
            dict(lift=lift, pitch=pitch, beta=round(beta, 1), n_visible=len(visible),
                 **{f"{name}_s": round(scores.get(name, 0.0), 3) for name in sw.names})
        )
        print(f"lift={lift:+.2f} pitch={pitch:+d} beta={beta:5.1f} "
              f"n={len(visible):2d} visible={visible}", flush=True)

        for variant, wanted in VARIANTS.items():
            keep = [name for name in wanted if scores.get(name, 0.0) >= threshold]
            missing = [name for name in wanted if name not in keep]
            row = dict(lift=lift, pitch=pitch, beta=round(beta, 1), dist=round(dist, 3),
                       variant=variant, n=len(keep), missing=" ".join(missing),
                       t_err_mm=float("nan"), ex_mm=float("nan"), ey_mm=float("nan"),
                       ez_mm=float("nan"), rot_err_deg=float("nan"), reproj_px=float("nan"))
            if len(keep) >= 4:
                observation = KeypointObservation(
                    keypoints_2d=np.asarray([points[name] for name in keep]),
                    keypoint_names=tuple(keep),
                    confidences=np.asarray([scores[name] for name in keep]),
                )
                try:
                    transform_est, reproj = solver.estimate(
                        observation, sw.K, np.zeros(5)
                    )
                    delta = (transform_est[:3, 3] - transform_gt[:3, 3]) * 1000.0
                    row["t_err_mm"] = float(np.linalg.norm(delta))
                    row["ex_mm"], row["ey_mm"], row["ez_mm"] = (float(x) for x in delta)
                    row["rot_err_deg"] = sv.rot_error_deg(
                        transform_gt[:3, :3], transform_est[:3, :3]
                    )
                    row["reproj_px"] = float(reproj)
                except Exception as exc:  # noqa: BLE001
                    row["missing"] = f"{row['missing']} | pnp: {exc}"
            rows.append(row)

    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "subset_pnp.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    with (OUT / "subset_scores.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(score_rows[0].keys()))
        writer.writeheader()
        writer.writerows(score_rows)

    print("\nvariant        n_poses  t_err_med  t_err_max  rot_med  reproj_med")
    for variant in VARIANTS:
        group = [r for r in rows if r["variant"] == variant and not math.isnan(r["t_err_mm"])]
        if not group:
            continue
        t = [r["t_err_mm"] for r in group]
        rot = [r["rot_err_deg"] for r in group]
        rep = [r["reproj_px"] for r in group]
        print(f"{variant:12s} {len(group):7d} {np.median(t):9.2f} {max(t):10.2f} "
              f"{np.median(rot):8.2f} {np.median(rep):10.2f}")
    print(f"\ncsv -> {OUT / 'subset_pnp.csv'} , {OUT / 'subset_scores.csv'}")


if __name__ == "__main__":
    main()
