#!/usr/bin/env python3
"""Offline height x yaw x pitch sweep for the 2027 exchange-station camera.

For every viewpoint this renders the sim's 640x640 second_camera image, runs the
same YOLO+LiteHRNet detector and SQPnP solver the perception node uses, and
records how many of the 12 keypoints clear visibility_score_threshold plus the
pose error against the model's ground truth.

The point of the sweep is to answer one question: does the sim-only vertical
lift (0.50..0.95m) actually buy more keypoints / better pose than the real
robot's fixed 0.65m mount?

Run inside the sim container (the live sim may keep running; this loads its own
model copy):

  docker exec -it rm_hkust_sim bash -lc \
    'source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; \
     cd /workspace/ore_sim/ore_sim/hkust_runtime; \
     python3 /workspace/RM/sim2027/sweep_view.py'

Outputs
  /workspace/RM/sim2027/logs/sweep_view.csv
  /workspace/RM/sim2027/_cap/sweep_view_contact.png
"""
from __future__ import annotations

import argparse
import csv
import itertools
import math
from pathlib import Path

import cv2
import mujoco
import numpy as np
from arm_exchange_core import load_config
from arm_exchange_core.perception.detector import YoloHRNetBackend
from arm_exchange_core.perception.pose import PnPEstimator

SCENE = Path(
    "/workspace/ore_sim/ore_sim/hkust_runtime/sim/arm_exchange_sim/model/arm_exchange_scene.xml"
)
WIDTH = HEIGHT = 640
CAMERA_FOVY = 60.0
MJ_CAMERA_TO_OPENCV = np.diag([1.0, -1.0, -1.0, 1.0])

LIFTS = (-0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
YAWS = (-45, -30, -15, 0, 15, 30, 45)
PITCHES = (-30, -15, 0, 15)
STATION_ZS = (0.55, 0.625, 0.70)
STATION_X = 0.0
STATION_Y = 0.11


def matrix_from_pos_rot(position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = np.asarray(rotation, dtype=float).reshape(3, 3)
    matrix[:3, 3] = np.asarray(position, dtype=float).reshape(3)
    return matrix


def invert(matrix: np.ndarray) -> np.ndarray:
    out = np.eye(4, dtype=float)
    out[:3, :3] = matrix[:3, :3].T
    out[:3, 3] = -(out[:3, :3] @ matrix[:3, 3])
    return out


def rot_error_deg(rotation_gt: np.ndarray, rotation_est: np.ndarray) -> float:
    cosine = (np.trace(rotation_gt.T @ rotation_est) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


class Sweep:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, HEIGHT, WIDTH)
        self.cam_id = self._id(mujoco.mjtObj.mjOBJ_CAMERA, "second_camera")
        self.station_id = self._id(mujoco.mjtObj.mjOBJ_BODY, "E")
        self.joint_addr = {
            name: int(self.model.jnt_qposadr[self._id(mujoco.mjtObj.mjOBJ_JOINT, name)])
            for name in (
                "second_camera_left_lift",
                "second_camera_left_yaw",
                "second_camera_left_pitch",
                "level_x",
                "level_y",
                "level_z",
                "level_theta",
                "level_phi",
                "level_alpha",
            )
        }
        self.focal = HEIGHT / (2.0 * math.tan(math.radians(CAMERA_FOVY) / 2.0))
        self.K = np.array(
            [[self.focal, 0.0, WIDTH / 2.0], [0.0, self.focal, HEIGHT / 2.0], [0.0, 0.0, 1.0]]
        )

        cfg = load_config()["perception"]
        pipeline = cfg["pipeline"]
        detector_cfg = dict(pipeline["keypoint_detector"])
        detector_cfg.pop("schema", None)
        detector_cfg["yolo_model"] = Path(detector_cfg["yolo_model"])
        detector_cfg["hrnet_model"] = Path(detector_cfg["hrnet_model"])
        self.detector = YoloHRNetBackend(**detector_cfg)
        self.threshold = float(detector_cfg["visibility_score_threshold"])

        solver_cfg = dict(pipeline["pose_solver"])
        solver_cfg.pop("output_frame", None)
        schema = str(solver_cfg.pop("schema"))
        self.points = {
            name: np.asarray(point, dtype=float)
            for name, point in cfg["keypoint_schemas"][schema]["points"].items()
        }
        self.names = list(self.points)
        solver_cfg["object_points"] = self.points
        self.solver = PnPEstimator(**solver_cfg)

    def _id(self, kind: int, name: str) -> int:
        value = mujoco.mj_name2id(self.model, kind, name)
        if value < 0:
            raise SystemExit(f"model missing {name}")
        return value

    def place(self, station_z: float, lift: float, yaw_deg: float, pitch_deg: float) -> None:
        qpos = self.data.qpos
        qpos[self.joint_addr["level_x"]] = STATION_X
        qpos[self.joint_addr["level_y"]] = STATION_Y
        qpos[self.joint_addr["level_z"]] = station_z
        for name in ("level_theta", "level_phi", "level_alpha"):
            qpos[self.joint_addr[name]] = 0.0
        qpos[self.joint_addr["second_camera_left_lift"]] = lift
        qpos[self.joint_addr["second_camera_left_yaw"]] = math.radians(yaw_deg)
        qpos[self.joint_addr["second_camera_left_pitch"]] = math.radians(pitch_deg)
        mujoco.mj_forward(self.model, self.data)

    def ground_truth(self) -> np.ndarray:
        t_world_camera = matrix_from_pos_rot(
            self.data.cam_xpos[self.cam_id],
            self.data.cam_xmat[self.cam_id].reshape(3, 3),
        )
        t_world_optical = t_world_camera @ MJ_CAMERA_TO_OPENCV
        t_world_station = matrix_from_pos_rot(
            self.data.xpos[self.station_id],
            self.data.xmat[self.station_id].reshape(3, 3),
        )
        return invert(t_world_optical) @ t_world_station

    def render(self) -> np.ndarray:
        self.renderer.update_scene(self.data, camera=self.cam_id)
        return cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)

    def detect(self, image: np.ndarray) -> tuple[object | None, str, dict[str, float], float]:
        """Return (observation, status, per-name scores, yolo_score)."""
        try:
            observation = self.detector.detect(image, image_id="sweep_view")
            scores = {
                name: float(score)
                for name, score in zip(
                    observation.keypoint_names, observation.confidences, strict=True
                )
            }
            return observation, "ok", scores, float(
                observation.metadata.get("yolo_score", float("nan"))
            )
        except RuntimeError as exc:
            try:
                result = self.detector._pipeline.predict_numpy(image, image_id="sweep_view_raw")
                if not result.instances:
                    return None, str(exc), {}, float("nan")
                instance = max(result.instances, key=lambda item: float(item.yolo_score))
                scores = {
                    name: float(score)
                    for name, score in zip(
                        result.keypoint_names, instance.keypoint_scores, strict=True
                    )
                    if name in self.points
                }
                return None, str(exc), scores, float(instance.yolo_score)
            except Exception:
                return None, str(exc), {}, float("nan")

    def project(self, transform: np.ndarray) -> np.ndarray:
        points = np.asarray([self.points[name] for name in self.names])
        camera = points @ transform[:3, :3].T + transform[:3, 3]
        uv = camera[:, :2] / camera[:, 2:3]
        return uv * [self.K[0, 0], self.K[1, 1]] + [self.K[0, 2], self.K[1, 2]]

    def run(self, out_csv: Path, contact_png: Path) -> list[dict]:
        out_csv.parent.mkdir(parents=True, exist_ok=True)
        contact_png.parent.mkdir(parents=True, exist_ok=True)
        rows: list[dict] = []
        total = len(STATION_ZS) * len(LIFTS) * len(YAWS) * len(PITCHES)
        index = 0
        for station_z, lift, yaw_deg, pitch_deg in itertools.product(
            STATION_ZS, LIFTS, YAWS, PITCHES
        ):
            index += 1
            self.place(station_z, lift, yaw_deg, pitch_deg)
            image = self.render()
            transform_gt = self.ground_truth()
            observation, status, scores, yolo_score = self.detect(image)
            n_visible = sum(1 for name in self.names if scores.get(name, 0.0) >= self.threshold)
            row = {
                "station_z_m": station_z,
                "lift_m": lift,
                "camera_z_m": 0.65 + lift,
                "yaw_deg": yaw_deg,
                "pitch_deg": pitch_deg,
                "det_ok": int(observation is not None),
                "status": status[:80],
                "n_visible": n_visible,
                "yolo_score": yolo_score,
                "t_err_mm": float("nan"),
                "ex_mm": float("nan"),
                "ey_mm": float("nan"),
                "ez_mm": float("nan"),
                "rot_err_deg": float("nan"),
                "reproj_px": float("nan"),
            }
            for name in self.names:
                row[f"{name}_s"] = scores.get(name, float("nan"))
            if observation is not None:
                try:
                    transform_est, reproj = self.solver.estimate(
                        observation, self.K, np.zeros(5)
                    )
                    delta = transform_est[:3, 3] - transform_gt[:3, 3]
                    row["t_err_mm"] = float(np.linalg.norm(delta) * 1000.0)
                    row["ex_mm"], row["ey_mm"], row["ez_mm"] = (
                        float(value * 1000.0) for value in delta
                    )
                    row["rot_err_deg"] = rot_error_deg(
                        transform_gt[:3, :3], transform_est[:3, :3]
                    )
                    row["reproj_px"] = float(reproj)
                except Exception as exc:
                    row["status"] = f"pnp failed: {exc}"[:80]
            rows.append(row)
            if index % 50 == 0 or index == total:
                print(f"  {index}/{total} station_z={station_z:.2f} lift={lift:+.2f} "
                      f"yaw={yaw_deg:+d} pitch={pitch_deg:+d} n={n_visible}", flush=True)
        self.write_csv(out_csv, rows)
        return rows

    def write_csv(self, path: Path, rows: list[dict]) -> None:
        fields = list(rows[0].keys())
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)

    def contact(self, path: Path) -> None:
        """Height ladder at yaw=0, pitch=0, station z=0.60 for a visual check."""
        tiles = []
        for lift in (-0.15, 0.0, 0.15, 0.30):
            self.place(0.60, lift, 0.0, 0.0)
            image = self.render()
            observation, status, scores, _ = self.detect(image)
            n_visible = sum(
                1 for name in self.names if scores.get(name, 0.0) >= self.threshold
            )
            if observation is not None:
                for name, point in zip(
                    observation.keypoint_names, observation.keypoints_2d, strict=True
                ):
                    cv2.circle(
                        image, (int(round(point[0])), int(round(point[1]))), 3, (0, 0, 255), -1
                    )
            cv2.putText(
                image,
                f"lift {lift * 100:+.0f}cm  n={n_visible}",
                (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )
            tiles.append(cv2.resize(image, (320, 320)))
        grid = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        cv2.imwrite(str(path), grid)
        print(f"contact sheet -> {path}")


def summarise(rows: list[dict]) -> None:
    print("\nstation_z  lift(m)  cam_z(m)  n_vis_mean  n_vis_max  t_err_mean_mm  t_err_min_mm")
    for station_z in STATION_ZS:
        for lift in LIFTS:
            group = [r for r in rows if r["station_z_m"] == station_z and r["lift_m"] == lift]
            n = [r["n_visible"] for r in group]
            errors = [r["t_err_mm"] for r in group if not math.isnan(r["t_err_mm"])]
            print(
                f"{station_z:10.2f} {lift:+8.2f} {0.65 + lift:9.2f} "
                f"{np.mean(n):11.2f} {max(n):10d} "
                f"{np.mean(errors) if errors else float('nan'):14.2f} "
                f"{min(errors) if errors else float('nan'):12.2f}"
            )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--out", type=Path, default=Path("/workspace/RM/sim2027/logs/sweep_view.csv")
    )
    parser.add_argument(
        "--contact",
        type=Path,
        default=Path("/workspace/RM/sim2027/_cap/sweep_view_contact.png"),
    )
    args = parser.parse_args()

    sweep = Sweep()
    sweep.contact(args.contact)
    rows = sweep.run(args.out, args.contact)
    summarise(rows)
    print(f"rows -> {args.out}")


if __name__ == "__main__":
    main()
