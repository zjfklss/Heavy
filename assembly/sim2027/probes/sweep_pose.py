#!/usr/bin/env python3
"""Measure 2026 YOLO+LiteHRNet accuracy on the 2027 MARK over a station-pose sweep.

Modes:
  probe  print ground-truth projections for the station pose currently in the sim
  sweep  drive theta/phi/alpha around a fixed station position and write a CSV

Run inside the sim container, cwd = ore_sim/hkust_runtime, with the sim running.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from arm_exchange_core import load_config
from arm_exchange_core.perception.detector import YoloHRNetBackend
from arm_exchange_core.perception.pose import PnPEstimator
from arm_exchange_interfaces.msg import ExchangeStationState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

IMAGE_TOPIC = "/second_camera_left/image_raw"
INFO_TOPIC = "/second_camera_left/camera_info"
STATE_TOPIC = "/debug/scene/exchange_station/set_state"
CAMERA_FRAME = "second_camera_left_optical"
BASE_FRAME = "arm_base"

# 2027 MARK plate is at x=-0.098 in the station (E) frame; the 5-point model keeps
# the 2026 object points so the sweep measures the weight/schema mismatch, not a new model.
MARK5 = {
    "TL": (-0.098, -0.040, 0.040),
    "TR": (-0.098, 0.040, 0.040),
    "BL": (-0.098, -0.040, -0.040),
    "BR": (-0.098, 0.040, -0.040),
    "ring": (0.0, 0.0, 0.0),
}
PLATE_CENTER = np.array([-0.098, 0.0, 0.0])


def decode(msg: Image) -> np.ndarray:
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc.startswith("bayer"):
        raw = buf.reshape(h, msg.step)[:, :w]
        codes = {
            "bayer_rggb8": cv2.COLOR_BayerBG2BGR,
            "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
            "bayer_gbrg8": cv2.COLOR_BayerGR2BGR,
            "bayer_grbg8": cv2.COLOR_BayerGB2BGR,
        }
        return cv2.cvtColor(raw, codes[enc])
    raise ValueError(f"unsupported encoding {msg.encoding}")


def to_matrix(msg) -> np.ndarray:
    t = msg.transform.translation
    q = msg.transform.rotation
    m = np.eye(4)
    x, y, z, w = q.x, q.y, q.z, q.w
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def project(T: np.ndarray, points: np.ndarray, K: np.ndarray) -> np.ndarray:
    cam = points @ T[:3, :3].T + T[:3, 3]
    uv = cam[:, :2] / cam[:, 2:3] * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
    return uv


def rot_deg(R: np.ndarray) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


MARK_ONLY = False


def self_only_mark() -> bool:
    return MARK_ONLY


# MJCF hard ranges (exchange_station.xml) -- writing qpos outside these causes
# limit-constraint transients, which make the view non-reproducible.
LIMITS = {
    "x": (-0.1, 0.0),
    "y": (0.1, 0.3),
    "z": (0.5, 0.7),
    "theta": (-1.5708, 1.5708),
    "phi": (0.0, 1.5708),
    "alpha": (-0.7854, 0.7854),
}


RANSAC_PX = None


def check_state(state: dict) -> None:
    for k, (lo, hi) in LIMITS.items():
        v = float(state[k])
        if v < lo - 1e-9 or v > hi + 1e-9:
            raise SystemExit(f"state {k}={v} outside MJCF joint range [{lo}, {hi}]")


class Sweep(Node):
    def __init__(self) -> None:
        super().__init__("ore_sweep")
        cfg = load_config()["perception"]
        pipe = cfg["pipeline"]
        det_cfg = dict(pipe["keypoint_detector"])
        det_cfg.pop("schema", None)
        det_cfg["yolo_model"] = Path(det_cfg["yolo_model"])
        det_cfg["hrnet_model"] = Path(det_cfg["hrnet_model"])
        self.detector = YoloHRNetBackend(**det_cfg)
        solver_cfg = dict(pipe["pose_solver"])
        self.output_frame = str(solver_cfg.pop("output_frame"))
        schema = str(solver_cfg.pop("schema"))
        all_points = dict(cfg["keypoint_schemas"][schema]["points"])
        keep_points = set(MARK5) if self_only_mark() else set(all_points)
        if RANSAC_PX is not None:
            solver_cfg["ransac_reprojection_error_px"] = float(RANSAC_PX)
        solver_cfg["object_points"] = {k: v for k, v in all_points.items() if k in keep_points}
        self.pose = PnPEstimator(**solver_cfg)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.K = None
        self.image = None
        self.frame_count = 0
        self.create_subscription(Image, IMAGE_TOPIC, self._on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, INFO_TOPIC, self._on_info, qos_profile_sensor_data)
        self.pub = self.create_publisher(ExchangeStationState, STATE_TOPIC, 10)

        self.spin_until(lambda: self.K is not None and self.frame_count >= 3, 20.0)
        if self.K is None:
            raise SystemExit("no camera_info; is the sim running?")
        self.get_logger().info(f"ready: {self.frame_count} frames, K={self.K[0, 0]:.1f}")

    def _on_image(self, msg: Image) -> None:
        self.image = decode(msg)
        self.frame_count += 1

    def _on_info(self, msg: CameraInfo) -> None:
        if self.K is None:
            self.K = np.asarray(msg.k, dtype=float).reshape(3, 3)

    def spin_until(self, pred, timeout_s: float) -> bool:
        deadline = self.get_clock().now().nanoseconds + int(timeout_s * 1e9)
        while rclpy.ok():
            if pred():
                return True
            if self.get_clock().now().nanoseconds > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.02)
        return False

    def goto(self, state: dict, frames: int = 6) -> bool:
        check_state(state)
        target = self.frame_count + frames
        self.pub.publish(ExchangeStationState(**{k: float(v) for k, v in state.items()}))
        return self.spin_until(lambda: self.frame_count >= target, 3.0)

    def ground_truth(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        ok = self.spin_until(
            lambda: self.tf_buffer.can_transform(BASE_FRAME, "exchange_station", rclpy.time.Time())
            and self.tf_buffer.can_transform(BASE_FRAME, CAMERA_FRAME, rclpy.time.Time()),
            5.0,
        )
        if not ok:
            raise SystemExit("TF unavailable")
        t_base_station = to_matrix(self.tf_buffer.lookup_transform(BASE_FRAME, "exchange_station", rclpy.time.Time()))
        t_base_cam = to_matrix(self.tf_buffer.lookup_transform(BASE_FRAME, CAMERA_FRAME, rclpy.time.Time()))
        t_cam_station = np.linalg.inv(t_base_cam) @ t_base_station
        return t_base_station, t_base_cam, t_cam_station

    def observe(self) -> tuple[object | None, str, dict]:
        """Return (observation, status, raw diagnostics)."""
        try:
            return self.detector.detect(self.image, image_id="sweep"), "ok", {}
        except RuntimeError as exc:
            raw = {}
            try:
                result = self.detector._pipeline.predict_numpy(self.image, image_id="sweep_raw")
                if result.instances:
                    inst = max(result.instances, key=lambda i: float(i.yolo_score))
                    raw = {
                        "raw_names": tuple(result.keypoint_names),
                        "raw_points": np.asarray(inst.keypoints_xy, dtype=float),
                        "raw_scores": np.asarray(inst.keypoint_scores, dtype=float),
                        "yolo_score": float(inst.yolo_score),
                    }
            except Exception:
                pass
            return None, str(exc), raw


def probe(node: Sweep) -> None:
    state = {k: float(v) for k, v in zip("xyz", (-0.05, 0.20, 0.60))}
    for k in ("theta", "phi", "alpha"):
        state[k] = 0.0
    node.goto(state)
    _, _, t_cam = node.ground_truth()
    pts = np.asarray([MARK5[n] for n in MARK5])
    uv = project(t_cam, pts, node.K)
    print(f"camera-station t={t_cam[:3, 3]}")
    for name, p in zip(MARK5, uv):
        print(f"  {name:5s} gt=({p[0]:7.2f},{p[1]:7.2f})")
    det, status, raw = node.observe()
    if det is not None:
        for n, p, s in zip(det.keypoint_names, det.keypoints_2d, det.confidences):
            print(f"  det {n:5s} ({p[0]:7.2f},{p[1]:7.2f}) score={s:.3f}")
    else:
        print(f"detect failed: {status}")


def snapshot(node: Sweep, state: dict, png: Path) -> None:
    """Put the station in one pose, save the frame, print GT vs detection."""
    node.goto(state)
    _, _, t_cam = node.ground_truth()
    uv = project(t_cam, np.asarray([MARK5[n] for n in MARK5]), node.K)
    img = node.image.copy()
    quad = np.round(uv[:4]).astype(np.int32).reshape(-1, 1, 2)
    cv2.polylines(img, [quad], True, (0, 255, 0), 1)
    for name, p in zip(MARK5, uv):
        cv2.circle(img, (int(round(p[0])), int(round(p[1]))), 2, (0, 255, 0), -1)
    det, status, raw = node.observe()
    if det is not None:
        for n, p, s in zip(det.keypoint_names, det.keypoints_2d, det.confidences):
            cv2.circle(img, (int(round(p[0])), int(round(p[1]))), 2, (0, 0, 255), -1)
            cv2.putText(img, f"{n} {s:.2f}", (int(p[0]) + 3, int(p[1]) - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.3, (0, 0, 255), 1)
    else:
        cv2.putText(img, status[:60], (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
    png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(png), img)
    print(f"{png}  det={0 if det is None else len(det.keypoint_names)}  status={status[:60]}")
    for name, p in zip(MARK5, uv):
        print(f"  gt {name:5s} ({p[0]:7.2f},{p[1]:7.2f})")


def jacobian(node: Sweep, xs, ys, zs) -> None:
    """Print how the MARK centre and size move with the station translation."""
    pts = np.asarray([MARK5[n] for n in MARK5])
    for axis, vals in (("x", xs), ("y", ys), ("z", zs)):
        for v in vals:
            xyz = {"x": -0.05, "y": 0.20, "z": 0.60}
            xyz[axis] = v
            node.goto({**xyz, "theta": 0.0, "phi": 0.0, "alpha": 0.0})
            _, _, t_cam = node.ground_truth()
            uv = project(t_cam, pts, node.K)
            c = uv[:4].mean(axis=0)
            area = 0.5 * abs(np.cross(uv[1] - uv[0], uv[3] - uv[0])) + 0.5 * abs(
                np.cross(uv[3] - uv[0], uv[2] - uv[0])
            )
            print(f"  {axis}={v:+.2f}  centre=({c[0]:7.1f},{c[1]:7.1f})  area={area:7.0f}px2")


def sweep(node: Sweep, out_path: Path, base_xyz: tuple[float, float, float]) -> None:
    thetas = (-90, -60, -30, 0, 30, 60, 90)
    phis = (0, 30, 60, 90)
    alphas = (-45, 0, 45)
    names = list(MARK5)
    fields = [
        "x", "y", "z", "theta_deg", "phi_deg", "alpha_deg",
        "det_ok", "status", "n_visible", "yolo_score",
        "gt_cu", "gt_cv", "gt_area_px2",
        "reproj_all_px", "reproj5_px",
        "t_err_mm", "ex_mm", "ey_mm", "ez_mm", "rot_err_deg", "objx_err_deg",
    ]
    for n in names:
        fields += [f"{n}_u", f"{n}_v", f"{n}_s"]
    rows = []
    for th in thetas:
        for ph in phis:
            for al in alphas:
                state = {
                    "x": base_xyz[0], "y": base_xyz[1], "z": base_xyz[2],
                    "theta": math.radians(th), "phi": math.radians(ph), "alpha": math.radians(al),
                }
                node.goto(state)
                _, _, t_cam = node.ground_truth()
                gt_uv = project(t_cam, np.asarray([MARK5[n] for n in names]), node.K)
                row = {
                    "x": state["x"], "y": state["y"], "z": state["z"],
                    "theta_deg": th, "phi_deg": ph, "alpha_deg": al,
                    "gt_cu": float(gt_uv[0:4, 0].mean()), "gt_cv": float(gt_uv[0:4, 1].mean()),
                    "gt_area_px2": 0.0,
                }
                gt4 = gt_uv[:4]
                row["gt_area_px2"] = float(
                    0.5 * abs(np.cross(gt4[1] - gt4[0], gt4[3] - gt4[0]))
                    + 0.5 * abs(np.cross(gt4[3] - gt4[0], gt4[2] - gt4[0]))
                )

                det, status, raw = node.observe()
                row["det_ok"] = int(det is not None)
                row["status"] = status[:80]
                row["n_visible"] = 0
                row["yolo_score"] = raw.get("yolo_score", float("nan"))
                row["reproj_all_px"] = float("nan")
                row["reproj5_px"] = float("nan")
                row["t_err_mm"] = float("nan")
                for k in ("ex_mm", "ey_mm", "ez_mm", "rot_err_deg", "objx_err_deg"):
                    row[k] = float("nan")
                for n in names:
                    row[f"{n}_u"] = float("nan")
                    row[f"{n}_v"] = float("nan")
                    row[f"{n}_s"] = float("nan")

                if det is not None:
                    row["n_visible"] = len(det.keypoint_names)
                    row["yolo_score"] = float(det.metadata.get("yolo_score", float("nan")))
                    for n, p, s in zip(det.keypoint_names, det.keypoints_2d, det.confidences):
                        if n in MARK5:
                            row[f"{n}_u"], row[f"{n}_v"], row[f"{n}_s"] = float(p[0]), float(p[1]), float(s)
                    try:
                        t_cam_est, reproj_all = node.pose.estimate(det, node.K, np.zeros(5))
                    except Exception as exc:
                        row["status"] = f"pnp failed: {exc}"[:80]
                        rows.append(row)
                        print(f"th={th:+4d} ph={ph:3d} al={al:+4d} det={row['n_visible']:2d} PnP FAIL {exc}")
                        continue
                    row["reproj_all_px"] = float(reproj_all)
                    t_base_station, t_base_cam, _ = node.ground_truth()
                    t_base_est = t_base_cam @ t_cam_est
                    d = t_base_est[:3, 3] - t_base_station[:3, 3]
                    row["t_err_mm"] = float(np.linalg.norm(d) * 1000.0)
                    row["ex_mm"], row["ey_mm"], row["ez_mm"] = (float(v * 1000.0) for v in d)
                    r_err = t_base_station[:3, :3].T @ t_base_est[:3, :3]
                    row["rot_err_deg"] = rot_deg(r_err)
                    rv = cv2.Rodrigues(r_err)[0].reshape(3)
                    row["objx_err_deg"] = float(math.degrees(rv[0]))
                    five = [(n, MARK5[n]) for n in names if not math.isnan(row[f"{n}_u"])]
                    if len(five) >= 4:
                        obj = np.asarray([p for _, p in five], dtype=float)
                        uv_est = project(t_cam_est, obj, node.K)
                        uv_obs = np.asarray([[row[f"{n}_u"], row[f"{n}_v"]] for n, _ in five])
                        row["reproj5_px"] = float(np.mean(np.linalg.norm(uv_est - uv_obs, axis=1)))
                rows.append(row)
                if row["det_ok"] and not math.isnan(row["t_err_mm"]) and row["t_err_mm"] > 100.0:
                    print(f"th={th:+4d} ph={ph:3d} al={al:+4d} WARN t_err={row['t_err_mm']:.0f}mm reproj={row['reproj_all_px']:.2f}")
                print(
                    f"th={th:+4d} ph={ph:3d} al={al:+4d} det={row['n_visible']:2d} "
                    f"gt=({row['gt_cu']:6.1f},{row['gt_cv']:6.1f}) "
                    f"t={row['t_err_mm']:6.1f}mm rot={row['rot_err_deg']:5.2f} "
                    f"reproj={row['reproj_all_px']:5.2f}"
                )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {len(rows)} rows to {out_path}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/workspace/RM/sim2027/sweep_pose.csv")
    ap.add_argument("--xyz", default="-0.05,0.20,0.60")
    ap.add_argument("--state", default="0,0,0", help="theta,phi,alpha in degrees for --mode state")
    ap.add_argument("--png", default="/workspace/RM/sim2027/snap.png")
    ap.add_argument("--mode", choices=("probe", "sweep", "state", "jacobian"), default="probe")
    ap.add_argument("--mark-only", action="store_true", help="solve with the 5 MARK points only")
    ap.add_argument("--ransac-px", type=float, default=None, help="override ransac_reprojection_error_px (px gate is resolution dependent)")
    args = ap.parse_args()
    global MARK_ONLY, RANSAC_PX
    MARK_ONLY = bool(args.mark_only)
    RANSAC_PX = args.ransac_px
    rclpy.init()
    node = Sweep()
    try:
        if args.mode == "probe":
            probe(node)
        elif args.mode == "jacobian":
            jacobian(node, [0.0, -0.10], [0.10, 0.20, 0.30], [0.50, 0.60, 0.70])
        elif args.mode == "state":
            xyz = [float(v) for v in args.xyz.split(",")]
            th, ph, al = (math.radians(float(v)) for v in args.state.split(","))
            snapshot(node, {"x": xyz[0], "y": xyz[1], "z": xyz[2],
                            "theta": th, "phi": ph, "alpha": al}, Path(args.png))
        else:
            sweep(node, Path(args.out), tuple(float(v) for v in args.xyz.split(",")))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
