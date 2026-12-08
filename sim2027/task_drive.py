#!/usr/bin/env python3
"""Task A driver for the RMUC2027 heavy exchange sim.

Drives /mcu/arm/* control topics and records /host/task_state transitions plus
arm state into a CSV, so each acceptance beat (A1..A5) can be checked offline.

Usage (inside container, ROS + env.sh sourced):
  python3 /workspace/RM/sim2027/task_drive.py --level 3 --stop-at ready
  python3 /workspace/RM/sim2027/task_drive.py --level 3 --q-deg 30
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from dataclasses import dataclass, field

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String

from arm_exchange_interfaces.msg import (
    ArmCtrlAdvanceMsg,
    ArmCtrlQMsg,
    ArmCtrlStartMsg,
    ArmHost2MCUMsg,
    ArmMCU2HostMsg,
)
from arm_exchange_core import load_config
from arm_exchange_core.arm_model import ArmModel

LATEST_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
)

STOP_ORDER = {"ready": 0, "slide": 1, "p": 2, "q": 3}


def rot_angle_deg(r_a: np.ndarray, r_b: np.ndarray) -> float:
    cos = (np.trace(r_a.T @ r_b) - 1.0) * 0.5
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


@dataclass
class Snapshot:
    t: float = 0.0
    state: str = ""
    level: int = 0
    q_manual_deg: float = 0.0
    q_target_deg: float = 0.0
    host_state: int = -1
    advance: int = 0
    joints: np.ndarray = field(default_factory=lambda: np.full(6, np.nan))
    tcp: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    tcp_rot: np.ndarray = field(default_factory=lambda: np.eye(3))
    station: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    station_q: np.ndarray = field(default_factory=lambda: np.full(4, np.nan))
    assembly: np.ndarray = field(default_factory=lambda: np.full(18, np.nan))


class TaskDriver(Node):
    def __init__(self, arm: ArmModel, csv_path: str) -> None:
        super().__init__("task_drive")
        self.arm = arm
        self.enabled = False
        self.host_state = -1
        self.state = ""
        self.level = 0
        self.q_manual_deg = 0.0
        self.q_target_deg = 0.0
        self.joints: np.ndarray | None = None
        self.station: np.ndarray | None = None
        self.station_q: np.ndarray | None = None
        self.assembly = np.full(18, np.nan)
        self.advance_active = False
        self.keep_alive = True
        self.t0 = time.monotonic()
        self.last_state = ""
        self.transitions: list[tuple[float, str]] = []

        self.pub_enable = self.create_publisher(Bool, "/sim/mcu/arm_enabled", 10)
        self.pub_start = self.create_publisher(ArmCtrlStartMsg, "/mcu/arm/ctrl_start", 10)
        self.pub_enter = self.create_publisher(Empty, "/mcu/arm/ctrl_enter", 10)
        self.pub_advance = self.create_publisher(ArmCtrlAdvanceMsg, "/mcu/arm/ctrl_advance", LATEST_QOS)
        self.pub_q = self.create_publisher(ArmCtrlQMsg, "/mcu/arm/ctrl_q", LATEST_QOS)

        self.create_subscription(String, "/host/task_state", self._on_state, 10)
        self.create_subscription(ArmMCU2HostMsg, "/mcu/arm/state", self._on_mcu, 10)
        self.create_subscription(ArmHost2MCUMsg, "/host/arm/host_output", self._on_host_output, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(
            PoseStamped, "/host/perception/exchange_station_pose", self._on_station, 10
        )
        self.create_subscription(
            Float64MultiArray, "/sim/exchange_station/assembly", self._on_assembly, 10
        )

        self._csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(
            ["t_s", "state", "level", "q_manual_deg", "q_target_deg", "host_state", "advance"]
            + [f"q{i + 1}" for i in range(6)]
            + ["tcp_x", "tcp_y", "tcp_z", "station_x", "station_y", "station_z"]
            + ["slide_m", "p_rad", "q_rad", "eu_x", "eu_y", "eu_z"]
            + [f"eu_r{i}{j}" for i in range(3) for j in range(3)]
            + ["asm_resid_mm", "asm_resid_deg", "asm_coupled"]
            + ["st_qx", "st_qy", "st_qz", "st_qw"]
        )
        self.create_timer(0.02, self._sample)
        self.create_timer(0.1, self._pump)
        self.get_logger().info(f"task_drive logging to {csv_path}")

    # ---- callbacks -----------------------------------------------------
    def _on_state(self, msg: String) -> None:
        parts = msg.data.split(":")
        self.state = parts[0]
        for part in parts[1:]:
            if "=" not in part:
                continue
            key, value = part.split("=", 1)
            if key == "level":
                self.level = int(value)
            elif key == "q":
                self.q_manual_deg = float(value)
            elif key == "q_target":
                self.q_target_deg = float(value)
        if self.state and self.state != self.last_state:
            self.last_state = self.state
            stamp = time.monotonic() - self.t0
            self.transitions.append((stamp, self.state))
            print(f"  [{stamp:7.2f}s] state -> {self.state}", flush=True)

    def _on_mcu(self, msg: ArmMCU2HostMsg) -> None:
        self.enabled = bool(msg.enabled)

    def _on_host_output(self, msg: ArmHost2MCUMsg) -> None:
        self.host_state = int(msg.host_state)

    def _on_joints(self, msg: JointState) -> None:
        if len(msg.position) < 6:
            return
        self.joints = np.asarray(msg.position[:6], dtype=float)

    def _on_assembly(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 15:
            self.assembly = np.asarray(msg.data[:18], dtype=float)

    def _on_station(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.station = np.asarray([p.x, p.y, p.z], dtype=float)

    # ---- housekeeping --------------------------------------------------
    def _pump(self) -> None:
        """Keep MCU enabled and deadman asserted; the MCU only latches on receipt."""
        self.pub_enable.publish(Bool(data=True))
        if self.advance_active:
            msg = ArmCtrlAdvanceMsg()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.active = True
            self.pub_advance.publish(msg)

    def snapshot(self) -> Snapshot:
        snap = Snapshot(
            t=time.monotonic() - self.t0,
            state=self.state,
            level=self.level,
            q_manual_deg=self.q_manual_deg,
            q_target_deg=self.q_target_deg,
            host_state=self.host_state,
            advance=int(self.advance_active),
        )
        if self.joints is not None:
            snap.joints = self.joints
            fk = self.arm.forward_kinematics(self.joints[None, :])
            tcp = fk.tcp_transforms[0]
            snap.tcp = tcp[:3, 3].copy()
            snap.tcp_rot = tcp[:3, :3].copy()
        if self.station is not None:
            snap.station = self.station
        if self.station_q is not None:
            snap.station_q = self.station_q
        snap.assembly = self.assembly
        return snap

    def _sample(self) -> None:
        snap = self.snapshot()
        self._csv.writerow(
            [f"{snap.t:.3f}", snap.state, snap.level, f"{snap.q_manual_deg:.2f}",
             f"{snap.q_target_deg:.2f}", snap.host_state, snap.advance]
            + [f"{v:.6f}" for v in snap.joints]
            + [f"{v:.6f}" for v in snap.tcp]
            + [f"{v:.6f}" for v in snap.station]
            + [f"{v:.6f}" for v in snap.assembly]
            + [f"{v:.6f}" for v in snap.station_q]
        )

    def close(self) -> None:
        self._csv_file.close()

    # ---- commands ------------------------------------------------------
    def send_start(self, level: int) -> None:
        for _ in range(3):
            msg = ArmCtrlStartMsg()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.level = int(level)
            self.pub_start.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)

    def send_enter(self) -> None:
        self.pub_enter.publish(Empty())
        print("  >> enter", flush=True)

    def set_advance(self, active: bool) -> None:
        self.advance_active = bool(active)
        msg = ArmCtrlAdvanceMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.active = self.advance_active
        self.pub_advance.publish(msg)
        print(f"  >> advance={int(self.advance_active)}", flush=True)

    def send_q(self, q_deg: float) -> None:
        msg = ArmCtrlQMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = ArmCtrlQMsg.MODE_TARGET
        msg.q_deg10 = int(round(q_deg * 10.0))
        self.pub_q.publish(msg)
        print(f"  >> ctrl_q target={q_deg:.1f} deg", flush=True)

    # ---- waiting -------------------------------------------------------
    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_state(self, names: tuple[str, ...], timeout: float, note: str) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.state in names:
                return True
            if self.state == "ERROR":
                print(f"  !! aborted: state=ERROR while waiting for {note}", flush=True)
                return False
        print(f"  !! timeout ({timeout:.0f}s) waiting for {note}; state={self.state}", flush=True)
        return False

    def wait_q(self, target_deg: float, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if abs(self.q_manual_deg - target_deg) < 1.0:
                return True
        print(f"  !! timeout waiting q={target_deg}; q={self.q_manual_deg:.2f}", flush=True)
        return False


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--level", type=int, default=3, choices=(1, 2, 3))
    parser.add_argument("--stop-at", default="q", choices=tuple(STOP_ORDER))
    parser.add_argument("--q-deg", type=float, default=30.0)
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--csv", default="")
    args = parser.parse_args()

    csv_path = args.csv or os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "logs",
        time.strftime(f"task_A_L{args.level}_%H%M%S.csv"),
    )
    os.makedirs(os.path.dirname(csv_path), exist_ok=True)

    rclpy.init()
    arm = ArmModel.from_config(load_config()["arm"])
    node = TaskDriver(arm, csv_path)
    rc = 0
    try:
        # Release the dead-man first: a previous run may have parked the host in
        # Q_MANUAL_ADJUST (or any ADJUST state) and "enable + start" alone will not
        # leave it -- the MCU only re-arms from IDLE.
        for _ in range(120):
            node.pub_enable.publish(Bool(data=False))
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.state.startswith("IDLE"):
                break
        # Let the disable land before re-arming: if the task was already IDLE the
        # loop above breaks after one publish, and that False can be delivered
        # after send_start, which resets the task back to IDLE (seen 2026-11-29).
        node.spin_for(0.6)
        print(f"  reset -> state={node.state}", flush=True)

        # --- A1: enable + start -----------------------------------------
        print("== A1 enable + start", flush=True)
        end = time.monotonic() + 15.0
        while time.monotonic() < end and not node.enabled:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.enabled:
            print("!! MCU never reported enabled", flush=True)
            return 1
        print(f"  MCU enabled, host_state={node.host_state}", flush=True)
        node.send_start(args.level)
        if not node.wait_state(("READY_TO_EXCHANGE",), args.timeout, "READY_TO_EXCHANGE"):
            return 1
        node.spin_for(1.0)
        ready = node.snapshot()
        print(f"  ready tcp={np.round(ready.tcp, 4).tolist()} station={np.round(ready.station, 4).tolist()}",
              flush=True)
        if args.stop_at == "ready":
            node.spin_for(2.0)
            return 0

        # --- A2: slide (lift 100 mm) ------------------------------------
        print("== A2 slide", flush=True)
        node.set_advance(True)
        node.send_enter()
        if not node.wait_state(("SLIDE_ADJUST", "P_ADJUST", "Q_MANUAL_ADJUST", "IDLE"), args.timeout, "slide"):
            return 1
        slide_exec_end = node.snapshot()      # first frame the slide trajectory is done
        node.set_advance(False)               # dead-man release = stop trimming past the plan
        node.spin_for(1.5)
        slide = node.snapshot()
        print(f"  slide dz(trajectory end)={slide_exec_end.tcp[2] - ready.tcp[2]:+.4f} m "
              f"| settled={slide.tcp[2] - ready.tcp[2]:+.4f} m "
              f"dxyz={np.round(slide_exec_end.tcp - ready.tcp, 4).tolist()}", flush=True)
        if args.level == 1 or args.stop_at == "slide":
            return 0
        if node.state != "SLIDE_ADJUST":
            print(f"  (level {args.level} skipped slide adjust; state={node.state})", flush=True)
        else:
            node.set_advance(True)
            node.send_enter()

        # --- A3: P rotate 90 deg ----------------------------------------
        print("== A3 P axis", flush=True)
        node.set_advance(True)
        if not node.wait_state(("P_ADJUST", "Q_MANUAL_ADJUST", "IDLE"), args.timeout, "P_ADJUST"):
            return 1
        p_exec_end = node.snapshot()          # first frame the P trajectory is done
        node.set_advance(False)               # dead-man release = stop trimming past the target
        node.spin_for(1.5)
        p_done = node.snapshot()
        print(f"  P rotation(trajectory end)={rot_angle_deg(slide.tcp_rot, p_exec_end.tcp_rot):.2f} deg "
              f"| settled={rot_angle_deg(slide.tcp_rot, p_done.tcp_rot):.2f} deg "
              f"dz={p_done.tcp[2] - slide.tcp[2]:+.4f} m", flush=True)
        if args.level == 2 or args.stop_at == "p":
            node.set_advance(False)
            node.spin_for(2.0)
            return 0
        node.send_enter()

        # --- A4: Q manual -----------------------------------------------
        print(f"== A4 Q manual -> {args.q_deg:.1f} deg", flush=True)
        if not node.wait_state(("Q_MANUAL_ADJUST", "IDLE"), 30.0, "Q_MANUAL_ADJUST"):
            return 1
        node.set_advance(False)
        node.send_q(args.q_deg)
        ok = node.wait_q(args.q_deg, 90.0)
        q_done = node.snapshot()
        print(f"  q={q_done.q_manual_deg:.2f} (target {q_done.q_target_deg:.2f}) "
              f"tcp={np.round(q_done.tcp, 4).tolist()}", flush=True)
        if not ok:
            rc = 2

        # --- A5: deadman released -> hold -------------------------------
        print("== A5 advance=false hold (settle 1.5 s, then 2 s window)", flush=True)
        node.set_advance(False)
        node.spin_for(1.5)
        hold_a = node.snapshot()
        node.spin_for(2.0)
        hold_b = node.snapshot()
        drift = float(np.linalg.norm(hold_b.tcp - hold_a.tcp))
        print(f"  hold drift={drift * 1000:.2f} mm over 2 s "
              f"(host_state={hold_b.host_state}, state={hold_b.state})", flush=True)
        if drift > 0.002:
            print("  !! drift above 2 mm", flush=True)
            rc = 3
        print(f"== transitions: {node.transitions}", flush=True)
        print(f"== csv: {csv_path}", flush=True)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
