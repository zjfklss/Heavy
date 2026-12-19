from __future__ import annotations

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import JointState

from arm_exchange_host import planning_node as planning_node_module
from arm_exchange_host.planning_node import PlanningNode
from arm_exchange_host.ros_utils import JOINT_NAMES
from arm_exchange_host.task_node import TaskNode
from arm_exchange_interfaces.msg import ApproachPlanningRequest, ApproachPlanningResult


class _CollectingPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def _approach_request(request_id: str) -> ApproachPlanningRequest:
    request = ApproachPlanningRequest()
    request.request_id = request_id
    request.station_pose_arm_base.header.frame_id = "arm_base"
    request.station_pose_arm_base.pose.orientation.w = 1.0
    request.initial_joint_state.name = list(JOINT_NAMES)
    request.initial_joint_state.position = [0.0] * len(JOINT_NAMES)
    return request


def test_insert_failure_is_reported_as_degraded_not_success(monkeypatch) -> None:
    rclpy.init()
    node = PlanningNode()
    try:
        initial = np.zeros(len(JOINT_NAMES))
        monkeypatch.setattr(node, "_select_approach_goal", lambda *a, **k: (initial, 0.0, 0.0))
        monkeypatch.setattr(
            planning_node_module,
            "plan_joint_path_bitstar",
            lambda *a, **k: np.asarray([initial, initial], dtype=float),
        )

        def fail_insert(*args, **kwargs):
            raise RuntimeError("injected insert IK failure")

        monkeypatch.setattr(node, "_plan_cartesian_offset_segment", fail_insert)
        publisher = _CollectingPublisher()
        monkeypatch.setattr(node, "approach_result_pub", publisher)

        node._on_approach_request(_approach_request("insert-fail"))

        assert len(publisher.messages) == 1
        result = publisher.messages[0]
        assert result.success is False
        assert "degraded" in result.message
        assert "injected insert IK failure" in result.message
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_degraded_approach_result_does_not_enter_ready_or_reconstruct(monkeypatch) -> None:
    rclpy.init()
    node = TaskNode()
    try:
        node.state = "PLANNING_APPROACH"
        node.pending_request_id = "insert-fail"
        node.pending_request_kind = "approach"
        reconstruct_calls = []
        monkeypatch.setattr(
            node,
            "_reconstruct_active_station_pose",
            lambda assembly_state: reconstruct_calls.append(assembly_state),
        )

        result = ApproachPlanningResult()
        result.request_id = "insert-fail"
        result.success = False
        result.message = "degraded: insert failed: injected"
        node._on_approach_result(result)

        assert node.state != "READY_TO_EXCHANGE"
        assert reconstruct_calls == []
    finally:
        node.destroy_node()
        rclpy.shutdown()
