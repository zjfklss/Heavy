from __future__ import annotations

import math

import mujoco
import numpy as np
from arm_exchange_interfaces.msg import ExchangeStationState
from mujoco_engine.plugin_base import BasePlugin, PluginContext, PluginSetupContext
from std_msgs.msg import Float64MultiArray, String


_STATION_JOINTS = {
    "x": "level_x",
    "y": "level_y",
    "z": "level_z",
    "alpha": "level_alpha",
    "theta": "level_theta",
    "phi": "level_phi",
}
_STATION_ACTUATORS = {name: f"ctrl_{joint}" for name, joint in _STATION_JOINTS.items()}
# Assembly hinges: the column the module is inserted into. In the real station the
# arm drives them; here they are position servos, so something has to follow.
_ASSEMBLY_JOINTS = ("step3_slide", "p_axis", "q_axis")
_ASSEMBLY_ACTUATORS = {
    "step3_slide": "ctrl_m_axis",
    "p_axis": "ctrl_p_axis",
    "q_axis": "ctrl_q_axis",
}
_ASSEMBLY_BODY = "energy_unit"
_STATION_FRAME = "E"
_P_HINGE_Z = 0.108  # p_axis hinge offset inside the M frame (exchange_station.xml)
# Task states in which the module is seated in the column bore, i.e. the arm and the
# column must move as one body. Anything before that (approach, plan) keeps the
# column parked so it does not chase the module through the air.
_COUPLED_STATES = {
    "SLIDE_READY",
    "SLIDE_EXECUTING",
    "SLIDE_ADJUST",
    "P_READY",
    "P_EXECUTING",
    "P_ADJUST",
    "Q_MANUAL_ADJUST",
}
_DEFAULT_STATE = {
    "x": -0.05,
    "y": 0.2,
    "z": 0.6,
    "alpha": 0.0,
    "theta": 0.0,
    "phi": 0.0,
}


def assembly_chain_transform(slide_m: float, p_rad: float, q_rad: float) -> np.ndarray:
    """Pose of the M body in the E frame for the assembly hinge chain.

    Must match the joint order and axes in exchange_station.xml: slide along +z,
    hinge about -y through (0, 0, 0.108), hinge about +z. At qpos = 0 this is the
    identity, so it doubles as the "column moved by this much" transform.
    """
    cp, sp = math.cos(p_rad), math.sin(p_rad)
    cq, sq = math.cos(q_rad), math.sin(q_rad)

    slide = np.eye(4)
    slide[2, 3] = float(slide_m)

    rot_p = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]])
    hinge_p = np.eye(4)
    hinge_p[:3, :3] = rot_p
    hinge_p[:3, 3] = np.array([0.0, 0.0, _P_HINGE_Z]) - rot_p @ np.array([0.0, 0.0, _P_HINGE_Z])

    hinge_q = np.eye(4)
    hinge_q[:3, :3] = np.array([[cq, -sq, 0.0], [sq, cq, 0.0], [0.0, 0.0, 1.0]])
    return slide @ hinge_p @ hinge_q


def assembly_module_delta(slide_m, p_rad, q_rad, offset) -> np.ndarray:
    """Relative transform of a point rigidly seated in the column, M(t) * M(0)^-1.

    The M body sits at `offset` in the E frame, so the chain transform has to be
    conjugated by that offset: the module's measured delta is the *relative* motion,
    and a translation before the chain is not a no-op for a rotation.
    """
    transform = assembly_chain_transform(slide_m, p_rad, q_rad)
    shift = np.eye(4)
    shift[:3, 3] = np.asarray(offset, dtype=float)
    undo = np.eye(4)
    undo[:3, 3] = -np.asarray(offset, dtype=float)
    return shift @ transform @ undo


def _rotvec(rotation: np.ndarray) -> np.ndarray:
    angle = math.acos(float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0)))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    return axis * (angle / (2.0 * math.sin(angle)))


class StationPlugin(BasePlugin):
    """Set the simulated exchange-station pose from a ROS message.

    Also mirrors the arm-driven assembly hinges: the inserted module is rigid, so the
    column is fitted to the module's measured motion (needs no contact model). The fit
    error is published so "does the module actually stay in the bore" stays measurable
    instead of being assumed.
    """

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.topic = str(kwargs.get("topic", "/debug/scene/exchange_station/set_state"))
        self.assembly_topic = str(
            kwargs.get("assembly_topic", "/sim/exchange_station/assembly")
        )
        self.assembly_log_period_s = float(kwargs.get("assembly_log_period_s", 0.02))
        self._assembly_last_log_s = -1.0
        self.coupling = bool(kwargs.get("assembly_coupling", True))
        self.task_state_topic = str(
            kwargs.get("task_state_topic", "/host/task_state")
        )
        self._task_state = ""
        self._coupled = False
        self._coupling_ref = None
        self._chain = np.zeros(3)
        self._residual_mm = 0.0
        self._residual_deg = 0.0
        self.slip_log_mm = float(kwargs.get("slip_log_mm", 5.0))
        self._slip_log_s = -1.0
        self._chain_limits = np.array([[-10.0, 10.0], [-10.0, 10.0], [-10.0, 10.0]])
        self.initial_state = _DEFAULT_STATE | {
            name: float(value) for name, value in kwargs.get("initial_state", {}).items()
        }
        self.limits = {
            name: tuple(float(value) for value in bounds)
            for name, bounds in kwargs["limits"].items()
        }
        if self.limits.keys() != _STATION_JOINTS.keys():
            raise ValueError(f"station limits must define {tuple(_STATION_JOINTS)}")
        self.ros_subscriptions[self.topic] = "arm_exchange_interfaces.msg.ExchangeStationState"
        if self.coupling:
            self.ros_subscriptions[self.task_state_topic] = "std_msgs.msg.String"

    def setup(self, context: PluginSetupContext):
        self.assembly_pub = context.node.create_publisher(
            Float64MultiArray, self.assembly_topic, 10
        )

    def on_compile_callback(self, context: PluginContext):
        self.qpos_addr = self._addresses(
            context.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            _STATION_JOINTS,
        )
        self.ctrl_addr = self._addresses(
            context.model,
            mujoco.mjtObj.mjOBJ_ACTUATOR,
            _STATION_ACTUATORS,
        )
        model = context.model
        self.assembly_qpos_addr = {}
        self.assembly_dof_addr = {}
        ranges = []
        for name in _ASSEMBLY_JOINTS:
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                continue
            self.assembly_qpos_addr[name] = int(model.jnt_qposadr[joint_id])
            self.assembly_dof_addr[name] = int(model.jnt_dofadr[joint_id])
            lower, upper = (float(v) for v in model.jnt_range[joint_id])
            if not upper > lower:  # joint not limited: fall back to a wide bound
                lower, upper = -2.0 * math.pi, 2.0 * math.pi
            ranges.append([lower, upper])
        if ranges:
            self._chain_limits = np.asarray(ranges, dtype=float)
        self.assembly_ctrl_addr = {}
        for name, actuator in _ASSEMBLY_ACTUATORS.items():
            actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator)
            if actuator_id >= 0:
                self.assembly_ctrl_addr[name] = int(actuator_id)
        self.assembly_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, _ASSEMBLY_BODY)
        m_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "M")
        self._m_frame_offset = (
            np.asarray(model.body_pos[m_body_id], dtype=float)
            if m_body_id >= 0
            else np.zeros(3)
        )
        self.station_frame_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, _STATION_FRAME)
        self._apply(context, self.initial_state)

    def on_message_callback(self, context: PluginContext, topic: str, msg):
        if topic == self.task_state_topic and isinstance(msg, String):
            state = msg.data.split(":", 1)[0].strip()
            if state != self._task_state:
                self._task_state = state
                if state.startswith("IDLE"):
                    self._reset_coupling(context)
            return
        if topic != self.topic or not isinstance(msg, ExchangeStationState):
            raise ValueError(f"StationPlugin received invalid message on {topic}")
        self._apply(context, {name: float(getattr(msg, name)) for name in _STATION_JOINTS})

    def on_step_callback(self, context: PluginContext):
        now_s = float(context.data.time)
        if now_s - self._assembly_last_log_s < self.assembly_log_period_s:
            return
        self._assembly_last_log_s = now_s
        self._follow_assembly_hinges(context)
        values = [float(context.data.qpos[addr]) for addr in self.assembly_qpos_addr.values()]
        if self.assembly_body_id >= 0:
            values.extend(float(v) for v in context.data.xpos[self.assembly_body_id])
            values.extend(float(v) for v in context.data.xmat[self.assembly_body_id])
        values.extend([self._residual_mm, self._residual_deg, 1.0 if self._coupled else 0.0])
        msg = Float64MultiArray()
        msg.data = values
        self.assembly_pub.publish(msg)

    # ---- assembly hinge coupling ---------------------------------------
    def _follow_assembly_hinges(self, context: PluginContext) -> None:
        if not self.coupling or self.station_frame_id < 0 or self.assembly_body_id < 0:
            return
        if self._task_state not in _COUPLED_STATES:
            return
        pose = self._module_pose_in_station(context)
        if pose is None:
            return
        rotation, position = pose
        if not self._coupled:
            self._coupled = True
            self._coupling_ref = (rotation.copy(), position.copy())
            self._chain = np.zeros(3)
            self._write_chain(context, self._chain)
            context.node.get_logger().info(
                f"assembly coupling latched at state={self._task_state}"
            )
            return
        ref_rotation, ref_position = self._coupling_ref
        rel_rotation = rotation @ ref_rotation.T
        rel_position = position - rel_rotation @ ref_position
        chain, slip, rot_error = self._fit_column(rel_position, rel_rotation, self._chain_limits)
        self._chain = chain
        self._residual_mm = float(np.linalg.norm(slip)) * 1000.0
        self._residual_deg = float(rot_error)
        self._write_chain(context, chain)
        if self._residual_mm > self.slip_log_mm:
            now_s = float(context.data.time)
            if now_s - self._slip_log_s >= 1.0:
                self._slip_log_s = now_s
                self._log_slip(context, slip)

    def _module_pose_in_station(self, context: PluginContext):
        data = context.data
        frame_rotation = data.xmat[self.station_frame_id].reshape(3, 3)
        frame_position = data.xpos[self.station_frame_id]
        module_rotation = data.xmat[self.assembly_body_id].reshape(3, 3)
        module_position = data.xpos[self.assembly_body_id]
        return (
            frame_rotation.T @ module_rotation,
            frame_rotation.T @ (module_position - frame_position),
        )

    def _fit_column(self, position, rotation, limits):
        """Decompose the module's measured motion into the column's three joints.

        The column is what constrains the module, so the joints are read off the
        module's motion instead of being optimised freely: the hinge angle is the pitch
        of the module's z axis, the yaw is what is left about the column axis, and the
        slide is the remaining axial offset. Whatever the three joints cannot
        reproduce is reported as slip instead of being hidden in a best-fit compromise.
        """
        offset = self._m_frame_offset
        hinge = float(limits[1][0]), float(limits[1][1])
        yaw = float(limits[2][0]), float(limits[2][1])
        stroke = float(limits[0][0]), float(limits[0][1])

        z_axis = rotation[:, 2]
        p_angle = math.atan2(-float(z_axis[0]), float(z_axis[2]))
        p_angle = min(max(p_angle, hinge[0]), hinge[1])
        cos_p, sin_p = math.cos(p_angle), math.sin(p_angle)
        rot_p = np.array([[cos_p, 0.0, -sin_p], [0.0, 1.0, 0.0], [sin_p, 0.0, cos_p]])
        rest = rot_p.T @ rotation
        q_angle = math.atan2(float(rest[1, 0]), float(rest[0, 0]))
        q_angle = min(max(q_angle, yaw[0]), yaw[1])

        cos_q, sin_q = math.cos(q_angle), math.sin(q_angle)
        rot_q = np.array([[cos_q, -sin_q, 0.0], [sin_q, cos_q, 0.0], [0.0, 0.0, 1.0]])
        rot = rot_p @ rot_q
        # Undo the offset conjugation to read the chain's own translation.
        chain_translation = np.asarray(position, dtype=float) - offset + rot @ offset
        axial = float(chain_translation[2]) - _P_HINGE_Z * (1.0 - cos_p)
        slide = min(max(axial, stroke[0]), stroke[1])

        expected = assembly_module_delta(slide, p_angle, q_angle, offset)[:3, 3]
        slip = np.asarray(position, dtype=float) - expected
        rot_error = np.rad2deg(np.linalg.norm(_rotvec(rot.T @ rotation)))
        return np.array([slide, p_angle, q_angle]), slip, rot_error

    def _write_chain(self, context: PluginContext, chain) -> None:
        """Slave the column joints to the module kinematically.

        Writing the position actuator is not enough: with the joint velocity reset
        below the servo creeps towards its target at a few degrees per second, so the
        column ends up a quarter turn behind the module. Setting qpos directly makes
        the column follow the module one to one, which is what this coupling mode is
        meant to model.
        """
        for index, name in enumerate(_ASSEMBLY_JOINTS):
            qpos = self.assembly_qpos_addr.get(name)
            if qpos is not None:
                context.data.qpos[qpos] = float(chain[index])
            dof = self.assembly_dof_addr.get(name)
            if dof is not None:
                context.data.qvel[dof] = 0.0
            actuator = self.assembly_ctrl_addr.get(name)
            if actuator is not None:
                context.data.ctrl[actuator] = float(chain[index])

    def _log_slip(self, context: PluginContext, slip: np.ndarray) -> None:
        context.node.get_logger().warn(
            "assembly column cannot follow the module: "
            f"slip={self._residual_mm:.1f} mm (dx={slip[0] * 1e3:.1f} "
            f"dy={slip[1] * 1e3:.1f} dz={slip[2] * 1e3:.1f}) "
            f"rot={self._residual_deg:.1f} deg "
            f"chain=[{self._chain[0]:.3f}, {np.rad2deg(self._chain[1]):.1f} deg, "
            f"{np.rad2deg(self._chain[2]):.1f} deg]"
        )

    def _reset_coupling(self, context: PluginContext) -> None:
        self._coupled = False
        self._coupling_ref = None
        self._chain = np.zeros(3)
        self._residual_mm = 0.0
        self._residual_deg = 0.0
        self._slip_log_s = -1.0
        if self.assembly_ctrl_addr:
            self._write_chain(context, self._chain)

    # ---- helpers -------------------------------------------------------
    @staticmethod
    def _addresses(model, object_type, names: dict[str, str]) -> dict[str, int]:
        addresses = {}
        for logical_name, mujoco_name in names.items():
            object_id = mujoco.mj_name2id(model, object_type, mujoco_name)
            if object_id < 0:
                raise ValueError(f"StationPlugin missing MuJoCo object: {mujoco_name}")
            addresses[logical_name] = int(
                model.jnt_qposadr[object_id]
                if object_type == mujoco.mjtObj.mjOBJ_JOINT
                else object_id
            )
        return addresses

    def _apply(self, context: PluginContext, values: dict[str, float]) -> None:
        for name, value in values.items():
            lower, upper = self.limits[name]
            if not lower <= value <= upper:
                raise ValueError(f"station {name}={value:.6f} outside [{lower:.6f}, {upper:.6f}]")
            context.data.qpos[self.qpos_addr[name]] = value
            context.data.ctrl[self.ctrl_addr[name]] = value
        mujoco.mj_forward(context.model, context.data)
