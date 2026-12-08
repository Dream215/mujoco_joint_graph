"""Bind graph nodes to position actuators and track their angles."""

import math
from dataclasses import dataclass

import mujoco

from .graph import JointGraph


@dataclass(frozen=True, slots=True)
class JointBinding:
    qpos_address: int
    actuator_id: int
    lower_rad: float
    upper_rad: float


class JointController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, graph: JointGraph) -> None:
        self._data = data
        self.graph = graph
        self._bindings: dict[str, JointBinding] = {}

        for node in graph.nodes.values():
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, node.name)
            actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, node.actuator)
            if joint_id < 0 or actuator_id < 0:
                raise ValueError(f"MJCF 中找不到关节 {node.name} 或执行器 {node.actuator}。")
            if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
                raise ValueError(f"关节 {node.name} 必须是单轴旋转关节（hinge）。")
            if (
                model.actuator_trntype[actuator_id] != mujoco.mjtTrn.mjTRN_JOINT
                or model.actuator_trnid[actuator_id, 0] != joint_id
                or model.actuator_gear[actuator_id, 0] != 1.0
            ):
                raise ValueError(f"执行器 {node.actuator} 必须以单位传动比直连 {node.name}。")
            gain = model.actuator_gainprm[actuator_id, 0]
            if (
                model.actuator_gaintype[actuator_id] != mujoco.mjtGain.mjGAIN_FIXED
                or model.actuator_biastype[actuator_id] != mujoco.mjtBias.mjBIAS_AFFINE
                or gain <= 0.0
                or not math.isclose(model.actuator_biasprm[actuator_id, 1], -gain)
            ):
                raise ValueError(f"执行器 {node.actuator} 必须配置为位置执行器。")

            lower, upper = -math.inf, math.inf
            if model.jnt_limited[joint_id]:
                lower, upper = map(float, model.jnt_range[joint_id])
            if model.actuator_ctrllimited[actuator_id]:
                ctrl_lower, ctrl_upper = model.actuator_ctrlrange[actuator_id]
                lower, upper = max(lower, float(ctrl_lower)), min(upper, float(ctrl_upper))
            if lower > upper:
                raise ValueError(f"关节 {node.name} 的关节限位与执行器范围没有交集。")

            address = int(model.jnt_qposadr[joint_id])
            self._bindings[node.name] = JointBinding(address, actuator_id, lower, upper)
            data.ctrl[actuator_id] = min(max(float(data.qpos[address]), lower), upper)
        self.update_state()

    def set_joint_angle(self, name: str, angle_deg: float) -> None:
        self.set_joint_angles({name: angle_deg})

    def set_joint_angles(self, angles_deg: dict[str, float]) -> None:
        """Validate the complete command before changing any target angle."""
        commands: list[tuple[str, int, float]] = []
        for name, angle_deg in angles_deg.items():
            if name not in self._bindings:
                raise ValueError(f"未知关节 {name}，可用关节为 {', '.join(self._bindings)}。")
            binding = self._bindings[name]
            angle_rad = math.radians(angle_deg)
            if not math.isfinite(angle_rad):
                raise ValueError(f"关节 {name} 的角度必须是有限数字。")
            if not binding.lower_rad - 1e-12 <= angle_rad <= binding.upper_rad + 1e-12:
                lower = math.degrees(binding.lower_rad)
                upper = math.degrees(binding.upper_rad)
                raise ValueError(f"{name} 的目标 {angle_deg:g}° 超出范围 [{lower:g}°, {upper:g}°]。")
            angle_rad = min(max(angle_rad, binding.lower_rad), binding.upper_rad)
            commands.append((name, binding.actuator_id, angle_rad))

        for name, actuator_id, angle_rad in commands:
            self._data.ctrl[actuator_id] = angle_rad
            self.graph.nodes[name].target_deg = math.degrees(angle_rad)

    def clamp_controls(self) -> None:
        """Apply joint limits to targets entered with the Viewer sliders."""
        for binding in self._bindings.values():
            ctrl = float(self._data.ctrl[binding.actuator_id])
            self._data.ctrl[binding.actuator_id] = min(max(ctrl, binding.lower_rad), binding.upper_rad)

    def update_state(self) -> None:
        for name, binding in self._bindings.items():
            node = self.graph.nodes[name]
            node.target_deg = math.degrees(self._data.ctrl[binding.actuator_id])
            node.actual_deg = math.degrees(self._data.qpos[binding.qpos_address])
