from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np

from digital_twin.io.loader import get_robot_model_spec, load_model_by_id
from digital_twin.models import RobotModelId, RobotModelSpec

from simpub.sim.mj_publisher import MujocoPublisher
from simpub.core import XRCavns

@dataclass(frozen=True)
class RealRobotState:
    arm_q: np.ndarray
    arm_dq: np.ndarray | None = None
    gripper_command: float | np.ndarray | None = None
    timestamp: float | None = None


class RobotMirror:
    """Visualization-only robot twin updated by direct state overwrite."""

    def __init__(
        self, model: mujoco.MjModel, data: mujoco.MjData, spec: RobotModelSpec
    ) -> None:
        self.model = model
        self.data = data
        self.spec = spec

        self._arm_qpos_adr = self._resolve_qpos_addresses(spec.arm_joint_names)
        self._arm_qvel_adr = self._resolve_qvel_addresses(spec.arm_joint_names)
        self._gripper_qpos_adr = self._resolve_qpos_addresses(spec.gripper_joint_names)
        self._publisher = MujocoPublisher(self.model, self.data, "192.168.0.117", visible_geoms_groups=[0, 1, 2])
        self._cavns = XRCavns("192.168.0.117")
        
        self._ee_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, spec.end_effector_body_name
        )
        if self._ee_body_id < 0:
            raise ValueError(
                f"End effector body '{spec.end_effector_body_name}' not found in model."
            )

    @classmethod
    def from_model_id(cls, model_id: str | RobotModelId) -> "RobotMirror":
        spec = get_robot_model_spec(model_id)
        model = load_model_by_id(spec.id)
        data = mujoco.MjData(model)
        return cls(model=model, data=data, spec=spec)

    def apply_arm_state(self, _arm_q: np.ndarray, _arm_dq: np.ndarray | None = None) -> None:
        arm_q = _as_finite_1d_array(_arm_q, field_name="arm_q")
        if arm_q.size != len(self._arm_qpos_adr):
            raise ValueError(
                f"arm_q length mismatch: expected {len(self._arm_qpos_adr)}, got {arm_q.size}"
            )
        for idx, value in zip(self._arm_qpos_adr, arm_q, strict=True):
            self.data.qpos[idx] = float(value)

        if _arm_dq is not None:
            if _arm_dq.size != len(self._arm_qvel_adr):
                raise ValueError(
                    f"arm_dq length mismatch: expected {len(self._arm_qvel_adr)}, got {arm_dq.size}"
                )
            for idx, value in zip(self._arm_qvel_adr, _arm_dq, strict=True):
                self.data.qvel[idx] = float(value)
        mujoco.mj_forward(self.model, self.data)


    def apply_state(self, state: RealRobotState) -> None:
        self.apply_arm_state(state.arm_q, state.arm_dq)

        if state.gripper_command is not None:
            self._apply_gripper(state.gripper_command)

        mujoco.mj_forward(self.model, self.data)

    def snapshot(self) -> dict[str, Any]:
        return {
            "qpos": np.array(self.data.qpos, copy=True),
            "qvel": np.array(self.data.qvel, copy=True),
            "time": float(self.data.time),
        }

    def get_end_effector_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Return the end effector pose in world frame.

        Returns:
            A tuple of (position, quaternion) where:
            - position: shape (3,) array [x, y, z]
            - quaternion: shape (4,) array [w, x, y, z] (MuJoCo convention)
        """
        return (
            np.array(self.data.xpos[self._ee_body_id], copy=True),
            np.array(self.data.xquat[self._ee_body_id], copy=True),
        )

    def _resolve_qpos_addresses(self, joint_names: tuple[str, ...]) -> list[int]:
        addresses: list[int] = []
        for name in joint_names:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise ValueError(
                    f"Joint '{name}' from model spec not found in loaded model."
                )
            addresses.append(int(self.model.jnt_qposadr[joint_id]))
        return addresses

    def _resolve_qvel_addresses(self, joint_names: tuple[str, ...]) -> list[int]:
        addresses: list[int] = []
        for name in joint_names:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise ValueError(
                    f"Joint '{name}' from model spec not found in loaded model."
                )
            addresses.append(int(self.model.jnt_dofadr[joint_id]))
        return addresses

    def _apply_gripper(self, gripper_command: float | np.ndarray) -> None:
        command = _as_finite_1d_array(gripper_command, field_name="gripper_command")

        if self.spec.gripper_mode == "position":
            if command.size == 1:
                values = np.repeat(command, len(self._gripper_qpos_adr))
            elif command.size == len(self._gripper_qpos_adr):
                values = command
            else:
                raise ValueError(
                    "gripper_command length mismatch for position mode: "
                    f"expected 1 or {len(self._gripper_qpos_adr)}, got {command.size}"
                )

        elif self.spec.gripper_mode == "width":
            if command.size != 1:
                raise ValueError(
                    "gripper_command length mismatch for width mode: "
                    f"expected 1, got {command.size}"
                )
            width = float(command[0])
            if width < 0:
                raise ValueError("gripper_command width must be >= 0")
            values = np.full(len(self._gripper_qpos_adr), width / 2.0)

        else:
            raise ValueError(f"Unsupported gripper mode: {self.spec.gripper_mode}")

        for idx, value in zip(self._gripper_qpos_adr, values, strict=True):
            self.data.qpos[idx] = float(value)


def _as_finite_1d_array(value: float | np.ndarray, field_name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float).reshape(-1)
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{field_name} must contain finite numeric values")
    return arr
