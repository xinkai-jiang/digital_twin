from dataclasses import dataclass
from strenum import StrEnum
from pathlib import Path
from typing import Literal


class RobotModelId(StrEnum):
    FRANKA_PANDA_FRANKA_GRIPPER = "franka_panda_franka_gripper"
    FRANKA_PANDA_ROBOTIQ = "franka_panda_robotiq"


@dataclass(frozen=True)
class RobotModelSpec:
    id: RobotModelId
    mjcf_path: Path
    arm_joint_names: tuple[str, ...]
    gripper_joint_names: tuple[str, ...]
    gripper_mode: Literal["position", "width"]
    end_effector_body_name: str
