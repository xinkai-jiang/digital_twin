from pathlib import Path

from digital_twin.models.types import RobotModelId, RobotModelSpec

PROJECT_ROOT = Path(__file__).resolve().parents[3]
ASSETS_ROOT = PROJECT_ROOT / "assets" / "robots"
MENAGERIE_ROOT = ASSETS_ROOT / "third_party" / "mujoco_menagerie"

_ARM_JOINTS_PANDA_PLACEHOLDER = (
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
)
_ARM_JOINTS_MENAGERIE_PANDA = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7",
)

_ROBOT_SPECS: dict[RobotModelId, RobotModelSpec] = {
    RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER: RobotModelSpec(
        id=RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER,
        mjcf_path=MENAGERIE_ROOT / "franka_emika_panda" / "panda.xml",
        arm_joint_names=_ARM_JOINTS_MENAGERIE_PANDA,
        gripper_joint_names=("finger_joint1", "finger_joint2"),
        gripper_mode="position",
        end_effector_body_name="hand",
    ),
    RobotModelId.FRANKA_PANDA_ROBOTIQ: RobotModelSpec(
        id=RobotModelId.FRANKA_PANDA_ROBOTIQ,
        mjcf_path=ASSETS_ROOT / "franka_panda_robotiq.xml",
        arm_joint_names=_ARM_JOINTS_MENAGERIE_PANDA,
        gripper_joint_names=("robotiq_left_finger_joint", "robotiq_right_finger_joint"),
        gripper_mode="width",
        end_effector_body_name="attachment",
    ),
}


def parse_model_id(model_id: str | RobotModelId) -> RobotModelId:
    if isinstance(model_id, RobotModelId):
        return model_id
    try:
        return RobotModelId(model_id)
    except ValueError as exc:
        valid = ", ".join(item.value for item in RobotModelId)
        raise ValueError(
            f"Unknown model id '{model_id}'. Valid options: {valid}"
        ) from exc


def get_model_spec(model_id: str | RobotModelId) -> RobotModelSpec:
    resolved = parse_model_id(model_id)
    return _ROBOT_SPECS[resolved]
