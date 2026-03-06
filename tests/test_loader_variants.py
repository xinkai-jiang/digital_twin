from digital_twin.io.loader import load_model_by_id
from digital_twin.models import RobotModelId


def test_load_franka_gripper_model() -> None:
    model = load_model_by_id(RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER)
    assert model.nq >= 9


def test_load_robotiq_model() -> None:
    model = load_model_by_id(RobotModelId.FRANKA_PANDA_ROBOTIQ)
    assert model.nq >= 9
