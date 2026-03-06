from digital_twin.models import RobotModelId, get_model_spec, parse_model_id


def test_parse_model_id() -> None:
    assert parse_model_id("franka_panda_franka_gripper") == RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER


def test_get_model_spec_paths() -> None:
    franka = get_model_spec(RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER)
    robotiq = get_model_spec(RobotModelId.FRANKA_PANDA_ROBOTIQ)

    assert franka.mjcf_path.name == "panda.xml"
    assert robotiq.mjcf_path.name == "franka_panda_robotiq.xml"
    assert franka.mjcf_path.exists()
    assert robotiq.mjcf_path.exists()
