import mujoco
import numpy as np
import pytest

from digital_twin.models import RobotModelId
from digital_twin.simulation.mirror import RealRobotState, RobotMirror


@pytest.mark.parametrize(
    ("model_id", "gripper_command", "expected"),
    [
        (RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER, 0.02, np.array([0.02, 0.02])),
        (RobotModelId.FRANKA_PANDA_ROBOTIQ, 0.08, np.array([0.04, 0.04])),
    ],
)
def test_apply_state_updates_qpos_and_gripper(
    model_id: RobotModelId,
    gripper_command: float,
    expected: np.ndarray,
) -> None:
    mirror = RobotMirror.from_model_id(model_id)
    state = RealRobotState(
        arm_q=np.array([0.1, -0.2, 0.3, -1.4, 0.5, 1.2, 0.7]),
        arm_dq=np.array([0.01, 0.01, 0.0, -0.02, 0.0, 0.01, 0.03]),
        gripper_command=gripper_command,
    )
    mirror.apply_state(state)

    qpos = mirror.snapshot()["qpos"]
    qvel = mirror.snapshot()["qvel"]

    assert np.allclose(qpos[:7], state.arm_q)
    assert np.allclose(qvel[:7], state.arm_dq)
    assert np.allclose(qpos[7:9], expected)


def test_apply_state_validates_lengths() -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER)
    with pytest.raises(ValueError, match="arm_q length mismatch"):
        mirror.apply_state(RealRobotState(arm_q=np.array([1.0, 2.0])))


def test_apply_state_rejects_nan() -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER)
    with pytest.raises(ValueError, match="finite"):
        mirror.apply_state(RealRobotState(arm_q=np.array([0.0, np.nan, 0.0, 0.0, 0.0, 0.0, 0.0])))


def test_apply_state_uses_forward_not_step(monkeypatch: pytest.MonkeyPatch) -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER)
    calls = {"forward": 0}

    def fake_forward(model: mujoco.MjModel, data: mujoco.MjData) -> None:
        del model, data
        calls["forward"] += 1

    def fail_step(model: mujoco.MjModel, data: mujoco.MjData) -> None:
        del model, data
        raise AssertionError("mj_step must not be called in mirror apply_state")

    monkeypatch.setattr(mujoco, "mj_forward", fake_forward)
    monkeypatch.setattr(mujoco, "mj_step", fail_step)

    mirror.apply_state(RealRobotState(arm_q=np.zeros(7), gripper_command=0.01))
    assert calls["forward"] == 1
