import numpy as np

from digital_twin.models import RobotModelId
from digital_twin.simulation.mirror import RealRobotState, RobotMirror


def main() -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_ROBOTIQ)
    rng = np.random.default_rng(seed=7)

    for step_idx in range(10):
        arm_q = rng.uniform(low=-1.5, high=1.5, size=7)
        arm_dq = rng.uniform(low=-0.3, high=0.3, size=7)
        gripper_width = float(rng.uniform(low=0.0, high=0.08))

        packet = RealRobotState(
            arm_q=arm_q,
            arm_dq=arm_dq,
            gripper_command=gripper_width,
        )
        mirror.apply_state(packet)

        snapshot = mirror.snapshot()
        print(
            f"update={step_idx:02d} "
            f"j1={snapshot['qpos'][0]: .3f} "
            f"j7={snapshot['qpos'][6]: .3f} "
            f"gripper_width={gripper_width: .3f}"
        )


if __name__ == "__main__":
    main()
