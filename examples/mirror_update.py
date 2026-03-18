import numpy as np

from digital_twin.models import RobotModelId
from digital_twin.simulation.mirror import RealRobotState, RobotMirror


def main() -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_ROBOTIQ)
    rng = np.random.default_rng(seed=7)
    arm_q = []
    arm_q.append([0.17773438, 0.19335938, -0.02587891, -2.1875, -0.66015625, 2.46875, 0.7578125])
    arm_q.append([0.23535156, 0.26757812, -0.04003906, -2.15625, -0.671875, 2.5625, 0.79296875])
    pos_list = []

    for step_idx in range(len(arm_q)):
        gripper_width = float(rng.uniform(low=0.0, high=0.08))

        packet = RealRobotState(
            arm_q=arm_q[step_idx],
            arm_dq=[0.0] * 7,
            gripper_command=gripper_width,
        )
        mirror.apply_state(packet)
        pos, _ = mirror.get_end_effector_pose()
        pos_list.append(np.array(pos))
        print(f"Step {step_idx}: End-effector position: {pos}, Gripper width: {gripper_width:.3f}")
        snapshot = mirror.snapshot()
        # print(
        #     f"update={step_idx:02d} "
        #     f"j1={snapshot['qpos'][0]: .3f} "
        #     f"j7={snapshot['qpos'][6]: .3f} "
        #     f"gripper_width={gripper_width: .3f}"
        # )
    print(np.linalg.norm(pos_list[0] - pos_list[1]))


if __name__ == "__main__":
    main()
