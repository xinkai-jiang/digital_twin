import time

import mujoco
import mujoco.viewer
import numpy as np

from digital_twin.models import RobotModelId
from digital_twin.simulation.mirror import RealRobotState, RobotMirror

from simpub.sim.mj_publisher import MujocoPublisher
from simpub.core import XRCavns


def main() -> None:
    mirror = RobotMirror.from_model_id(RobotModelId.FRANKA_PANDA_ROBOTIQ)
    rng = np.random.default_rng(seed=42)

    update_hz = 30
    dt = 1.0 / update_hz

    publisher = MujocoPublisher(mirror.model, mirror.data, "192.168.0.117")
    cavns = XRCavns("192.168.0.117")

    with mujoco.viewer.launch_passive(mirror.model, mirror.data) as viewer:
        print("Viewer started. Close the window to stop.")
        way_points = []
        way_points.append({"pos": mirror.get_end_effector_pose()[0].tolist(), "color": [0.0, 1.0, 0.0, 1.0]})
        traj = cavns.create_trajectory(name="ee_trajectory", waypoints=way_points, width=0.01)
        arm_q = mirror.data.qpos[mirror._arm_qpos_adr].copy()
        while viewer.is_running():
            arm_q += rng.uniform(low=-0.1, high=0.1, size=7)  # Add small random delta
            arm_dq = rng.uniform(low=-0.3, high=0.3, size=7)
            gripper_width = float(rng.uniform(low=0.0, high=0.08))

            mirror.apply_state(
                RealRobotState(
                    arm_q=arm_q,
                    arm_dq=arm_dq,
                    gripper_command=gripper_width,
                )
            )
            pos, _ = mirror.get_end_effector_pose()
            way_points.append({"pos": pos.tolist(), "color": [0.0, 1.0, 0.0, 1.0]})
            traj.update(waypoints=way_points)
            viewer.sync()
            time.sleep(dt)

if __name__ == "__main__":
    main()
