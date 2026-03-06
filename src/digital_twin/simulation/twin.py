from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np

from digital_twin.io.loader import load_model_by_id
from digital_twin.models import RobotModelId
from digital_twin.simulation.engine import create_data, create_model, step


@dataclass
class DigitalTwin:
    """High-level wrapper around a MuJoCo model + data pair."""

    model: mujoco.MjModel
    data: mujoco.MjData

    @classmethod
    def from_mjcf(cls, path: str) -> "DigitalTwin":
        model = create_model(path)
        data = create_data(model)
        return cls(model=model, data=data)

    @classmethod
    def from_model_id(cls, model_id: str | RobotModelId) -> "DigitalTwin":
        model = load_model_by_id(model_id)
        data = create_data(model)
        return cls(model=model, data=data)

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)

    def step(self, n_steps: int = 1) -> None:
        step(self.model, self.data, n_steps=n_steps)

    def state(self) -> dict[str, Any]:
        return {
            "time": float(self.data.time),
            "qpos": np.array(self.data.qpos, copy=True),
            "qvel": np.array(self.data.qvel, copy=True),
        }
