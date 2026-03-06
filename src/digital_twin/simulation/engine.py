import mujoco

from digital_twin.io.loader import load_model


def create_model(xml_path: str) -> mujoco.MjModel:
    """Create a MuJoCo model from MJCF path."""
    return load_model(xml_path)


def create_data(model: mujoco.MjModel) -> mujoco.MjData:
    """Create simulation data for a MuJoCo model."""
    return mujoco.MjData(model)


def step(model: mujoco.MjModel, data: mujoco.MjData, n_steps: int = 1) -> None:
    """Advance simulation for a fixed number of steps."""
    if n_steps < 1:
        raise ValueError("n_steps must be >= 1")
    for _ in range(n_steps):
        mujoco.mj_step(model, data)
