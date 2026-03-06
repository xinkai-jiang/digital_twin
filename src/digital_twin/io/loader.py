from pathlib import Path

import mujoco

from digital_twin.models import RobotModelId, RobotModelSpec, get_model_spec


def load_model(xml_path: str) -> mujoco.MjModel:
    """Load a MuJoCo model from an MJCF file path."""
    path = Path(xml_path)
    if not path.exists():
        raise FileNotFoundError(f"Model file does not exist: {path}")
    if not path.is_file():
        raise ValueError(f"Model path is not a file: {path}")

    try:
        return mujoco.MjModel.from_xml_path(str(path))
    except Exception as exc:  # MuJoCo raises implementation-specific exceptions.
        raise ValueError(f"Failed to load MJCF model from {path}: {exc}") from exc


def get_robot_model_spec(model_id: str | RobotModelId) -> RobotModelSpec:
    """Return registry metadata for a known robot model id."""
    return get_model_spec(model_id)


def load_model_by_id(model_id: str | RobotModelId) -> mujoco.MjModel:
    """Load a known robot model from the built-in model registry."""
    spec = get_robot_model_spec(model_id)
    if not spec.mjcf_path.exists():
        raise FileNotFoundError(
            f"Model asset not found: {spec.mjcf_path}. "
            "Run asset sync or place the model file under assets/robots/."
        )
    return load_model(str(spec.mjcf_path))
