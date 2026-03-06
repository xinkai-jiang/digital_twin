"""Typed robot model registry and metadata."""

from digital_twin.models.registry import get_model_spec, parse_model_id
from digital_twin.models.types import RobotModelId, RobotModelSpec

__all__ = ["RobotModelId", "RobotModelSpec", "parse_model_id", "get_model_spec"]
