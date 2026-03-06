from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class SimulationConfig:
    """Config for a single simulation execution."""

    model_path: Path
    steps: int = 1
