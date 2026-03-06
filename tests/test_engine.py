from pathlib import Path

import pytest

from digital_twin.simulation.engine import create_data, create_model, step

FIXTURES = Path(__file__).parent / "fixtures"
MINIMAL_XML = FIXTURES / "minimal.xml"


def test_create_model_and_data() -> None:
    model = create_model(str(MINIMAL_XML))
    data = create_data(model)
    assert model.nq > 0
    assert data.qpos.shape[0] == model.nq


def test_step_advances_time() -> None:
    model = create_model(str(MINIMAL_XML))
    data = create_data(model)
    t0 = float(data.time)
    step(model, data, n_steps=10)
    assert float(data.time) > t0


def test_missing_model_file() -> None:
    with pytest.raises(FileNotFoundError, match="Model file does not exist"):
        create_model("tests/fixtures/does_not_exist.xml")


def test_invalid_mjcf() -> None:
    with pytest.raises(ValueError, match="Failed to load MJCF model"):
        create_model(__file__)
