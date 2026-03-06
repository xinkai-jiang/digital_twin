from pathlib import Path

from digital_twin.simulation.twin import DigitalTwin

MINIMAL_XML = Path(__file__).parent / "fixtures" / "minimal.xml"


def test_from_mjcf_initializes() -> None:
    twin = DigitalTwin.from_mjcf(str(MINIMAL_XML))
    assert twin.model.nq > 0
    assert twin.data.qpos.shape[0] == twin.model.nq


def test_reset_restores_state() -> None:
    twin = DigitalTwin.from_mjcf(str(MINIMAL_XML))
    initial_qpos = twin.state()["qpos"].copy()
    twin.step(10)
    twin.reset()
    reset_qpos = twin.state()["qpos"]
    assert reset_qpos.shape == initial_qpos.shape
    assert (reset_qpos == initial_qpos).all()


def test_state_contains_expected_keys() -> None:
    twin = DigitalTwin.from_mjcf(str(MINIMAL_XML))
    snapshot = twin.state()
    assert set(snapshot.keys()) == {"time", "qpos", "qvel"}
    assert snapshot["qpos"].ndim == 1
    assert snapshot["qvel"].ndim == 1
