from pathlib import Path

import pytest

from digital_twin.cli import main
from digital_twin.models import RobotModelId

MINIMAL_XML = Path(__file__).parent / "fixtures" / "minimal.xml"


def test_cli_help_renders(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc_info:
        main(["--help"])
    assert exc_info.value.code == 0
    captured = capsys.readouterr()
    assert "digital-twin" in captured.out


def test_info_command(capsys: pytest.CaptureFixture[str]) -> None:
    rc = main(["info", "--model", str(MINIMAL_XML)])
    captured = capsys.readouterr()
    assert rc == 0
    assert "nq=" in captured.out


def test_info_command_with_model_id(capsys: pytest.CaptureFixture[str]) -> None:
    rc = main(["info", "--model-id", RobotModelId.FRANKA_PANDA_FRANKA_GRIPPER.value])
    captured = capsys.readouterr()
    assert rc == 0
    assert "nq=" in captured.out


def test_run_command(capsys: pytest.CaptureFixture[str]) -> None:
    rc = main(["run", "--model", str(MINIMAL_XML), "--steps", "10"])
    captured = capsys.readouterr()
    assert rc == 0
    assert "Simulation complete" in captured.out


def test_run_command_rejects_missing_model(capsys: pytest.CaptureFixture[str]) -> None:
    rc = main(["run", "--model", "tests/fixtures/missing.xml", "--steps", "10"])
    captured = capsys.readouterr()
    assert rc == 1
    assert "Model file does not exist" in captured.err
