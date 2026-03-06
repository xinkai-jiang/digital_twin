from pathlib import Path

from digital_twin.simulation.twin import DigitalTwin


def main() -> None:
    project_root = Path(__file__).resolve().parent.parent
    model_path = project_root / "assets" / "mujoco" / "minimal.xml"

    twin = DigitalTwin.from_mjcf(str(model_path))
    twin.step(100)
    snapshot = twin.state()
    print(f"time={snapshot['time']:.6f}")
    print(f"qpos={snapshot['qpos']}")
    print(f"qvel={snapshot['qvel']}")


if __name__ == "__main__":
    main()
