import argparse
import sys

from digital_twin.simulation.twin import DigitalTwin


def _add_model_source_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--model", help="Path to MJCF model (.xml)")
    group.add_argument(
        "--model-id",
        help="Built-in model id (franka_panda_franka_gripper or franka_panda_robotiq)",
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="digital-twin",
        description="CLI for running and inspecting MuJoCo digital twins.",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    run_parser = subparsers.add_parser("run", help="Run simulation for N steps.")
    _add_model_source_args(run_parser)
    run_parser.add_argument("--steps", type=int, default=1000, help="Number of simulation steps.")

    info_parser = subparsers.add_parser("info", help="Print model metadata.")
    _add_model_source_args(info_parser)

    return parser


def _load_twin(model_path: str | None, model_id: str | None) -> DigitalTwin:
    if model_id is not None:
        return DigitalTwin.from_model_id(model_id)
    if model_path is None:
        raise ValueError("One of --model or --model-id must be provided")
    return DigitalTwin.from_mjcf(model_path)


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)

    try:
        twin = _load_twin(args.model, args.model_id)
        source = args.model_id if args.model_id is not None else args.model

        if args.command == "info":
            print(f"Model: {source}")
            print(
                f"nq={twin.model.nq} nv={twin.model.nv} nu={twin.model.nu} nbody={twin.model.nbody}"
            )
            return 0

        if args.command == "run":
            if args.steps < 1:
                raise ValueError("--steps must be >= 1")
            twin.step(args.steps)
            snapshot = twin.state()
            print(f"Simulation complete for {args.steps} steps.")
            print(
                f"time={snapshot['time']:.6f} "
                f"qpos_dim={snapshot['qpos'].shape[0]} "
                f"qvel_dim={snapshot['qvel'].shape[0]}"
            )
            return 0

        parser.error(f"Unknown command: {args.command}")
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
