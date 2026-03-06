# Digital Twin (MuJoCo)

A standard Python repository scaffold for building digital twins with the official MuJoCo Python API.

## Features

- `src/` package layout with reusable core APIs.
- Built-in model ids for two variants:
  - `franka_panda_franka_gripper`
  - `franka_panda_robotiq`
- `RobotMirror` API for visualization-only mirroring from real robot state.
- `digital-twin` CLI with `run` and `info` commands.
- Test suite for loader, twin, model registry, and mirror update behavior.
- Baseline tooling: `uv`, `pytest`, `ruff`, `mypy`.

## Quickstart

1. Install dependencies:

```bash
uv sync --dev
```

2. Inspect built-in robot models:

```bash
uv run digital-twin info --model-id franka_panda_franka_gripper
uv run digital-twin info --model-id franka_panda_robotiq
```

3. Run mirror update example (no simulation stepping required):

```bash
uv run python examples/mirror_update.py
```

4. Run checks:

```bash
uv run pytest
uv run ruff check .
uv run ruff format --check .
uv run mypy
```

## Visualization-Only Mirror Flow

Use `RobotMirror.apply_state(...)` to overwrite virtual robot state immediately from real-robot packets:

- writes `arm_q` into `data.qpos`
- optionally writes `arm_dq` into `data.qvel`
- maps gripper command by model mode (`position` or `width`)
- calls `mujoco.mj_forward(model, data)`
- does not use PD, control targets, or `mj_step`

## Repository Layout

```text
src/digital_twin/         Package source
tests/                    Unit tests
examples/                 Runnable usage examples
assets/mujoco/            Basic MJCF example assets
assets/robots/            Built-in robot model assets
```
