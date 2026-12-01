# Training environment

This project has its own `pyproject.toml`, `uv.lock` and `.venv`. It installs the official
LeRobot release `0.7.0` from PyPI, including training tools. Linux uses locked PyTorch
`2.11.0+cu128`; Mac uses native `2.11.0` and cannot run NVIDIA CUDA.

It does not install the control application or the SCS215 hardware plugin: training reads
datasets and runs policies only. The root hardware environment keeps its own lock and plugin.

The isolated environment includes the `smolvla` and `pi` extras. ACT uses the core policy
dependencies. The root hardware environment keeps its existing lock. Run
`python scripts/policy.py doctor` with this project to import all three policy families;
add `--require-cuda` on the GPU host.
See the [policy deployment guide](../../docs/policy/README.md) for frozen artifacts,
offline inference, data checks and training recipes. Imports do not verify model
weights, GPU performance or task success.

A new ACT model downloads the ResNet-18 backbone from `download.pytorch.org` once; a host
without that access needs the file in PyTorch's hub cache before training.

From the application repository root:

```sh
uv sync --locked --project environments/training
uv run --locked --project environments/training python scripts/check_training_env.py
```

On an NVIDIA host, add `--require-cuda`:

```sh
uv run --locked --project environments/training python scripts/check_training_env.py --require-cuda
```

A successful software-only check does not validate a GPU or training job.
The check rejects a Git or course-fork LeRobot, and a training environment that installed
the control application or the hardware plugin.
**macOS is the only supported platform**; the Windows training installer and
Conda adapter were removed on 2026-11-28. See [the macOS environment guide](../../docs/environments.md)
for installation, diagnostics, example training commands and acceptance scope.

Use `uv run --locked --project environments/training ...` for daily training
commands. CI and the guides retain `--no-sync` only after explicit
locked synchronization. See the [shared command policy](../../docs/environments.md#command-policy).
