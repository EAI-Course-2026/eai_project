#!/usr/bin/env bash
# AutoDL GPU setup for M1/M2 LIBERO-Object paired ablations (minimal vs rua).
# Creates an isolated simulation virtualenv under environments/simulation/.venv
# without touching the root macOS control lockfile.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM_DIR="${ROOT_DIR}/environments/simulation"
VENV_DIR="${SIM_DIR}/.venv"

mkdir -p "${SIM_DIR}"

echo "[1/4] Creating isolated Python 3.12 simulation virtualenv at ${VENV_DIR}"
uv venv --python 3.12 "${VENV_DIR}"

echo "[2/4] Installing MuJoCo, robosuite, LIBERO, and lightweight agent runtime deps"
uv pip install --python "${VENV_DIR}/bin/python" \
  "numpy<2" \
  "opencv-python-headless" \
  "mujoco>=3.1" \
  "robosuite==1.4.1" \
  "bddl" \
  "easydict" \
  "h5py" \
  "openai" \
  "pydantic" \
  "python-dotenv" \
  "jsonschema"

if [[ ! -d "${SIM_DIR}/LIBERO" ]]; then
  echo "[3/4] Cloning LIBERO into ${SIM_DIR}/LIBERO"
  git clone --depth 1 https://github.com/Lifelong-Robot-Learning/LIBERO.git "${SIM_DIR}/LIBERO"
fi
uv pip install --python "${VENV_DIR}/bin/python" --no-deps -e "${SIM_DIR}/LIBERO"

echo "[4/4] Verifying headless EGL rendering and libero_object import"
MUJOCO_GL=egl PYTHONPATH="${ROOT_DIR}/src" "${VENV_DIR}/bin/python" -c '
from libero.libero import benchmark
bench = benchmark.get_benchmark_dict()["libero_object"]()
print(f"OK: libero_object loaded with {bench.n_tasks} tasks; task[0]={bench.get_task(0).language!r}")
'

cat <<'EOF'

Setup complete. Next steps on AutoDL (RTX 4090):
1. Start SAM 3 HTTP perception server in its own isolated venv on port 8100:
   PYTHONPATH=src <sam3-venv>/bin/python -m eai_robot.perception.server \
     --backend sam3 --device cuda --port 8100

2. Export DEEPSEEK_API_KEY and create configs/agent/deepseek.local.toml (no secret inside).

3. Run M1 2x2 smoke test (with SAM 3 endpoint):
   MUJOCO_GL=egl PYTHONPATH=src environments/simulation/.venv/bin/python \
     -m eai_robot.harness.eval.libero_runner \
     --suite libero_object --tasks 0,1 --init-states 0,1 \
     --profiles minimal,rua \
     --perception-endpoint http://127.0.0.1:8100 \
     --provider-config configs/agent/deepseek.local.toml \
     --output-dir outputs/eval/libero_object_smoke

4. Run M2 full 50-episode/group ablation (10 tasks x 5 init states):
   MUJOCO_GL=egl PYTHONPATH=src environments/simulation/.venv/bin/python \
     -m eai_robot.harness.eval.libero_runner \
     --suite libero_object --tasks all --init-states 0,1,2,3,4 \
     --profiles minimal,rua \
     --perception-endpoint http://127.0.0.1:8100 \
     --provider-config configs/agent/deepseek.local.toml \
     --output-dir outputs/eval/libero_object_full
EOF
