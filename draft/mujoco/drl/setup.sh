#!/usr/bin/env bash
# Creates rl_arm/.venv (CPU-only PyTorch) and fetches the official ElRobot URDF.
set -euo pipefail
cd -- "$(dirname -- "$0")"
python3 -m venv --without-pip .venv
[[ -f .pip.pyz ]] || curl --fail --location https://bootstrap.pypa.io/pip/pip.pyz -o .pip.pyz
.venv/bin/python .pip.pyz install --index-url https://download.pytorch.org/whl/cpu torch==2.8.0
.venv/bin/python .pip.pyz install -r requirements.txt
# Same official ElRobot revision as arm_control/setup.sh (URDF + STL meshes only).
if [[ ! -d .sdk/.git ]]; then
  git init -q .sdk
  git -C .sdk remote add origin https://github.com/norma-core/norma-core.git
fi
git -C .sdk sparse-checkout set hardware/elrobot/simulation
git -C .sdk fetch -q --depth 1 --filter=blob:none origin 6b494f77fac366a878ae71222458b196f8400dee
git -C .sdk checkout -q --detach FETCH_HEAD
.venv/bin/python -c "import torch, mujoco, stable_baselines3; print('ok torch', torch.__version__, 'mujoco', mujoco.__version__, 'sb3', stable_baselines3.__version__)"
