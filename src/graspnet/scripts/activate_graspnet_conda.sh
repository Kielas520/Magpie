#!/usr/bin/env bash
# 为 run/command_*.sh 激活 GraspNet 默认 conda 环境。
#
# 用法（在其它 bash 脚本内 source）：
#   cd "$(dirname "${BASH_SOURCE[0]}")/.."
#   # shellcheck source=scripts/activate_graspnet_conda.sh
#   source scripts/activate_graspnet_conda.sh
#
# CONDA_ENV_NAME 默认为 graspnet-baseline（与 scripts/reproduce_graspnet_baseline_env.sh 一致）。

CONDA_ENV_NAME="${CONDA_ENV_NAME:-graspnet-baseline}"

if [[ -n "${CONDA_PREFIX:-}" ]] && [[ "$(basename "${CONDA_PREFIX}")" == "${CONDA_ENV_NAME}" ]]; then
  :
elif command -v conda >/dev/null 2>&1; then
  eval "$(conda shell.bash hook)"
  conda activate "${CONDA_ENV_NAME}"
else
  echo "错误: 未找到 conda，且当前不在 ${CONDA_ENV_NAME}。请先执行: conda activate ${CONDA_ENV_NAME}" >&2
  if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    exit 1
  fi
  return 1
fi
