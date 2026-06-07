#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

DATASET_ROOT="${DATASET_ROOT:-/home/bbncf305/graspnet-baseline/data/graspnet}"
DUMP_DIR="${DUMP_DIR:-logs/dump_rs_pretrained}"
SCENE="${SCENE:-100}"
CAMERA="${CAMERA:-realsense}"
FRAME="${FRAME:-0}"
TOPK="${TOPK:-50}"
NO_VIS="${NO_VIS:-0}"

EXTRA_ARGS=()
if [[ "${NO_VIS}" == "1" ]]; then
  EXTRA_ARGS+=(--no_vis)
fi

"${CONDA_PREFIX}/bin/python" tools/vis_dump_frame.py \
  --dataset_root "${DATASET_ROOT}" \
  --dump_dir "${DUMP_DIR}" \
  --scene "${SCENE}" \
  --camera "${CAMERA}" \
  --frame "${FRAME}" \
  --topk "${TOPK}" \
  "${EXTRA_ARGS[@]}"
