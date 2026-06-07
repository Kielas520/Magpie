#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" test.py --dump_dir logs/dump_rs --checkpoint_path logs/log_rs/checkpoint.tar --camera realsense --dataset_root /home/bbncf305/graspnet-baseline/data/graspnet
# CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" test.py --dump_dir logs/dump_kn --checkpoint_path logs/log_kn/checkpoint.tar --camera kinect --dataset_root /home/bbncf305/graspnet-baseline/data/graspnet
