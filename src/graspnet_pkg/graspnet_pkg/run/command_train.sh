#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" train.py --camera realsense --log_dir logs/log_rs --batch_size 2 --dataset_root /home/bbncf305/graspnet-baseline/data/graspnet
# CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" train.py --camera kinect --log_dir logs/log_kn --batch_size 2 --dataset_root /home/bbncf305/graspnet-baseline/data/graspnet
