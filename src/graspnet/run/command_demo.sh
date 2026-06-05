#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

# Official demo from doc/example_data using Kinect pretrained weights.
# Download checkpoint-kn.tar first if missing.
CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" run/demo.py --checkpoint_path checkpoint-kn.tar
