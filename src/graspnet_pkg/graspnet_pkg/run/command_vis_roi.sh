#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

python tools/vis_roi.py
