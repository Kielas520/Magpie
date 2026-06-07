#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

# Kinect 单物体/通用抓取演示脚本（推荐入口）。
#
# 前置条件：
# 1) checkpoint-kn.tar 在项目根目录
# 2) Azure Kinect Sensor SDK(libk4a) + pyk4a 已安装
# 3) 设备序列号与 --serial 一致
# 4) 已安装 conda；脚本会激活 graspnet-baseline（可用 CONDA_ENV_NAME 覆盖；已在正确环境则跳过）
#
# 参数说明：
# - collision_thresh=0：优先验证采集与推理链路，避免候选被过滤光
# - 720p + nfov_unbinned + 30fps：当前机器实测稳定组合
# - roi=240,120,1040,630：1280x720 下居中工作区，减少边缘误检
# - topk=10：Open3D 显示前 10 个候选（其中 Top-1 红色）

CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" run/demo_kinect_azure.py \
  --checkpoint_path checkpoint-kn.tar \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --collision_thresh 0 \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 334,110,886,495 \
  --topk 10 \
  --dump_dir logs/dump_live_kinect \
  --frame_id 0
