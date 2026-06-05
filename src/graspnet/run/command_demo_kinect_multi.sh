#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

# Kinect 多物体抓取演示脚本（推荐入口）。
#
# 前置：conda + graspnet-baseline（脚本会自动 conda activate；CONDA_ENV_NAME 可覆盖）。
#
# 功能：
# - 在单帧 Kinect 点云上输出"每个物体（聚类）"的最佳抓取位姿
# - Open3D 显示每个物体多个候选抓取
# - 每个物体最佳抓取框为红色，其余候选用该物体专属颜色
#
# 关键参数建议：
# - 若一个物体被拆成多个簇：增大 --cluster_dist（如 0.12）
# - 若多个相邻物体被合并：减小 --cluster_dist（如 0.07）
# - 若画面太乱：减小 --per_object_topk（如 8）

CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" run/demo_kinect_multi_object.py \
  --checkpoint_path checkpoint-kn.tar \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --collision_thresh 0 \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 266,352,1027,697 \
  --dewarp \
  --cluster_dist 0.117 \
  --cluster_candidates 300 \
  --cluster_min_size 1 \
  --per_object_topk 10 \
  --best_non_collision_first \
  --best_collision_thresh 0.01 \
  --max_objects 10 \
  --dump_dir logs/dump_live_kinect_multi \
  --frame_id 0
