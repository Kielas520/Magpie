#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."
# shellcheck source=scripts/activate_graspnet_conda.sh
source scripts/activate_graspnet_conda.sh

# Real-time GraspNet 推理 + 2D/3D 可视化演示
#
# 前置条件：
# 1) checkpoint-kn.tar 在项目根目录
# 2) Azure Kinect Sensor SDK(libk4a) + pyk4a 已安装
# 3) 设备序列号与 --serial 一致
# 4) conda 环境已配置（脚本自动激活 graspnet-baseline）
#
# 运行时行为：
# - 持续采集帧，逐帧推理，2D + 3D 窗口同步更新
# - 按 'q' 键退出
#
# 参数说明：
# - topk_3d=10：3D 窗口显示前 10 个抓取候选（红色=最优，绿色=其余）
# - topk_2d=1：2D 图像叠加 1 个最优抓取矩形框
# - collision_thresh=0：优先验证连续推理链路，默认关闭碰撞过滤
# - roi=300,160,980,620：1280x720 居中工作区

CUDA_VISIBLE_DEVICES=0 "${CONDA_PREFIX}/bin/python" run/demo_realtime.py \
  --checkpoint_path checkpoint-kn.tar \
  --camera kinect \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --collision_thresh 0 \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 404,232,881,539 \
  --topk_3d 10 \
  --topk_2d 1
