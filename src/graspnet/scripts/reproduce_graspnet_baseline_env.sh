#!/usr/bin/env bash
# GraspNet Baseline：在新主机上复现 Conda + PyTorch + 依赖 + 扩展编译
# 用法：
#   bash scripts/reproduce_graspnet_baseline_env.sh
# 可选环境变量：
#   CONDA_ENV_NAME   默认 graspnet-baseline
#   SKIP_CONDA_CREATE 设为 1 则跳过 conda create（仅安装 pip/编译）
#   SKIP_BUILD_EXT     设为 1 则跳过 pointnet2/knn 编译
set -euo pipefail

CONDA_ENV_NAME="${CONDA_ENV_NAME:-graspnet-baseline}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

# ---------- 可修改：镜像与 wheel 版本（须与 Python 标签 cp310 一致）----------
PYTORCH_WHEEL_TORCH='https://mirrors.aliyun.com/pytorch-wheels/cu121/torch-2.5.1%2Bcu121-cp310-cp310-linux_x86_64.whl'
PYTORCH_WHEEL_TORCHVISION='https://mirrors.aliyun.com/pytorch-wheels/cu121/torchvision-0.20.1%2Bcu121-cp310-cp310-linux_x86_64.whl'
PIP_INDEX='https://pypi.tuna.tsinghua.edu.cn/simple'

# ---------- Conda ----------
if ! command -v conda >/dev/null 2>&1; then
  echo "错误: 未找到 conda，请先安装 Miniconda/Anaconda 并初始化 shell。"
  exit 1
fi

eval "$(conda shell.bash hook)"

if [[ "${SKIP_CONDA_CREATE:-0}" != "1" ]]; then
  if conda env list | awk '{print $1}' | grep -qx "${CONDA_ENV_NAME}"; then
    echo "Conda 环境已存在: ${CONDA_ENV_NAME}"
  else
    conda create -n "${CONDA_ENV_NAME}" python=3.10 -y
  fi
fi

conda activate "${CONDA_ENV_NAME}"

# ---------- PyTorch（阿里云直链 + 清华 PyPI）----------
"${CONDA_PREFIX}/bin/python" -m pip install --upgrade pip
"${CONDA_PREFIX}/bin/python" -m pip install \
  "${PYTORCH_WHEEL_TORCH}" "${PYTORCH_WHEEL_TORCHVISION}" \
  -i "${PIP_INDEX}" \
  --trusted-host mirrors.aliyun.com \
  --trusted-host pypi.tuna.tsinghua.edu.cn \
  --timeout 600 --retries 15 --resume-retries 50

# ---------- 依赖 ----------
"${CONDA_PREFIX}/bin/python" -m pip install -r "${REPO_ROOT}/requirements.txt" \
  -i "${PIP_INDEX}" --trusted-host pypi.tuna.tsinghua.edu.cn
"${CONDA_PREFIX}/bin/python" -m pip install tensorboard \
  -i "${PIP_INDEX}" --trusted-host pypi.tuna.tsinghua.edu.cn

# CUDA 编译辅助（pip 头文件）
"${CONDA_PREFIX}/bin/python" -m pip install nvidia-cuda-cccl-cu12 \
  -i "${PIP_INDEX}" --trusted-host pypi.tuna.tsinghua.edu.cn || true

# ---------- nvcc：优先 conda；失败则提示手动安装本地包 ----------
if [[ ! -x "${CONDA_PREFIX}/bin/nvcc" ]]; then
  if conda install -n "${CONDA_ENV_NAME}" cuda-nvcc=12.1 -c nvidia -y; then
    :
  else
    echo "警告: conda 安装 cuda-nvcc 失败。可手动下载后执行:"
    echo "  curl -L -o /tmp/cuda-nvcc-12.1.105-0.tar.bz2 https://conda.anaconda.org/nvidia/linux-64/cuda-nvcc-12.1.105-0.tar.bz2"
    echo "  conda install -n ${CONDA_ENV_NAME} -y /tmp/cuda-nvcc-12.1.105-0.tar.bz2"
    exit 1
  fi
fi

# libcudart 链接名（部分链接器找 -lcudart）
SITE_PACKAGES="$("${CONDA_PREFIX}/bin/python" -c 'import site; print(site.getsitepackages()[0])')"
CUDART_DIR="${SITE_PACKAGES}/nvidia/cuda_runtime/lib"
if [[ -f "${CUDART_DIR}/libcudart.so.12" ]]; then
  ln -sf "${CUDART_DIR}/libcudart.so.12" "${CUDART_DIR}/libcudart.so" || true
  ln -sf "${CUDART_DIR}/libcudart.so.12" "${CONDA_PREFIX}/lib/libcudart.so" || true
fi

# ---------- 兼容性：graspnet_dataset.py ----------
if grep -q 'from torch._six import container_abcs' "${REPO_ROOT}/dataset/graspnet_dataset.py" 2>/dev/null; then
  sed -i 's/from torch._six import container_abcs/import collections.abc as container_abcs/' \
    "${REPO_ROOT}/dataset/graspnet_dataset.py"
  echo "已修补 dataset/graspnet_dataset.py (torch._six)"
fi

# ---------- graspnetAPI ----------
API_DIR="${REPO_ROOT}/graspnetAPI"
if [[ ! -d "${API_DIR}/.git" ]]; then
  git clone https://github.com/graspnet/graspnetAPI.git "${API_DIR}"
fi
if [[ -f "${API_DIR}/setup.py" ]]; then
  sed -i "s/'sklearn'/'scikit-learn'/" "${API_DIR}/setup.py"
  sed -i "s/numpy==1.23.4/numpy==1.23.0/" "${API_DIR}/setup.py"
fi
"${CONDA_PREFIX}/bin/python" -m pip install "${API_DIR}" \
  -i "${PIP_INDEX}" --trusted-host pypi.tuna.tsinghua.edu.cn

# ---------- 编译扩展 ----------
if [[ "${SKIP_BUILD_EXT:-0}" != "1" ]]; then
  INCLUDES="$("${CONDA_PREFIX}/bin/python" -c "import os,site,glob; sp=site.getsitepackages()[0]; print(':'.join(sorted([p for p in glob.glob(os.path.join(sp,'nvidia','*','include')) if os.path.isdir(p)])))")"
  LIBS="$("${CONDA_PREFIX}/bin/python" -c "import os,site,glob; sp=site.getsitepackages()[0]; print(':'.join(sorted([p for p in glob.glob(os.path.join(sp,'nvidia','*','lib')) if os.path.isdir(p)])))")"
  export CUDA_HOME="${CONDA_PREFIX}"
  export PATH="${CONDA_PREFIX}/bin:${PATH}"
  export CPATH="${INCLUDES}${CPATH:+:}${CPATH:-}"
  export LIBRARY_PATH="${LIBS}${LIBRARY_PATH:+:}${LIBRARY_PATH:-}"
  export LD_LIBRARY_PATH="${LIBS}:${CONDA_PREFIX}/lib${LD_LIBRARY_PATH:+:}${LD_LIBRARY_PATH:-}"

  (cd "${REPO_ROOT}/pointnet2" && "${CONDA_PREFIX}/bin/python" setup.py install)
  (cd "${REPO_ROOT}/knn" && "${CONDA_PREFIX}/bin/python" setup.py install)
fi

echo "完成。请执行: conda activate ${CONDA_ENV_NAME}"
echo "验证: python3 -c \"import torch, pointnet2._ext, knn_pytorch.knn_pytorch; print(torch.__version__)\""
echo "测试(预训练): mkdir -p logs/dump_rs_pretrained && CUDA_VISIBLE_DEVICES=0 python3 test.py --dump_dir logs/dump_rs_pretrained --checkpoint_path checkpoint-rs.tar --camera realsense --dataset_root /home/bbncf305/graspnet-baseline/data/graspnet"
echo "单帧可视化(命令脚本): bash command_vis_dump.sh"
echo "仅打印位姿(命令脚本): NO_VIS=1 bash command_vis_dump.sh"
echo "指定帧示例: SCENE=103 FRAME=25 TOPK=30 NO_VIS=1 bash command_vis_dump.sh"
