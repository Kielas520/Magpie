#!/usr/bin/env bash
# GraspNet Baseline 环境一键配置脚本（Kinect 版）
# 用法: bash setup_env.sh
# 可重入: 已安装的步骤会自动跳过
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_ENV_NAME="${CONDA_ENV_NAME:-graspnet-baseline}"
PIP_MIRROR="https://pypi.tuna.tsinghua.edu.cn/simple"

# ---------- 0. conda 环境 ----------
if ! command -v conda >/dev/null 2>&1; then
  echo "错误: 未找到 conda，请先安装 Miniconda。"
  exit 1
fi
eval "$(conda shell.bash hook)"

if conda env list | awk '{print $1}' | grep -qx "${CONDA_ENV_NAME}"; then
  echo "[SKIP] conda 环境已存在: ${CONDA_ENV_NAME}"
else
  echo "[STEP] 创建 conda 环境..."
  conda create -n "${CONDA_ENV_NAME}" python=3.10 -y
fi
conda activate "${CONDA_ENV_NAME}"
CONDA_PREFIX="${CONDA_PREFIX}"

# ---------- 1. 检查 PyTorch ----------
if "${CONDA_PREFIX}/bin/python" -c "import torch; print(torch.__version__)" 2>/dev/null; then
  echo "[SKIP] PyTorch 已安装"
else
  echo "[STEP] 安装 PyTorch 2.5.1 + CUDA 12.1 (conda 清华源)..."
  conda install -n "${CONDA_ENV_NAME}" \
    pytorch==2.5.1 torchvision==0.20.1 pytorch-cuda=12.1 \
    -c https://mirrors.tuna.tsinghua.edu.cn/anaconda/cloud/pytorch \
    -c nvidia -y
fi

# ---------- 2. pip 依赖 ----------
echo "[STEP] 安装 pip 依赖..."
"${CONDA_PREFIX}/bin/python" -m pip install --upgrade pip -i "${PIP_MIRROR}" --quiet
"${CONDA_PREFIX}/bin/python" -m pip install -r "${SCRIPT_DIR}/requirements.txt" \
  -i "${PIP_MIRROR}" --trusted-host pypi.tuna.tsinghua.edu.cn

# nvidia CCCL 头文件（编译 CUDA 扩展需要）
"${CONDA_PREFIX}/bin/python" -m pip install nvidia-cuda-cccl-cu12 \
  -i "${PIP_MIRROR}" --trusted-host pypi.tuna.tsinghua.edu.cn --quiet || true

# ---------- 3. CUDA nvcc 12.1 ----------
if [[ ! -x "${CONDA_PREFIX}/bin/nvcc" ]]; then
  echo "[STEP] 安装 cuda-nvcc=12.1..."
  conda install -n "${CONDA_ENV_NAME}" cuda-nvcc=12.1 -c nvidia -y
fi

# ---------- 4. conda GCC 9.5（兼容 PyTorch 2.5 C++ 头文件）----------
CONDA_GXX="${CONDA_PREFIX}/bin/x86_64-conda-linux-gnu-g++"
if [[ ! -x "${CONDA_GXX}" ]]; then
  echo "[STEP] 安装 GCC 9.5 (conda-forge)..."
  conda install -n "${CONDA_ENV_NAME}" gxx_linux-64=9.5.0 -c conda-forge -y
fi

# ---------- 5. libcudart 符号链接 ----------
SITE="$("${CONDA_PREFIX}/bin/python" -c 'import site; print(site.getsitepackages()[0])')"
CUDART_LIB="${SITE}/nvidia/cuda_runtime/lib"
if [[ -f "${CUDART_LIB}/libcudart.so.12" ]] && [[ ! -f "${CUDART_LIB}/libcudart.so" ]]; then
  echo "[STEP] 创建 libcudart.so 符号链接..."
  ln -sf "${CUDART_LIB}/libcudart.so.12" "${CUDART_LIB}/libcudart.so"
fi
if [[ -f "${CUDART_LIB}/libcudart.so.12" ]] && [[ ! -f "${CONDA_PREFIX}/lib/libcudart.so" ]]; then
  ln -sf "${CUDART_LIB}/libcudart.so.12" "${CONDA_PREFIX}/lib/libcudart.so"
fi

# ---------- 6. 编译 CUDA 扩展 ----------
setup_cuda_env() {
  export CUDA_HOME="${CONDA_PREFIX}"
  export PATH="${CONDA_PREFIX}/bin:${PATH}"
  export CC="${CONDA_PREFIX}/bin/x86_64-conda-linux-gnu-gcc"
  export CXX="${CONDA_PREFIX}/bin/x86_64-conda-linux-gnu-g++"
  # 排除 cuda_cccl 的 libcxx 子目录（与系统 GCC 头文件冲突）
  export CPATH="$(find "${SITE}/nvidia" -type d -name include ! -path '*/libcxx/*' | tr '\n' ':')${CPATH:-}"
  export LIBRARY_PATH="$(find "${SITE}/nvidia" -type d -name lib ! -path '*/libcxx/*' | tr '\n' ':')${LIBRARY_PATH:-}"
  export LD_LIBRARY_PATH="$(find "${SITE}/nvidia" -type d -name lib ! -path '*/libcxx/*' | tr '\n' ':')${LD_LIBRARY_PATH:-}"
}

if "${CONDA_PREFIX}/bin/python" -c "import pointnet2._ext" 2>/dev/null; then
  echo "[SKIP] pointnet2 已编译"
else
  echo "[STEP] 编译 pointnet2 CUDA 扩展..."
  setup_cuda_env
  (cd "${SCRIPT_DIR}/pointnet2" && "${CONDA_PREFIX}/bin/python" setup.py install)
fi

if "${CONDA_PREFIX}/bin/python" -c "import knn_pytorch.knn_pytorch" 2>/dev/null; then
  echo "[SKIP] knn 已编译"
else
  echo "[STEP] 编译 knn CUDA 扩展..."
  setup_cuda_env
  (cd "${SCRIPT_DIR}/knn" && "${CONDA_PREFIX}/bin/python" setup.py install)
fi

# ---------- 7. graspnetAPI（非 editable，避免 finder 兼容问题）----------
if "${CONDA_PREFIX}/bin/python" -c "from graspnetAPI import GraspGroup" 2>/dev/null; then
  echo "[SKIP] graspnetAPI 已安装"
else
  echo "[STEP] 安装 graspnetAPI..."
  "${CONDA_PREFIX}/bin/python" -m pip install "${SCRIPT_DIR}/graspnetAPI" \
    -i "${PIP_MIRROR}" --trusted-host pypi.tuna.tsinghua.edu.cn
fi

# ---------- 8. 兼容性补丁 ----------
if grep -q 'from torch._six import container_abcs' "${SCRIPT_DIR}/dataset/graspnet_dataset.py" 2>/dev/null; then
  echo "[STEP] 修补 dataset/graspnet_dataset.py (torch._six)..."
  sed -i 's/from torch._six import container_abcs/import collections.abc as container_abcs/' \
    "${SCRIPT_DIR}/dataset/graspnet_dataset.py"
fi

# ---------- 验证 ----------
echo ""
echo "===== 验证 ====="
"${CONDA_PREFIX}/bin/python" -c "
import torch
import pointnet2._ext
import knn_pytorch.knn_pytorch
from graspnetAPI import GraspGroup
print(f'  torch: {torch.__version__}, CUDA: {torch.cuda.is_available()}')
print(f'  pointnet2._ext: OK')
print(f'  knn_pytorch: OK')
print(f'  graspnetAPI: OK')
print(f'  nvcc: $(nvcc --version 2>/dev/null | tail -1)')
" 2>&1

echo ""
echo "===== 完成 ====="
echo "激活环境: conda activate ${CONDA_ENV_NAME}"
echo ""
echo "启动 Demo:"
echo "  CUDA_VISIBLE_DEVICES=0 python demo_kinect_azure.py \\"
echo "    --checkpoint_path checkpoint-kn.tar \\"
echo "    --serial 000008613612 \\"
echo "    --aligned --depth_mode nfov_unbinned --color_resolution 720p --fps 30 \\"
echo "    --roi 411,230,851,565 --topk 10"
