#!/bin/bash
# Magpie 一键启动/部署脚本
# Usage: ./deploy.sh [tracking_test|full]

set -e

MODE="${1:-tracking_test}"

# 1. 激活 conda 环境
if [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]; then
    source "$HOME/miniconda3/etc/profile.d/conda.sh"
    conda activate kielas 2>/dev/null || true
fi

# 2. Source ROS 2 + Magpie 工作空间
source /opt/ros/humble/setup.bash
source "$HOME/Magpie/install/setup.bash"

# 3. 修复 conda openssl 冲突
if [ -d "$HOME/miniconda3/envs/kielas/lib" ]; then
    export LD_LIBRARY_PATH="$HOME/miniconda3/envs/kielas/lib:$LD_LIBRARY_PATH"
fi

# 4. 低延迟 DDS (已禁用: CycloneDDS 绑定 lo 导致 UR 臂网络通信断开)

# 5. 启动
case "$MODE" in
    full)
        echo "=== 启动完整管线 ==="
        ros2 launch magpie_bringup full_pipeline_ur5.launch.py "$@"
        ;;
    tracking_test)
        echo "=== 启动跟踪测试管线 ==="
        ros2 launch magpie_bringup tracking_test_ur5.launch.py
        ;;
    *)
        echo "Usage: ./deploy.sh [tracking_test|full]"
        exit 1
        ;;
esac
