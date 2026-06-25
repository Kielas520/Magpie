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

# 4. 低延迟 DDS (CycloneDDS)
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/Magpie/cyclonedds_lowlatency.xml"

# 4.1 写入 bashrc（永久生效）
if ! grep -q "RMW_IMPLEMENTATION" "$HOME/.bashrc" 2>/dev/null; then
    cat >> "$HOME/.bashrc" << 'ENVEOF'

# === Magpie: CycloneDDS 低延迟 + conda openssl 修复 ===
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/Magpie/cyclonedds_lowlatency.xml"
if [ -d "$HOME/miniconda3/envs/kielas/lib" ]; then
    export LD_LIBRARY_PATH="$HOME/miniconda3/envs/kielas/lib:$LD_LIBRARY_PATH"
fi
# === 可删除本块，需要先: sudo apt install ros-humble-rmw-cyclonedds-cpp ===
ENVEOF
    echo ">>> 已将环境变量写入 ~/.bashrc，下次新终端自动生效"
fi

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
