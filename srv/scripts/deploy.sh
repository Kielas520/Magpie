#!/bin/bash
# ============================================================
# 本地 FP++ FoundationPose 服务部署脚本
# 用途: 在本机 srv conda 环境中管理 FP 姿态估计服务
# 端口: 5555 (ZMQ)
# 用法: bash srv/scripts/deploy.sh {check|start|stop|test|logs}
# ============================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SRV_ROOT="$(cd "$(dirname "$SCRIPT_DIR")" && pwd)"
CONDA_ENV="srv"
CONFIG_FILE="${SRV_ROOT}/config/foundation_pose.yaml"
PID_FILE="/tmp/fp_local.pid"
LOG_FILE="${SRV_ROOT}/fp_server.log"
PORT=5555

# ────────────────────────────────────────────
# 从 YAML 读取值
# ────────────────────────────────────────────
_yaml_val() {
    python3 -c "import yaml; c=yaml.safe_load(open('${CONFIG_FILE}')); print($1)" 2>/dev/null
}

# ────────────────────────────────────────────
# 检查函数
# ────────────────────────────────────────────

check_port() {
    echo "[Step 1] 检查端口 ${PORT} ..."
    if ss -tlnp 2>/dev/null | grep -q ":${PORT} "; then
        echo "  [WARN] 端口 ${PORT} 已被占用:"
        ss -tlnp | grep ":${PORT} "
        return 1
    fi
    echo "  [OK] 端口 ${PORT} 可用"
}

check_gpu() {
    echo "[Step 2] 检查 GPU ..."
    if ! nvidia-smi --query-gpu=index,name,memory.free --format=csv,noheader &>/dev/null; then
        echo "  [ERROR] GPU 不可用"
        return 1
    fi
    echo "  [OK] GPU 就绪"
    nvidia-smi --query-gpu=index,name,memory.free --format=csv,noheader 2>/dev/null
}

check_weights() {
    echo "[Step 3] 检查模型权重 ..."
    local REFINER=$(python3 -c "import yaml,os; c=yaml.safe_load(open('${CONFIG_FILE}')); print(os.path.expanduser(c['model']['refiner_weights']))" 2>/dev/null)
    local SCORER=$(python3 -c "import yaml,os; c=yaml.safe_load(open('${CONFIG_FILE}')); print(os.path.expanduser(c['model']['scorer_weights']))" 2>/dev/null)

    for pth in "${REFINER}/model_best.pth" "${SCORER}/model_best.pth"; do
        if [ -f "${pth}" ]; then
            echo "  [OK] ${pth} ($(du -h "${pth}" | cut -f1))"
        else
            echo "  [ERROR] 缺少 ${pth}"
            return 1
        fi
    done
}

check_deps() {
    echo "[Step 4] 检查 Python 依赖 ..."
    conda run -n ${CONDA_ENV} python -c "
import torch, zmq, trimesh, nvdiffrast
import pytorch3d, kornia
print('OK')
" 2>/dev/null || {
        echo "  [ERROR] 依赖缺失，请先在 srv 环境中安装"
        return 1
    }
    echo "  [OK] 依赖就绪"
}

do_check() {
    echo "============================================"
    echo " FP++ 本地服务 — 环境检查"
    echo "============================================"
    check_port   || exit 1
    check_gpu    || exit 1
    check_weights || exit 1
    check_deps   || exit 1
    echo ""
    echo "[OK] 所有检查通过，可以启动服务"
}

# ────────────────────────────────────────────
# 启动 / 停止 / 测试 / 日志
# ────────────────────────────────────────────

do_start() {
    do_check

    # 清理残留进程
    if [ -f "${PID_FILE}" ]; then
        OLD_PID=$(cat "${PID_FILE}")
        if kill -0 "${OLD_PID}" 2>/dev/null; then
            echo "[WARN] 检测到残留进程 PID=${OLD_PID}，先停止..."
            kill "${OLD_PID}" 2>/dev/null || true
            sleep 2
        fi
        rm -f "${PID_FILE}"
    fi

    # 通过端口杀残留
    local STALE_PID
    STALE_PID=$(ss -tlnp 2>/dev/null | grep ":${PORT} " | grep -oP 'pid=\K[0-9]+' || true)
    if [ -n "${STALE_PID}" ]; then
        echo "[WARN] 端口 ${PORT} 被 PID=${STALE_PID} 占用，清理中..."
        kill "${STALE_PID}" 2>/dev/null || true
        sleep 2
    fi

    echo ""
    echo "============================================"
    echo " 启动 FP++ FoundationPose 本地服务"
    echo " 端口:      ${PORT}"
    echo " 配置:      ${CONFIG_FILE}"
    echo " Conda 环境: ${CONDA_ENV}"
    echo "============================================"
    echo ""

    # 设置库路径 (torch libs, cuda libs)
    local CONDA_PREFIX="${HOME}/.conda/envs/${CONDA_ENV}"
    local TORCH_LIB="${CONDA_PREFIX}/lib/python3.11/site-packages/torch/lib"
    local CONDA_LIB="${CONDA_PREFIX}/lib"
    export LD_LIBRARY_PATH="${CONDA_LIB}:${TORCH_LIB}:${LD_LIBRARY_PATH}"

    cd "${SRV_ROOT}/.."
    nohup env LD_LIBRARY_PATH="${LD_LIBRARY_PATH}" \
        conda run -n ${CONDA_ENV} python -m srv.foundation_pose_server \
        --config "${CONFIG_FILE}" \
        </dev/null > "${LOG_FILE}" 2>&1 &

    PID=$!
    echo "${PID}" > "${PID_FILE}"
    echo "[OK] 服务已启动 (PID: ${PID})"
    echo "[INFO] 查看日志: tail -f ${LOG_FILE}"

    # 等待服务就绪
    echo -n "[INFO] 等待服务就绪"
    for i in $(seq 1 20); do
        if conda run -n ${CONDA_ENV} python -c "
import zmq, json
ctx = zmq.Context()
s = ctx.socket(zmq.REQ)
s.setsockopt(zmq.RCVTIMEO, 1000)
s.connect('tcp://localhost:${PORT}')
s.send_string(json.dumps({'cmd': 'ping'}))
resp = json.loads(s.recv_string())
assert resp.get('status') == 'ok', 'unexpected response'
" 2>/dev/null; then
            echo " [OK] (${i}s)"
            return 0
        fi
        echo -n "."
        sleep 2
    done
    echo ""
    echo "[WARN] 服务启动超时，请检查日志: tail -f ${LOG_FILE}"
}

do_stop() {
    echo "停止 FP++ FoundationPose 本地服务..."

    local stopped=0

    if [ -f "${PID_FILE}" ]; then
        PID=$(cat "${PID_FILE}")
        if kill "${PID}" 2>/dev/null; then
            echo "[OK] 已停止 PID=${PID}"
            stopped=1
        fi
        rm -f "${PID_FILE}"
    fi

    # 端口杀
    local PORT_PIDS
    PORT_PIDS=$(ss -tlnp 2>/dev/null | grep ":${PORT} " | grep -oP 'pid=\K[0-9]+' || true)
    if [ -n "${PORT_PIDS}" ]; then
        for p in ${PORT_PIDS}; do
            kill "$p" 2>/dev/null && echo "[OK] 已停止端口占用 PID=$p"
        done
        stopped=1
    fi

    if [ ${stopped} -eq 0 ]; then
        echo "[INFO] 无运行中的 FP 服务"
    fi
}

do_test() {
    echo "测试 FP++ FoundationPose 本地服务..."
    conda run -n ${CONDA_ENV} python -c "
import zmq, json
ctx = zmq.Context()
s = ctx.socket(zmq.REQ)
s.setsockopt(zmq.RCVTIMEO, 3000)
s.connect('tcp://localhost:${PORT}')
s.send_string(json.dumps({'cmd': 'ping'}))
resp = json.loads(s.recv_string())
print('response:', json.dumps(resp, indent=2))
assert resp['status'] == 'ok', 'ping FAILED'
print('')
print('[OK] ping 成功，服务正常运行')
"
}

do_logs() {
    if [ -f "${LOG_FILE}" ]; then
        tail -f "${LOG_FILE}"
    else
        echo "[INFO] 日志文件尚不存在: ${LOG_FILE}"
    fi
}

# ────────────────────────────────────────────
# 主入口
# ────────────────────────────────────────────

case "${1:-start}" in
    check) do_check ;;
    start) do_start ;;
    stop)  do_stop ;;
    test)  do_test ;;
    logs)  do_logs ;;
    *)
        echo "用法: $0 {check|start|stop|test|logs}"
        echo ""
        echo "  check  - 检查端口/GPU/权重/依赖 (不启动)"
        echo "  start  - 检查并启动服务"
        echo "  stop   - 停止服务"
        echo "  test   - 冒烟测试 (ZMQ ping)"
        echo "  logs   - 查看服务日志 (tail -f)"
        exit 1
        ;;
esac
