# wsh_fdt_client

用于分布式 FoundationPose：本机连接摄像头采集 RGB-D，局域网主机执行推理。

## 目录

- `remote_client.py`：与现有服务端协议兼容的通信封装（`init/update/release`）。
- `run_client.py`：采集 + 远程推理主循环。

## 运行前提

- 本机可访问 Orbbec 相机（`pyorbbecsdk` 正常）。
- 服务端已启动并监听 ZeroMQ 地址（如 `tcp://0.0.0.0:5555`）。
- 客户端到服务端网络可达（同局域网，端口放行）。

## 启动示例

在项目根目录执行：

```bash
python scripts/wsh_fdt_client/run_client.py \
  --server tcp://192.168.1.100:5555 \
  --prompt yellow \
  --mesh /home/oscar/fdt_client/tmp/scaled_mesh.obj \
  --device-index 0 \
  --show
```

## 常用参数

- `--server`：服务端地址，默认 `tcp://127.0.0.1:5555`。
- `--prompt`：初始化文本提示词（必填）。
- `--mesh`：mesh 文件路径（必填）。
- `--device-index`：摄像头索引，默认 `0`。
- `--show`：打开可视化窗口，按 `q` 或 `ESC` 退出。
- `--timeout-ms`：网络收发超时，默认 `5000`。

## 联调检查清单

1. 客户端日志出现“连接服务端”和 `Session ID`。
2. 首帧后日志出现“初始化成功”。
3. 运行中无连续 `update` 错误，窗口有 3D 框（启用 `--show` 时）。
4. 退出时日志出现“远程会话已释放”。
