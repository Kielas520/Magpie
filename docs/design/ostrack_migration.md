# OSTrack 迁移设计文档

将 `tracking_pkg` 的视觉跟踪算法从 OpenCV CSRT 替换为 OSTrack (ECCV 2022)，解决 CSRT 跟丢/跟错问题。

## 动机

CSRT 是 2018 年的判别式相关滤波算法，在以下场景表现差：

- 物体快速移动或旋转
- 遮挡、光照变化
- 相似物体干扰（跟错目标）

OSTrack 是基于 ViT Transformer 的单流跟踪框架，端到端联合学习特征与关系建模，GOT-10k AO 73.7，远超 CSRT 的约 50 AO。

详见 [CSRT 跟踪问题分析](../trouble/csrt_tracking_issues.md)。

## 核心设计原则

- **最小改动**：适配器封装 OSTrack 为 cv2 兼容接口，`local_tracking_node.py` 仅改 3 行
- **本地推理**：OSTrack 模型与 Magpie 在同一台机器运行（GPU），不引入额外网络通信
- **接口兼容**：封装后的 API 与 `cv2.Tracker` 一致 (`init`/`update`)，无需改动追踪逻辑

## 数据流（迁移后）

```
Camera (Azure Kinect, 30fps BGR)
  → /camera/color/image_raw
  → local_tracking_node
      ├── OSTrackAdapter.init(frame_bgr, bbox)     # BGR→RGB 转换后调 OSTrack.initialize
      └── OSTrackAdapter.update(frame_bgr)          # BGR→RGB 转换后调 OSTrack.track
  → /tracking/result (TrackingResult)
  → (下游不变)
```

## 改动清单

### 1. 新建 `core/ostrack_tracker.py` — OSTrack 适配器

```
tracking_pkg/
  tracking_pkg/
    core/
      __init__.py
      ostrack_tracker.py    ← 新增
    local_tracking_node.py  ← 修改
```

适配器封装 OSTrack 为 `cv2.Tracker` 风格接口：

```python
class OSTrackAdapter:
    def __init__(self, config: str, checkpoint: str, device: str = 'cuda'):
        # 加载 build_ostrack(params.cfg) + 权重
        # 初始化 Preprocessor, hann window
        ...

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        """等价于 cv2.Tracker.init(). bbox 格式 (x, y, w, h)."""
        # BGR → RGB
        # 调 tracker.initialize(rgb_image, {'init_bbox': list(bbox)})
        ...

    def update(self, frame_bgr: np.ndarray) -> tuple[bool, list | None]:
        """等价于 cv2.Tracker.update(). 返回 (success, [x, y, w, h])."""
        # BGR → RGB
        # out = tracker.track(rgb_image)
        # return (True, out['target_bbox']) or (False, None) on error
        ...
```

**内部关键处理**：
- 色彩空间转换：`cv2.COLOR_BGR2RGB`（OSTrack 使用 RGB）
- 出错时 `update` 返回 `(False, None)`，与 CSRT 失败行为一致
- 模型仅加载一次（`__init__` 中），`init` 只做首帧模板提取

### 2. 修改 `local_tracking_node.py`（3 行）

```diff
- if hasattr(cv2, 'legacy') and hasattr(cv2.legacy, 'TrackerCSRT_create'):
-     tracker = cv2.legacy.TrackerCSRT_create()
- else:
-     tracker = cv2.TrackerCSRT_create()
+ from tracking_pkg.core.ostrack_tracker import OSTrackAdapter
+ tracker = OSTrackAdapter(
+     config=self.ostrack_config,
+     checkpoint=self.ostrack_checkpoint,
+     device=self.ostrack_device,
+ )
```

同时改日志（第 49 行）: `"local CSRT"` → `"local OSTrack"`。

### 3. 修改 `config/tracking.yaml` — 新增 OSTrack 参数

```yaml
/tracking_node:
  ros__parameters:
    update_rate: 30.0
    ostrack_config: "vitb_256_mae_ce_32x4_ep300"
    ostrack_checkpoint: "/path/to/OSTrack_ep0300.pth"
    ostrack_device: "cuda"
```

### 4. 修改 `setup.py` — 依赖

无需改 entry_points（`local_tracking_node` 名称不变）。

### 不改动的文件

| 文件 | 原因 |
|------|------|
| `remote_tracking_node.py` | 保留备用 |
| 3 个 launch 文件 | executable 名不变 |
| `magpie_interfaces/*` | TrackingResult 接口不变 |
| `object_pose_pkg` / `kalman_predictor` / `global_planner` | 下游消费者无感知 |

## OSTrack API 对照

| | OpenCV CSRT | OSTrack (封装前) | OSTrackAdapter (封装后) |
|---|---|---|---|
| 初始化 | `tracker.init(bgr_img, (x,y,w,h))` | `tracker.initialize(rgb_img, {'init_bbox':[x,y,w,h]})` | `tracker.init(bgr_img, (x,y,w,h))` |
| 追踪 | `success, bbox = tracker.update(bgr_img)` | `out = tracker.track(rgb_img)` → `out['target_bbox']` | `success, bbox = tracker.update(bgr_img)` |
| bbox 格式 | `(x, y, w, h)` 左上角 x,y | `[x, y, w, h]` 左上角 x,y | `[x, y, w, h]` 左上角 x,y |
| 色彩空间 | BGR | RGB | 内部转换，外部 BGR |

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `ostrack_config` | `vitb_256_mae_ce_32x4_ep300` | OSTrack 模型配置名 |
| `ostrack_checkpoint` | `./OSTrack_ep0300.pth` | 预训练权重路径 |
| `ostrack_device` | `cuda` | 推理设备 (cuda / cpu) |

OSTrack 配置对应 OSTrack 仓库 `experiments/ostrack/` 下的配置文件名（不含 `.yaml`），决定模型结构（ViT-B/256 或 ViT-B/384）。

## 前置条件

```bash
# 1. 安装 PyTorch (CUDA 11.x+)
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118

# 2. 安装 OSTrack 依赖
git clone https://github.com/botaoye/OSTrack.git /path/to/OSTrack
cd /path/to/OSTrack && bash install.sh

# 3. 下载预训练模型
# Google Drive: https://drive.google.com/drive/folders/1PS4inLS8bWNCecpYZ0W2fE5-A04DvTcd

# 4. 确保 PYTHONPATH 包含 OSTrack 仓库
export PYTHONPATH=/path/to/OSTrack:$PYTHONPATH

# 5. 验证
python -c "from lib.models.ostrack import build_ostrack; print('OK')"
```

## 风险与注意事项

1. **GPU 显存**：OSTrack ViT-B/256 约需 2-3GB 显存（推理），确保不与 VLM 冲突
2. **首帧延迟**：`init` 调 `initialize` 约需 50-100ms（单次 ViT forward），比 CSRT 的 ~5ms 慢，但仅首帧付出
3. **追踪帧率**：OSTrack 单帧推理约 10-15ms（RTX 2080Ti），30fps 可满足
4. **模型路径**：`ostrack_checkpoint` 必须为绝对路径或 ROS 工作目录的相对路径
5. **回退方案**：保留原 CSRT 代码在 git 历史中；如需快速回退，revert 即可
