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
      __init__.py            ← 修改
      ostrack_tracker.py     ← 新增
    local_tracking_node.py   ← 修改
```

适配器分为三层，模型仅加载一次：

```python
class OSTrackModel:            # 共享模型，单次加载 GPU/W 权重
    def __init__(self, config, checkpoint, device):
        ...
    def create_session(self):  # 返回轻量级 session

class _OSTrackSession:         # 每个物体一个 session，共享 model 网络
    def init(self, frame_bgr, bbox): ...
    def update(self, frame_bgr): ...

class OSTrackAdapter:          # 单对象快捷接口（内部持有 Model + Session）
    def init(self, frame_bgr, bbox): ...
    def update(self, frame_bgr): ...
```

**内部关键处理**：
- 色彩空间转换：`cv2.COLOR_BGR2RGB`（OSTrack 使用 RGB）
- 出错时 `update` 返回 `(False, None)`，与 CSRT 失败行为一致
- 模型仅加载一次（`OSTrackModel` 在 Node `__init__` 中创建），多对象共享网络权重
- 使用 OSTrack-384 配置（template=192, search=384）

### 2. 修改 `local_tracking_node.py`

```diff
- if hasattr(cv2, 'legacy') and hasattr(cv2.legacy, 'TrackerCSRT_create'):
-     tracker = cv2.legacy.TrackerCSRT_create()
- else:
-     tracker = cv2.TrackerCSRT_create()
+ from tracking_pkg.core.ostrack_tracker import OSTrackModel
+
+ # __init__ 中加载模型一次：
+ self.ostrack_model = OSTrackModel(config=..., checkpoint=..., device=...)
+
+ # _start_callback 中创建 session：
+ tracker = self.ostrack_model.create_session()
```

同时改日志: `"local CSRT"` → `"local OSTrack"`。

### 3. 修改 `config/tracking.yaml` — 新增 OSTrack 参数

```yaml
/tracking_node:
  ros__parameters:
    update_rate: 30.0
    ostrack_config: "vitb_384_mae_ce_32x4_ep300"
    ostrack_checkpoint: "/home/tsingtech/OSTrack/output/checkpoints/train/ostrack/vitb_384_mae_ce_32x4_ep300/OSTrack_ep0300.pth.tar"
    ostrack_device: "cuda"
```

### 4. 修改 `setup.py` / `requirements.txt` — 依赖

```diff
# setup.py
- install_requires=['setuptools', 'pyzmq'],
+ install_requires=['setuptools', 'pyzmq', 'torch', 'timm', 'easydict', 'tensorboardX'],

# requirements.txt
+ torch, timm, easydict, tensorboardX    # OSTrack 推理依赖
```

无需改 entry_points（`local_tracking_node` 名称不变）。

### 不改动的文件

| 文件 | 原因 |
|------|------|
| `remote_tracking_node.py` | 保留备用 |
| 3 个 launch 文件 | executable 名不变 |
| `magpie_interfaces/*` | TrackingResult 接口不变 |
| `object_pose_pkg` / `kalman_predictor` / `global_planner` | 下游消费者无感知 |

## OSTrack API 对照

| | OpenCV CSRT | OSTrack (封装前) | OSTrackModel + Session (封装后) |
|---|---|---|---|
| 初始化 | `tracker.init(bgr_img, (x,y,w,h))` | `tracker.initialize(rgb_img, {'init_bbox':[x,y,w,h]})` | `session.init(bgr_img, (x,y,w,h))` |
| 追踪 | `success, bbox = tracker.update(bgr_img)` | `out = tracker.track(rgb_img)` → `out['target_bbox']` | `success, bbox = session.update(bgr_img)` |
| bbox 格式 | `(x, y, w, h)` 左上角 x,y | `[x, y, w, h]` 左上角 x,y | `[x, y, w, h]` 左上角 x,y |
| 色彩空间 | BGR | RGB | 内部转换，外部 BGR |
| 模型加载 | 无 | 每次构造加载 | 仅 `OSTrackModel` 构造时加载一次，Session 复用 |

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `ostrack_config` | `vitb_384_mae_ce_32x4_ep300` | OSTrack 模型配置名 |
| `ostrack_checkpoint` | `/home/tsingtech/OSTrack/output/.../OSTrack_ep0300.pth.tar` | 预训练权重路径 |
| `ostrack_device` | `cuda` | 推理设备 (cuda / cpu) |

OSTrack 配置对应 OSTrack 仓库 `experiments/ostrack/` 下的配置文件名（不含 `.yaml`），决定模型结构和推理参数。
当前使用 OSTrack-384（template=192, search=384），预训练权重通过 ModelScope 下载（`damo/cv_vitb_video-single-object-tracking_ostrack`）。

## 前置条件

```bash
# 1. 安装 PyTorch
pip install torch torchvision

# 2. 安装 OSTrack 依赖
pip install timm easydict tensorboardX pyyaml scipy opencv-python

# 3. 克隆 OSTrack 仓库并配置路径
git clone https://github.com/botaoye/OSTrack.git ~/OSTrack
cd ~/OSTrack
python tracking/create_default_local_file.py --workspace_dir . --data_dir ./data --save_dir ./output

# 4. 下载 OSTrack-384 预训练模型 (~355MB)
python -c "
from modelscope import snapshot_download
snapshot_download('damo/cv_vitb_video-single-object-tracking_ostrack',
                  cache_dir='./output/checkpoints/train/ostrack')
"
# 将 pytorch_model.bin 软链接到 OSTrack 期望的路径
mkdir -p output/checkpoints/train/ostrack/vitb_384_mae_ce_32x4_ep300
ln -sf $(find output/checkpoints -name pytorch_model.bin | head -1) \
    output/checkpoints/train/ostrack/vitb_384_mae_ce_32x4_ep300/OSTrack_ep0300.pth.tar

# 5. 设置环境变量
export OSTRACK_PATH=~/OSTrack
```

## 风险与注意事项

1. **GPU 显存**：OSTrack ViT-B/384 约需 2-3GB 显存（推理），GTX 1660 (6GB) 足够；注意不与 VLM 冲突
2. **首帧延迟**：`init` 调 `initialize` 约需 50-100ms（单次 ViT forward），比 CSRT 的 ~5ms 慢，但仅首帧付出
3. **追踪帧率**：OSTrack 单帧推理约 10-15ms（GTX 1660），30fps 可满足
4. **模型路径**：`ostrack_checkpoint` 必须为有效的 `.pth.tar` 路径
5. **回退方案**：保留原 CSRT 代码在 git 历史中；如需快速回退，git revert 即可
