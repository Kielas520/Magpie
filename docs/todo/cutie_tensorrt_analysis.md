# Cutie + TensorRT 推理加速可行性分析

## 现状

- Cutie VOS 模型: ResNet-50 backbone + Transformer memory + Conv decoder
- 当前帧率: ~30Hz（480 内部分辨率）
- 推理链路: `cutie_engine.py` 通过 `InferenceCore.step()` 逐帧调用
- 源码: `src/foundationpose_pkg/cutie/`（CVPR 2024，基于 https://github.com/hkchengrex/Cutie）

## 推理链路拆解

```
每帧 step():
  ├── ImageFeatureStore.get_features(encode_image)
  │     ├── pixel_encoder (ResNet-50)        ← CNN，可转 TRT
  │     └── pix_feat_proj (Conv2d)            ← CNN，可转 TRT
  ├── ImageFeatureStore.get_key(key_proj)
  │     └── key_proj (Conv layers)            ← CNN，可转 TRT
  ├── memory.read()
  │     ├── get_similarity(query, mem_key)    ← 动态 attention，不可转
  │     ├── do_softmax(top_k=30)              ← 稀疏 + 变长，不可转
  │     ├── _readout(affinity @ value)        ← 动态矩阵乘，不可转
  │     ├── pixel_fusion()                    ← Conv，可转 TRT
  │     └── readout_query (Object Transformer) ← 可转但复杂
  ├── segment()
  │     └── mask_decoder (Conv + upsample)    ← CNN，可转 TRT
  └── _add_memory() (每 N 帧)
        ├── encode_mask (ResNet-18)           ← CNN，可转 TRT
        └── object_summarizer                 ← 可转但复杂
```

## 全量 TensorRT 转换的障碍

### 1. 动态 Shape

- **memory_key 大小随帧增长**: `max_mem_frames=5`，每帧新增空间 token，memory key shape 不断变化
- **TensorRT 要求固定 shape**: engine build 时需要确定所有 tensor 的 dims，无法处理逐帧变化的 memory 维度

### 2. top_k 稀疏 Attention

- `memory_manager.py:146-149`: `do_softmax(top_k=30)` 只保留最大的 30 个 affinity 值
- 标准 TensorRT attention 插件不支持 top_k 稀疏化
- `get_similarity()` + `do_softmax()` 使用自定义 CUDA kernel（`memory_utils`），不是标准 Softmax

### 3. 有状态推理

- TensorRT engine 是无状态的: 输入 → 输出，不保留跨调用状态
- Cutie 需要在帧间保持:
  - sensory memory (per-object, 256 维)
  - working memory key/value (KV store)
  - long-term memory key/value
  - object summaries
  - last_mask

### 4. 复杂控制流

- `InferenceCore.step()` 有多个分支:
  - 首帧初始化 (有 mask) vs 后续 track (无 mask)
  - memory write vs skip (每 mem_every=5 帧写一次)
  - sensory update (stagger 机制)
  - flip_aug 双路推理
- 这些分支无法静态编译为单一 engine

## 可行的部分加速方案

### 方案 A: torch.compile（推荐优先尝试）

```python
# cutie_engine.py
cls._model = torch.compile(CUTIE(cfg).to(cls._device).eval())
```

或对 InferenceCore 中耗时部分做 compile:

```python
# 将 _segment 中的核心 op 封装为 compile 版本
self._compiled_segment = torch.compile(self._segment, mode="reduce-overhead")
```

优点: 改动极小，处理动态 shape，与现有代码兼容
预期加速: 10-30%

#### 编译缓存持久化

`torch.compile` 默认是 JIT 编译，首次调用时触发。Inductor 编译器默认把生成的 kernel 缓存到 `/tmp/torchinductor_xxx/`，下次启动只要模型代码和 input shape 不变就会命中缓存，不再编译。

**问题**: Docker 重启或 `/tmp` 被清理时缓存丢失，需重新编译（几十秒到几分钟）。

**解决**: 指定持久化缓存目录：

```python
import os
os.environ["TORCHINDUCTOR_CACHE_DIR"] = "/home/zun/.cache/torchinductor"
```

放在 `cutie_engine.py` 文件顶部，import torch 之前设置。首次部署后只需等一次编译，后续日常重启零开销。

#### 模型加载时预热

在模型加载阶段跑一帧 dummy input，把编译成本提前吃掉：

```python
@classmethod
def _get_model(cls):
    if cls._model is None:
        # ... 现有加载逻辑 ...

        cls._model = torch.compile(CUTIE(cfg).to(cls._device).eval())
        cls._model.load_weights(model_weights)

        # 预热：触发首次编译 + 写入缓存
        dummy = torch.randn(3, 480, 640, device=cls._device)
        cls._model.encode_image(dummy)
```

这样首次编译发生在 ROS init 阶段，实际推理时已预热完成，无额外延迟。

### 方案 B: FP16 全链路

当前只在 affinity 计算处显式关闭了 AMP:

```python
# model/cutie.py:119
with torch.cuda.amp.autocast(enabled=False):
    affinity = get_affinity(...)
```

把其他部分（encode_image, segment, encode_mask）改用 `autocast(dtype=torch.float16)`:

```python
# cutie_engine.py
with torch.inference_mode(), torch.cuda.amp.autocast(dtype=torch.float16):
    prob = self._processor.step(image_tensor)
```

注意: `torch.inference_mode()` 与 `autocast` 兼容，不影响内存管理。
预期加速: 20-40%（显存也减半）

### 方案 C: ResNet-50 Backbone → TensorRT

只把最重的 CNN 部分（pixel_encoder）单独导出为 TRT engine:

```python
# 替换 self.network.encode_image 中的 pixel_encoder
# TRT engine: BGR(3,H,W) → multi-scale features list
```

优点: ResNet-50 是标准模型，TRT 转换成熟
缺点: 加速有限（~5-15%），因为瓶颈在 memory attention 而非 CNN backbone

### 方案 D: CUDA Graph

对 track-only（无 mask 输入）的推理路径录制 CUDA Graph:

```python
# 预热若干帧后
g = torch.cuda.CUDAGraph()
with torch.cuda.graph(g):
    prob = self._processor.step(image_tensor)
# 后续帧直接 replay
g.replay()
```

优点: 减少 kernel launch overhead
缺点: memory 大小变化时需重新录制；输入 shape 变化时需重新录制

## 综合评估

| 方案 | 加速预期 | 实现复杂度 | 风险 | 推荐优先级 |
|------|:---:|:---:|------|:---:|
| torch.compile | 10-30% | 极低 | 低 | 1 |
| FP16 全链路 | 20-40% | 低 | 中（需验证精度） | 2 |
| ResNet-50 → TRT | 5-15% | 中 | 低 | 3 |
| CUDA Graph | 10-20% | 中 | 中 | 4 |
| 全量 TensorRT | N/A | 极高 | 高 | 不推荐 |

## 结论

Cutie 的计算瓶颈是 **memory attention**（affinity 矩阵 + readout），而不是 CNN backbone。
这部分因为动态 shape 和 top_k 稀疏化，TensorRT 难以处理。

最优路径是 **torch.compile + FP16 组合**，改动小、风险低，预期可达 40-60% 加速（即 ~50-75Hz）。

如果仍需更高帧率，可考虑:
- 降 `max_internal_size`（当前 480）
- 降 `max_mem_frames`（当前 5）
- 更换为更轻量的 VOS 模型（如 XMem 的 lightweight backbone）
