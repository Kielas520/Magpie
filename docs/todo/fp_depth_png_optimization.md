# FP track_one depth 传输 PNG 压缩优化

> 目标: 减少 FoundationPose `track_one` 的客户端编码 + 网络传输耗时
> 当前瓶颈: depth raw uint16 → base64 占用 ~50ms (encode 25ms + transfer 20ms + decode 5ms)

---

## 一、问题分析

### 当前传输格式

```
客户端 (fp_client.py)                           服务端 (codec.py)
──────────────────                              ────────────────
depth_mm [H,W] uint16  (1.8MB)                  
  → tobytes()                                   base64 decode
  → base64 encode  (1.8MB → 2.4MB)             np.frombuffer(shape)
  → JSON string 嵌入 msg                         float32 / 1000.0
  → ZMQ send (~3MB total payload)

耗时: encode=25ms   transfer=20ms   decode=5ms  = 50ms
```

### PNG 压缩优势

- 深度图为 16-bit 灰度，值域平滑渐变，PNG 预测滤波器压缩效率极高 (3:1 ~ 5:1)
- 1.8MB raw → ~400KB PNG → ~550KB base64 (缩减 ~70%)
- PIL/Pillow `'I;16'` 模式原生支持 16-bit

---

## 二、改造方案

### 客户端 `fp_client.py` — `encode_depth()`

```python
# 改前
@staticmethod
def encode_depth(depth_mm: np.ndarray) -> str:
    if depth_mm.dtype != np.uint16:
        depth_mm = depth_mm.astype(np.uint16)
    return base64.b64encode(depth_mm.tobytes()).decode("utf-8")

# 改后
@staticmethod
def encode_depth(depth_mm: np.ndarray) -> str:
    if depth_mm.dtype != np.uint16:
        depth_mm = depth_mm.astype(np.uint16)
    img = Image.fromarray(depth_mm, mode='I;16')
    buf = BytesIO()
    img.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("utf-8")
```

### 服务端 `codec.py` — `decode_depth()`

```python
# 改前
def decode_depth(b64: str, shape: tuple[int, int]) -> np.ndarray:
    data = base64.b64decode(b64)
    depth_mm = np.frombuffer(data, dtype=np.uint16).reshape(shape)
    return depth_mm.astype(np.float32) / 1000.0

# 改后
def decode_depth(b64: str, shape: tuple[int, int] | None = None) -> np.ndarray:
    data = base64.b64decode(b64)
    img = np.array(Image.open(BytesIO(data)).convert('I;16'))
    return img.astype(np.float32) / 1000.0
```

PNG 头内嵌分辨率，`shape` 参数不再需要。保留签名兼容性但忽略 `shape`。

### 服务端 `handler.py` — 调用点

`decode_depth` 调用不再需要 `depth_h/depth_w` 参与 reshape，保持现有传参不变即可（签名接受 `shape=None`）。

---

## 三、预计效果

| 阶段 | 改前 | 改后 | 节省 |
|------|------|------|------|
| 客户端编码 | ~25ms | ~7ms | **18ms** |
| 网络传输 | ~20ms | ~5ms | **15ms** |
| 服务端解码 | ~5ms | ~7ms | +2ms |
| **总计** | **~50ms** | **~19ms** | **~31ms** |

单次 `track_one` 预计从 ~200ms 降至 ~170ms，提升 ~15%。

---

## 四、部署

两端必须**原子更新**（协议格式不兼容新旧混用）:

1. 停服务端进程
2. 部署服务端 `codec.py` + `handler.py`
3. 部署客户端 `fp_client.py`
4. 启服务端
5. colcon build 客户端

---

## 五、回滚

若 PNG 格式有问题（罕见: 某些深度值域超出 uint16 的 PNG 压缩极限），改回原 `tobytes()` + `frombuffer(reshape)` 即可。
