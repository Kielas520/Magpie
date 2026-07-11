# Hunyuan3D 集成: 自动 Mesh 生成

> 替代手动 mesh 配置，首帧自动生成物体 3D 模型。

---

## 一、管线

```
VLM bbox → SAM-HQ mask
  │
  ├── 本地拼 rgba (rgb + mask做alpha) → md5 做缓存 key
  │
  ├── 缓存命中? → 跳过 Hunyuan3D, 直接读 mesh.obj + dims
  │
  └── 缓存未命中:
        Hunyuan3D.generate(rgba) → mesh.glb (~2min)
          → glb_to_obj → mesh.obj (存缓存)
            → dims = mesh.bounding_box.extents
              → FP.register(rgb, depth, K, mesh.obj, mask) → init_pose
```

---

## 二、Hunyuan3D 服务 API

### 端点

```
POST http://192.168.10.242:18081/generate
Content-Type: multipart/form-data
```

### 请求

| 字段 | 类型 | 说明 |
|------|------|------|
| `image` | file (PNG) | RGBA 透明背景物体切图 |
| `seed` | int (可选) | 随机种子, 默认 42 |

### 响应

```
成功: HTTP 200, Content-Type: application/octet-stream → <GLB binary>
失败: HTTP 500, {"status":"error","error":"描述"}
```

### 异步接口 (可选)

| 端点 | 说明 |
|------|------|
| `POST /send` | 异步提交, 返回 `{"uid":"..."}` |
| `GET /status/{uid}` | 查询进度 |

---

## 三、Magpie 侧组件

### 3.1 Hunyuan3DClient

```python
class Hunyuan3DClient:
    def __init__(self, base_url, timeout=180)
    def generate(self, rgba_bytes: bytes) -> bytes  # raw GLB
    def health(self) -> bool
```

### 3.2 glb_to_obj 工具

```python
def glb_to_obj(glb_bytes: bytes, output_path: str) -> list:
    """GLB → OBJ, 返回 dims = [dx, dy, dz]"""
```

使用 `trimesh.load(BytesIO(glb_bytes))` → `mesh.export(obj_path)` → `bounding_box.extents`

### 3.3 rgba 生成 (本地)

```python
def make_rgba_bytes(rgb_bgr: np.ndarray, mask: np.ndarray) -> bytes:
    """BGR + mask[0/1] → RGBA PNG bytes"""
    rgb = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2RGBA)
    rgb[:, :, 3] = mask.astype(np.uint8) * 255
    ok, buf = cv2.imencode('.png', rgb)
    return buf.tobytes()
```

### 3.4 缓存策略 (双键)

```
foundationpose_pkg/meshes/
  {md5_hex16}.obj         # 缓存的 OBJ 文件
  _cache_index.json       # 双键索引
```

**索引结构**:
```json
{
  "red_cup": {"key": "abc123...", "obj_path": "abc123...obj", "dims": [0.08, 0.08, 0.12]},
  "blue_box": {"key": "def456...", "obj_path": "def456...obj", "dims": [0.10, 0.15, 0.06]},
  "by_key": {
    "abc123...": "red_cup",
    "def456...": "blue_box"
  }
}
```

**命中逻辑**:
1. Name lookup: `object_name` → 匹配 `key` 且 `.obj` 文件存在 → 命中
2. Content lookup: `md5(rgba)` → `by_key` → 关联到已有 `object_name` → 命中 (不同名字, 同一物体)
3. 都不中: 调 Hunyuan3D 生成 → 保存 mesh + 更新索引

---

## 四、Coordinator 改造

### `_init_callback` 流程

```
for each object:
  1. samhq.segment(rgb, bbox) → mask
  2. rgba_bytes = make_rgba_bytes(rgb, mask)
  3. cache_key = md5(rgba_bytes)[:16]
  4. mesh_path = MESH_DIR / f"{cache_key}.obj"
  
  5. if not mesh_path.exists():
       glb_bytes = hunyuan3d.generate(rgba_bytes)   # ~2min
       dims = glb_to_obj(glb_bytes, mesh_path)
     else:
       dims = trimesh.load(mesh_path).bounding_box.extents
  
  6. pose, _ = fp.register(sid, mesh_path, K, rgb, depth_mm, mask)
  7. cutie.initialize(rgb, mask)
  8. 创建 ObjectSession (bbox_dims=dims)
```

### 参数

```yaml
hunyuan3d_url: "http://192.168.10.242:18081"
hunyuan3d_timeout: 180
mesh_cache_dir: ""    # 空=默认 {pkg}/meshes/
```

---

## 五、文件清单

| 文件 | 操作 |
|------|------|
| `foundationpose_pkg/foundationpose_pkg/hunyuan3d_client.py` | 新增 |
| `foundationpose_pkg/foundationpose_pkg/glb_utils.py` | 新增 |
| `foundationpose_pkg/foundationpose_pkg/foundation_pose_coordinator.py` | 改 `_init_callback` |
| `foundationpose_pkg/meshes/` | mesh 缓存目录 |
