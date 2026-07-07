# Hunyuan3D 服务端接口规格

> Magpie client 侧需要 Hunyuan3D 服务提供什么，以什么格式。

---

## 一、API 定义

### 端点

```
POST http://<host>:18081/generate
Content-Type: multipart/form-data
```

### 请求

| 字段 | 类型 | 说明 |
|------|------|------|
| `image` | file (PNG) | RGBA 透明背景物体切图，SAM-HQ 输出 |
| `seed` | int (可选) | 随机种子，默认 42 |

### 响应 (成功)

```
HTTP 200
Content-Type: application/octet-stream

<raw GLB binary>
```

**GLB 文件**: 标准的二进制 glTF 2.0，包含 mesh 几何 + PBR 材质。

### 响应 (错误)

```
HTTP 500
Content-Type: application/json

{"status": "error", "error": "描述信息"}
```

---

## 二、调用时序

```
Magpie coordinator                    Hunyuan3D :18081
     │                                      │
     │  POST /generate                       │
     │  image=rgba.png                       │
     │ ──────────────────────────────────▶  │
     │                                      │  ~2min 生成
     │  ◀────────────────────────────────── │
     │  <GLB binary stream>                 │
     │                                      │
     │  保存为 mesh.glb                      │
     │  glb_to_obj(mesh.glb) → mesh.obj      │
     │                                      │
     │  fp_client.register(..., mesh.obj)    │
```

---

## 三、Magpie 侧需要的输出

1. **GLB 文件** → coordinator 本地保存 → `glb_to_obj` 转 OBJ → 传给 FP register
2. **不做额外格式转换** — 服务端只负责生成 GLB，GLB→OBJ 转换由客户端本地 `trimesh` 完成（复用 FP++ 的 `glb_to_obj.py`）
3. **不需要返回尺寸** — `glb_to_obj` 时从 GLB 的 `bounding_box.extents` 提取

---

## 四、服务端代码结构（仿 magpie_srv 风格）

```
src/hunyuan3d_server/
  __init__.py
  __main__.py        # CLI: python -m src.hunyuan3d_server --config config/hunyuan3d.yaml
  server.py          # FastAPI app + uvicorn
  routes.py          # POST /generate, GET /health
  schema.py          # Pydantic response model

config/hunyuan3d.yaml:
  server:
    host: "0.0.0.0"
    port: 18081
  model:
    # Tencent Cloud API credentials / local model path
    secret_id: ""
    secret_key: ""
  logging:
    level: "INFO"

scripts/deploy_hunyuan3d.sh    # {check|start|stop|test|logs}
```

---

## 五、已有参考代码

FP++ 仓库中的两版 bridge:

| 文件 | 说明 |
|------|------|
| `foundationpose-plus-plus/scripts/hunyuan3d_bridge.py` | V1: 直接调腾讯云 API 的 CLI 脚本 |
| `foundationpose-plus-plus/scripts/hunyuan3d_bridge_v2.1_service.py` | V2: 本地 HTTP 服务包装，可参考 API 结构 |

V2 的关键接口:
```python
@app.route('/generate', methods=['POST'])
def generate():
    data = request.get_json()
    image_b64 = data['image']     # base64 RGBA PNG
    seed = data.get('seed', 42)
    # → 调腾讯云 API → 返回 GLB 二进制流
    return Response(glb_bytes, mimetype='model/gltf-binary')
```
