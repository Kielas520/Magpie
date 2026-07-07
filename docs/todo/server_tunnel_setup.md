# 服务器远程隧道设置清单

> 远程服务器 `192.168.10.242:48097` (user: bodyai2) 上的 4 个推理服务，通过本机 SSH 隧道映射到 localhost。

---

## 一、远程服务状态

| # | 服务 | 端口 | PID | 协议 | 状态 |
|---|------|:---:|------|------|:---:|
| 1 | **VLLM QwenVL 30B** | 12067 | 1840114 | HTTP (OpenAI API) | 运行中 |
| 2 | **Hunyuan3D Wrapper** | 18081 | 1824284 | HTTP | 运行中 |
| 3 | **Hunyuan3D Internal API** | 18083 | 1824522 | HTTP | 运行中 |
| 4 | **SAM HQ** | 9003 | 1850899 | HTTP | 运行中 |
| 5 | **FoundationPose** | 5555 | 2166362 | ZMQ REQ/REP | 运行中 |

> VLLM 采用直连方式(`config.py` 写 `192.168.10.242:12067/v1`)，不走隧道。

---

## 二、本机隧道清单

```
本机 localhost ◀── SSH/VSCode 隧道 ──▶ 192.168.10.242:48097
```

| 本机端口 | 类型 | 远端 :port | 服务 | PID | 状态 |
|:---:|---|:---:|------|------|:---:|
| `18081` | `ssh -fNL` | :18081 | Hunyuan3D Wrapper | 227041 | ✅ |
| `18083` | `ssh -fNL` | :18083 | Hunyuan3D Internal | 227043 | ✅ |
| `9003` | VS Code Forward | :9003 | SAM HQ | 221357 | ✅ |
| `9004` | `ssh -fNL` | :9003 | SAM HQ (备用) | 227039 | ✅ |
| `41997` | `ssh -D` SOCKS5 | - | 动态代理 | 221170 | ✅ |

---

## 三、TODO

- [x] Hunyuan3D Wrapper (`:18081`) 隧道
- [x] Hunyuan3D Internal API (`:18083`) 隧道
- [x] SAM HQ (`:9003`) 隧道 (VS Code + SSH 双备份)
- [ ] **FoundationPose (`:5555`) 隧道 —— 缺失**

> `foundation_pose.yaml` 配置 `zmq_server: "tcp://127.0.0.1:5555"`，需补一条 ZMQ 隧道。

---

## 四、一键启动所有隧道

```bash
#!/bin/bash
# 启动所有 magpie 服务隧道 (除 VS Code 转发和 SOCKS 代理外)

REMOTE="bodyai2@192.168.10.242"
PORT=48097

# Hunyuan3D
ssh -fNL 18081:127.0.0.1:18081 ${REMOTE} -p ${PORT}
ssh -fNL 18083:127.0.0.1:18083 ${REMOTE} -p ${PORT}

# SAM HQ (备用，9003 已由 VS Code 转发)
ssh -fNL 9004:127.0.0.1:9003 ${REMOTE} -p ${PORT}

# FoundationPose ZMQ (TODO: 待补充)
ssh -fNL 5555:127.0.0.1:5555 ${REMOTE} -p ${PORT}
```

---

## 五、验证命令

```bash
# Hunyuan3D Wrapper
curl -s -o /dev/null -w "%{http_code}" http://127.0.0.1:18081/health

# Hunyuan3D Internal
curl -s -o /dev/null -w "%{http_code}" http://127.0.0.1:18083/health

# SAM HQ (VS Code 转发)
curl -s -o /dev/null -w "%{http_code}" http://127.0.0.1:9003/health

# SAM HQ (SSH 备用)
curl -s -o /dev/null -w "%{http_code}" http://127.0.0.1:9004/health

# FoundationPose (ZMQ ping, 隧道建立后测试)
python3 -c "
import zmq, json
ctx = zmq.Context()
s = ctx.socket(zmq.REQ)
s.setsockopt(zmq.RCVTIMEO, 3000)
s.connect('tcp://127.0.0.1:5555')
s.send_string(json.dumps({'cmd':'ping'}))
print(json.loads(s.recv_string()))
"

# VLLM QwenVL (直连)
curl -s -o /dev/null -w "%{http_code}" http://192.168.10.242:12067/health
```
