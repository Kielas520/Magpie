# FoundationPose 端到端启动 Checklist

> 按顺序执行，每步验证通过后再往下走。
> 本机路径: `~/magpie/`
> 最后更新: 2026-07-10 — 移除 SSH 隧道，改用直连方式

---

## 阶段 0: 环境检查

- [ ] GPU 服务器 `192.168.10.242` 可 ping 通
- [ ] `~/magpie` 已 `colcon build --symlink-install` 通过
- [ ] Kinect DK 已连接，`lsusb | grep Kinect` 可见 3 个设备
- [ ] Cutie 权重已下载到 `foundationpose_pkg/models/cutie/`
- [ ] UR5 控制柜 `192.168.10.174` 可 ping 通
- [ ] UR5 Polyscope 中 External Control 程序已运行
- [ ] 夹爪 `/dev/ttyUSB0` 串口已连接，权限 `sudo chmod 666 /dev/ttyUSB0`

---

## 阶段 1: 远程服务启动 (GPU 服务器 192.168.10.242)

```bash
ssh bodyai2@192.168.10.242 -p 48097
```

- [ ] **FoundationPose** `bash ~/magpie_srv/scripts/deploy_foundation_pose.sh start`
  - 验证: `bash ~/magpie_srv/scripts/deploy_foundation_pose.sh test`

- [ ] **SAM-HQ** `bash ~/magpie_srv/scripts/deploy_sam_hq.sh start`
  - 验证: `bash ~/magpie_srv/scripts/deploy_sam_hq.sh test`

- [ ] **Hunyuan3D Internal** `bash /data1/bodyai2/Hunyuan3D-2.1/deploy_api.sh start`
  - 验证: `curl http://localhost:18083/health`

- [ ] **Hunyuan3D Wrapper** `bash ~/magpie_srv/scripts/deploy_hunyuan3d.sh start`
  - 验证: `bash ~/magpie_srv/scripts/deploy_hunyuan3d.sh test`

---

## 阶段 2: Magpie 节点启动

**每次新终端都要做的 source:**

```bash
conda activate magpie
source /opt/ros/humble/setup.bash
source ~/magpie/install/setup.bash
```

### 一键启动（推荐）

```bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174
```

> 相机通过 C++ `k4a_ros2_bridge` 包启动，无需手动启动 pyk4a

### 或分步启动

- [ ] **相机** (C++): launch 文件中 `k4a_ros2_bridge` 自动启动，1080P 30fps
  - 验证: `ros2 topic hz /camera/color/image_raw` → ~30Hz

- [ ] **标定** (conda): `ros2 run object_pose_pkg calibration_visualizer --ros-args -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-07-05_20-26-24_calibration.json" -p camera_frame:=rgb_camera_link`
  - 验证: `ros2 run tf2_tools view_frames` → camera_base → base_link 连线存在

- [ ] **VLM** (conda): `ros2 run vlm_engine_pkg vlm_engine`
  - 验证: `ros2 service list | grep vlm`

- [ ] **Coordinator** (conda): 
  ```bash
  PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True ros2 run foundationpose_pkg foundation_pose_coordinator --ros-args \
    -p camera_frame:=rgb_camera_link \
    -p samhq_url:=http://192.168.10.242:9003 \
    -p fp_address:=tcp://192.168.10.242:5555 \
    -p hunyuan3d_url:=http://192.168.10.242:18081 \
    -p cutie_max_internal_size:=480 \
    -p fp_register_timeout_ms:=300000 \
    -p gravity_snap:=true
  ```
  - 验证 cutie mask: `ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_mask`
  - 验证 FP bbox 投影: `ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_fp_bbox`
  - 注: `cutie_max_internal_size:=-1` 可用全分辨率（需 VRAM > 24G）
  - 注: `fp_register_timeout_ms:=300000` 给 Hunyuan3D (~2min) + FP register (~1min) 留足时间
  - 注: `gravity_snap:=true` 修正无纹理物体 scorer 误判的倾角（默认已开启）

- [ ] **Kalman** (conda): `ros2 run kalman_predictor kalman_predictor_node --ros-args --params-file $(ros2 pkg prefix kalman_predictor)/share/kalman_predictor/config/kalman_predictor.yaml -p camera_frame:=rgb_camera_link`
  - 验证: `ros2 topic echo /object_pose/predicted --once` (无输出 = 正常，no targets yet)

- [ ] **Marker** (conda): `ros2 run object_pose_pkg object_pose_marker_node`

- [ ] **GlobalPlanner** (conda): `ros2 run global_planner_pkg global_planner_node --ros-args --params-file $(ros2 pkg prefix global_planner_pkg)/share/global_planner_pkg/config/global_planner.yaml`
  - 验证: `ros2 topic echo /executor/state` → "data: GOHOME" 然后 "data: IDLE"

- [ ] **UR5** (conda): `ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args -p robot_ip:=192.168.10.174 -p speed:=0.25 -p acceleration:=0.5`
  - 验证: `ros2 topic echo /ur_rtde_controller/tcp_pose --once`

- [ ] **夹爪** (conda): `ros2 run gripper_pkg robotiq_2f140_node --ros-args -p serial_port:=/dev/ttyUSB0`
  - 验证: `ros2 topic pub /gripper std_msgs/msg/Bool '{data: false}' --once` (夹爪张开)

- [ ] **工作空间** (conda): `ros2 run ur_rtde_control_pkg workspace_visualizer`

---

## 阶段 3: 首帧初始化

- [ ] 用 VLM 发出指令:
  ```bash
  ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
    "{command: '把chili拿起来放basket里'}"
  ```

- demo-list
  - brown_box
  - basket
  - corn
  - green_chili
  ```bash
  ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
    "{command: 'box'}"
  ```
  ```bash
  ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
    "{command: '把brown_box拿起来放basket里'}"
  ```

- [ ] 观察 coordinator 日志:
  ```
  [INFO] [red_cup] starting init pipeline...
  [INFO] [red_cup] generating mesh (Hunyuan3D ~2min)...   ← 首次
  或
  [INFO] [red_cup] mesh cache hit: ...                     ← 缓存命中 (GLB 格式)
  [INFO] [red_cup] init complete
  ```

- [ ] 验证 Cutie 跟踪:
  ```bash
  ros2 topic echo /object_pose/cutie_pos --once
  ```
  应看到物体的 3D 位置 (camera 系)

- [ ] 验证 FP 跟踪:
  ```bash
  ros2 topic echo /object_pose/target --once
  ```
  应看到 6D 位姿 (camera 系)

- [ ] **验证 FP 3D bbox 投影** (新增 debug):
  ```bash
  ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_fp_bbox
  ```
  如果 bbox 线框准确包裹目标 → FP 跟踪正常。如果没有线框 → FP 还没出结果。
  线框位置偏/倾角大 → 检查 `gravity_snap` 是否开启。

---

## 阶段 4: Kalman 融合验证

- [ ] Kalman 输出在 base_link 系:
  ```bash
  ros2 topic echo /object_pose/predicted --once
  ```
  应有 position + orientation (非恒等) + dimensions

- [ ] 验证双源融合:
  - Cutie 30Hz 高频 → XY 精度好
  - FP 5Hz 低频 → 提供姿态
  - 5s 后位姿应稳定

---

## 阶段 5: 抓取执行

- [ ] Planner 进入 MOVING 状态:
  ```bash
  ros2 topic echo /executor/state
  ```
  IDLE → MOVING (收到 moveTo 指令)

- [ ] 机械臂开始移动:
  ```bash
  ros2 topic echo /arm_cmd --once
  ```
  应有 mode="track" 的 PoseStamped

- [ ] 接近物体 → 稳定判定 → GRIPPING:
  - 夹爪闭合
  - 下探完成 → 抬升
  - 状态 → 下一个 act 或 GOHOME

---

## 阶段 6: 故障排查

| 症状 | 检查 |
|------|------|
| K4A 无画面 | `lsusb \| grep Kinect` → 3 设备？拔插 USB 后 `dmesg` 有无错误 |
| colcon build 失败 | 确认 conda magpie 已激活，清空 `build/` `install/` 重试 |
| coordinator 无日志 | `ros2 topic hz /camera/color/image_raw` → 确认相机工作 |
| init 卡在 Hunyuan3D | `curl http://192.168.10.242:18081/health` → backend=healthy? |
| FP register 失败 / ZMQ timeout | 首次 init 需加大 `fp_register_timeout_ms:=300000` |
| 物体倾角大 (如 22°) | 无纹理物体 scorer 区分度不足 → 确认 `gravity_snap:=true` |
| 物体纹理/颜色不对 | 旧版 OBJ 传输丢失纹理 → 已修复为 GLB，清除 meshes/ 缓存重试 |
| Cutie 无输出 | coordinator 日志: cutie.initialize 成功? 权重存在? |
| Kalman 无 predicted | 检查 `camera_frame` 参数, TF 树有 camera_base→base_link? |
| Planner 不动 | 检查 `/arm_cmd` 话题, robot_ip 通不通 |
| 抓取不够精准 | 调 `r_cutie_z` (深度噪声), `local_approach_x/y/z` (偏移) |
| 多次 re-register | Hunyuan3D 生成 mesh 不准 → 用真实 mesh 文件替代自动生成 |
| debug_fp_bbox 无显示 | 无 active session → 先 VLM 触发 init |
| colcon build 失败 | 确认 conda magpie 已激活，清空 `build/` `install/` 重试 |
