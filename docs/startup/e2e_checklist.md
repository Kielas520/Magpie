# FoundationPose 端到端启动 Checklist

> 按顺序执行，每步验证通过后再往下走。

---

## 阶段 0: 环境检查

- [ ] GPU 服务器 `192.168.10.242` 可 ping 通
- [ ] Magpie 本机 `~/Magpie` 已 `colcon build --symlink-install` 通过
- [ ] Cutie 权重已下载到 `foundationpose_pkg/models/cutie/`
- [ ] UR5 控制柜 `192.168.10.174` 可 ping 通
- [ ] UR5 Polyscope 中 External Control 程序已运行
- [ ] 夹爪 `/dev/ttyUSB0` 串口已连接，权限 `sudo chmod 666 /dev/ttyUSB0`

---

## 阶段 1: 远程服务启动 (GPU 服务器)

```bash
ssh user@192.168.10.242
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

## 阶段 1.5: SSH 隧道 (仅当防火墙拦截 HTTP 端口时)

```bash
# 在 Magpie 本机执行:
ssh -fNL 9004:127.0.0.1:9003 bodyai2@192.168.10.242 -p 48097
ssh -fNL 18081:127.0.0.1:18081 bodyai2@192.168.10.242 -p 48097
```

- [ ] 验证隧道:
  ```bash
  curl http://127.0.0.1:9004/health    # → {"status":"ok"}
  curl http://127.0.0.1:18081/health   # → {"status":"healthy","backend":"healthy"}
  ```

---

## 阶段 2: Magpie 节点启动

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source ~/Magpie/install/setup.bash
```

- [ ] **相机**: 手动启动
  ```bash
  source ~/Azure_Kinect_ROS_Driver/install/setup.bash
  ros2 run azure_kinect_ros_driver node --ros-args \
    -p depth_enabled:=true -p depth_unit:='32FC1' -p color_enabled:=true \
    -p color_format:='bgra' -p color_resolution:='1080P' -p fps:=30 \
    -p point_cloud:=false -p rgb_point_cloud:=false \
    -r rgb/image_raw:=/camera/color/image_raw \
    -r rgb/camera_info:=/camera/color/camera_info \
    -r depth_to_rgb/image_raw:=/camera/depth/image_raw \
    -r depth_to_rgb/camera_info:=/camera/depth/camera_info
  ```
  - 验证: `ros2 topic hz /camera/color/image_raw` → ~30Hz

- [ ] **标定**: `ros2 run object_pose_pkg calibration_visualizer --ros-args -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-07-05_20-26-24_calibration_cambase.json" -p camera_frame:=rgb_camera_link`
  - 验证: `ros2 run tf2_tools view_frames` → camera_base → base_link 连线存在

- [ ] **VLM**: `ros2 run vlm_engine_pkg vlm_engine`
  - 验证: `ros2 service list | grep vlm`

- [ ] **Coordinator**: `ros2 run foundationpose_pkg foundation_pose_coordinator --ros-args -p camera_frame:=rgb_camera_link -p samhq_url:=http://192.168.10.242:9003 -p fp_address:=tcp://192.168.10.242:5555 -p hunyuan3d_url:=http://192.168.10.242:18081`
  - 有 SSH 隧道时: `ros2 run foundationpose_pkg foundation_pose_coordinator --ros-args -p camera_frame:=rgb_camera_link -p samhq_url:=http://127.0.0.1:9004 -p fp_address:=tcp://192.168.10.242:5555 -p hunyuan3d_url:=http://127.0.0.1:18081`
  - 验证: cutie mask debug: `ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_mask`

- [ ] **Kalman**: `ros2 run kalman_predictor kalman_predictor_node --ros-args --params-file $(ros2 pkg prefix kalman_predictor)/share/kalman_predictor/config/kalman_predictor.yaml -p camera_frame:=rgb_camera_link`
  - 验证: `ros2 topic echo /object_pose/predicted --once` (无输出 = 正常，no targets yet)

- [ ] **Marker**: `ros2 run object_pose_pkg object_pose_marker_node`
  - 验证: 无需

- [ ] **GlobalPlanner**: `ros2 run global_planner_pkg global_planner_node --ros-args --params-file $(ros2 pkg prefix global_planner_pkg)/share/global_planner_pkg/config/global_planner.yaml`
  - 验证: `ros2 topic echo /executor/state` → "data: GOHOME" 然后 "data: IDLE"

- [ ] **UR5**: `ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args -p robot_ip:=192.168.10.174 -p speed:=0.25 -p acceleration:=0.5`
  - 验证: `ros2 topic echo /ur_rtde_controller/tcp_pose --once`

- [ ] **夹爪**: `ros2 run gripper_pkg robotiq_2f140_node --ros-args -p serial_port:=/dev/ttyUSB0`
  - 验证: `ros2 topic pub /gripper std_msgs/msg/Bool '{data: false}' --once` (夹爪张开)

- [ ] **工作空间**: `ros2 run ur_rtde_control_pkg workspace_visualizer`

---

## 阶段 3: 首帧初始化

- [ ] 用 VLM 发出指令:
  ```bash
  ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
    "{command: '把红色杯子拿起来'}"
  ```
  
- [ ] 观察 coordinator 日志:
  ```
  [INFO] [red_cup] starting init pipeline...
  [INFO] [red_cup] generating mesh (Hunyuan3D ~2min)...   ← 首次
  或
  [INFO] [red_cup] mesh cache hit: ...                     ← 缓存命中
  [INFO] [red_cup] init complete
  ```

- [ ] 验证 Cutie 跟踪:
  ```bash
  ros2 topic echo /object_pose/cutie_pos --once
  ```
  应看到 `test` 物体的 3D 位置 (camera 系)

- [ ] 验证 FP 跟踪:
  ```bash
  ros2 topic echo /object_pose/target --once
  ```
  应看到 6D 位姿 (camera 系)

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
| coordinator 无日志 | `ros2 topic echo /camera/color/image_raw` → 确认相机工作 |
| init 卡在 Hunyuan3D | `curl http://192.168.10.242:18081/health` → backend=healthy? |
| FP register 失败 | `bash ~/magpie_srv/scripts/deploy_foundation_pose.sh test` → ZMQ ping 通? |
| Cutie 无输出 | coordinator 日志: cutie.initialize 成功? 权重存在? |
| Kalman 无 predicted | 检查 `camera_frame` 参数, TF 树有 camera_base→base_link? |
| Planner 不动 | 检查 `/arm_cmd` 话题, robot_ip 通不通 |
| 抓取不够精准 | 调 `r_cutie_z` (深度噪声), `local_approach_x/y/z` (偏移) |
| 多次 re-register | Hunyuan3D 生成 mesh 不准 → 用真实 mesh 文件替代自动生成 |
