## 启动机械臂节点

```
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5 robot_ip:=192.168.58.100
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5 launch_servo:=true
```

然后在CB3控制器加载 控制接口程序，然后呢可以同过在moveit 的gui交互中，控制机械臂运动就表示，双向数据通讯正常

接下来需要更改他的控制器，以启动servo 模式

```
ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller
```

还需要启动servo控制模式服务

```
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger

requester: making request: std_srvs.srv.Trigger_Request()

response:
std_srvs.srv.Trigger_Response(success=True, message='')

```

## 启动ruckig_pkg

首先要启动核心节点，

```
ros2 run ruckig_pkg ruckig_position_trajectory_node 
#启动action服务部分
ros2 run ruckig_pkg execute_position_action_node 
```

## 启动Magpie模型部分

### 首先启动vlm核心节点

#### 感知部分启动

```
#camera 是gemini 2
ros2 launch orbbec_camera gemini2.launch.py
```

#### 推理节点启动

```
ros2 run vlm_engine_pkg vlm_engine 
[INFO] [1773666696.545039565] [vlm_robot_node]: VLM Robot Node 已启动，等待指令...
```

##### 追踪部分启动

如果使用的是本地的cv2的追踪模块的话可以执行如下命令

```
ros2 run tracking_pkg local_tracking_node 
[INFO] [1773666932.075444525] [tracking_node]: TrackingNode started (local CSRT), rate=30.0Hz
```

##### 如果想使用pytracking 模块的话就是运用

```
ros2 run tracking_pkg local_tracking_node 
```

##### 目标管理节点启动

```
ros2 run object_pose_pkg object_pose_node 
```

##### 服务调用

```
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色苹果'}"
```

#### 下层决策层启动
