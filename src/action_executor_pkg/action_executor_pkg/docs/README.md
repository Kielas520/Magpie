结构设计
1. 接入层：ROS 通信
2. 应用层：任务编排
3. 领域层：动作/位姿计算规则
4. 基础设施层：TF、ActionClient、Gripper、Topic 这些具体实现






第一版的理想结构

action_executor_pkg/
├── node/
│   └── action_executor_node.py        # 只负责 ROS 接口接入
│
├── application/
│   ├── task_executor.py               # 负责执行一串 acts
│   ├── task_parser.py                 # 负责把 VLM JSON 转成内部任务对象
│   └── actions/
│       ├── move_to.py
│       ├── grip.py
│       └── release.py
│
├── domain/
│   ├── models.py                      # Task, ActionStep, ObjectTarget, PoseRequest
│   └── policies.py                    # 纯计算逻辑：offset、z 限幅、姿态选择等
│
├── infrastructure/
│   ├── pose_provider_tf.py            # 从 TF 获取物体位姿
│   ├── pose_provider_topic.py         # 从 /object_pose/target 获取物体位姿
│   ├── arm_motion_client.py           # 对 /execute_pose 的封装
│   └── gripper_controller.py          # 对 /gripper 的封装
│
└── config.py                          # 参数读取与配置对象