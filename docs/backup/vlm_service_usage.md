# VLM服务调用指南

## 服务信息

- **服务名称**：`/vlm/task_command`
- **服务类型**：`magpie_interfaces/srv/VlmCommand`
- **请求参数**：`command` (string) - 自然语言指令
- **返回参数**：
  - `success` (bool) - 是否处理成功
  - `result_json` (string) - LLM返回的JSON结果字符串
  - `message` (string) - 附加信息（如错误描述）

## 调用命令

### 方式1：使用ros2 service call

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '请找到画面中的红色杯子'}"
```


## 示例指令

### 示例1：查找物体
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '请找到画面中的红色杯子'}"
```

### 示例2：抓取物体
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '帮我抓取红色杯子'}"
```

### 示例3：移动到物体
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '移动到红色杯子'}"
```

### 示例4：清理桌面
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '把桌子擦干净'}"
```

## 预期返回

成功时，服务会返回类似这样的JSON：

```json
{
  "say": "目标物体为红色杯子，位于桌面上",
  "task": "移动到红色杯子",
  "acts": [
    ["moveTo", "red_cup"]
  ],
  "objs": {
    "red_cup": [248, 497, 383, 912]
  }
}
```

## 注意事项

1. **确保节点在运行**：
   ```bash
   # 检查服务是否可用
   ros2 service list | grep vlm
   # 应该看到：/vlm/task_command
   ```

2. **确保相机在运行**：
   - VLM节点需要订阅 `/camera/color/image_raw` topic
   - 如果相机未启动，服务会返回错误

3. **中文指令**：
   - 如果终端支持中文，可以直接使用中文指令
   - 如果遇到编码问题，可以尝试使用英文指令

4. **查看返回结果**：
   - `result_json` 字段包含完整的JSON字符串
   - 可以使用 `jq` 工具格式化查看：
     ```bash
     ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '找到红色杯子'}" | grep result_json | jq
     ```

## 完整工作流程

1. **启动相机**：
   ```bash
   ros2 launch orbbec_camera orbbec_camera.launch.py
   ```

2. **启动VLM节点**：
   ```bash
   ros2 run vlm_engine_pkg vlm_robot_node
   ```

3. **调用服务**：
   ```bash
   ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '找到红色杯子'}"
   ```

4. **查看结果**：
   - 终端会显示返回的JSON
   - 可以查看 `/vlm/debug_image` topic 查看可视化结果
