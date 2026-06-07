std_msgs/Header header
geometry_msgs/Pose pose         # 抓取位姿（夹爪中心，相机/基座系）
float32 score                   # 抓取得分 (0~1)
float32 width                   # 夹爪开合宽度 (m)
float32 height                  # 夹爪高度 (m)
float32 depth                   # 夹爪深度 (m)
int32 object_id                 # 物体 ID（-1 为无效）
