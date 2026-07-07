std_msgs/Header header
string item                    # 目标物体名称
geometry_msgs/Pose pose        # 3D 位姿
float32[3] dimensions          # 物体包围盒 [dx, dy, dz] (m)

# 示例（ObjectPoseArray 中的单个 ObjectPose）：
#
# header:
#   stamp:
#     sec: 1773395281
#     nanosec: 368308692
#   frame_id: base_link
# item: yellow_toy
# pose:
#   position:
#     x: 0.499239735778097
#     y: -0.1356889614430897
#     z: 0.005957727395411391
#   orientation:
#     x: 0.0
#     y: 0.0
#     z: 0.0
#     w: 1.0
