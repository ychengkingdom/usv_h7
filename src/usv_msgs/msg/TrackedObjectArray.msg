# 被跟踪目标列表
# 发布节点: usv_perception_fusion_node
# 频率: 10 Hz

std_msgs/Header header      # timestamp=感知时刻, frame_id=usv/base_link
TrackedObject[] objects     # 当前帧所有跟踪目标
