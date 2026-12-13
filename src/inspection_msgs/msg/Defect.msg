# 一次疑似缺陷事件，由视觉节点发布，任务节点消费。
std_msgs/Header header

# 缺陷类别，例如 rust / crack / scratch
string class_name

# 检测置信度 0.0 ~ 1.0
float32 confidence

# 归一化包围盒：中心 x、中心 y、宽、高，取值 0.0 ~ 1.0
float32[4] bbox

# 缺陷在地图坐标系下的位置。无法定位时三个分量均为 NaN。
float32[3] position

# 是否为复查阶段的重复上报
bool revisit
