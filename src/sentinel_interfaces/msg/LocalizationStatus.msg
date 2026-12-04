# 定位可信度状态。由 loc_guard 发布, 决策层订阅。
#
# 为什么需要这条消息:
#   AMCL 发散时不会报错, 照样输出位姿, 上层无从判断。
#   这个节点把 "激光和地图还吻合吗" 显式变成一条状态消息。

std_msgs/Header header

# 状态码
uint8 STATE_NORMAL = 0     # 可信, 可以正常跑
uint8 STATE_DEGRADED = 1   # 可疑, 建议降速
uint8 STATE_LOST = 2       # 不可信, 建议停车
uint8 STATE_UNKNOWN = 3    # 还判断不了 (没地图 / 没激光 / TF 没起来)

uint8 state 3

# 激光与地图的吻合度 0~1。小于 0 表示本帧无法评估(有效激光束太少)。
float32 score

# 位置不确定度, 单位米。来自 /amcl_pose 的协方差。
float32 cov_xy

# 这一帧 "map->base 的增量" 与 "odom->base 的增量" 之间的差, 单位米。
# 正常跟踪时接近 0; AMCL 突然做大范围校正(比如跳到镜像位置)时会很大。
float32 jump

# 本帧参与评分的激光束数量
uint16 valid_beams

# 给人看的说明
string reason
