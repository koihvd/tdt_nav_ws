# 底盘回传状态。由 sentinel_bridge 从 STM32 的 0x0002 帧解出来。
# 注意: 这里的 vx/vy/wz 是四轮编码器逆解算的真实速度, 不是指令。

std_msgs/Header header

# 底盘真实速度 (REP-103: vx 前+, vy 左+, wz 逆时针+)
float32 vx
float32 vy
float32 wz

# 板载 IMU 欧拉角, 单位度
float32 yaw
float32 pitch
float32 roll

# flags_register 解出来的位
bool ros_ctrl_active      # bit4: 当前是否允许 ROS2 控制
uint8 enemy_color         # bits[1:0]
uint8 work_mode           # bits[3:2]
uint8 bullet_speed        # bits[15:8]

# 链路诊断
bool connected
uint32 rx_frames
uint32 crc_errors
