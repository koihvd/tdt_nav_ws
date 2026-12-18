# 底盘回传状态。由 sentinel_bridge 从 STM32 的 0x0002 / 0x0004 帧解出来。
# 注意: vx/vy 已从云台系转到 base_link 系 (REP-103)。
# wz 是云台 IMU 的角速度 Z，不是底盘四轮解算出来的自旋角速度，导航不要拿它当底盘 yaw rate。

std_msgs/Header header

# 底盘平移速度 (REP-103: vx 前+, vy 左+)
float32 vx
float32 vy

# 云台 IMU 角速度 Z (rad/s)，只用于诊断，不是底盘 yaw rate
float32 wz

# 板载 IMU 欧拉角, 单位度
float32 yaw
float32 pitch
float32 roll

# 云台相对底盘的偏航角, 单位 rad, 逆时针为正
float32 gimbal_rel_yaw
float32 gimbal_rel_yaw_rate
bool gimbal_rel_yaw_valid
bool gimbal_rel_yaw_rate_valid

# flags_register 解出来的位
bool ros_ctrl_active      # bit4: 当前是否允许 ROS2 控制
uint8 enemy_color         # bits[1:0]
uint8 work_mode           # bits[3:2]
uint8 bullet_speed        # bits[15:8]

# 链路诊断
bool connected
uint32 rx_frames
uint32 crc_errors
