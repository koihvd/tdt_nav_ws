# 动态云台导航

## 1. 目标

云台相对底盘转动时，FAST-LIO 估计的是云台/雷达位姿。导航必须只使用底盘位姿，否则 `base_link` 会跟着云台一起转，AMCL、代价地图和 Nav2 都会出错。

本方案把两件事分开：

- FAST-LIO 只输出云台位姿，不发布 TF。
- `gimbal_tf_adapter` 结合下位机上报的云台相对角，换算并发布底盘位姿和 TF。

TF 链：

```text
odom
  └── base_link
        ├── gimbal_yaw_link
        │     └── laser_link
        ├── wheel_1_link
        ├── wheel_2_link
        ├── wheel_3_link
        └── wheel_4_link
```

Nav2、AMCL、代价地图只使用 `base_link`。

## 2. 下位机协议要求

下位机必须周期上报 Seasky 帧 `cmd_id = 0x0004`。

字段：

| 字段 | 要求 |
|---|---|
| `cmd_id` | `0x0004`，小端 |
| `flags` | bit0 = 1 表示角度有效 |
| payload | 1 个 little-endian `float32` |
| 单位 | rad |
| 方向 | 云台相对底盘逆时针为正 |
| 建议频率 | 50~100 Hz，最低不要低于 20 Hz |

无有效 `0x0004` 时，底盘桥会立即发零速度，导航不会继续用车。禁止用固定 0 度冒充有效角度。

`0x0002` 中的绝对 yaw 不能代替这个相对角。

## 3. 坐标换算

记云台相对底盘角为 `theta`：

```text
v_gimbal = R(-theta) * v_base
v_base   = R(+theta) * v_gimbal
```

- `/cmd_vel` 是 `base_link` 系，底盘桥下发前转到云台系。
- `0x0002` 回传速度是云台系，底盘桥转回 `base_link` 后发布 `/chassis/state`。
- `gimbal_tf_adapter` 用云台位姿和 `theta` 计算 `odom -> base_link`。

适配器换算 twist 时还会扣掉云台相对角速度 `theta_dot`：

```text
w_base = R(+theta) * w_gimbal - [0, 0, theta_dot]
v_base = R(+theta) * v_gimbal - w_base × t_base_gimbal
```

`theta_dot` 由底盘桥对 `0x0004` 的相邻角度差分得到，`±pi` 跨零已处理，并做限幅和低通。没有有效角速度时按 0 处理，但云台角本身无效或超时仍然强制停车。

方向标定：

1. 车头朝前，云台逆时针转。
2. 看 `ros2 topic echo /chassis/state --field gimbal_rel_yaw`。
3. 角度应增大。若减小，把 `src/sentinel_bridge/config/bridge.yaml` 的 `gimbal_yaw_sign` 改成 `-1.0`。

## 4. 话题和 TF

| 名称 | 含义 |
|---|---|
| `/Odometry_gimbal` | FAST-LIO 云台位姿，`odom -> gimbal_yaw_link` |
| `/Odometry` | 适配器输出，`odom -> base_link` |
| `/chassis/state` | 底盘状态、`gimbal_rel_yaw` 及其角速度 |
| `/cmd_vel` | Nav2 输出的 `base_link` 速度 |
| `base_link -> gimbal_yaw_link` | 适配器动态发布 |
| `gimbal_yaw_link -> laser_link` | robot_state_publisher 从 URDF 发布 |

`ChassisState.wz` 是 `0x0002` 里的云台 IMU 角速度 Z，不是底盘自旋角速度，导航代码不要拿它当底盘 `yaw rate`。底盘 `yaw rate` 由 FAST-LIO 位姿和适配器计算。

适配器发布 TF 时，时间戳比 `/Odometry` 再前置 `tf_lead_time`（默认 0.15 s）。
原因：`/scan` 由 `pointcloud_to_laserscan` 用接收时刻打戳，和 TF 打戳几乎同时发生，
谁先谁后没有保证。TF 落后几毫秒时，tf2 在扫描时刻就会报
`extrapolation into the future`，代价地图的 message filter 会把整帧扫描丢掉
（实测 100% 丢）。前置半个发布周期，扫描时刻就永远落在 TF 历史窗口内部。

不要再启动 `joint_state_publisher_gui`。它会和适配器同时发布 `base_link -> gimbal_yaw_link`，导致 TF 冲突。

## 5. 启动

导航、定位或建图默认会自动启动底盘桥和适配器：

```bash
ros2 launch sentinel_localization navigation.launch.py driver:=true
```

单独调试底盘和动态 TF：

```bash
ros2 launch sentinel_bridge base.launch.py
```

底盘桥和适配器已经单独启动时：

```bash
ros2 launch sentinel_localization navigation.launch.py \
    driver:=true start_base:=false
```

## 6. 检查

```bash
ros2 topic hz /Odometry_gimbal
ros2 topic hz /Odometry
ros2 topic echo /chassis/state --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link gimbal_yaw_link
ros2 run tf2_ros tf2_echo gimbal_yaw_link laser_link
```

正常时：

- `/Odometry_gimbal` 约 10 Hz。
- `/Odometry` 约 10 Hz。
- 转动云台时，`base_link -> gimbal_yaw_link` 的 yaw 跟着变。
- 转动云台时，`odom -> base_link` 不应跟着云台一起转。
- 没有 `gimbal_rel_yaw_valid: true` 时，车必须停。

## 7. 当前外参

最新 URDF 的 TF：

```text
base_link -> gimbal_yaw_link:  (0, 0, 0.0011)
gimbal_yaw_link -> laser_link: (0, -0.048785451649317, 0.409451449682230)
```

FAST-LIO 当前配置：

```yaml
body_to_gimbal_T: [-0.011, 0.025495451649317, -0.365331449682230]
body_to_gimbal_R: [1, 0, 0, 0, 1, 0, 0, 0, 1]
```

这个值是按当前轻量 URDF 和 MID360 标称 `extrinsic_T` 推导的候选值：

```text
T_body_gimbal = extrinsic_T - T_gimbal_laser
              = [-0.011, -0.02329, 0.04412]
                - [0, -0.048785451649317, 0.409451449682230]
              = [-0.011, 0.025495451649317, -0.365331449682230]
```

`body_to_gimbal_T` 在 FAST-LIO 里表示 body/IMU 到 gimbal 的平移，不是在 gimbal 下描述 body 原点。这个值**不是实车标定结果**，装车后必须用 LI-Init 或等价方法实测替换；如果 IMU 与雷达坐标轴不完全对齐，还要同时标定 `body_to_gimbal_R`。
