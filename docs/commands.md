# 命令行速查

所有命令分两种执行位置：

- **【宿主】** 在 MobaXterm 的 `lubancat (cat)` 标签里，用户必须是 `cat`
- **【容器】** 先执行 `bash ~/sentry_shell.sh` 进去，ROS 环境已自动加载

> **宿主机上可以直接跑 `map_build` / `goal_gui` / `locate`。**
> 这三个在 `/usr/local/bin` 里有包装脚本（`/usr/local/bin/sentry`），会自动
> `docker exec` 进容器并 source 好环境，所以不用先 `sentry_shell.sh`。
> 其它 `ros2 ...` 命令还是得进容器，否则会报 `ros2: 未找到命令`。

---

## 0. 进容器

```bash
# 【宿主】
bash ~/sentry_shell.sh
```

判断自己在哪：

```bash
ls /opt/ros          # 有 humble = 容器里，没有 = 宿主机
```

> ⚠️ 不要在宿主机上切 root。root 的 PATH 里没有 docker，而且宿主机没有 `/opt/ros`。

---

## 1. 硬件自检

```bash
# 【宿主】
ip -br addr show eth0            # 必须 UP + 192.168.168.100/24
ping -c 3 192.168.168.3          # 雷达，应该 0% 丢包，1~2 ms
ls -l /dev/ttyACM0               # STM32 串口
lsusb | grep -i ch34             # 串口芯片是否识别
```

没配网卡的话：

```bash
# 【宿主】
sudo ip addr add 192.168.168.100/24 dev eth0
sudo ip link set eth0 up
```

---

## 2. 启动

### 2.1 只测底盘和动态 TF

```bash
# 【容器】
ros2 launch sentinel_bridge base.launch.py
```

### 2.2 键盘遥控（另开一个终端）

```bash
# 【容器】
ros2 run sentinel_bridge keyboard_teleop
```

```
w/s 前进后退   a/d 左右平移   q/e 左右转
空格 停车      +/- 调速       ESC 退出
```

**必须在真终端里跑**，`ros2 run` 通过管道启动时读不到按键。

### 2.3 建图

推荐用一条龙脚本：

```bash
# 【容器】起建图（会先查网卡/链路/串口/云台角/扫描数据）
ros2 run sentinel_localization map_build start

# 推着车走完之后
ros2 run sentinel_localization map_build save field_v2
ros2 run sentinel_localization map_build verify field_v2

# 停
ros2 run sentinel_localization map_build stop
```

| 子命令 | 说明 |
|---|---|
| `start [--rviz]` | 起建图。`--rviz` 需要 X11 转发 |
| `status` | launch 在不在、关键话题有没有、云台角有效不 |
| `save [名字]` | 存到 `/home/cat/maps/<名字>`，默认 `field_v2`，存完自动算占据率 |
| `verify [名字]` | 用 `locate` 验收（目标：第一名 ≥0.95 且领先 ≥0.2） |
| `stop` | 停建图并清掉孤儿进程 |

手动只起 launch（老办法）：

```bash
# 【容器】
ros2 launch sentinel_localization mapping.launch.py driver:=true
```

带 RViz：`... driver:=true`（默认就带，`with_rviz:=false` 可关）

> 建图时 `gimbal_tf_adapter` 会用 `stamp_mode:=input`，让 TF 和 `/scan` 都用雷达时间戳。
> 这是建图 launch 自动传的，不要手改成 `now`，否则图会沿运动方向糊掉。

### 2.4 定位 + 导航（日常用这个）

```bash
# 【容器】
ros2 launch sentinel_localization navigation.launch.py driver:=true show_rviz:=false
```

启动约 50 秒。会自动跑一次 `activate_nav` 兜底。

`navigation` / `localization` / `mapping` 默认会一起启动底盘桥和云台 TF 适配器。不要再手动起一份；需要分开调试时传 `start_base:=false`。

### 2.5 只定位，不启 Nav2

```bash
# 【容器】
ros2 launch sentinel_localization localization.launch.py driver:=true with_rviz:=false
```

### 2.6 换地图

```bash
# 【容器】
ros2 launch sentinel_localization navigation.launch.py \
    driver:=true show_rviz:=false \
    map:=/home/cat/maps/field_v2.yaml
```

### 2.7 常用参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `driver` | `false` | 是否一起启 MID360 驱动 |
| `show_rviz` | `true` | 是否开 RViz（板子上建议关） |
| `with_rviz` | `true` | `mapping`/`localization` 用这个名 |
| `map` | `/home/cat/maps/field.yaml` | 地图路径 |
| `start_lio` | `true` | FAST-LIO 是否一起启 |
| `init_x/init_y/init_yaw` | `0` | 初始位姿 |
| `start_base` | `true` | 是否一起启动底盘桥和云台 TF 适配器 |
| `device` | `/dev/ttyACM0` | STM32 串口设备 |

---

## 3. 三个工具

### 3.1 `locate` — 我在哪

```bash
# 【容器】只算，不动 AMCL
ros2 run sentinel_localization locate

# 算完直接写入 AMCL（有三道保险）
ros2 run sentinel_localization locate --apply

# 多看几个候选 / 换地图
ros2 run sentinel_localization locate --top 6
ros2 run sentinel_localization locate --apply --map /home/cat/maps/field_v2.yaml
```

输出里看**第一名和第二名的分差**：

```
✓ 唯一解: 领先第二名 0.244      → 可以用
⚠ 歧义: 只领先 0.012           → 地图特征不够，别信
```

### 3.2 `goal_gui` — 可视化 + 航点队列

```bash
# 【容器】
ros2 run sentinel_localization goal_gui

# 换地图
ros2 run sentinel_localization goal_gui --ros-args -p map:=/home/cat/maps/field_v2.yaml
```

| 操作 | 效果 |
|---|---|
| **左键点地图** | **追加一个航点**（红圈带编号） |
| 右键点地图 | 设车的位置（发 `/initialpose`） |
| **Enter / 开始** | 下发航线，从第 1 个连续走完 |
| **Esc / 暂停** | 取消当前导航 |
| **撤销** | 删掉最后一个航点 |
| **清除** | 清空所有航点 |
| **循环** | 走完回到第 1 个；只有 1 个航点时自动忽略 |
| `+` / `-` | 缩放 |

**航点队列怎么用：**

```
① 左键连点若干个点 → 它们按点击顺序编号 1、2、3...
② 勾不勾「循环」看你想要单程还是巡逻
③ 按 Enter 或点「开始」
④ 它会走到 1，到达后自动发 2，2 到了发 3……
```

走的途中可以继续左键加点，**新点会接在队尾**，下一次到达后生效。

界面上看到的东西：

| 颜色 | 含义 |
|---|---|
| 橙色 | 局部代价地图的**实时障碍** |
| 绿线 | Nav2 算出的全局路径（3 Hz 刷新） |
| 灰虚线 | 航点之间的连线（勾了循环就闭合） |
| 白圈/红圈 | 航点；**红圈是当前目标** |
| 蓝色三角 | 车的位置和朝向 |

> 注意：局部代价地图的障碍叠加大概吃 15% CPU。不需要的话把「障碍」勾选框关掉。

### 3.3 `activate_nav` — 生命周期兜底

```bash
# 【容器】
ros2 run sentinel_localization activate_nav

# 只激活指定节点
ros2 run sentinel_localization activate_nav map_server amcl
```

---

## 4. 看状态

### 4.1 定位

```bash
# 【容器】定位质量（最重要的一个）
ros2 topic echo /localization/status

# 只看关键字段
ros2 topic echo /localization/status --field score
ros2 topic echo /localization/status --field state

# AMCL 位姿
ros2 topic echo /amcl_pose --once
ros2 topic echo /amcl_pose --once --field pose.pose.position
```

`state` 含义：`0` 正常 / `1` 降级 / `2` 丢失 / `3` 未知

### 4.2 底盘

```bash
# 【容器】
ros2 topic echo /chassis/state --once

# 只看关键三项
ros2 topic echo /chassis/state --once --field ros_ctrl_active
ros2 topic echo /chassis/state --once --field rx_frames

# 云台相对角必须持续有效，否则底盘桥会强制零速
ros2 topic echo /chassis/state --once --field gimbal_rel_yaw
ros2 topic echo /chassis/state --once --field gimbal_rel_yaw_valid
```

必须看到 `ros_ctrl_active: true` 才会接受 ROS 指令；同时 `gimbal_rel_yaw_valid` 必须为 `true`，下位机要持续发送 `0x0004`。

### 4.3 数据流

```bash
# 【容器】
ros2 topic hz /livox/lidar         # 10 Hz
ros2 topic hz /livox/imu           # 200 Hz
ros2 topic hz /cloud_registered    # 10 Hz
ros2 topic hz /scan                # 10 Hz
ros2 topic hz /Odometry_gimbal     # 10 Hz，FAST-LIO 云台位姿
ros2 topic hz /Odometry            # 10 Hz，适配器输出的底盘位姿
ros2 topic hz /chassis/state       # 200 Hz
ros2 topic hz /cmd_vel             # 20 Hz（有目标时）
```

### 4.4 TF

```bash
# 【容器】
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo base_link gimbal_yaw_link  # z=0.0011，航向随云台变化
ros2 run tf2_ros tf2_echo gimbal_yaw_link laser_link # (0, -0.0488, 0.4095)
```

### 4.5 代价地图

```bash
# 【容器】局部代价地图有没有障碍物（避障是否在工作的关键指标）
ros2 topic echo /local_costmap/costmap --once --field info
```

想看难度量：

```bash
# 【容器】
ros2 topic echo /local_costmap/costmap --once --field data | head -c 300
```

### 4.6 生命周期

```bash
# 【容器】
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
```

健康时全是 `active [3]`。

---

## 5. 节点操控

### 5.1 手动激活

```bash
# 【容器】顺序有讲究：map_server 必须在 amcl 之前
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 lifecycle set /amcl configure
ros2 lifecycle set /amcl activate
```

### 5.2 全局重定位

```bash
# 【容器】彻底不知道车在哪时用
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

---

## 6. 发目标（不用 GUI）

```bash
# 【容器】规划到 (2.0, 1.0)，不执行
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}, use_start: false}"

# 真的导航过去
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

---

## 7. 建图

```bash
# 【容器】1. 建图模式
ros2 launch sentinel_localization mapping.launch.py driver:=true

#        2. 推着车走满全场，回到起点做回环

#        3. 保存（另开终端）
mkdir -p /home/cat/maps
ros2 run nav2_map_server map_saver_cli -f /home/cat/maps/field_v2

#        4. 验收
ros2 run sentinel_localization locate --map /home/cat/maps/field_v2.yaml
```

验收标准：第一名 **≥ 0.95**，且领先第二名 **≥ 0.2**。

QoS 报错时加参数：

```bash
ros2 run nav2_map_server map_saver_cli -f /home/cat/maps/field_v2 \
  --ros-args -p map_subscribe_transient_local:=true
```

---

## 8. 停止

### 8.1 停单个

```bash
# 【容器】注意方括号！否则 pkill 会匹配到自己的命令行
pkill -9 -f '[n]avigation.launch'
pkill -9 -f '[l]oc_guard'
pkill -9 -f '[g]oal_gui'
```

### 8.2 停全部 ROS

```bash
# 【宿主】最可靠：重启容器
docker restart lubancat
```

容器起来后要重新起底盘桥和导航栈。

### 8.3 看日志

```bash
# 【容器】
tail -f /tmp/nav.log         # 导航栈
tail -f /tmp/bridge.log      # 底盘桥
tail -f /tmp/gui.log         # goal_gui
tail -f /tmp/lg.log          # loc_guard（单独起的）
```

---

## 9. 编译

```bash
# 【容器】
cd ~/tdt_nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 只编一个包
colcon build --packages-select sentinel_localization

# 从零编译（先删产物）
rm -rf build install log
colcon build --symlink-install
```

编完记得给脚本加执行位（`--symlink-install` 有时会丢）：

```bash
chmod +x ~/tdt_nav_ws/install/sentinel_localization/lib/sentinel_localization/*
```

---

## 10. 排障对照表

| 症状 | 先查什么 | 命令 |
|---|---|---|
| 车不避障 | 局部代价地图有没有障碍 | `ros2 topic echo /local_costmap/costmap --once --field info` |
| 车不动 | 遥控在不在 ROS 档 | `ros2 topic echo /chassis/state --once --field ros_ctrl_active` |
| 车不动 | `/cmd_vel` 有没有人发 | `ros2 topic info /cmd_vel` |
| 定位乱飘 | 地图有没有歧义 | `ros2 run sentinel_localization locate --top 4` |
| 定位乱飘 | 是不是没初始化位姿 | `ros2 topic echo /amcl_pose --once` |
| 定位报"激光超时" | `/scan` 在不在发 | `ros2 topic hz /scan` |
| 定位报"等待地图" | map_server 激活没 | `ros2 lifecycle get /map_server` |
| Nav2 节点没起来 | 生命周期管理器卡住 | `ros2 run sentinel_localization activate_nav` |
| 雷达没数据 | 网卡通不通 | `ping 192.168.168.3` |
| 串口打不开 | 设备在不在 | `ls -l /dev/ttyACM0` |
| `ros2: 未找到命令` | 你在宿主机 | `ls /opt/ros` → 没有就 `bash ~/sentry_shell.sh` |
| `docker: 未找到命令` | 你切了 root | 退回 `cat` 用户 |

---

## 11. 一页流程（复制粘贴用）

```bash
# ── 宿主机 ──────────────────────────
ssh cat@192.168.28.215
ip -br addr show eth0                 # 192.168.168.100/24
ping -c 2 192.168.168.3               # 雷达通
bash ~/sentry_shell.sh                # 进容器
```

```bash
# ── 容器 ────────────────────────────
ros2 launch sentinel_bridge bridge.launch.py
```
```bash
# ── 容器（第二个终端）──────────────
ros2 launch sentinel_localization navigation.launch.py driver:=true show_rviz:=false
# 等约 50 秒
```
```bash
# ── 容器（第三个终端）──────────────
ros2 run sentinel_localization locate --apply     # 先定位
ros2 run sentinel_localization goal_gui           # 再点目标
```
```
# ── 车上 ────────────────────────────
遥控 SWA 下拨（使能）
遥控 SWB 下拨（切 ROS）
确认 ros2 topic echo /chassis/state --once --field ros_ctrl_active → true
```
