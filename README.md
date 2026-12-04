# 哨兵导航栈（RM 2026）

RK3588S + Livox MID360 + 全向底盘 的 ROS 2 Humble 导航栈。

```
MID360 ──► FAST-LIO ──► /cloud_registered ──► 点云转激光 ──► /scan
              │                                                  │
              └──► /Odometry (odom→base_link)                    │
                                                                 ▼
  map_server ──► AMCL ──► map→odom ──► 代价地图 ──► Nav2（规划/控制/平滑）
                    │                                   │
                loc_guard（监控）                    /cmd_vel
                                                        │
                                                  chassis_bridge ──► STM32
```

---

## 一、现在能干什么

| 能力 | 状态 |
|---|---|
| 雷达驱动、点云、IMU | ✅ |
| FAST-LIO 里程计 | ✅ |
| 建图（slam_toolbox） | ✅ 能建，但当前这张图质量不够 |
| 定位（AMCL + 地图） | ✅ 能跑，需要人工给初始位姿 |
| 点对点导航 | ✅ 已通 |
| 路径平滑（Min-Snap） | ✅ 插件已加载 |
| 底盘控制、键盘遥控 | ✅ |
| 动态避障 | ✅ 已修好（见第五节） |
| 巡逻 / 搜索 | ❌ 没写 |

---

> 📋 所有命令的完整清单见 [`docs/commands.md`](docs/commands.md)

## 二、五分钟跑起来

### 0. 硬件前提

```bash
ip -br addr show eth0        # 必须是 192.168.168.100/24
ls /dev/ttyACM0              # STM32 串口
```

### 1. 进容器

宿主机上执行（**用户必须是 `cat`，不要切 root**）：

```bash
bash ~/sentry_shell.sh
```

容器里 ROS 环境已自动加载，不需要再 source。

> 判断自己在哪：`ls /opt/ros` 有 `humble` 就是容器里，没有就是宿主机。

### 2. 起全套

```bash
# 底盘桥
ros2 launch sentinel_bridge bridge.launch.py

# 导航栈（另开一个终端；不开 RViz）
ros2 launch sentinel_localization navigation.launch.py driver:=true show_rviz:=false

# 可视化（第三个终端）
ros2 run sentinel_localization goal_gui
```

### 3. 定位

**每次启动都要做一次**，因为 AMCL 默认认为车在 (0,0)：

```bash
ros2 run sentinel_localization locate --apply
```

它会输出前几名候选和得分。看到 `✓ 唯一解` 才说明可信。

### 4. 发目标

在 `goal_gui` 里：左键点地图 → Enter。

---

## 三、目录结构

```
src/
├── livox_ros_driver2/      MID360 驱动（第三方，未修改）
├── fast_lio/               FAST-LIO2 里程计（第三方，已裁剪 doc/）
│
├── sentinel_description/   机器人描述（轻量 URDF，无网格）
│   ├── urdf/sentinel.urdf
│   └── launch/description.launch.py
│
├── sentinel_interfaces/    消息定义
│   ├── msg/LocalizationStatus.msg
│   └── msg/ChassisState.msg
│
├── sentinel_localization/  定位 + 工具 + 全部 launch
│   ├── src/loc_guard.cpp
│   ├── scripts/locate.py           暴力匹配定位
│   ├── scripts/goal_gui.py         轻量可视化 + 点目标
│   ├── scripts/activate_nav.sh     生命周期兜底
│   ├── launch/mapping.launch.py
│   ├── launch/localization.launch.py
│   ├── launch/navigation.launch.py
│   ├── config/{amcl_params,nav2_params,slam_toolbox,loc_guard}.yaml
│   └── rviz/{mapping,navigation}.rviz
│
├── sentinel_bridge/        底盘桥
│   ├── include/sentinel_bridge/seasky.hpp   CRC + 组帧 + 解析
│   ├── src/chassis_bridge.cpp
│   └── src/keyboard_teleop.cpp
│
├── tdt_nav/                规划库（A* / 动力学 A* / Min-Snap / SFC）
└── tdt_smoother/           Min-Snap 的 Nav2 smoother 插件
```

---

## 四、三个工具

### `locate` — 我在哪

拿当前激光在地图上暴力搜索最匹配的位姿。**不依赖 AMCL，也不依赖初始位姿。**

```bash
ros2 run sentinel_localization locate                # 只算
ros2 run sentinel_localization locate --apply        # 算完写入 AMCL
ros2 run sentinel_localization locate --map xxx.yaml --top 6
```

输出例：

```
  排名    X       Y      朝向     得分    地图上
  ----------------------------------------------------
   1     0.500   0.880   -97.2°   0.889   空闲
   2    -6.450  -0.620    77.9°   0.644   空闲
✓ 唯一解: 领先第二名 0.244
```

**关键是第二列比较**：第一名和第二名差得越多，定位越可信。差得少说明地图有歧义，此时 `--apply` 会拒绝写入。

`--apply` 的三道保险：最高分 < 0.80 不写、有歧义不写、都过了才发 `/initialpose`。

### `goal_gui` — 不卡的可视化 + 航点队列

RViz 在板子上走软件 OpenGL，重绘点云把 CPU 吃满。这个只画静态位图 + 几个图形项。

| 操作 | 效果 |
|---|---|
| 左键点地图 | **追加航点**（可连点多个） |
| 右键点地图 | 设置车的位置（发 `/initialpose`） |
| Enter / 开始 | 按顺序连续走完所有航点 |
| Esc / 暂停 | 取消导航 |
| 撤销 / 清除 | 删航点 / 清空 |
| 循环 | 走完回到第一个，用于巡逻 |

界面叠加：橙色=实时障碍，绿线=全局路径，灰虚线=航线，红圈=当前目标，蓝三角=车。

### `activate_nav` — 生命周期兜底

`nav2_lifecycle_manager` 在负载高时会把节点漏掉（实测卡在 `map_server` 和 `controller_server` 上过）。这个脚本幂等地把 9 个节点推到 active。

`navigation.launch.py` 里已经接了，启动 15 秒后自动跑一次。也可以手动：

```bash
ros2 run sentinel_localization activate_nav
```

---

## 五、踩过的坑（按重要性）

这一节是这份文档最值钱的部分。每一条都是实测出来的，不是推测。

### 1. 局部代价地图一直是空的 → 车不避障

**现象**：有人站到路线上，车直接开过去。

**原因两层**：

- `min_obstacle_height` 默认 **0.0**。激光点从 `base_link` 转到 `odom` 后 z 是 **-0.159**（`base_link` 在 odom 里高度是负的），插入前就被过滤掉了。
- 体素网格 `origin_z: 0.0`，范围 0~0.8 m，-0.159 在网格下方，会被再丢一次。

**修法**：源级 `min_obstacle_height: -1.0`，体素 `origin_z: -0.5`、`z_voxels: 20`。

**验证**：局部代价地图的致命格从 **0** 变成 **2595**。

### 2. `pkill -f ros2` 会杀掉自己

`docker exec bash -c "pkill -f ros2; ..."` 里，`ros2` 匹配到了自己的命令行，shell 当场死掉，后面的命令全不执行。

**修法**：用方括号 `pkill -f '[r]os2'`，或者直接 `docker restart lubancat`。

### 3. 生命周期管理器会卡住

负载高时 `change_state` 服务响应超时，管理器放弃后续所有节点。表现是 `map_server` 停在 unconfigured、AMCL 拿不到地图、位姿在乱飘。

**修法**：`bond_timeout: 0.0` + `activate_nav` 兜底。

### 4. AMCL 恢复参数是个两难

| 设置 | 结果 |
|---|---|
| `recovery_alpha = 0` | 发散后永远回不来 |
| `recovery_alpha = 0.001/0.1` | 地图稀疏时粒子被不断随机注入，位姿每秒跳一米 |

**现在选 0（关掉自动恢复）**，用显式重定位：
- 日常：`locate --apply`
- 彻底不知道在哪：`ros2 service call /reinitialize_global_localization std_srvs/srv/Empty`

实测 `alpha=0` 时全局重定位服务照样有效，所以关掉不损失能力。

### 5. AMCL 静止时不重发位姿 → 协方差是旧的

手动置位后注入协方差 0.09，`loc_guard` 算出 0.28 超过阈值，**一直报 DEGRADED**。

**修法**：协方差只在收到 `/amcl_pose` 后 3 秒内有效，过期按未知处理（显示 `cov_xy: -1.0`）。

### 6. 雷达时钟比主机慢约 1.4 秒

`now() - msg.header.stamp ≈ 1.4 s`，且稳定（是偏移不是延迟）。

- FAST-LIO 点云和 TF 都用雷达时间，**自洽**，没影响
- **`loc_guard` 原先拿消息戳比 `now()` 判超时 → 每帧都判超时**

**修法**：看门狗按**到达时刻**计时，不看消息头。

### 7. launch 参数名会串台

`navigation.launch.py` 里有 `with_rviz`，它 include 的 `localization.launch.py` 里也有 `with_rviz`。include 时传 `false` 把外层也改成了 false，RViz 起不来。

**修法**：外层改名 `show_rviz`。

### 8. `docker exec` 是 root，`HOME=/root`

改 `/home/cat/.bashrc` 不起作用，因为 root shell 读的是 `/root/.bashrc`。两个都要写。

### 9. `set -u` 和 ROS 的 setup.bash 冲突

ROS 的 setup 脚本引用未定义变量 `AMENT_TRACE_SETUP_FILES`，在 nounset 下 source 直接报错退出。

### 10. 键盘节点需要真 tty

`ros2 run` 起的节点如果 stdin 不是终端，读不到按键。必须在真终端里跑，或者用 pty 包一层。

---

## 六、关键参数与校准数据

### loc_guard 的 score 到底代表什么

在合成的 10×5 m 房间里做过标定（已知真值，人为加偏移）：

| 偏移 | score | 状态 |
|---|---|---|
| 正确 | 1.000 | NORMAL |
| 平移 0.5 m | 0.880 | NORMAL |
| 平移 1.0 m | 0.755 | NORMAL |
| **平移 2.0 m** | **0.689** | **仍然是 NORMAL** |
| 旋转 0.3 rad | 0.735 | NORMAL |
| 旋转 0.6 rad | 0.503 | DEGRADED |
| 旋转 1.2 rad | 0.305 | LOST |

**结论：score 对旋转敏感，对平移几乎不敏感。** 平移 2 米还能拿 0.689。

所以 **不要用 score 判断位置对不对**。判断位置用 `locate` 的候选分差。

### 实测对比（真场景，说明 score 靠不住）

| 位姿 | loc_guard 的 score |
|---|---|
| 错的 (-0.51, -0.45) | 0.848 |
| 对的 (-5.46, 0.69) | 0.768 |

**错的分数更高。** 因为场地特征重复。

### 机器人几何

```
base_link → laser_link:  平移 (0.18219, 0, 0.0479171)，旋转全零
四轮轴距:                0.307 × 0.307 m
轮半径:                  URDF 用 0.072（外廓），固件用 63 mm（滚动半径）
代价地图机器人半径:      局部 0.18 / 全局 0.28
                         （车体实际 0.30x0.30，内切 0.15 / 外接 0.24）
```

---

## 七、已知问题（说在前面）

### 地图是当前最大的瓶颈

现在这张 `field.yaml`：

```
299 × 302 格 @ 0.05 m  →  14.95 × 15.1 m
占据 3.2% / 空闲 32.0% / 未知 64.8%
```

问题：
- **只覆盖了一半场地**（场地是 28 × 15）
- **整体歪了 10~15 度**（建图时车头没摆正，map 系等于当时的车头方向）
- **中间有放射状噪声**（建图时有人走动 / 车体倾斜扫到地面）
- **特征重复**，多个位置得分都超过 0.87

**这就是为什么 AMCL 定不住。** 不是算法问题。

### 其它

| 问题 | 影响 |
|---|---|
| `body_to_base_T` 是旧车外参 | `base_link` 在 odom 里 z=-0.159，靠 `min_obstacle_height: -1.0` 绕过，没真正修 |
| 避障只用单层扫描 | 高度带 0.05~0.55 m，低于 5 cm / 高于 55 cm 的看不见 |
| 没有 3D 避障 | 有 MID360 的点云，但只取了其中一层 |
| 全局重规划 1 Hz | 动态障碍反应有延迟 |
| 没有巡逻/搜索 | `sentinel_behavior` 没写 |
| Min-Snap 最坏耗时没测 | 只在 x86 上测过最坏 126 ms，板子上没量 |

---

## 八、重建地图（下一步该做的）

现在这张图已经到极限。重建流程：

```bash
# 1) 建图
ros2 launch sentinel_localization mapping.launch.py driver:=true

# 2) 推着车走满 28×15，四个角都走到底，回到起点做回环
#    车头对着场地长边起步，否则图是歪的
#    场地清人，走慢点，拐角多停一下

# 3) 保存
ros2 run nav2_map_server map_saver_cli -f /home/cat/maps/field_v2

# 4) 验收
ros2 run sentinel_localization locate --map /home/cat/maps/field_v2.yaml
```

**验收标准**：任意位置的第一名得分 **≥ 0.95**，且**领先第二名 ≥ 0.2**。

如果达不到，说明该区域特征不足或有歧义，需要补走。

---

## 九、编译

```bash
cd ~/tdt_nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

8 个包，从零编译约 **1 分 10 秒**，0 错误。

依赖：PCL 1.12、Eigen 3.4、GTSAM 4.2、OSQP、OsqpEigen、Livox-SDK2、Nav2、rviz2、slam_toolbox、python3-tk、python3-yaml。

---

## 十、硬件与环境

```
主板    LubanCat / RK3588S，Ubuntu 22.04，内核 6.1.84
容器    lubancat，ROS 2 Humble
雷达    MID360，eth0 = 192.168.168.100/24，雷达 192.168.168.3
底盘    STM32，/dev/ttyACM0 @ 115200，Seasky 协议
```

### Seasky 协议（从固件源码扒的，不是猜的）

| | 参数 |
|---|---|
| 帧头 | `0xA5` |
| CRC8 | SHT75 表，多项式 `0x31`，初值 `0x00`，不反射 |
| CRC16 | 反射多项式 `0xA001`，初值 `0xFFFF`，无最终异或 |
| 下行 | 22 字节，`cmd_id=0x0003`，`vx/vy/wz` 小端 float |
| 上行 | 34 字节，`cmd_id=0x0002`，`yaw/pitch/roll` + `vx/vy/wz` |

**注意 CRC16 不是常见的 CCITT（0x1021）**，是反射 0xA001。猜错一个参数帧就永远校验不过。

### 轴向修正

实测键盘 `a`（左移）车往右走，说明固件 `vy` 的符号和 REP-103 相反。

`bridge.yaml` 里：

```yaml
sign_vx: 1.0
sign_vy: -1.0     # 左右反了，翻这个
sign_wz: 1.0
```

同时作用于下发和上报，保证 ROS 侧收发一致。以后哪个轴反了改对应符号即可，不用改固件。

### 遥控器要求

`/chassis/state` 里 `ros_ctrl_active` 必须是 `true`，否则固件拒收 ROS 指令。

```
① 车架空
② SWA 下拨（使能）
③ SWB 下拨（切 ROS 接管）
④ 确认 ros_ctrl_active: true
```
