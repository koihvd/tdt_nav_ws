# 哨兵导航栈（RM 2026）

RK3588S + Livox MID360 + 全向底盘 的 ROS 2 Humble 导航栈。

```
MID360 ──► FAST-LIO ──► /Odometry_gimbal ──► gimbal_tf_adapter ──► /Odometry
              │               (odom→gimbal_yaw_link)       (odom→base_link)
              └──► /cloud_registered ──► 点云转激光 ──► /scan
                                                           │
  map_server ──► AMCL ──► map→odom ──► 代价地图 ──► Nav2 ←──┘
                    │                                   │
                loc_guard（监控）                    /cmd_vel
                                                        │
                                                  chassis_bridge ──► STM32
```

> Nav2 里依次是三段：`SmacPlanner2D`（全局）→ `MinSnapSmoother`（平滑）→ `MPPIController`（局部，2026-12-13 起）。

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
| 局部控制（MPPI） | 🧪 2026-12-13 起换成 `nav2_mppi_controller`，见第十一节 |
| 底盘控制、键盘遥控 | ✅ |
| 动态避障 | ✅ 已通；代价地图高度窗口 2026-12-13 又修过一次（见第五节 11） |
| 巡逻 / 搜索 | ❌ 没写 |

---

> 📋 所有命令的完整清单见 [`docs/commands.md`](docs/commands.md)，动态云台方案见 [`docs/dynamic_gimbal.md`](docs/dynamic_gimbal.md)。

## 二、五分钟跑起来

### 0. 硬件前提

```bash
ip -br addr show eth0        # 必须是 192.168.168.100/24
ls /dev/ttyACM0              # STM32 串口
```

下位机还必须持续发送 `0x0004` 云台相对角；没有有效角度时，底盘桥会强制零速。

### 1. 进容器

宿主机上执行（**用户必须是 `cat`，不要切 root**）：

```bash
bash ~/sentry_shell.sh
```

容器里 ROS 环境已自动加载，不需要再 source。

> 判断自己在哪：`ls /opt/ros` 有 `humble` 就是容器里，没有就是宿主机。

### 2. 起全套

```bash
# 导航栈会自动启动底盘桥和云台 TF 适配器（不开 RViz）
ros2 launch sentinel_localization navigation.launch.py \
    driver:=true show_rviz:=false map:=/home/cat/maps/field_v3.yaml

# 可视化（另一个终端）
ros2 run sentinel_localization goal_gui
```

### 3. 定位

**每次启动/重启都要做一次**，因为 AMCL 默认认为车在 (0,0)：

```bash
ros2 run sentinel_localization locate \
    --map /home/cat/maps/field_v3.yaml --top 8 --beams 150 --apply
```

它会输出前几名候选和得分。三条都满足才可信：

1. 出现 `✓ 唯一解`
2. 第一名在地图上标 **"空闲"**（标"未知"是假解 —— 实测假的能拿 0.973）
3. 领先第二名 **≥ 0.2**

> `--map` 一定要和正在跑的图一致（launch 默认是 `field.yaml`，日常跑的是 `field_v3.yaml`）。
> 重启的正确姿势、以及**什么时候不该做重定位**，见 [第十二节](#十二重启与恢复踩了血坑之后的标准流程)。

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
│   ├── src/gimbal_tf_adapter.cpp
│   ├── launch/base.launch.py
│   └── src/keyboard_teleop.cpp
│
├── tdt_nav/                规划库（A* / 动力学 A* / Min-Snap / SFC）
└── tdt_smoother/           Min-Snap 的 Nav2 smoother 插件
```

---

## 四、工具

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

### `check_still` — 重定位前的静止自检

FAST-LIO 发散时车静止也会报几米每秒，`/scan` 跟着一起烂；这种状态下做 `locate`
会匹配到"未知"区域并给出假高分（见第五节 15）。这个工具把判据做成一条命令：

```bash
ros2 run sentinel_localization check_still
```

它看三件事：IMU 频率、`/Odometry` 的 `twist` 幅值、`/scan` 中位距离的波动。
**退出码 0 才可以继续 `locate --apply`**。完整流程见第十二节。

### `loc_watch` — 定位漂移守护（自动重定位）

导航过程中盯着 `loc_guard`，检测到"飘"就自动做一次重定位。**不是定时重定位**，
原因和完全规则见第十三节。

```bash
ros2 run sentinel_localization loc_watch --ros-args -p map:=/home/cat/maps/field_v3.yaml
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

- FAST-LIO 点云和适配器 TF 都沿用雷达时间，**自洽**，没影响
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

### 11. 车把自己当障碍物 → 局部代价地图清不掉旧障碍（2026-12-13）

**现象**：`goal_gui` 车脚下一直有橙色；MPPI 报 `Optimizer fail to compute path`。

**根因**：局部代价地图的体素网格下界 `origin_z: -0.5`，但动态云台方案下
`odom→base_link` 的 z 是 **-0.547**，激光原点在 odom 里约 **-0.55 ~ -0.60**
—— 传感器原点正好落在网格外，每帧刷：

```
Sensor origin at (x, y, -0.50) is out of map bounds (...) to (...).
The costmap cannot raytrace for it.
```

raytrace 整帧被跳过 → **障碍只标记、永不清除**。车走一圈，旧回波全堆在脚下。

**修法**：`origin_z: -1.0`、`z_voxels: 20`（覆盖 -1.0 ~ +1.0），并显式
`footprint_clearing_enabled: true`。

**验证**：`out of map bounds` 归零；连续采样机器人所在格全为 0、0.25 m 内致命格 0 个。

### 12. MPPI 的 `CostCritic.consider_footprint` 必须是 `false`

局部 costmap 用的是 `robot_radius: 0.18`（圆形），没有多边形 footprint。开 `true` 会让
`controller_server` 在 configure 阶段直接 FATAL：

```
Considering footprint in collision checking but no robot footprint provided in the costmap.
```

以后把 `local_costmap` 改成 footprint 多边形（0.30×0.30 车体）再改回 `true`。

### 13. 这版 nav2（1.1.20）没有 `ax_max / ay_max / az_max`

`strings libmppi_controller.so` 里只有 `vx_max / vx_min / vy_max / wz_max`。
写了不报错，**静默忽略**。加速度限幅实际由 `velocity_smoother.max_accel: 2.0` 负责。

判断参数到底生没生效，只能用 `ros2 param dump`——**日志不会告诉你**。

### 14. 反复重启栈会让 livox 驱动的 IMU 挂掉，只有 `docker restart` 能救

在容器内反复起停导航栈后，驱动日志出现 `bind failed`，`/livox/imu` **Publisher count = 0**。
FAST-LIO 没 IMU 就一直不出 `/Odometry`，TF 里没有 `odom` 帧，整条链
（AMCL / 代价地图 / MPPI）全部报 `Invalid frame ID "odom"`。

**修法**：`docker restart lubancat`，然后按第十二节流程走。**不要**对 livox 驱动用 `SIGKILL`。

### 15. 里程计发散时做 `locate`，会得到假高分并把 AMCL 打歪

驱动状态坏掉后 FAST-LIO 会**发散**：车静止时 `/Odometry` 的 `twist` 报 **1.7 ~ 3.9 m/s**
（峰值见到 82 m/s），`/scan` 的 p50 在 0.8 ~ 7.0 m 之间乱跳。

这种扫描去做 `locate`，会匹配到地图的 **"未知"** 区域并给出 **0.973** 的分数
（正是第六节那条"错的分数更高"），`--apply` 之后 AMCL 跳到错误位姿、协方差涨到 5.5、
`loc_guard` 连续 `LOST`（单帧 jump 9.72 m），表现就是"飘"。

**顺序不能反**：先确认静止一致（判据见第十二节），再做重定位。

### 16. `publish_freq` 千万别提到 20（会让 FAST-LIO 发散）

为了把局部代价地图从 6.4 Hz 提上去，试过把驱动的 `publish_freq` 从 10 改成 20
（MID360 硬件 10 Hz，驱动会把一帧拆成两条消息）。结果：

```
odom->base_link z = -0.5  →  +2.35  →  +5.48 m     （里程计在 z 方向发散）
局部代价地图 6400 格全 0                            （点全被 z 窗口过滤）
/scan 只剩 74 束、0.52~1.45 m                      （扫描本身已经歪了）
locate → 8 个并列 1.000                            （假解）
```

原因：拆帧后每条消息的 point `offset_time` 和 IMU 时间轴对不上，去畸变/同步失效。
**保持 `publish_freq: 10.0`**，代价地图的提频靠改 costmap 参数（resolution / z_voxels /
update_frequency），见 CHANGELOG 2026-12-13 深夜。

### 17. `locate` 的两类假解

| 假解 | 原因 | 现在怎么防 |
|---|---|---|
| 每个位姿都 1.000（并列） | 扫描退化（只剩几十束、全在 1~1.5 m）时，膨胀后的障碍图让多个对称位姿满命中 | 有效光束 < 50 时 `--apply` 直接拒绝 |
| 把扫描点甩出地图的位姿也能拿高分 | 原实现把越界点 `np.clip` 到边界格，边界若是障碍就算命中 | 已改成越界点算**未命中** |

两者都会让 `loc_watch` 的"score ≥ 0.90"判据失效，所以修在 `locate` 侧最划算。

### 18. 局部代价地图已换成 2D `ObstacleLayer`，别再改回 voxel

voxel 的 z 网格会被 **odom 的 z 漂移**搞坏（FAST-LIO 静止漂移 23 mm/29 s，
10 分钟就能漂 0.5 m），传感器原点一出界，marking 和 raytrace 同时失效——
代价地图要么全空、要么旧障碍清不掉。

现在局部代价地图用的是 **2D `ObstacleLayer`**：没有 z 网格，永远不会有
`out of map bounds`，也不受 z 漂移影响。

**改 2D 层时有个坑**：除了每个观测源的 `min/max_obstacle_height`，
`ObstacleLayer` 自己还有一层**层级过滤**，默认 `min_obstacle_height: 0.0`。
扫描平面在 odom 里 z ≈ -0.34，只配源级那套会导致**代价地图全 0**
（看起来像"雷达没数据"，其实是被这层全过滤了）。两套都要配：

```yaml
obstacle_layer:
  min_obstacle_height: -1.5
  max_obstacle_height: 2.0
  scan:
    min_obstacle_height: -1.5
    max_obstacle_height: 2.0
```

以后要上真 3D 避障（多层高度带）再换回 `VoxelLayer`，但**必须先解决 z 漂移**，
否则老问题会原样回来。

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
base_link → gimbal_yaw_link:  平移 (0, 0, 0.0011)，绕 Z 轴转动
gimbal_yaw_link → laser_link: 平移 (0, -0.04878545, 0.40945145)，绕 X 转 180°（MID360 倒装）
四轮中心:                      最新 CAD 坐标，轴距约 0.315 × 0.315 m
轮半径:                        URDF 用 0.072（外廓），固件用 63 mm（滚动半径）
FAST-LIO 外参:                 body_to_gimbal_T = (-0.011, 0.02549545, -0.36533145)（URDF 推导，待实车标定）
代价地图机器人半径:            局部 0.18 / 全局 0.28
                               （车体实际 0.30x0.30，内切 0.15 / 外接 0.24）
odom→base_link 的 z:           ≈ -0.547（决定局部 costmap 的 z 窗口下界，见坑 11）
```

> **MID360 是倒着装的**（透光罩朝下），所以：
> - `/Odometry_gimbal` 的 roll ≈ ±180° 是**正常现象**，不是姿态解算错了；
> - `gimbal_tf_adapter` 会把 roll/pitch 投影掉，只留平面 yaw 给 `base_link`；
> - 外参 `body_to_gimbal_R` 保持单位阵 —— 改成 Rx(180) 会让那个 −0.365 m 的
>   z 补偿跟着转反，odom 整体偏 0.73 m，**不要动**。
> - 如果哪天推车往前、`/Odometry` 的 `twist.linear.x` 是负的，说明雷达 x 轴朝后，
>   把 URDF 里 `laser_joint` 的 rpy 改成 `(3.14159265 0 3.14159265)`。

---

## 七、已知问题（说在前面）

### 地图是当前最大的瓶颈

现在跑的是 `field_v3.yaml`（旧图 `field.yaml` / `field_v2.yaml` 还在 `~/maps`）：

```
295 × 269 格 @ 0.05 m  →  14.75 × 13.45 m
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
| FAST-LIO 外参是 URDF 推导值 | 不是实车标定；装车后必须用 LI-Init 等工具重新标定 |
| 避障只用单层扫描 | 高度带 0.05~0.55 m，低于 5 cm / 高于 55 cm 的看不见 |
| 没有 3D 避障 | 有 MID360 的点云，但只取了其中一层 |
| 全局重规划 3 Hz | 已从 1 Hz 提到 3 Hz（行为树 `RateController`），仍有约 330 ms 延迟 |
| 没有巡逻/搜索 | `sentinel_behavior` 没写 |
| Min-Snap 最坏耗时没测 | 只在 x86 上测过最坏 126 ms，板子上没量 |
| MPPI 最坏耗时没测 | 板子上只量过平均 CPU（13~15%），**P99 未测** |
| AMCL 一旦 LOST 不会自恢复 | `recovery_alpha=0`，只能手动 `locate --apply` |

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
cd ~/tdt_nav_ws_dynamic_gimbal
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

8 个包，从零编译约 **1 分 10 秒**，0 错误。

> `config/` 是 `--symlink-install` 软链的，改 `nav2_params.yaml` / `amcl_params.yaml`
> **不用重编**，重启导航即可生效。脚本（`goal_gui` / `locate` / `map_build`）是拷贝安装的，
> 改了要 `colcon build --packages-select sentinel_localization`。

依赖：PCL 1.12、Eigen 3.4、GTSAM 4.2、OSQP、OsqpEigen、Livox-SDK2、Nav2（含 `nav2_mppi_controller`）、rviz2、slam_toolbox、python3-tk、python3-yaml。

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

> 底盘断电后 `/dev/ttyACM0` 会重新枚举（`ls -l /dev/ttyACM0` 看时间戳），
> `chassis_bridge` 有 500 ms 重连，但**整栈重启一次更稳**。

---

## 十一、局部控制器：MPPI（2026-12-13 起）

`FollowPath` 现在挂的是 `nav2_mppi_controller::MPPIController`（采样式 MPC）。
DWB 的参数**整段保留**在同一个 yaml 的 `DWB:` 条目里，回退只需改行为树的 `controller_id`。

### 参数要点

| 参数 | 值 | 为什么 |
|---|---|---|
| `motion_model` | `Omni` | 车能横移、不能自转 |
| `wz_max` | `0.0` | mode 2 固件清零 wz；不锁死会"想去转但转不动"而卡死 |
| `batch_size` / `time_steps` / `model_dt` | 1000 / 40 / 0.05 | 2 s 时域。板子压不住再降（500 / 32），`model_dt` 别动 |
| `vx_max` / `vx_min` / `vy_max` | 1.0 / -0.5 / 1.0 | **MPPI 没有 `max_speed_xy`**，对角能到 √2 ≈ 1.41 m/s |
| `critics` | Constraint / Cost / Goal / PathAlign / PathFollow | 砍掉 GoalAngle / PathAngle / PreferForward（车头不可控、全向要横移） |
| `CostCritic.consider_footprint` | `false` | 见坑 12，开 true 会 configure 崩 |
| `odom_topic`（controller_server 级） | `/Odometry` | MPPI 拿当前速度做初始状态；配错就一顿一顿（见坑 13 的同类问题：默认值是 `odom`） |

### 换控制器后观察到的

- 目标刚下发的前 1~2 拍偶发 `Optimizer fail to compute path`，BT 清图后自愈。
  每次都卡就先调 `PathFollowCritic.threshold_to_consider` / `prune_distance`。
- 实测 `/Odometry` 10~11 Hz、`/scan` 8~10 Hz 时 `controller_server` 约 **13~15% CPU**。
- **P99 没量**。只有平均值，别当成结论 —— 和 Min-Snap 那个坑一样。

### 切回 DWB

```bash
# 行为树 navigate_replan_fast.xml:
#   <FollowPath path="{path}" controller_id="FollowPath"/>   →  controller_id="DWB"
# 或者把 nav2_params.yaml 里 FollowPath.plugin 换回 dwb_core::DWBLocalPlanner
```

两者同时加载（`controller_plugins: ["FollowPath", "DWB"]`），切换不用重编译。

---

## 十二、重启与恢复（踩了血坑之后的标准流程）

### 唯一可靠的重启方式

```bash
docker restart lubancat
bash /home/cat/nav_up.sh /home/cat/maps/field_v3.yaml
sleep 60          # 等 FAST-LIO 静态初始化 + 生命周期走完
# ↓ 先做静止自检，通过后再重定位
ros2 run sentinel_localization check_still   # 判据见下表
ros2 run sentinel_localization locate \
    --map /home/cat/maps/field_v3.yaml --top 8 --beams 150 --apply
```

**为什么不能只重启进程**：见坑 14 —— 容器内反复起停栈会让驱动的 IMU 挂掉，
FAST-LIO 不出里程计，整条链断。只有 `docker restart` 能清干净。

### 重定位前的判据（缺一条就别信结果）

| 检查 | 阈值 | 含义 |
|---|---|---|
| 车静止时 `/Odometry` 的 `twist.linear` 幅值 | **< 0.5 m/s** | 发散时会报几米每秒（坑 15） |
| `/scan` 的 p50 波动（std） | **< 0.4 m** | 扫描跟着里程计一起烂的征兆 |
| `locate` 第一名标记 | **"空闲"** | 标"未知"是假解 |
| 第一名领先第二名 | **≥ 0.2** | 分差小说明地图有歧义 |

写完后 `loc_guard` 应在 2~3 帧内回到 `state=0 NORMAL`、`score ≈ 0.93`。

### 车已经在"飘"时的处置顺序

1. **先停控制链路**（别在错误位姿下继续开）：
   `pkill -TERM -f 'nav2_controller/controller_server'`、`pkill -TERM -f 'nav2_bt_navigator/bt_navigator'`
2. `docker restart lubancat` + 重新起栈
3. 静止自检 → 重定位 → 看 `loc_guard`

**不要**在 `loc_guard` 报 `LOST` 时去改 AMCL 参数或者灌位姿——先确认里程计是好的。

---

## 十三、定位漂移守护：`loc_watch`（2026-12-13）

导航过程中自动检测"飘"并做一次重定位。**刻意不做"每 N 秒调一次 locate"**。

### 为什么不做定时重定位

1. 一次 `locate` 墙钟 **3~5 秒**（起节点 ~1 s + 粗搜 0.4 s + 8 个候选精搜 + `--apply` 连发 2 s），比 2 秒还长；
2. `/initialpose` 会**重置 AMCL 的粒子滤波**。每 2 秒灌一次，等于把 500~2000 粒子的 MCL
   降级成单帧暴力匹配器——没有时序、没有里程计先验，对噪声更敏感，**只会更飘**；
3. 板子上 FAST-LIO 已占约 28% CPU、MPPI 约 15%，常驻全图 numpy 搜索会挤掉局部代价地图
   的更新（实测已经只有 6.9 Hz）。

### 实际流程

```
loc_guard（5 Hz，已有）→ 判"可疑"
      → 车在动? 先取消导航，等停
      → 静止 ≥ 1 s
      → 跑 locate（只算不写）
      → 强解判据
      → 写 /initialpose（连发 2 s）
```

| 环节 | 规则（都可用 `-p` 覆盖） |
|---|---|
| 触发 | `LOST` 持续 ≥ 2 s，**或** `DEGRADED` 持续 ≥ 5 s 且 `jump > 0.30 m` |
| 行驶中 | **只取消导航**（`/navigate_to_pose/_action/cancel_goal` 目标 id 全零 = 取消全部），绝不跳位 |
| 静止 | `\|v\| < 0.10 m/s` 持续 ≥ 1 s |
| 强解 | `score ≥ 0.90` **且** `gap ≥ 0.20` **且** 落点标 **"空闲"** |
| 差异 | 与当前 AMCL 位姿差 **> 0.30 m 或 > 15°** 才写（避免来回横跳） |
| 节流 | 冷却 **60 s**；**10 分钟最多 3 次**，用完就停下来喊人 |

### 用法

```bash
# 正常：自动检测 + 自动写入
ros2 run sentinel_localization loc_watch \
    --ros-args -p map:=/home/cat/maps/field_v3.yaml

# 只观察不写（想先看触发得对不对）
ros2 run sentinel_localization loc_watch \
    --ros-args -p map:=/home/cat/maps/field_v3.yaml -p enable:=false
```

日志：`/home/cat/loc_watch.log`。启动时会打印全部阈值，便于核对。

### 它救不了什么

| 场景 | 说明 |
|---|---|
| **里程计发散**（坑 15） | `locate` 的输入就是坏的，会给出假高分。这种要 `docker restart`，不是重定位。所以"静止 + LOST"才判位姿错；"行驶中 LOST"更可能是里程计坏 |
| 地图没覆盖的区域 | `locate` 会落到"未知"区被拒——**拒绝比乱写安全** |
| 系统性定位问题 | 10 分钟 3 次用完就停，说明该修图/修里程计，不是靠重试 |
