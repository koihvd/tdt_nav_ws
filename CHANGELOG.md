# 改动记录

## 2026-12-13 深夜 — 代价地图提频 / publish_freq 试验（失败） / locate 加固

### 一、局部代价地图刷新率 6.36 → 12.1 Hz

| 参数 | 原 | 现 |
|---|---|---|
| `resolution` | 0.05 | **0.075** |
| `update_frequency` | 10 | **20** |
| `publish_frequency` | 10 | **20** |
| `voxel_layer.origin_z` | -1.0 | **-1.0（不动）** |
| `z_resolution` | 0.10 | **0.05** |
| `z_voxels` | 20 | **16** |

体素 28.8 万 → 10.2 万（-64%），格子 14400 → 6400（-55%）。
CPU：`controller_server` 26.3% → **5~10%**，`planner_server` 16.7% → **4.7%**。

**踩坑**：先试过把 z 窗口收窄到 -0.70~-0.32（8 层），立刻冒出 38 条/分钟的
`Sensor origin ... out of map bounds`。costmap 里的"传感器原点 z"实测能到 **-0.83**
（比 `odom->base_link` 低约 0.34 m，且在 -0.50 / -0.60 / -0.83 之间漂）。
**下界必须留在 -1.0，只能压层数。**

### 二、`publish_freq: 10 → 20`：失败，已回退

现象：`odom->base_link` 的 z 从 **-0.5** 漂到 **+2.35 → +5.48 m**；扫描点整体移出
costmap 的 z 窗口 → 局部代价地图变空（6400 格全 0）；`/scan` 只剩 74 束；
`locate` 给出 **8 个并列 1.000** 的假解；`loc_watch` 连续 5 次"飘了+车在动 → 取消导航"。

原因：驱动把 10 Hz 一帧拆成两条消息后，每条消息的 point `offset_time` 与 IMU
时间轴对不上，FAST-LIO 的去畸变/同步失效。**MID360 硬件帧率就是 10 Hz，跟着它走。**

### 三、`locate.py` 加固

| 改动 | 说明 |
|---|---|
| `_hit_or_zero()` | 地图外的光束**算未命中**，不再 `np.clip` 到边界格。<br>潜在 bug：若地图边界是障碍，任何把点甩出地图的位姿都能刷出 1.000 |
| 退化扫描守卫 | 有效光束 **< 50** 时打印警告，且 `--apply` 直接拒绝。<br>起因：一次扫描只剩 74 束、全部 0.52~1.45 m，多个位姿并列满分 |

验证：clamp 复现用例 0.208 → **0.183**（该图边界是空闲的，所以影响小，但逻辑已正确）；
真实 `locate` 仍唯一解 **(0.110, -1.020, -155.7°) score 0.920**，无回归。

### 四、局部代价地图从 VoxelLayer 换成 ObstacleLayer（2D）—— 治本

**为什么**：voxel 有 z 网格，而 odom 的 z 会漂（FAST-LIO 静止漂移 23 mm/29 s
≈ 0.8 mm/s）。实测 10 分钟内 `odom->base_link` 的 z 从 **-0.5 漂到 +0.27**
（另一次漂到 **-0.83**）。传感器原点一旦跑出网格，每帧刷
`Sensor origin ... out of map bounds`（一次累积 **3692 条**），marking 和 raytrace
**同时失效**：代价地图要么全空（看不见障碍）、要么旧障碍清不掉（又变回"把自己当障碍"）。
任何固定的 `origin_z` 都只能撑 20~30 分钟。

输入本来就是单层 `LaserScan`，不需要 3D。

**改动**：`plugins: ["voxel_layer", ...]` → `["obstacle_layer", ...]`，删掉
`origin_z / z_voxels / z_resolution / publish_voxel_map / mark_threshold`。

**踩坑**：换成 2D 层后代价地图**全 0**。原因是 `ObstacleLayer` 除了每个观测源的
`min/max_obstacle_height`，还有一层**层级过滤**，默认 `min_obstacle_height: 0.0`；
扫描平面在 odom 里 z ≈ **-0.34**，被整片过滤。补上：

```yaml
obstacle_layer:
  min_obstacle_height: -1.5     # 层级过滤（源级那套管不到它）
  max_obstacle_height: 2.0
  scan:
    min_obstacle_height: -1.5
    max_obstacle_height: 2.0
```

**验证**：`out-of-bounds` **0 条**；代价地图 **1687 个致命格**（非空）；
0.5 m 内 **0 个**；刷新率 **12.4 Hz**；`loc_guard` NORMAL 0.92；ERROR 0；
IMU 204 Hz、`/Odometry` 10.4 Hz、`/scan` 10.7 Hz。

**代价**：以后要上真 3D 避障（多层高度带）得换回 VoxelLayer，并且要解决 z 漂移
（否则老问题会原样回来）。

## 2026-12-13 晚 — 定位漂移守护 loc_watch（自动重定位）

### 背景

导航过程中 AMCL 一旦飘，`recovery_alpha=0` 让它永远不会自己回来，只能人工跑
`locate --apply`。希望它能自动发现并自救。

**明确否决的方案**：每 2 秒调一次 `locate`。理由：

- 一次 `locate` 墙钟 3~5 s（含 `--apply` 的 2 s 连发），比周期还长；
- `/initialpose` 会重置 AMCL 的粒子滤波，定时灌 = 把 MCL 降级成单帧匹配器；
- 板子 CPU 已吃紧（FAST-LIO 28% + MPPI 15%），常驻全图搜索会挤掉代价地图。

### 新增

| 文件 | 说明 |
|---|---|
| `sentinel_localization/scripts/loc_watch.py` | 定位漂移守护，约 300 行 |
| `sentinel_localization/CMakeLists.txt` | 注册 `loc_watch` |

**逻辑**（详见 README 第十三节）：

1. 触发：`LOST` ≥ 2 s，或 `DEGRADED` ≥ 5 s 且 `jump > 0.30 m`；
2. 车在动 → **取消导航**（`cancel_goal` 全零）等停，绝不跳位；
3. 静止 ≥ 1 s → 跑 `locate`（只算不写）；
4. 强解：`score ≥ 0.90` 且 `gap ≥ 0.20` 且落点="空闲"；
5. 与当前 AMCL 差 > 0.30 m 或 > 15° 才写 `/initialpose`（连发 2 s）；
6. 冷却 60 s，10 分钟最多 3 次，用完停手。

### 验证（板上）

```
解析函数自测: 唯一解 → (0.21,-0.37,-166.4°) score 0.96 gap 0.260 空闲  ✓
             歧义+未知 → gap 0.000、落点"未知"                        ✓（会被拒）
空跑 25 秒   : 日志仅启动 1 行，无误触发                                ✓
当时 loc_guard: state=0 NORMAL score≈0.76 jump≈0                        ✓
```

**没有验证的部分**：真实触发路径（需要人为制造 LOST）。要么现场把它弄飘一次，
要么等它自然触发——日志会完整记录"为什么触发/为什么拒绝"。

### 已知取舍

- "行驶中 LOST"只取消导航、不重定位。因为那种情况更可能是里程计坏了（坑 15），
  重定位会把坏扫描的结果写进 AMCL。
- 它会**打断正在跑的任务**（取消导航）。这是用户明确要求的。

## 2026-12-13 — 局部控制器 DWB → MPPI（试验）

### 背景

DWB 是"每个周期独立采样一对 (vx, vy)，再用 critics 挑一个"。mode 2（车头跟随云台、
固件清零 wz）下它已经被砍到只剩 5 个 critic，能用的信息很少：拐角容易顿、贴障碍时
速度选择不连续，前方有人插进来只能等 3 Hz 重规划。

MPPI 是采样式 MPC：在一个 2 s 时域内采样整条控制序列，按 critics 加权求最优，直接吃
局部代价地图（CostCritic），输出天然连续。它是官方包，不用自己写算法。

### 改动

只动了一个文件，`sentinel_localization/config/nav2_params.yaml`：

| 位置 | 改动 |
|---|---|
| `controller_server.odom_topic` | 新增 `odom_topic: /Odometry` + `odom_duration: 0.1` |
| `controller_server.controller_plugins` | `["FollowPath"]` → `["FollowPath", "DWB"]` |
| `controller_server.FollowPath.plugin` | `dwb_core::DWBLocalPlanner` → `nav2_mppi_controller::MPPIController` |
| `controller_server.DWB` | 原 DWB 参数整段搬到这里（内容一字未改） |

行为树 `navigate_replan_fast.xml` **不用动**：它调用的 `controller_id="FollowPath"`
现在就是 MPPI。smoother / velocity_smoother / goal_checker / 3 Hz 重规划全部不变。

### 为什么必须补 odom_topic

`controller_server` 的 `odom_topic` 默认值是 `odom`，而我们的里程计话题是 `/Odometry`
（之前只配在 `velocity_smoother` 上，DWB 不读当前速度所以一直没暴露）。MPPI 用它做初始
状态和坐标系换算，配错的表现是"每周期都当静止起步"，输出一顿一顿。

### 为什么砍掉三个 critic

mode 2 下车头转不动：

- `GoalAngleCritic`（到点对齐朝向）—— 永远做不到，只会拖住到点判定
- `PathAngleCritic`（车头沿路径方向）—— 同上
- `PreferForwardCritic`（惩罚横移/倒车）—— 会直接废掉全向底盘的横移

保留 `ConstraintCritic / CostCritic / GoalCritic / PathAlignCritic / PathFollowCritic`。

### 依赖

镜像里可能没有这个包，先查再装：

```bash
ros2 pkg prefix nav2_mppi_controller || sudo apt install ros-humble-nav2-mppi-controller
```

装完务必 `ros2 param dump /controller_server` 确认参数真的生效 —— YAML 里**未被声明的
参数会被静默忽略，不会报错**，这是最容易"看起来改了其实没改"的地方。

### 回退

把 `navigate_replan_fast.xml` 里的 `controller_id="FollowPath"` 改成 `"DWB"` 即可
（`DWB` 已经作为第二个插件加载），不用改 yaml、不用重编译。

### 上板必查（按顺序）

1. `ros2 param dump /controller_server` 里有 `motion_model: Omni`、`wz_max: 0.0`
2. `ros2 topic echo /cmd_vel`，`angular.z` 恒为 0
3. `controller_server` 日志里当前速度非 0（验证 `odom_topic` 生效）
4. 单周期耗时 P99 < 50 ms（20 Hz）。压不住先 `batch_size: 1000 → 500`，
   再 `time_steps: 40 → 32`，`model_dt` 不动
5. 跑一段有动态障碍的路线，看局部代价地图致命格是否非 0、车是否真的减速/绕行

### 已知风险

- MPPI 没有 DWB 的 `max_speed_xy`，对角方向可达 √2·1.0 ≈ 1.41 m/s，而
  `velocity_smoother` 只按轴钳 1.2。要压幅值就把 `vx_max / vy_max` 一起降到 0.85。
- `global_costmap.track_unknown_space: false`，MPPI 对未知区的处理与 DWB 不同。
  如果车到了图边缘"不敢往前走"，调 `CostCritic.neutral_cost`。
- 定位飘的时候 MPPI 会"精确地追错位置"，这个改动不解决地图/定位问题（见 README 第七节）。
- 本次没在板子上跑过，只做了 YAML 结构校验。`grep` 不会告诉你采样耗时。

### 板上实测（2026-12-13 16:5x，RK3588S + nav2 1.1.20）

编译 8 包 0 错误（fast_lio 2min43s，总共 3min10s）。起车后：

| 检查项 | 结果 |
|---|---|
| `controller_server` | `active [3]` |
| `controller_plugins` | `['FollowPath', 'DWB']` |
| `FollowPath.plugin` | `nav2_mppi_controller::MPPIController` |
| `FollowPath.motion_model / wz_max` | `Omni` / `0.0` |
| 5 个 critic | Constraint 4.0 / CostCritic 300·0.015（圆形碰撞）/ Goal 5.0 / PathAlign 14.0 / PathFollow 全部 loaded |
| `/Odometry` · `/scan` | 10.17 Hz · 9.91 Hz |
| TF | `map→odom`、`odom→base_link` 都在 |
| `nav.log` ERROR | 0 条 |
| controller_server CPU | 12.9%（含空转，**不是** P99） |

**两个必须记住的坑：**

1. **`CostCritic.consider_footprint` 必须是 `false`**。局部 costmap 用的是
   `robot_radius: 0.18`（圆形），没有多边形 footprint；写成 `true` 会让
   `controller_server` 在 configure 阶段抛异常直接 FATAL：

   ```
   Considering footprint in collision checking but no robot footprint provided in the costmap.
   ```

   以后把 `local_costmap` 改成 footprint 多边形（0.30×0.30 车体）再改回 `true`。

2. **这版 nav2_mppi_controller（1.1.20）没有 `ax_max / ay_max / az_max` 参数**。
   `strings libmppi_controller.so` 里只有 `vx_max / vx_min / vy_max / wz_max`。
   写了也不会报错，会被**静默忽略**；加速度限幅实际由 `velocity_smoother`
   的 `max_accel: 2.0` 负责。判断参数到底生没生效，只能用
   `ros2 param dump /controller_server`，看日志看不出来。

### 重启与回退（板子上）

### 2026-12-13 修：车把自己当障碍物（局部代价地图清不掉旧障碍）

**现象**：换上 MPPI 后车不动，日志刷
`Optimizer fail to compute path`；在 goal_gui 里看，车脚下一直有障碍。

**根因不在 MPPI**：`local_costmap.voxel_layer.origin_z: -0.5`，但动态云台方案下
`odom->base_link` 的 z = **-0.547**，激光原点在 odom 里约 **-0.55 ~ -0.60**
—— 传感器原点正落在体素网格下界之外，每帧都报：

```
Sensor origin at (x, y, -0.50) is out of map bounds (...) to (...).
The costmap cannot raytrace for it.
```

raytrace 整帧被跳过 → **障碍只标记、永不清除**。车走一圈把旧回波和自身回波
堆在脚下，最终所有轨迹都被判碰撞。

**修法**：

| 参数 | 原值 | 现值 |
|---|---|---|
| `local_costmap.voxel_layer.origin_z` | -0.5 | **-1.0** |
| `local_costmap.voxel_layer.z_voxels` | 16 | **20**（覆盖 -1.0 ~ +1.0） |
| `local_costmap.footprint_clearing_enabled` | （未设，默认 true） | **显式 true** |

**验证（修后实测）**：

- `out of map bounds` 告警：**0 条**
- 连续采样 8 帧：机器人所在格全为 **0**，0.25 m 内**致命格 0 个**
- 8 个 lifecycle 节点全 `active [3]`，`/Odometry` 11.6 Hz、`/scan` 9.9 Hz
- `Optimizer fail to compute path` 不再出现

**附带踩到的坑**：调试时用 `pkill -KILL` 杀驱动后，`/livox/imu` 不再发布
（驱动日志 `bind failed`），FAST-LIO 因为没有 IMU 一直不出 `/Odometry`，
整条 TF 链断掉（`Invalid frame ID "odom"`）。**换成 `kill -TERM` 优雅重启**
后 IMU 立刻恢复 233 Hz。以后别再对 livox 驱动用 SIGKILL。

### 2026-12-13 晚 补记：反复 SIGKILL 之后 FAST-LIO 会发散，且必须整容器重启才恢复

现象链（一次完整踩坑）：

1. 多次 SIGKILL 驱动后，IMU 推流状态坏掉（`bind failed`）；
2. FAST-LIO 起来后**里程计发散**：车静止时 `/Odometry` 的 `twist` 报
   **1.7 ~ 3.9 m/s**（一度到 82 m/s），`/Odometry` 位姿每秒漂几米；
3. `/scan` 是 `cloud_registered` 投出来的，跟着一起烂：`p50` 在 0.8 ~ 7.0 m 之间乱跳；
4. 这时跑 `locate` 会**误匹配到地图的"未知"区域**，还能给出 0.973 的假高分
   （正是 README 里"错的分数更高"那条），把 AMCL 打到错误位姿 → 表现就是"飘"。

**恢复步骤（顺序不能乱）**：

```bash
docker restart lubancat                       # 只有这一步能清干净 socket/IMU 状态
bash /home/cat/nav_up.sh /home/cat/maps/field_v3.yaml
sleep 60                                      # 等 FAST-LIO 静止初始化 + 生命周期
# 先确认"静止且一致"，再重定位：
python3 /home/cat/.dsh_still.py               # odom|v|<0.5 且 scan p50 波动 <0.4
ros2 run sentinel_localization locate --map /home/cat/maps/field_v3.yaml \
    --top 8 --beams 150 --apply
```

**判据**：`locate` 第一名必须标 **"空闲"**（不是"未知"）且 `领先第二名 ≥ 0.2`；
写完后 `loc_guard` 应在 2~3 帧内回到 `state=0 NORMAL`、`score ≈ 0.93`。

2026-12-13 17:2x 按此流程恢复成功：`(0.760, -0.220, -152.9°)`，score **0.960**，
领先第二名 **0.347**，`/Odometry` 10.2 Hz、静止 |v| 平均 **0.067 m/s**、
`/scan` p50 波动 **0.05 m**。

```bash
# 重启（会顺带起底盘桥/云台适配器）
bash ~/nav_up.sh /home/cat/maps/field_v3.yaml

# 回退到 DWB：把行为树 controller_id 改成 "DWB"，或把 FollowPath.plugin 换回去
```

> 注意：`pkill -f controller_server` 会直接杀掉 `ros2 launch` 里的那个
> controller_server（不是只杀你自己起的测试节点），整条导航只剩半口气。
> 调试时用 `--ros-args -r __node:=cs_test` 之类的独立节点名，别和在线栈同名。

## 2026-12-12 晚 — MID360 倒装显式化

### 背景

MID360 是**倒着装的**（透光罩朝下，CAD 和实车都能看出来）。实测
`/Odometry_gimbal` 的 RPY 是 `roll=178.7° pitch=-0.1°`，也就是 FAST-LIO 输出的
body 系 z 轴朝下。

以前这件事只被两处隐式兜住：

1. FAST-LIO 用 IMU 重力对齐，`odom` 世界系自动是正的；
2. `gimbal_tf_adapter` 把 roll/pitch 直接投影掉，只留平面 yaw。

但 URDF 里 `laser_joint` 写的是 `rpy="0 0 0"`，等于**假设正装**，TF 树在撒谎
（`laser_link` 姿态差 180°）。现在没人用它，所以没炸；以后上 3D 避障、
body 系点云就会直接看到倒过来的地面。

### 改动

| 文件 | 改动 |
|---|---|
| `sentinel_description/urdf/sentinel.urdf` | `laser_joint` 的 `rpy` 从 `0 0 0` 改成 `(π, 0, 0)`，把倒装写进 TF |
| `sentinel_bridge/src/gimbal_tf_adapter.cpp` | 新增 `expect_inverted_mount` 参数 + 首帧检测：|roll|≈180° 时打一条 INFO 确认倒装，和声明不符则 WARN。**行为不变** |
| `sentinel_bridge/config/gimbal_tf_adapter.yaml` | 暴露 `expect_inverted_mount: true` |

### 明确不改的

- **`body_to_gimbal_R` 保持单位阵**。改成 Rx(180) 能让 `/Odometry_gimbal` 的 roll
  变好看，但位置补偿 `p_off = q_ob * body_to_gimbal_T` 和姿态耦合，那个 −0.3653 m
  的 z 补偿会一起转反，odom 整体偏 **0.73 m**。收益是观感，代价是整条里程计。
- **不删 adapter 的平面投影**。它是目前保证 `base_link` 水平的唯一东西。
- **不动 FAST-LIO 的 `extrinsic_T/R`**。

### 影响面

`laser_link` 是叶子帧，当前链路里没有消费者：

- `pointcloud_to_laserscan` 的 `target_frame` 是 `base_link`（不经过 laser_link）
- FAST-LIO 不做 TF 查询
- 所以**已经建好的地图不需要重建**，`/scan` 点数、频率都不受影响

### 待标定

URDF 里用的是 `rpy=(π, 0, 0)`，前提是**雷达 x 轴朝前**。验证方法：
推车往前 1 m，看 `/Odometry` 的 `twist.linear.x` 应该是正的。
如果是负的，改成 `(π, 0, π)`。

## 2026-12-12 下午 — 建图脚本 + 建图时基修正

### 新增

`map_build` 建图一条龙（`src/sentinel_localization/scripts/map_build.sh`）：

| 子命令 | 作用 |
|---|---|
| `start [--rviz]` | 起飞前检查（网卡/链路/串口）→ 起 mapping.launch → 等 `/map` → 查云台角 → 查 `/scan` 有没有数据 |
| `status` | launch 在不在、关键话题有没有、云台角有效不 |
| `save [名字]` | 存到 `/home/cat/maps/<名字>`（默认 field_v2），QoS 失败自动重试，存完直接算尺寸和占据率 |
| | **存之前先查覆盖率**：图几乎全"未知"（<3%）时直接拒绝，除非加 `--force` |

> 踩过的坑: `slam_toolbox` 只在走过 30 cm 或转过 0.3 rad 之后才往图里插关键帧。
> 起来就停着不动直接 `save`，存下来的是"只有第一帧"的图 —— 实测 174×322 格里
> 只有 0.44% 有数据，`locate` 对所有候选都给 0.100。现在 `save` 会拦住这种情况。
| `verify [名字]` | 跑 `locate` 验收，自动判"无歧义"和"≥0.95" |
| `stop` | 停建图，并把 launch 被 kill 时留下的孤儿子进程一起清掉 |

### 修正

- **建图时基不一致**。`gimbal_tf_adapter` 新增 `stamp_mode`：
  - `now`（默认，导航用）：TF 用接收时刻，配合 `/scan` 的接收时刻打戳；
  - `input`（`mapping.launch.py` 自动传）：TF 沿用 FAST-LIO 的雷达时间戳，
    和建图链路的 `/scan` 指向**同一个物理时刻**。

  之前建图时 TF 是接收时刻、`/scan` 是雷达时间（慢 1.35 s），每帧扫描都会被配到
  1.3 s 之前的位姿上，推着车建出来的图会沿运动方向糊掉一个字。这条直接决定
  重建地图的质量。

- `map_build` 的 `/scan` 检查原先写成 `timeout ... | grep -q`，在 `pipefail` 下
  `timeout` 的 124 会把整条管道判成失败，明明有数据也报"没数据"。改成先取输出再匹配。

- `map_build save` 调 `map_saver_cli` 时把 `save_map_timeout` 从默认 **2 s** 抬到 **25 s**。
  这块板子上 DDS 发现 + slam_toolbox 的 `/map`（1 Hz 发布）经常凑不够 2 s，
  直接报 `Failed to spin map subscription` 然后退出，两次都失败。
  要手动存的话:
  `ros2 run nav2_map_server map_saver_cli -f /home/cat/maps/field_v2 --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=25.0`

## 2026-12-12 — 修掉代价地图丢扫描

### 现象

`local_costmap` / `global_costmap` 持续刷：

```
Message Filter dropping message: frame 'base_link' at time ...
for reason 'the timestamp on the message is earlier than all the data in the transform cache'
```

局部代价地图拿不到 `/scan`，车等于瞎开。

### 根因

不是时钟偏移，是**打戳顺序的竞争**：

- 雷达时钟比主机慢约 1.35 s，FAST-LIO 的 `/Odometry_gimbal` 沿用雷达时间；
- `pointcloud_to_laserscan` 输出的 `/scan` 用的是**接收时刻**；
- `gimbal_tf_adapter` 也改成用接收时刻打戳 `odom -> base_link`。

两边几乎同时发生，TF 只要落后几毫秒，tf2 在扫描时刻就判
`extrapolation into the future`，整帧扫描被 message filter 丢掉。

实测：`/scan` 的 stamp 比同一时刻最新 TF 只新 3~5 ms，却 100% 丢。

### 修法

`gimbal_tf_adapter` 新增参数 `tf_lead_time`（默认 0.15 s）：TF 时间戳比
`/Odometry` 前置半个发布周期，扫描时刻永远落在 TF 历史窗口内部。

### 验证

同样跑 3 分钟：

| | 丢帧数 |
|---|---|
| 修改前 | 178（持续丢，约 0.5 条/秒） |
| 修改后 | 3（只在启动后前 2 秒，AMCL 的 `map->odom` 还没攒够历史） |

局部代价地图恢复：120×120，`lethal=291`、`nonzero=588`。

### 顺带修的

- `activate_nav.sh` 的状态判断用的是 `*active*` 通配，而 `inactive [2]` 里也含
  `active`，所以它永远把没激活的节点当成"已 active"直接跳过 —— 没人真的兜底。
  改成按前缀精确匹配 `active* / inactive* / unconfigured*`，并把写死的
  `/home/cat/tdt_nav_ws` 换成从脚本自身位置推导 overlay。
- 启动前几秒仍会有 2~3 条丢帧，是 AMCL 的 `map->odom` 还没攒够历史
  （它的时间戳被 `transform_tolerance` 推到未来 1 s），属正常。

### 仍未处理

- 雷达时钟与主机差 1.35 s 这件事本身没解决，`/Odometry` 是把 1.35 s 前的位姿
  盖成"现在"，导航有约 1.35 s 的位姿延迟。要根治得在驱动或 FAST-LIO 里
  把雷达时间戳换算到主机时基，再撤掉打戳改写。
- FAST-LIO 静止漂移实测 23 mm / 29 s。

## 2026-12-11 — 动态云台导航适配

### 改动

| 项目 | 说明 |
|---|---|
| TF 分层 | `odom -> base_link -> gimbal_yaw_link -> laser_link`，四轮挂在 `base_link` |
| FAST-LIO | 输出 `/Odometry_gimbal`，不再发布 TF |
| 新增适配器 | `gimbal_tf_adapter` 把云台位姿换算成底盘位姿，并发布动态 TF |
| 底盘桥 | 解析 `0x0004` 云台相对角；角度缺失/无效/超时强制零速 |
| 速度坐标 | `/cmd_vel` 从 `base_link` 转到云台系下发，`0x0002` 反馈转回 `base_link` |
| URDF | 四个轮组改为 fixed，避免没有 joint state 时轮组 TF 断开 |
| Launch | 导航、定位、建图默认一起启动底盘桥和适配器 |

### 仍需实车确认

- FAST-LIO 的 `body_to_gimbal_T` 目前是按 URDF 和 MID360 标称外参推导的候选值，不是实测值。
- 下位机必须实现 `0x0004`，字段为 `flags bit0=有效` + 一个小端 float32 角度，单位 rad，逆时针为正，建议 50~100 Hz。
- 云台有明显 pitch 时，导航期间应先锁定 pitch；本方案只补偿 yaw。

## 2026-12-04 — 从零搭到能跑

这一天把整套栈从"只有规划库"推到"能定位、能导航、能避障"，中间踩了不少坑。

### 新增

| 东西 | 说明 |
|---|---|
| `fast_lio` | 从你的 `ros2_mid360_fixed` 里拷进来，裁掉 doc/（省了 115 MB GIF） |
| `sentinel_description` | 轻量 URDF，无网格，7 KB |
| `sentinel_localization` | 定位层 + 三个工具 + 全部 launch |
| `sentinel_bridge` | 底盘桥 + 键盘遥控 |
| `sentinel_interfaces` | `LocalizationStatus` / `ChassisState` |
| `nav2_params.yaml` | 完整 Nav2 配置（DWB + SMAC 2D + Min-Snap 平滑） |
| `amcl_params.yaml` | AMCL 配置（全向模型，关自动恢复） |
| `slam_toolbox.yaml` | 建图配置 |
| 工具 `locate` | 暴力匹配定位，能判断歧义 |
| 工具 `goal_gui` | 轻量可视化 + 点目标，替代卡顿的 RViz |
| 工具 `activate_nav` | 生命周期兜底 |

### 修复的 bug

1. **局部代价地图为空** → 车完全不会避障。
   两层过滤把激光点全丢了：源级 `min_obstacle_height` 默认 0.0（点在 z=-0.159）、体素 `origin_z: 0.0`（在网格下方）。
   修完致命格 0 → 2595。

2. **`loc_guard` 状态机死锁** → 一旦 LOST 永远回不来。
   "可疑帧只会把坏计数往上顶，从不下降"。

3. **`loc_guard` 用消息时间戳判超时** → 每帧都判超时。
   雷达时钟比主机慢 1.4 s，改成按到达时刻计时。

4. **`loc_guard` 用过期协方差** → 手动置位后一直报 DEGRADED。
   改成协方差只在 3 秒内有效。

5. **生命周期管理器卡住** → `map_server` / `controller_server` 停在 unconfigured。
   加 `bond_timeout: 0.0` + `activate_nav` 兜底。

6. **RViz 起不来** → launch 参数 `with_rviz` 与 include 的同名参数串台。改名 `show_rviz`。

7. **`vy` 方向反了** → 键盘左移车往右走。加 `sign_vy: -1.0`。

8. **`pkill -f ros2` 自杀** → 匹配到自己的命令行。改用容器重启或方括号。

9. **`activate_nav` 跑不起来** → `set -u` 与 ROS 的 setup.bash 冲突。

10. **`/initialpose` 发不进去** → 发布节点只活 0.5 秒，DDS 连接没建立就退出。改成等订阅者出现后连发 3 秒。

### 关键结论

**地图是当前最大瓶颈。**

现有 `field.yaml`：14.95 × 15.1 m，未知占 64.8%，整体歪 10~15 度，中间有噪声。

实测数据表明 score 判不了对错：

| 位姿 | score |
|---|---|
| 错的 | 0.848 |
| 对的 | 0.768 |

所以定位可信度改用 `locate` 的**候选分差**判断，不用 score。

### 待办

- [ ] 重建地图（走满 28×15，车头摆正，验收标准：第一名 ≥0.95 且领先 ≥0.2）
- [ ] ~~改 `body_to_base_T`~~（已由 2026-12-11 的动态云台方案替代）
- [ ] 实测量 `wheel radius`（固件 63 mm vs URDF 72 mm，差 14%）
- [ ] 写 `sentinel_behavior`（巡逻/搜索）
- [ ] 在板子上量 Min-Snap 的最坏耗时
- [ ] 考虑用 3D 点云做真 3D 避障

---

## 2026-12-04 下午 — 提速 + 航点队列

### 新增

| 东西 | 说明 |
|---|---|
| `behavior_trees/navigate_replan_fast.xml` | 重规划 1 Hz → **3 Hz**，动态障碍反应快 3 倍 |
| `goal_gui` 障碍叠加 | 实时显示局部代价地图的致命格（橙色），用来判断避障有没有生效 |
| `goal_gui` 航点队列 | 左键连点多点 → 按顺序连续走完，可循环（巡逻） |
| `goal_gui` 窗口自适应 | 按地图大小开窗、地图居中、滚轮缩放 |
| `locate --beams` | 光束数可调。实测 120 束比 90 束更容易搜出正确解 |
| 静态 IP 持久化 | NetworkManager 的以太网连接锁定 eth0 + 192.168.168.100/24 |

### 参数调整

| 参数 | 原值 | 现值 | 原因 |
|---|---|---|---|
| 局部 `robot_radius` | **0.1**（默认值，漏设） | **0.18** | 0.1 比车体半宽 0.15 还小，DWB 以为车能穿 20cm 的缝 |
| 全局代价地图 `update_frequency` | 2 Hz | 5 Hz | 全局规划也要尽快看见动态障碍 |
| 局部 `publish_frequency` | 5 Hz | 10 Hz | 和雷达同频，可视化不过期 |
| `max_decel` | -2.0 | -3.0 m/s² | 1 m/s 刹车 0.5s → 0.33s |

### 发现的问题

1. **重启后 eth0 变 NO-CARRIER** —— 不是配置问题，是雷达没供电。`carrier=0` 就是这个特征。
2. **雷达 +45° 方向有个 18 cm 的近距离回波** —— 不在车体本身（按扇区统计只有 1 个扇区），可能是杆子/线缆/支架。配上 0.18 的半径刚好贴死，会让代价地图把车所在格标成致命，车开不动。
3. **90 束光束不够** —— 同一个位置，90 束算出 0.767（落在墙里），120 束算出 0.933（正确）。光束少的时候容易搜偏。

### 实测数据（供以后参考）

```
雷达         10 Hz      点云 13.4 Hz     激光 9.9 Hz
里程计       10.1 Hz    底盘 200 Hz      0 CRC 错误
局部代价地图 6.9 Hz（目标 10，CPU 限制）
定位 score   0.93（locate 与 AMCL 一致时）
goal_gui     CPU 约 15%（开着障碍叠加）
```

### 待办（更新）

- [ ] 重建地图（最大瓶颈，没变）
- [ ] 处理 +45° 那个 18cm 回波（调 `range_min` 或查实物）
- [ ] ~~`body_to_base_T` 还是旧车外参~~（已由动态云台方案替代）
- [ ] 写 `sentinel_behavior`
- [ ] 量 Min-Snap 在板子上的最坏耗时
