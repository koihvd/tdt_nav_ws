# 改动记录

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
- [ ] 改 `body_to_base_T`（现在是旧车外参，`base_link` 在 odom 里 z=-0.159）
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
- [ ] `body_to_base_T` 还是旧车外参
- [ ] 写 `sentinel_behavior`
- [ ] 量 Min-Snap 在板子上的最坏耗时