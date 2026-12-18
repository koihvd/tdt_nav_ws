#!/bin/bash
# 兜底激活脚本。
#
# 为什么需要它:
#   nav2_lifecycle_manager 在这块板子上不可靠 —— 系统负载高时它发
#   change_state 服务的响应会超时，然后就放弃了，后面的节点全部停在
#   unconfigured。实测 map_server / controller_server 都卡过。
#
#   本脚本按固定顺序把每个节点推到 active，已经是 active 的跳过。
#   幂等，可以反复跑。
#
# 用法:
#   ros2 run sentinel_localization activate_nav
#   或 bash activate_nav.sh

# 注意：不能开 set -u。ROS 的 setup.bash 会引用未定义变量
# (AMENT_TRACE_SETUP_FILES)，在 nounset 下 source 直接报错退出。

if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

# 从脚本自身位置推 overlay：<install>/<pkg>/lib/<pkg>/activate_nav
# 往上三级就是 <install>，避免写死某个工作区路径（以前写死的是旧栈
# ~/tdt_nav_ws，换工作区后 source 的是别的东西）。
_self_dir="$(cd "$(dirname "$0")" && pwd)"
_overlay="$(cd "$_self_dir/../../.." && pwd)/setup.bash"
if [ -f "$_overlay" ]; then
  # shellcheck disable=SC1091
  source "$_overlay"
fi

# 顺序有讲究：map_server 必须在 amcl 之前 active，否则 AMCL 拿不到地图。
NODES="${*:-map_server amcl controller_server planner_server smoother_server behavior_server bt_navigator waypoint_follower velocity_smoother}"

echo "[activate_nav] 开始检查 $NODES"

for n in $NODES; do
  # 等节点出现
  ok=0
  for _ in $(seq 1 30); do
    if ros2 lifecycle get "/$n" >/dev/null 2>&1; then ok=1; break; fi
    sleep 1
  done
  if [ "$ok" -eq 0 ]; then
    echo "[activate_nav] /$n 不存在，跳过"
    continue
  fi

  # 最多 120 秒把它推到 active
  for _ in $(seq 1 120); do
    s=$(ros2 lifecycle get "/$n" 2>/dev/null)
    # 注意：不能用 *active* 通配，"inactive [2]" 里也含 "active"，
    # 会把没激活的节点当成已激活直接跳过。只能按前缀精确匹配。
    case "$s" in
      active*)
        echo "[activate_nav] /$n 已 active"
        break
        ;;
      inactive*)
        ros2 lifecycle set "/$n" activate >/dev/null 2>&1
        sleep 1
        ;;
      unconfigured*)
        ros2 lifecycle set "/$n" configure >/dev/null 2>&1
        sleep 1
        ;;
      *)
        sleep 1
        ;;
    esac
  done

  s=$(ros2 lifecycle get "/$n" 2>/dev/null)
  case "$s" in
    active*) : ;;
    *) echo "[activate_nav] /$n 仍是：$s" ;;
  esac
done

echo "[activate_nav] 完成"
