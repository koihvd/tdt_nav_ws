#!/bin/bash
# 建图一条龙：起 / 看 / 存 / 验收 / 停。
#
# 用法（在容器里）:
#   map_build start            起建图（不开 RViz）
#   map_build start --rviz     起建图并开 RViz（需要 X11 转发）
#   map_build status           看链路通不通
#   map_build save [名字]      存到 /home/cat/maps/<名字>，默认 field_v2
#   map_build verify [名字]    用 locate 验收
#   map_build stop             停建图
#
# 为什么要有这个脚本:
#   mapping.launch.py 只管把节点拉起来。真建图还要: 清残留、查雷达/串口/
#   云台角、确认 /map 真的在出、保存时处理 QoS、保存后算占据率、再跑
#   locate 验收。散着敲容易漏一步，漏了就是白推一小时车。

set -o pipefail
# 不能开 set -u: ROS 的 setup.bash 会引用未定义变量 (AMENT_TRACE_SETUP_FILES)

MAPS_DIR=${MAPS_DIR:-/home/cat/maps}
DEFAULT_NAME=${DEFAULT_NAME:-field_v2}
LOG=/tmp/mapping.log

# 从脚本自身位置推 overlay: <install>/<pkg>/lib/<pkg>/map_build
_self_dir="$(cd "$(dirname "$0")" && pwd)"
_overlay="$(cd "$_self_dir/../../.." && pwd)/setup.bash"

die() { echo "[map_build] 错误: $*" >&2; exit 1; }
warn() { echo "[map_build] 注意: $*" >&2; }

source_env() {
  if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  else
    die "找不到 /opt/ros/humble —— 你是不是在宿主机上？先 bash ~/sentry_shell.sh 进容器"
  fi
  if [ -f "$_overlay" ]; then
    # shellcheck disable=SC1091
    source "$_overlay"
  fi
}

nav_pids() { pgrep -f '[n]avigation.launch' || true; }
map_pids() { pgrep -f '[m]apping.launch' || true; }

preflight() {
  local bad=0
  # 容器里没有 ip / ping（镜像没装），只能靠 hostname 和 /sys 判断
  if hostname -I 2>/dev/null | tr ' ' '\n' | grep -qx '192.168.168.100'; then
    echo "  [ok] eth0 有 192.168.168.100"
  else
    warn "网卡上没有 192.168.168.100/24，雷达大概率连不上（宿主机 ip addr add 配一下）"
    bad=1
  fi
  if [ "$(cat /sys/class/net/eth0/operstate 2>/dev/null)" = "up" ]; then
    echo "  [ok] eth0 链路 up"
  else
    warn "eth0 不是 up —— 雷达没供电时就是这个状态（NO-CARRIER）"
    bad=1
  fi
  if command -v ping >/dev/null 2>&1; then
    if ping -c 1 -W 1 192.168.168.3 >/dev/null 2>&1; then
      echo "  [ok] 雷达 192.168.168.3 可达"
    else
      warn "ping 不通 192.168.168.3（雷达没供电？网线松了？）"
      bad=1
    fi
  else
    echo "  [跳过] 容器里没有 ping，雷达是否真出数据看下面的 /scan 速率"
  fi
  if [ -e /dev/ttyACM0 ]; then
    echo "  [ok] /dev/ttyACM0 在"
  else
    warn "/dev/ttyACM0 不存在，底盘桥起不来，云台角也拿不到"
    bad=1
  fi
  return $bad
}

topic_rate_ok() {
  local topic=$1 out
  # 不能写成 timeout 8 ros2 ... | grep -q: 开了 pipefail 之后
  # timeout 杀掉 ros2 返回 124，整条管道就判失败，即使 grep 已经匹配上了。
  out=$(timeout 8 ros2 topic hz "$topic" 2>/dev/null)
  case "$out" in
    *"average rate"*) return 0 ;;
    *) return 1 ;;
  esac
}

wait_topic() {
  local topic=$1 timeout=${2:-90} i
  for i in $(seq 1 "$timeout"); do
    if ros2 topic list 2>/dev/null | grep -qx "$topic"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

gimbal_valid() {
  local v
  v=$(timeout 10 ros2 topic echo /chassis/state --once --field gimbal_rel_yaw_valid 2>/dev/null)
  echo "$v" | grep -qi true
}

cmd_start() {
  local rviz=false
  [ "$1" = "--rviz" ] && rviz=true

  if [ -n "$(map_pids)" ]; then
    die "建图已经在跑了（pid $(map_pids)），要重来先 map_build stop"
  fi
  if [ -n "$(nav_pids)" ]; then
    die "导航还在跑，先 map_build stop 或手动关掉 navigation.launch —— 两个都用同一个雷达和串口"
  fi

  source_env
  echo "[map_build] 起飞前检查:"
  preflight || true

  : > "$LOG"
  local src_extra=""
  [ -f "$_overlay" ] && src_extra="source '${_overlay}';"
  echo "[map_build] 启动建图（rviz=$rviz），日志 $LOG"
  nohup setsid bash -lc "source /opt/ros/humble/setup.bash; ${src_extra} exec ros2 launch sentinel_localization mapping.launch.py driver:=true with_rviz:=$rviz" \
    >> "$LOG" 2>&1 &

  echo -n "[map_build] 等 /map 出现"
  if wait_topic /map 120; then
    echo " —— 好了"
  else
    echo
    die "等了 120 s 没有 /map，看 $LOG"
  fi

  sleep 3
  if gimbal_valid; then
    echo "  [ok] 云台相对角有效（0x0004 在发）"
  else
    warn "gimbal_rel_yaw_valid 不是 true！odom -> base_link 不会更新，"
    warn "     slam_toolbox 会一直等 TF，图建不出来。先确认下位机 0x0004。"
  fi

  echo -n "[map_build] 检查 /scan 有没有数据"
  if topic_rate_ok /scan; then
    echo " —— 有"
  else
    echo
    warn "/scan 没数据，图会是空的。先 map_build stop，看 $LOG"
  fi

  cat <<'TIP'

现在就可以推着车走了。走的过程中想看进度:  map_build status

【下面两条等走完再敲，别和 start 一起粘进来】
  map_build save field_v2      存图
  map_build verify field_v2    验收

注意: slam_toolbox 要走够 30 cm / 转够 0.3 rad 才往图里插关键帧。
      车原地不动的话，图里只有第一帧，几乎全是未知 —— 这时候 save 会被拒绝。
TIP
}

# 订阅 /map，输出一行: 宽(m) 高(m) 分辨率 已知% 占据%
# 拿不到就什么都不输出
map_coverage() {
  python3 - <<'PY' 2>/dev/null
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
class P(Node):
    def __init__(self):
        super().__init__('map_cov')
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.cb, q)
        self.done = False
    def cb(self, m):
        n = max(1, len(m.data))
        known = sum(1 for v in m.data if v >= 0)
        occ = sum(1 for v in m.data if v >= 65)
        print('%.1f %.1f %.2f %.2f %.2f' % (
            m.info.width * m.info.resolution,
            m.info.height * m.info.resolution,
            m.info.resolution,
            100.0 * known / n,
            100.0 * occ / n))
        self.done = True
rclpy.init()
n = P()
end = time.time() + 12
while time.time() < end and not n.done:
    rclpy.spin_once(n, timeout_sec=0.1)
rclpy.shutdown()
PY
}

cov_field() { echo "$1" | awk -v f="$2" '{printf "%.2f", $f}'; }

cmd_status() {
  source_env
  echo "[map_build] 建图 launch : $([ -n "$(map_pids)" ] && echo "在跑 pid $(map_pids)" || echo '没起')"
  echo "[map_build] 导航 launch : $([ -n "$(nav_pids)" ] && echo "在跑 pid $(nav_pids)" || echo '没起')"

  local t
  for t in /scan /cloud_registered /Odometry /map; do
    if ros2 topic list 2>/dev/null | grep -qx "$t"; then
      printf '  %-20s 有\n' "$t"
    else
      printf '  %-20s 没有\n' "$t"
    fi
  done
  printf '  %-20s %s\n' "云台角有效" "$(gimbal_valid && echo true || echo 'false/取不到')"

  local cov
  cov=$(map_coverage)
  if [ -n "$cov" ]; then
    echo "$cov" | awk '{printf "  地图                 %.1f x %.1f m @ %.2f m/格, 已知 %.2f%%, 占据 %.2f%%\n", $1, $2, $3, $4, $5}'
    if [ "$(cov_field "$cov" 1 | cut -d. -f1)" -lt 25 ] 2>/dev/null; then
      echo "  提示                 还没走满（场地约 28 x 15 m），继续推着走"
    fi
  fi
}

cmd_save() {
  local name=$DEFAULT_NAME force=0
  for a in "$@"; do
    case "$a" in
      --force) force=1 ;;
      *) name=$a ;;
    esac
  done
  source_env
  wait_topic /map 5 || die "没有 /map 话题，建图没在跑？"

  # 建图没在跑的时候，/map 是 map_server 加载的**静态图**（也就是磁盘上那张）。
  # 这时候 save 等于把旧图复制一份，还会显示 100% 覆盖。必须挡住。
  if [ -z "$(map_pids)" ]; then
    die "建图没在跑（/map 现在来自 map_server 的静态图），存出来只是旧图的副本。
     先 map_build start 建图，走完再 save"
  fi

  # 存之前先看这张图有没有内容。slam_toolbox 只在走过 30 cm / 转过 0.3 rad
  # 之后才往图里插新关键帧，所以车不动的话图里只有第一帧，几乎全是"未知"。
  local cov probe pct
  cov=$(map_coverage)
  probe=$(cov_field "$cov" 4)
  pct=${probe%%.*}
  if [ -z "$pct" ]; then
    warn "拿不到 /map 内容，跳过空图检查"
  elif [ "$pct" -lt 3 ] 2>/dev/null; then
    if [ "$force" -ne 1 ]; then
      die "这张图基本是空的（只观测到 ${probe}%，一片未知）。
     常见原因: 起来就直接存了，车没推着走。slam_toolbox 要走过 30 cm 才插关键帧。
     真要继续存就加 --force:  map_build save $name --force"
    fi
    warn "图只有 ${probe}% 有数据，按 --force 继续存"
  else
    echo "[map_build] 图覆盖 ${probe}%"
  fi

  mkdir -p "$MAPS_DIR"

  echo "[map_build] 保存到 $MAPS_DIR/$name"
  # save_map_timeout 默认只有 2 s。这块板子上 DDS 发现 + slam_toolbox 的
  # /map 发布间隔（map_update_interval 1 s）经常超过 2 s，直接报
  # "Failed to spin map subscription" 然后退出。抬到 25 s。
  if ! timeout 90 ros2 run nav2_map_server map_saver_cli -f "$MAPS_DIR/$name" \
      --ros-args -p map_subscribe_transient_local:=true \
      -p save_map_timeout:=25.0 -p free_thresh:=0.25 -p occupied_thresh:=0.65 \
      >/tmp/map_save.log 2>&1; then
    warn "第一次保存失败，重试一次（不带 transient_local，超时同样 25 s）"
    timeout 90 ros2 run nav2_map_server map_saver_cli -f "$MAPS_DIR/$name" \
      --ros-args -p save_map_timeout:=25.0 >>/tmp/map_save.log 2>&1 \
      || { tail -n 8 /tmp/map_save.log >&2; die "保存失败，看 /tmp/map_save.log"; }
  fi

  [ -f "$MAPS_DIR/$name.yaml" ] || die "没生成 $name.yaml"
  [ -f "$MAPS_DIR/$name.pgm" ] || die "没生成 $name.pgm"
  echo "  [ok] $(ls -l "$MAPS_DIR/$name.yaml" "$MAPS_DIR/$name.pgm" | awk '{print $5" "$9}' | tr '\n' ' ')"

  python3 - "$MAPS_DIR/$name.yaml" <<'PY' 2>/dev/null || true
import os, re, sys
y = sys.argv[1]
txt = open(y, encoding='utf-8', errors='ignore').read()
img = re.search(r'image:\s*(\S+)', txt).group(1)
if not os.path.isabs(img):
    img = os.path.join(os.path.dirname(y), img)
res = float(re.search(r'resolution:\s*([0-9.]+)', txt).group(1))
data = open(img, 'rb').read()
tok, i = [], 0
while len(tok) < 4:
    while data[i:i+1].isspace():
        i += 1
    if data[i:i+1] == b'#':
        while data[i:i+1] != b'\n':
            i += 1
        continue
    j = i
    while not data[j:j+1].isspace():
        j += 1
    tok.append(data[i:j]); i = j
i += 1
w, h = int(tok[1]), int(tok[2])
px = data[i:i + w * h]
occ = px.count(0)
unk = px.count(205)
free = w * h - occ - unk
print("  地图 %.2f x %.2f m, %d x %d 格 @ %.3f m" % (w * res, h * res, w, h, res))
print("  占据 %.1f%% / 空闲 %.1f%% / 未知 %.1f%%" % (100.0 * occ / (w * h), 100.0 * free / (w * h), 100.0 * unk / (w * h)))
PY

  echo "[map_build] 跑一遍验收:  map_build verify $name"
}

cmd_verify() {
  local name=${1:-$DEFAULT_NAME}
  local yaml="$MAPS_DIR/$name.yaml"
  source_env
  [ -f "$yaml" ] || die "找不到 $yaml"

  echo "[map_build] 用 locate 验收 $yaml"
  timeout 300 ros2 run sentinel_localization locate --map "$yaml" --top 6 2>&1 | tee /tmp/map_verify.log

  echo
  # 目标（README 定的验收标准）: 第一名 ≥0.95 且领先第二名 ≥0.2。
  # locate 自己显示"唯一解/歧义"用的是它更松的默认阈值，所以这里自己算。
  local top gap
  top=$(awk '/^[[:space:]]*1[[:space:]]+-?[0-9]/{print $(NF-1); exit}' /tmp/map_verify.log)
  gap=$(grep -o '领先第二名[^0-9]*[0-9.]*' /tmp/map_verify.log | tail -n 1 | grep -o '[0-9][0-9.]*$')
  echo "[map_build] 第一名得分 ${top:-?}，领先第二名 ${gap:-?}"

  if [ -n "$top" ] && [ -n "$gap" ] \
     && awk "BEGIN{exit !($top >= 0.95)}" \
     && awk "BEGIN{exit !($gap >= 0.2)}"; then
    echo "[map_build] 验收通过: 得分 ≥0.95 且领先 ≥0.2 ✓"
  else
    warn "验收没过（目标: 第一名 ≥0.95，且领先第二名 ≥0.2）"
    if [ -n "$top" ] && awk "BEGIN{exit !($top < 0.95)}"; then
      warn "  得分 $top 偏低 —— 这块区域特征不足，补走一遍 / 走慢点"
    fi
    if [ -n "$gap" ] && awk "BEGIN{exit !($gap < 0.2)}"; then
      warn "  只领先 $gap —— 地图有歧义，好几个位置长得像"
    fi
  fi
  return 0
}

cmd_stop() {
  if [ -z "$(map_pids)" ]; then
    echo "[map_build] 建图没在跑"
    return 0
  fi
  echo "[map_build] 停建图"
  pkill -INT -f '[m]apping.launch'
  sleep 6
  pkill -9 -f '[m]apping.launch' 2>/dev/null
  # launch 被 kill 时子进程可能留成孤儿，这里按二进制路径再清一遍
  pkill -9 -f 'tdt_nav_ws_dynamic_gimbal/install/sentinel_bridge' 2>/dev/null
  pkill -9 -f 'tdt_nav_ws_dynamic_gimbal/install/fast_lio' 2>/dev/null
  pkill -9 -f 'tdt_nav_ws_dynamic_gimbal/install/livox_ros_driver2' 2>/dev/null
  pkill -9 -f '/opt/ros/humble/lib/pointcloud_to_laserscan' 2>/dev/null
  pkill -9 -f '/opt/ros/humble/lib/slam_toolbox' 2>/dev/null
  sleep 1
  if [ -n "$(map_pids)" ]; then
    warn "还有残留: $(map_pids)"
  else
    echo "[map_build] 干净了"
  fi
}

usage() {
  cat <<'TIP'
用法: map_build <命令> [参数]

  start [--rviz]     起建图（--rviz 需要 X11 转发）
  status             看链路
  save [名字] [--force]
                     保存地图，默认 field_v2；图几乎是空的时候会拒绝，要存加 --force
  verify [名字]      用 locate 验收
  stop               停建图

环境变量: MAPS_DIR（默认 /home/cat/maps）
TIP
}

cmd=${1:-help}
shift 2>/dev/null

case "$cmd" in
  start)  cmd_start "$@" ;;
  status) cmd_status ;;
  save)   cmd_save "$@" ;;
  verify) cmd_verify "$@" ;;
  stop)   cmd_stop ;;
  help|-h|--help) usage ;;
  *) usage; exit 1 ;;
esac
