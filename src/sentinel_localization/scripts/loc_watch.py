#!/usr/bin/env python3
"""loc_watch —— 定位漂移守护：检测到"飘"就自动做一次暴力重定位。

设计原则（见 README 第十二节）：
  * **不**定时无脑重定位。locate 一次 3~5 s，而且 /initialpose 会重置 AMCL 的
    粒子滤波；每 2 秒灌一次等于把 MCL 降级成单帧匹配器，只会更飘。
  * locate 在这里只当**仲裁者**：平时不写，只在它强烈反对当前 AMCL 位姿时才写。
  * 行驶中绝不跳位：先取消导航、等车停稳，再重定位。

触发链：
  loc_guard LOST ≥ lost_hold_s
    或 (DEGRADED ≥ degraded_hold_s 且 jump > jump_thresh)
  → 车在动? 取消导航并等停
  → 静止 ≥ still_hold_s
  → 跑 locate（只算不写）
  → 强解判据：score ≥ min_score 且 gap ≥ min_gap 且落点="空闲"
             且与当前 AMCL 位姿差 > min_move m 或 > min_yaw_deg°
  → 写 /initialpose（连发 2 s）
  → 冷却 cooldown_s，10 分钟内最多 max_attempts 次

用法：
    ros2 run sentinel_localization loc_watch \
        --ros-args -p map:=/home/cat/maps/field_v3.yaml
"""
import math
import re
import subprocess
import time

import rclpy
from rclpy.node import Node
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sentinel_interfaces.msg import LocalizationStatus

STATE_TEXT = {0: 'NORMAL', 1: 'DEGRADED', 2: 'LOST'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class LocWatch(Node):
    def __init__(self):
        super().__init__('loc_watch')

        self.declare_parameter('map', '/home/cat/maps/field_v3.yaml')
        self.declare_parameter('enable', True)
        self.declare_parameter('lost_hold_s', 2.0)
        self.declare_parameter('degraded_hold_s', 5.0)
        self.declare_parameter('jump_thresh', 0.30)
        self.declare_parameter('still_v', 0.10)
        self.declare_parameter('still_hold_s', 1.0)
        self.declare_parameter('min_score', 0.90)
        self.declare_parameter('min_gap', 0.20)
        self.declare_parameter('min_move_m', 0.30)
        self.declare_parameter('min_yaw_deg', 15.0)
        self.declare_parameter('cooldown_s', 60.0)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('attempt_window_s', 600.0)
        self.declare_parameter('beams', 150)
        self.declare_parameter('top', 8)
        self.declare_parameter('locate_timeout_s', 40.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map = p('map')
        self.enable = p('enable')
        self.lost_hold_s = float(p('lost_hold_s'))
        self.degraded_hold_s = float(p('degraded_hold_s'))
        self.jump_thresh = float(p('jump_thresh'))
        self.still_v = float(p('still_v'))
        self.still_hold_s = float(p('still_hold_s'))
        self.min_score = float(p('min_score'))
        self.min_gap = float(p('min_gap'))
        self.min_move_m = float(p('min_move_m'))
        self.min_yaw_deg = float(p('min_yaw_deg'))
        self.cooldown_s = float(p('cooldown_s'))
        self.max_attempts = int(p('max_attempts'))
        self.attempt_window_s = float(p('attempt_window_s'))
        self.beams = int(p('beams'))
        self.top = int(p('top'))
        self.locate_timeout_s = float(p('locate_timeout_s'))

        # 订阅
        self.status = None
        self.odom = None
        self.pose = None
        self.create_subscription(LocalizationStatus, '/localization/status', self.on_status, 10)
        self.create_subscription(Odometry, '/Odometry', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: setattr(self, 'pose', m), 10)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cancel_np = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.cancel_ntp = self.create_client(
            CancelGoal, '/navigate_through_poses/_action/cancel_goal')

        # 状态机
        self._lost_t = 0.0
        self._degr_t = 0.0
        self._still_t = 0.0
        self._last_dt = time.time()
        self._last_reloc = -1e9
        self._attempts = []
        self._cancelled_for_this = False
        self._pending_pose = None
        self._publish_until = 0.0
        self._last_report = 0.0

        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            'loc_watch 启动: map=%s enable=%s 触发[LOST≥%.1fs | DEGRADED≥%.1fs且jump>%.2f] '
            '判据[score≥%.2f gap≥%.2f 空闲 且位移>%.2fm/yaw>%.0f°]'
            % (self.map, self.enable, self.lost_hold_s, self.degraded_hold_s,
               self.jump_thresh, self.min_score, self.min_gap, self.min_move_m,
               self.min_yaw_deg))

    # ------------------------------------------------------------ 回调
    def on_status(self, msg):
        self.status = msg

    # ------------------------------------------------------------ 工具
    def speed(self):
        if self.odom is None:
            return float('inf')
        t = self.odom.twist.twist
        return math.hypot(t.linear.x, t.linear.y)

    def cancel_navigation(self):
        req = CancelGoal.Request()          # goal_id 全 0 = 取消全部目标
        for name, cli in (('navigate_to_pose', self.cancel_np),
                          ('navigate_through_poses', self.cancel_ntp)):
            if not cli.service_is_ready():
                self.get_logger().warn('取消导航: %s 服务未就绪，跳过' % name)
                continue
            cli.call_async(req)
            self.get_logger().warn('已请求取消 %s 的目标（定位 LOST 且车在动）' % name)

    def run_locate(self):
        cmd = ['ros2', 'run', 'sentinel_localization', 'locate',
               '--map', self.map, '--top', str(self.top), '--beams', str(self.beams)]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True,
                                 timeout=self.locate_timeout_s)
        except subprocess.TimeoutExpired:
            self.get_logger().error('locate 超时（%.0fs），放弃本次' % self.locate_timeout_s)
            return None, ''
        return out.stdout, out.stderr

    @staticmethod
    def parse_locate(stdout):
        """从 locate 输出里取第一名的 (x, y, yaw_deg, score, kind) 和 gap"""
        if not stdout:
            return None
        best = None
        for line in stdout.splitlines():
            tok = line.split()
            if len(tok) >= 6 and tok[0] == '1':
                try:
                    best = (float(tok[1]), float(tok[2]),
                            float(tok[3].rstrip('°')), float(tok[4]), tok[5])
                except ValueError:
                    continue
                break
        gap = 0.0
        m = re.search(r'领先第二名\s*([0-9.]+)', stdout)
        if m:
            gap = float(m.group(1))
        elif '歧义' in stdout:
            gap = 0.0
        return (best, gap)

    def publish_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.09
        msg.pose.covariance[7] = 0.09
        msg.pose.covariance[35] = 0.03
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(msg)

    # ------------------------------------------------------------ 主循环
    def tick(self):
        now = time.time()
        dt = min(0.5, now - self._last_dt)
        self._last_dt = now

        # 待发送的 /initialpose（连发 2 s，等 DDS 订阅者握手）
        if self._pending_pose is not None:
            if now < self._publish_until:
                self.publish_initial_pose(*self._pending_pose)
            else:
                self.get_logger().info('✓ /initialpose 发送完毕')
                self._pending_pose = None
            return

        if not self.enable or self.status is None or self.odom is None:
            return

        st = self.status
        # 计时器
        self._lost_t = self._lost_t + dt if st.state == 2 else 0.0
        self._degr_t = self._degr_t + dt if st.state == 1 else 0.0
        v = self.speed()
        self._still_t = self._still_t + dt if v < self.still_v else 0.0

        trigger = (self._lost_t >= self.lost_hold_s) or \
                  (self._degr_t >= self.degraded_hold_s and st.jump > self.jump_thresh)
        if not trigger:
            self._cancelled_for_this = False
            return

        why = ('LOST 持续 %.1fs' % self._lost_t) if self._lost_t >= self.lost_hold_s else \
              ('DEGRADED 持续 %.1fs 且 jump=%.2fm' % (self._degr_t, st.jump))

        # 车在动 → 只取消导航，等它停
        if v >= self.still_v:
            if not self._cancelled_for_this:
                self.get_logger().warn('触发[%s] 但车在动 (%.2f m/s)，先取消导航等停' % (why, v))
                self.cancel_navigation()
                self._cancelled_for_this = True
            return

        if self._still_t < self.still_hold_s:
            return

        # 冷却 & 次数
        if now - self._last_reloc < self.cooldown_s:
            return
        self._attempts = [t for t in self._attempts if now - t < self.attempt_window_s]
        if len(self._attempts) >= self.max_attempts:
            if now - self._last_report > 10.0:
                self.get_logger().error(
                    '触发[%s] 但 %.0f 分钟内已重试 %d 次，暂停自动重定位（需人工介入）'
                    % (why, self.attempt_window_s / 60.0, len(self._attempts)))
                self._last_report = now
            return

        self.do_relocalize(why, now)

    def do_relocalize(self, why, now):
        self._last_reloc = now
        self._attempts.append(now)
        self._lost_t = self._degr_t = 0.0

        old = None
        if self.pose is not None:
            pp = self.pose.pose.pose
            old = (pp.position.x, pp.position.y, yaw_of(pp.orientation))

        self.get_logger().warn('=== 触发自动重定位：%s，开始跑 locate（只算不写）===' % why)
        stdout, stderr = self.run_locate()
        parsed = self.parse_locate(stdout)
        if parsed is None:
            self.get_logger().error('locate 没解析到结果，放弃\n--- stdout ---\n%s\n--- stderr ---\n%s'
                                    % ((stdout or '')[-800:], (stderr or '')[-400:]))
            return
        best, gap = parsed
        if best is None:
            self.get_logger().error('locate 输出里没有第 1 名，放弃')
            return
        x, y, yaw_deg, score, kind = best
        self.get_logger().info('locate 最佳解: (%.3f, %.3f, %.1f°) score=%.3f gap=%.3f 落点=%s'
                               % (x, y, yaw_deg, score, gap, kind))

        # ---- 强解判据 ----
        if score < self.min_score:
            self.get_logger().warn('✗ 拒绝：score %.3f < %.2f' % (score, self.min_score))
            return
        if kind != '空闲':
            self.get_logger().warn('✗ 拒绝：落点在“%s”（不是空闲），这是典型的假高分' % kind)
            return
        if gap < self.min_gap:
            self.get_logger().warn('✗ 拒绝：歧义（gap %.3f < %.2f）' % (gap, self.min_gap))
            return

        if old is not None:
            dist = math.hypot(x - old[0], y - old[1])
            dyaw = abs(math.degrees(wrap(math.radians(yaw_deg) - old[2])))
            if dist < self.min_move_m and dyaw < self.min_yaw_deg:
                self.get_logger().info('✗ 拒绝：与当前 AMCL 位姿差别太小（%.2fm / %.0f°），不必动'
                                       % (dist, dyaw))
                return
            self.get_logger().info('与 AMCL 差 %.2fm / %.0f°，满足写入条件' % (dist, dyaw))

        # ---- 写入 ----
        self._pending_pose = (x, y, math.radians(yaw_deg))
        self._publish_until = now + 2.0
        self.get_logger().warn('✓ 写入 /initialpose: (%.3f, %.3f, %.1f°)' % (x, y, yaw_deg))


def main():
    rclpy.init()
    node = LocWatch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
