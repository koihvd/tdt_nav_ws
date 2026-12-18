#!/usr/bin/env python3
"""启动导航后安全地开小陀螺：先定位、确认稳定，再切 mode 1；发散自动退回。

顺序：
  1. 等 /localization/status 和 /Odometry 就绪
  2. 先把底盘切到 revert_mode（默认 2，跟随云台），保证定位阶段不会自旋
  3. 等车静止：|v_odom| < still_speed 持续 still_time
  4. 跑一次 locate --apply（和手动重定位相同）
  5. 观察 loc_guard：state=NORMAL、score>=min_score、cov<=max_cov、jump<=max_jump
     连续 stable_time 秒 → 判定稳定
  6. 切 ros_chassis_mode = spin_mode（默认 1 = 小陀螺）
  7. 观察 guard_time 秒：出现 LOST（≥lost_hold）或 |v|>speed_limit → 自动切回 revert_mode

用法：
  ros2 run sentinel_localization spin_guard
  ros2 run sentinel_localization spin_guard --ros-args \
      -p map:=/home/cat/maps/field_v3.yaml -p min_score:=0.9 -p stable_time:=8.0
"""

import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from lifecycle_msgs.srv import GetState
from sentinel_interfaces.msg import LocalizationStatus


class SpinGuard(Node):
    def __init__(self):
        super().__init__('spin_guard')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.map = str(p('map', '/home/cat/maps/field_v3.yaml'))
        self.bridge = str(p('bridge_node', '/chassis_bridge'))
        self.spin_mode = int(p('spin_mode', 1))
        self.revert_mode = int(p('revert_mode', 2))
        self.run_locate = bool(p('run_locate', True))
        # FAST-LIO 的速度估计在静止时也会偶尔跳到 0.1~0.5（噪声），
        # 阈值太严会永远判"没静止"。0.25 与 check_still 的 |v|<0.5 同一量级。
        self.still_speed = float(p('still_speed', 0.25))
        self.still_time = float(p('still_time', 2.0))
        self.stable_time = float(p('stable_time', 8.0))
        self.min_score = float(p('min_score', 0.85))
        self.max_cov = float(p('max_cov', 0.35))
        self.max_jump = float(p('max_jump', 0.10))
        self.startup_timeout = float(p('startup_timeout', 20.0))
        self.still_timeout = float(p('still_timeout', 30.0))
        self.stable_timeout = float(p('stable_timeout', 60.0))
        self.guard_time = float(p('guard_time', 20.0))
        self.speed_limit = float(p('speed_limit', 3.0))
        self.lost_hold = float(p('lost_hold', 1.5))

        self.status = None
        self.v = 0.0
        self.state_since = None
        self.state = None

        self.create_subscription(LocalizationStatus, '/localization/status',
                                 self._on_status, 10)
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 20)
        self.param_cli = self.create_client(
            SetParameters, self.bridge + '/set_parameters')
        self.amcl_cli = self.create_client(GetState, '/amcl/get_state')

        self.get_logger().info(
            'spin_guard: map=%s rim=[still %.2f m/s x %.0fs → locate → '
            'stable %.0fs (score≥%.2f cov≤%.2f) → mode %d] guard %.0fs (v<%.1f)'
            % (self.map, self.still_speed, self.still_time, self.stable_time,
               self.min_score, self.max_cov, self.spin_mode, self.guard_time,
               self.speed_limit))

    # ---------------- 订阅 ----------------
    def _on_status(self, msg):
        self.status = msg
        # 状态持续计时（用于 LOST 保持时间）
        if msg.state != self.state:
            self.state = msg.state
            self.state_since = time.time()

    def _on_odom(self, msg):
        t = msg.twist.twist.linear
        self.v = math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z)

    # ---------------- 工具 ----------------
    def spin(self, t):
        rclpy.spin_once(self, timeout_sec=t)

    def set_mode(self, mode):
        """通过 /chassis_bridge/set_parameters 在线切 ros_chassis_mode。"""
        # 启动早期 chassis_bridge 可能还没注册服务，别只等 3 秒就放弃
        t_wait = time.time()
        while rclpy.ok() and not self.param_cli.service_is_ready() \
                and time.time() - t_wait < 30.0:
            self.spin(0.1)
        if not self.param_cli.service_is_ready():
            self.get_logger().error(
                '等 %s/set_parameters 服务超时（30s）' % self.bridge)
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter(
            name='ros_chassis_mode',
            value=ParameterValue(type=ParameterType.PARAMETER_INTEGER,
                                 integer_value=int(mode)))]
        fut = self.param_cli.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done() and time.time() - t0 < 3.0:
            self.spin(0.05)
        if not fut.done():
            self.get_logger().error('设置 ros_chassis_mode=%d 超时' % mode)
            return False
        res = fut.result()
        ok = bool(res) and all(r.successful for r in res.results)
        if ok:
            self.get_logger().info('ros_chassis_mode -> %d' % mode)
        else:
            self.get_logger().error('设置 ros_chassis_mode=%d 失败: %s'
                                    % (mode, res.results if res else '无响应'))
        return ok

    def wait_amcl_active(self, timeout):
        """等 AMCL 到 active（lifecycle 没起来时 locate --apply 会白写）。"""
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            if self.amcl_cli.wait_for_service(timeout_sec=0.5):
                fut = self.amcl_cli.call_async(GetState.Request())
                while rclpy.ok() and not fut.done() and time.time() - t0 < timeout:
                    self.spin(0.05)
                if fut.done() and fut.result() is not None:
                    st = fut.result().current_state
                    if st.id == 3:          # primary_state = ACTIVE
                        self.get_logger().info('AMCL active')
                        return True
            self.spin(0.2)
        return False

    # ---------------- 流程 ----------------
    def run(self):
        log = self.get_logger()

        # 1. 等数据
        t0 = time.time()
        while rclpy.ok() and (self.status is None) and time.time() - t0 < self.startup_timeout:
            self.spin(0.1)
        if self.status is None:
            log.error('等待 /localization/status 超时（%ss）' % self.startup_timeout)
            return 1
        log.info('收到定位状态，先切到不旋转模式（%d）' % self.revert_mode)
        if not self.set_mode(self.revert_mode):
            return 1

        # 等 AMCL 到 active 再继续（launch 里 lifecycle 可能要十几秒）
        if not self.wait_amcl_active(timeout=90.0):
            log.error('等 AMCL active 超时（90s）→ 不开小陀螺')
            return 1

        # 2. 等车静止
        still_since = None
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < self.still_timeout:
            self.spin(0.05)
            now = time.time()
            if self.v < self.still_speed:
                if still_since is None:
                    still_since = now
                elif now - still_since >= self.still_time:
                    break
            else:
                still_since = None
        else:
            log.error('车没静止（|v_odom|=%.2f m/s），先停稳再运行 spin_guard'
                      % self.v)
            return 1
        log.info('车静止 %.0fs，开始定位' % self.still_time)

        # 3. locate --apply
        if self.run_locate:
            cmd = ['ros2', 'run', 'sentinel_localization', 'locate',
                   '--map', self.map, '--top', '8', '--beams', '150', '--apply']
            log.info('执行: ' + ' '.join(cmd))
            try:
                out = subprocess.run(cmd, capture_output=True, text=True,
                                     timeout=120)
            except subprocess.TimeoutExpired:
                log.error('locate 超时')
                return 1
            text = (out.stdout or '') + (out.stderr or '')
            tail = text.strip().splitlines()[-3:]
            log.info('locate 输出末尾: ' + ' | '.join(tail))
            if out.returncode != 0 or '已写入' not in text:
                log.error('locate 没有成功写入位姿（返回 %d）→ 不开小陀螺'
                          % out.returncode)
                return 1

        # 4. 等定位稳定
        stable_since = None
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < self.stable_timeout:
            self.spin(0.05)
            now = time.time()
            s = self.status
            ok = (s is not None and s.state == LocalizationStatus.STATE_NORMAL
                  and s.score >= self.min_score and s.cov_xy <= self.max_cov
                  and abs(s.jump) <= self.max_jump and self.v < self.still_speed)
            if ok:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= self.stable_time:
                    log.info('定位稳定 %.0fs（score=%.2f cov=%.2f jump=%.2f）'
                             % (self.stable_time, s.score, s.cov_xy, s.jump))
                    break
            else:
                stable_since = None
        else:
            s = self.status
            if s is not None:
                log.error('定位未稳定：state=%d score=%.2f cov=%.2f jump=%.2f'
                          % (s.state, s.score, s.cov_xy, s.jump))
            else:
                log.error('定位未稳定（无状态）')
            return 1

        # 5. 打开小陀螺
        log.info('定位稳定 → 打开小陀螺（mode %d）' % self.spin_mode)
        if not self.set_mode(self.spin_mode):
            return 1

        # 6. 观察期：发散就退回
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < self.guard_time:
            self.spin(0.05)
            s = self.status
            lost_too_long = (s is not None and s.state == LocalizationStatus.STATE_LOST
                             and self.state_since is not None
                             and time.time() - self.state_since >= self.lost_hold)
            if lost_too_long or self.v > self.speed_limit:
                why = ('LOST %.1fs' % (time.time() - self.state_since)) if lost_too_long \
                    else ('|v_odom|=%.1f m/s' % self.v)
                log.warn('小陀螺开启后定位发散（%s）→ 退回 mode %d'
                         % (why, self.revert_mode))
                self.set_mode(self.revert_mode)
                return 1
        log.info('小陀螺已开启并稳定观察 %.0fs（|v|=%.2f, state=%d, score=%.2f）'
                 % (self.guard_time, self.v,
                    self.status.state if self.status else -1,
                    self.status.score if self.status else -1))
        return 0


def main():
    rclpy.init()
    node = SpinGuard()
    rc = 1
    try:
        rc = node.run()
    except KeyboardInterrupt:
        rc = 130
        node.get_logger().warn('中断')
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    raise SystemExit(rc)


if __name__ == '__main__':
    main()
