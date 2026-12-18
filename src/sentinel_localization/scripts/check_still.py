#!/usr/bin/env python3
"""静止自检：判断里程计/扫描是否健康到可以做重定位。

用法:
    ros2 run sentinel_localization check_still

为什么需要它：FAST-LIO 一旦发散，车静止时 /Odometry 的 twist 会报几米每秒，
/scan 是 cloud_registered 投出来的，也跟着烂。这时候跑 `locate --apply` 会
匹配到地图的"未知"区域并给出 0.97 的假高分（详见 README 第五节 15），
把 AMCL 打到错误位姿上。所以重定位之前必须先过这一关。

退出码: 0 = 通过（可以做重定位），1 = 不通过
"""
import math
import statistics
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry

V_LIMIT = 0.5      # m/s，静止时线速度幅值上限
P50_STD_LIMIT = 0.4  # m，scan 中位距离的波动上限
IMU_MIN_HZ = 50.0


class Checker(Node):
    def __init__(self):
        super().__init__('check_still')
        self.scan = None
        self.odom = None
        self.imu_count = 0
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 10)
        self.create_subscription(Imu, '/livox/imu', self._on_imu, qos_profile_sensor_data)

    def _on_scan(self, msg):
        self.scan = msg

    def _on_odom(self, msg):
        self.odom = msg

    def _on_imu(self, msg):
        self.imu_count += 1


def main():
    rclpy.init()
    node = Checker()
    speeds, p50s = [], []
    for _ in range(10):
        deadline = node.get_clock().now().nanoseconds + 1_000_000_000
        while node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.odom is not None:
            twist = node.odom.twist.twist
            speeds.append(math.hypot(twist.linear.x, twist.linear.y))
        if node.scan is not None:
            ranges = sorted(r for r in node.scan.ranges if math.isfinite(r))
            if ranges:
                p50s.append(ranges[len(ranges) // 2])

    imu_hz = node.imu_count / 10.0
    print('IMU 频率      : %.0f Hz' % imu_hz)
    ok = True

    if speeds:
        print('odom |v|      : 平均 %.3f  最大 %.3f m/s   (要求 max < %.1f)'
              % (statistics.mean(speeds), max(speeds), V_LIMIT))
        ok = ok and max(speeds) < V_LIMIT
    else:
        print('odom |v|      : 收不到 /Odometry')
        ok = False

    if p50s:
        std = statistics.pstdev(p50s)
        print('scan p50      : 平均 %.2f  波动 std %.2f m   (要求 std < %.1f)'
              % (statistics.mean(p50s), std, P50_STD_LIMIT))
        ok = ok and std < P50_STD_LIMIT
    else:
        print('scan p50      : 收不到 /scan')
        ok = False

    ok = ok and imu_hz >= IMU_MIN_HZ

    if ok:
        print('结论          : ✓ 静止且一致，可以做 locate --apply')
    else:
        print('结论          : ✗ 不通过 —— 车在动，或驱动/里程计发散')
        print('                先 docker restart lubancat 再起栈，别急着重定位')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
