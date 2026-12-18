#!/usr/bin/env python3
"""把 /scan_raw 重新打上接收时刻的戳，顺便可以屏蔽车身自击的一段扇区。

为什么要屏蔽：
  MID360 倒装在云台上，2D 切片高度带（0.02~0.55 m 相对 base_link）会把
  车里那根支撑立柱也切进来。实测 +33°~+58°、r≈0.39~0.41 m 有 100 多条
  固定回波，代价地图会把它当成障碍 —— 起点落在致命格里，规划直接拒绝。

为什么不直接抬 range_min：
  range_min 是全方向的，抬到 0.45 会让四周 0.45 m 全盲；按角度屏蔽只牺牲
  那一段扇区，其他方向的近处障碍照样看得见。

参数（都在 launch 里给）:
  mask_enabled    是否启用屏蔽
  mask_deg_min    扇区起始角（度，base_link 系，逆时针为正）
  mask_deg_max    扇区结束角（度）；min > max 时按跨 ±180° 处理
  mask_max_range  只屏蔽这个距离以内的回波，远处的真障碍不受影响
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanRestamper(Node):
    def __init__(self):
        super().__init__("scan_restamper")
        self.mask_enabled = bool(
            self.declare_parameter("mask_enabled", False).value)
        self.mask_deg_min = float(
            self.declare_parameter("mask_deg_min", 0.0).value)
        self.mask_deg_max = float(
            self.declare_parameter("mask_deg_max", 0.0).value)
        self.mask_max_range = float(
            self.declare_parameter("mask_max_range", 0.6).value)
        # 屏蔽掉的那几条光束填什么值很重要：
        #   填 inf   → 代价地图认为"这一方向没数据"，那条射线不参与 raycast，
        #              扇区里的格子永远保持"未知"。如果未知格落进机器人足迹，
        #              DWB 的 BaseObstacle（现为 MPPI 的 CostCritic）会判"碰撞"，
        #              所有采样轨迹全废 —— 车一动不动。
        #   填有限值 → 射线打到很远（超出局部代价地图 6 m 范围），
        #              沿途的格子被正常清成"空闲"，远端也不会留下障碍。
        self.mask_fill_range = float(
            self.declare_parameter("mask_fill_range", 11.5).value)

        qos = qos_profile_sensor_data
        self.publisher = self.create_publisher(LaserScan, "scan_out", qos)
        self.subscription = self.create_subscription(
            LaserScan, "scan_in", self.on_scan, qos)

        self.get_logger().info(
            "scan_restamper: mask=%s sector=[%.1f, %.1f] deg, max_range=%.2f m"
            % (self.mask_enabled, self.mask_deg_min, self.mask_deg_max,
               self.mask_max_range))

    def _in_sector(self, deg):
        if self.mask_deg_min <= self.mask_deg_max:
            return self.mask_deg_min <= deg <= self.mask_deg_max
        return deg >= self.mask_deg_min or deg <= self.mask_deg_max

    def on_scan(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.mask_enabled:
            for i, r in enumerate(msg.ranges):
                if not math.isfinite(r) or r > self.mask_max_range:
                    continue
                deg = math.degrees(msg.angle_min + i * msg.angle_increment)
                if self._in_sector(deg):
                    msg.ranges[i] = self.mask_fill_range
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = ScanRestamper()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
